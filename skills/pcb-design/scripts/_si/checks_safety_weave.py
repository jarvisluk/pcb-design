"""ESD/TVS routing order, HV isolation barrier, Kelvin sense noise crossing, and fiber-weave skew checks."""

from __future__ import annotations

import math
import re
from collections import defaultdict
import heapq
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from .geometry import (
    bbox_to_polygon,
    point_in_polygon,
    point_in_pour,
    point_to_point_distance,
    point_to_polygon_edge_distance,
    point_to_segment_distance,
    segment_intersects_polygon,
    segment_to_polygon_distance,
    segment_to_polygon_edge_distance,
    segments_intersect,
)
from .models import (
    BoardData,
    Component,
    DiffPair,
    EPS,
    Finding,
    MIL_TO_MM,
    Pad,
    Point,
    Polygon,
    SIConfig,
    Track,
    Via,
    canonical_layer_name,
    is_ground_net,
    is_high_speed_net,
    is_power_net,
)
from .parsing import _as_polygon, _extract_stackup_list


_TVS_REF_RE = re.compile(r"^(?:TVS|ESD|D_ESD|U_ESD|PESD|TPD)", re.IGNORECASE)


_CONN_REF_RE = re.compile(r"^(?:J|CN|CON|USB|HDMI|RJ|P)\d+", re.IGNORECASE)


_KELVIN_NET_RE = re.compile(
    r"(?:^|[_\-\.])(?:CSA|CSB|ISENSE|ISNS|CS_?[PN]|VSENSE|VSNS|VFB|FB|SENSE_?[PN]|KELVIN)(?:$|[_\-\.\d])",
    re.IGNORECASE,
)


_SW_AGGRESSOR_RE = re.compile(
    r"(?:^|[_\-\.])(?:SW\d*|PH|PHASE|BST\d*|BOOT\d*|GATE|HG|LG|HO|LO|DRV|LX\d*)(?:$|[_\-\.])",
    re.IGNORECASE,
)


_LOW_SPEED_WEAVE_EXEMPT_RE = re.compile(
    r"(?:^|[_\-\.])(?:USB2|USB_2|USB-2|ETH_?100M|ETH_?1G|RGMII|RMII|CAN\d*|RS485|RS232|UART|SPI|I2C|I2S|PCIE_?GEN[12]|MIPI_?[12]G)(?:$|[_\-\.\d])",
    re.IGNORECASE,
)


_UHS_10G_PLUS_WEAVE_RE = re.compile(
    r"(?:PCIE[_\- ]?GEN[456]|GEN[456][_\- ]?PCIE|USB4|USB_4|TBT\d*|THUNDERBOLT|HDMI[_\- ]?2\.?1|25G|56G|112G|DDR5|LPDDR5|10GBASE|10G[_\-]|SFI|XFI|CEI)",
    re.IGNORECASE,
)


_UHS_WEAVE_RE = re.compile(
    r"(?:USB3|USB_3|USB-3|SS[TR]X|PCIE|PCI_E|HDMI|SATA|MIPI|SERDES|10G|DDR4|LPDDR4|DDR5)",
    re.IGNORECASE,
)


_SPREAD_GLASS_RE = re.compile(
    r"\b(?:1067|1078|3313|2113|7628|1035)\b|spread|flat[-_ ]?glass|ne[-_ ]?glass",
    re.IGNORECASE,
)


def _check_esd_tvs_path_via_and_stub(
    board: BoardData, raw: Dict[str, Any], cfg: SIConfig
) -> List[Finding]:
    """TI SLVA680A / SLVAEX9B: forbid vias between connector and TVS; flag long TVS stubs."""
    findings: List[Finding] = []
    scale = board.unit_scale

    # Identify TVS & connector components
    tvs_refs: Set[str] = set()
    conn_refs: Set[str] = set()
    for c in board.components:
        ctype = (c.comp_type or "").lower()
        if ctype in ("tvs", "esd", "esd_diode") or _TVS_REF_RE.search(c.ref):
            tvs_refs.add(c.ref)
        elif ctype in ("connector", "conn", "usb", "jack", "header") or _CONN_REF_RE.search(c.ref):
            conn_refs.add(c.ref)
    for r in raw.get("esd_components") or []:
        tvs_refs.add(str(r))
    for r in raw.get("connectors") or []:
        conn_refs.add(str(r))

    if not tvs_refs or not conn_refs:
        return findings

    pads_by_net: Dict[str, List[Pad]] = defaultdict(list)
    for pad in board.pads:
        if pad.net:
            pads_by_net[pad.net].append(pad)

    tracks_by_net: Dict[str, List[Track]] = defaultdict(list)
    for tr in board.tracks:
        if tr.net:
            tracks_by_net[tr.net].append(tr)

    vias_by_net: Dict[str, List[Via]] = defaultdict(list)
    for v in board.vias:
        if v.net:
            vias_by_net[v.net].append(v)

    for net, net_pads in sorted(pads_by_net.items()):
        if is_ground_net(net) or is_power_net(net):
            continue
        c_pads = [p for p in net_pads if p.comp in conn_refs]
        t_pads = [p for p in net_pads if p.comp in tvs_refs]
        if not c_pads or not t_pads:
            continue

        net_vias = vias_by_net.get(net, [])
        net_tracks = tracks_by_net.get(net, [])

        seen_via_between: Set[Tuple[str, str, str]] = set()
        # Pair each connector pad with its closest TVS pad on this net
        for cp in c_pads:
            tp = min(t_pads, key=lambda p: point_to_point_distance(cp.center, p.center))
            dist_ct = point_to_point_distance(cp.center, tp.center)
            if dist_ct < 1e-6:
                continue

            # (a) Check for any same-net via lying between connector pad and TVS pad
            for v in net_vias:
                # Project via onto segment cp -> tp
                dx, dy = tp.x - cp.x, tp.y - cp.y
                t_proj = ((v.x - cp.x) * dx + (v.y - cp.y) * dy) / (dist_ct * dist_ct)
                if 0.05 <= t_proj <= 0.95:
                    perp = point_to_segment_distance(v.center, cp.center, tp.center)
                    if perp <= max(1.5, dist_ct * 0.35):
                        vkey = (v.id, cp.comp, tp.comp)
                        if vkey in seen_via_between:
                            continue
                        seen_via_between.add(vkey)
                        findings.append(
                            Finding(
                                check="esd_tvs_path_via_and_stub",
                                severity="ERROR",
                                net=net,
                                layer=cp.layer,
                                message=(
                                    f"Via {v.id} on net {net} sits between connector {cp.comp} "
                                    f"and ESD/TVS {tp.comp} (degrades clamping / increases V_ESD at IC)"
                                ),
                                coords_mm=[[round(v.x, 4), round(v.y, 4)]],
                                details={
                                    "subcheck": "via_between_connector_and_tvs",
                                    "via_id": v.id,
                                    "connector_ref": cp.comp,
                                    "tvs_ref": tp.comp,
                                    "conn_to_tvs_mm": round(dist_ct, 3),
                                },
                            )
                        )

            # (b) Check for dead-end T-stub (including multi-segment stubs) and detours
            if net_tracks:
                snap = 0.15
                pad_tol = max(snap, tp.width * 0.6)
                layer_tracks = [tr for tr in net_tracks if tr.layer == tp.layer]

                # Build snapped graph for this layer, splitting segments where another segment endpoint touches interior
                nodes: List[Point] = []

                def _get_node(pt: Point) -> int:
                    for idx_n, npt in enumerate(nodes):
                        if point_to_point_distance(pt, npt) <= snap:
                            return idx_n
                    nodes.append(pt)
                    return len(nodes) - 1

                raw_pts: List[Point] = []
                for tr in layer_tracks:
                    raw_pts.append((tr.sx, tr.sy))
                    raw_pts.append((tr.ex, tr.ey))
                for p in net_pads:
                    if p.layer == tp.layer:
                        raw_pts.append(p.center)

                adj: Dict[int, List[Tuple[int, float]]] = defaultdict(list)

                def _add_edge(u: int, v: int, w: float) -> None:
                    if u == v or w <= 1e-9:
                        return
                    if not any(nb == v for nb, _ in adj[u]):
                        adj[u].append((v, w))
                        adj[v].append((u, w))

                for tr in layer_tracks:
                    a, b = (tr.sx, tr.sy), (tr.ex, tr.ey)
                    seg_len = tr.length
                    if seg_len <= 1e-9:
                        continue
                    dx, dy = b[0] - a[0], b[1] - a[1]
                    # Find all points touching the segment (endpoints + tee junctions + pads)
                    splits: List[Tuple[float, Point]] = [(0.0, a), (1.0, b)]
                    for pt in raw_pts:
                        d_pt = point_to_segment_distance(pt, a, b)
                        if d_pt <= max(snap, tr.width * 0.6):
                            t = max(0.0, min(1.0, ((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / (seg_len * seg_len)))
                            if 1e-4 < t < 1.0 - 1e-4:
                                splits.append((t, (a[0] + t * dx, a[1] + t * dy)))
                    splits.sort(key=lambda s: s[0])
                    dedup: List[Tuple[float, int]] = []
                    for t, sp in splits:
                        nid = _get_node(sp)
                        if not dedup or dedup[-1][1] != nid:
                            dedup.append((t, nid))
                    for k_i in range(len(dedup) - 1):
                        u_n, v_n = dedup[k_i][1], dedup[k_i + 1][1]
                        _add_edge(u_n, v_n, point_to_point_distance(nodes[u_n], nodes[v_n]))

                # Locate TVS pad node(s)
                tvs_nodes = [
                    idx_n for idx_n, npt in enumerate(nodes)
                    if point_to_point_distance(npt, tp.center) <= pad_tol
                ]
                conn_nodes = [
                    idx_n for idx_n, npt in enumerate(nodes)
                    if point_to_point_distance(npt, cp.center) <= max(snap, cp.width * 0.6)
                ]

                # Detect multi-segment dead-end T-stub starting from TVS pad
                mid_pass = any(len(adj.get(tn, ())) >= 2 for tn in tvs_nodes)
                if not mid_pass:
                    for tn in tvs_nodes:
                        if len(adj.get(tn, ())) != 1:
                            continue
                        cur = tn
                        prev = -1
                        total_stub = 0.0
                        seg_count = 0
                        visited_stub: Set[int] = {cur}
                        while True:
                            nbs = [(nb, w) for nb, w in adj.get(cur, ()) if nb != prev]
                            if not nbs:
                                break
                            nxt, w = nbs[0]
                            total_stub += w
                            seg_count += 1
                            if nxt in visited_stub:
                                break
                            visited_stub.add(nxt)
                            # Stop at a T-junction (degree >= 3) or non-TVS pad
                            if len(adj.get(nxt, ())) >= 3:
                                break
                            if any(
                                p.comp != tp.comp and point_to_point_distance(nodes[nxt], p.center) <= max(snap, p.width * 0.6)
                                for p in net_pads
                                if p.layer == tp.layer
                            ):
                                break
                            prev, cur = cur, nxt
                        if total_stub > cfg.tvs_stub_warn_mm:
                            sev = "ERROR" if total_stub > cfg.tvs_stub_error_mm else "WARN"
                            findings.append(
                                Finding(
                                    check="esd_tvs_path_via_and_stub",
                                    severity=sev,
                                    net=net,
                                    layer=tp.layer,
                                    message=(
                                        f"ESD/TVS {tp.comp} on net {net} is fed by a {total_stub:.2f} mm "
                                        f"({seg_count}-segment) T-stub (> {cfg.tvs_stub_warn_mm:.2f} mm; "
                                        f"route flow-through directly across TVS pad)"
                                    ),
                                    coords_mm=[[round(tp.x, 4), round(tp.y, 4)]],
                                    details={
                                        "subcheck": "tvs_stub_too_long",
                                        "tvs_ref": tp.comp,
                                        "stub_length_mm": round(total_stub, 3),
                                        "stub_segments": seg_count,
                                        "threshold_mm": cfg.tvs_stub_warn_mm,
                                    },
                                )
                            )
                        break

                # Detect routed detour between connector pad and TVS pad (shortest path >> straight-line)
                if conn_nodes and tvs_nodes:
                    tvs_set = set(tvs_nodes)
                    dist_map: Dict[int, float] = {cn: 0.0 for cn in conn_nodes}
                    pq: List[Tuple[float, int]] = [(0.0, cn) for cn in conn_nodes]
                    routed_len: Optional[float] = None
                    while pq:
                        d_cur, u = heapq.heappop(pq)
                        if u in tvs_set:
                            routed_len = d_cur
                            break
                        if d_cur > dist_map.get(u, math.inf) + 1e-9:
                            continue
                        for nb, w in adj.get(u, ()):
                            nd = d_cur + w
                            if nd < dist_map.get(nb, math.inf):
                                dist_map[nb] = nd
                                heapq.heappush(pq, (nd, nb))
                    if (
                        routed_len is not None
                        and routed_len > max(dist_ct * 1.5, dist_ct + 2.0)
                        and (routed_len - dist_ct) > cfg.tvs_stub_warn_mm
                    ):
                        extra = routed_len - dist_ct
                        sev = "ERROR" if extra > cfg.tvs_stub_error_mm else "WARN"
                        findings.append(
                            Finding(
                                check="esd_tvs_path_via_and_stub",
                                severity=sev,
                                net=net,
                                layer=tp.layer,
                                message=(
                                    f"Routed path from connector {cp.comp} to ESD/TVS {tp.comp} on {net} "
                                    f"detours to {routed_len:.2f} mm vs {dist_ct:.2f} mm direct "
                                    f"(+{extra:.2f} mm excess inductance)"
                                ),
                                coords_mm=[[round(tp.x, 4), round(tp.y, 4)]],
                                details={
                                    "subcheck": "tvs_path_detour",
                                    "connector_ref": cp.comp,
                                    "tvs_ref": tp.comp,
                                    "direct_distance_mm": round(dist_ct, 3),
                                    "routed_distance_mm": round(routed_len, 3),
                                    "excess_length_mm": round(extra, 3),
                                },
                            )
                        )

            # (c) Unprotected connector-to-TVS segment parallelism vs other signal traces (< 3W gap)
            dp_partner: Dict[str, str] = {}
            for dp in board.diff_pairs:
                dp_partner[dp.pos_net] = dp.neg_net
                dp_partner[dp.neg_net] = dp.pos_net
            partner_net = dp_partner.get(net, "")
            unprot_segs = [
                tr for tr in net_tracks
                if tr.layer == cp.layer
                and (
                    point_to_segment_distance(cp.center, (tr.sx, tr.sy), (tr.ex, tr.ey)) <= max(1.5, dist_ct * 0.6)
                    or point_to_segment_distance(tp.center, (tr.sx, tr.sy), (tr.ex, tr.ey)) <= max(1.5, dist_ct * 0.6)
                )
            ]
            seen_par: Set[Tuple[str, str]] = set()
            for useg in unprot_segs:
                u_dx, u_dy = useg.ex - useg.sx, useg.ey - useg.sy
                u_len = math.hypot(u_dx, u_dy)
                if u_len <= 1e-6:
                    continue
                for otr in board.tracks:
                    if not otr.net or otr.net == net or otr.net == partner_net:
                        continue
                    if otr.layer != useg.layer:
                        continue
                    if is_ground_net(otr.net) or is_power_net(otr.net):
                        continue
                    o_dx, o_dy = otr.ex - otr.sx, otr.ey - otr.sy
                    o_len = math.hypot(o_dx, o_dy)
                    if o_len <= 1e-6:
                        continue
                    cos_a = min(1.0, abs((u_dx * o_dx + u_dy * o_dy) / (u_len * o_len)))
                    if math.degrees(math.acos(cos_a)) > 15.0:
                        continue
                    d_cc = _seg_to_seg_dist((useg.sx, useg.sy), (useg.ex, useg.ey), (otr.sx, otr.sy), (otr.ex, otr.ey))
                    w_max = max(useg.width, otr.width)
                    gap = d_cc - 0.5 * (useg.width + otr.width)
                    if gap < 3.0 * w_max - EPS:
                        pk = (useg.id, otr.net)
                        if pk in seen_par:
                            continue
                        seen_par.add(pk)
                        findings.append(
                            Finding(
                                check="esd_tvs_path_via_and_stub",
                                severity="WARN",
                                net=net,
                                layer=useg.layer,
                                message=(
                                    f"Unprotected connector-to-TVS trace {useg.id} ({net}) runs parallel "
                                    f"to {otr.net} with gap {gap:.3f} mm (< 3W = {3.0 * w_max:.3f} mm)"
                                ),
                                coords_mm=[[round((useg.sx + useg.ex) * 0.5, 4), round((useg.sy + useg.ey) * 0.5, 4)]],
                                details={
                                    "subcheck": "unprotected_tvs_parallel_coupling",
                                    "unprotected_track_id": useg.id,
                                    "coupled_net": otr.net,
                                    "gap_mm": round(gap, 4),
                                    "required_gap_mm": round(3.0 * w_max, 4),
                                },
                            )
                        )

    # (d) TVS GND pad return via count & conductive_epoxy VIP check
    is_multilayer = len(board.stackup) >= 2 or len(board.pours) > 0
    gnd_vias = [v for v in board.vias if is_ground_net(v.net)]
    seen_tvs_gnd_missing: Set[str] = set()
    for tvs_ref in sorted(tvs_refs):
        tvs_gnd_pads = [p for p in board.pads if p.comp == tvs_ref and is_ground_net(p.net)]
        for gp in tvs_gnd_pads:
            near_vias = [
                v for v in gnd_vias
                if point_to_point_distance(gp.center, v.center) <= 2.0 + EPS
            ]
            if is_multilayer and len(near_vias) == 0:
                if tvs_ref in seen_tvs_gnd_missing:
                    continue
                seen_tvs_gnd_missing.add(tvs_ref)
                findings.append(
                    Finding(
                        check="esd_tvs_path_via_and_stub",
                        severity="ERROR",
                        net=gp.net,
                        layer=gp.layer,
                        message=(
                            f"ESD/TVS {tvs_ref} GND pad has 0 GND return vias within 2.0 mm "
                            f"on multilayer board"
                        ),
                        coords_mm=[[round(gp.x, 4), round(gp.y, 4)]],
                        details={
                            "subcheck": "tvs_gnd_via_missing",
                            "tvs_ref": tvs_ref,
                            "gnd_via_count": 0,
                        },
                    )
                )
            elif len(near_vias) < 2:
                findings.append(
                    Finding(
                        check="esd_tvs_path_via_and_stub",
                        severity="WARN",
                        net=gp.net,
                        layer=gp.layer,
                        message=(
                            f"ESD/TVS {tvs_ref} GND pad has only {len(near_vias)} GND return via "
                            f"within 2.0 mm (recommended >= 2)"
                        ),
                        coords_mm=[[round(gp.x, 4), round(gp.y, 4)]],
                        details={
                            "subcheck": "tvs_gnd_via_insufficient",
                            "tvs_ref": tvs_ref,
                            "gnd_via_count": len(near_vias),
                            "min_required": 2,
                        },
                    )
                )
            for nv in near_vias:
                if nv.via_fill == "conductive_epoxy":
                    findings.append(
                        Finding(
                            check="esd_tvs_path_via_and_stub",
                            severity="WARN",
                            net=gp.net,
                            layer=gp.layer,
                            message=(
                                f"ESD/TVS {tvs_ref} GND via {nv.id} uses conductive_epoxy fill "
                                f"(risk of high surge impedance / thermal failure under ESD)"
                            ),
                            coords_mm=[[round(nv.x, 4), round(nv.y, 4)]],
                            details={
                                "subcheck": "tvs_gnd_via_conductive_epoxy",
                                "tvs_ref": tvs_ref,
                                "via_id": nv.id,
                                "via_fill": nv.via_fill,
                            },
                        )
                    )
    return findings


def _pad_polygon(pad: Pad) -> Polygon:
    hw = max(0.0, pad.width * 0.5)
    hh = max(0.0, pad.height * 0.5)
    return bbox_to_polygon([pad.x - hw, pad.y - hh, pad.x + hw, pad.y + hh])


def _polygons_intersect(p1: Polygon, p2: Polygon) -> bool:
    if not p1 or not p2:
        return False
    if any(point_in_polygon(pt, p2) for pt in p1):
        return True
    if any(point_in_polygon(pt, p1) for pt in p2):
        return True
    n1 = len(p1)
    for i in range(n1):
        if segment_intersects_polygon(p1[i], p1[(i + 1) % n1], p2):
            return True
    return False


def _seg_to_seg_dist(a1: Point, a2: Point, b1: Point, b2: Point) -> float:
    if segments_intersect(a1, a2, b1, b2):
        return 0.0
    return min(
        point_to_segment_distance(a1, b1, b2),
        point_to_segment_distance(a2, b1, b2),
        point_to_segment_distance(b1, a1, a2),
        point_to_segment_distance(b2, a1, a2),
    )


def _poly_to_poly_dist(p1: Polygon, p2: Polygon) -> float:
    if _polygons_intersect(p1, p2):
        return 0.0
    min_d = math.inf
    n1 = len(p1)
    for i in range(n1):
        d = segment_to_polygon_edge_distance(p1[i], p1[(i + 1) % n1], p2)
        if d < min_d:
            min_d = d
    return min_d


def _via_spans_layer(via: Via, layer: str, board: BoardData) -> bool:
    if not via.start_layer or not via.end_layer:
        return True
    by_name = board.layer_by_name()
    s_lyr = by_name.get(canonical_layer_name(via.start_layer))
    e_lyr = by_name.get(canonical_layer_name(via.end_layer))
    t_lyr = by_name.get(canonical_layer_name(layer))
    if s_lyr is None or e_lyr is None or t_lyr is None:
        return True
    lo, hi = sorted((s_lyr.index, e_lyr.index))
    return lo <= t_lyr.index <= hi


def _prim_clearance(prim_a: Tuple[str, str, Any, Point], prim_b: Tuple[str, str, Any, Point]) -> float:
    ka, _ida, ga, _ca = prim_a
    kb, _idb, gb, _cb = prim_b

    # Canonical ordering by kind: track < pad < via < pour
    order = {"track": 0, "pad": 1, "via": 2, "pour": 3}
    if order[ka] > order[kb]:
        return _prim_clearance(prim_b, prim_a)

    if ka == "track" and kb == "track":
        ta, tb = ga, gb
        d_cc = _seg_to_seg_dist((ta.sx, ta.sy), (ta.ex, ta.ey), (tb.sx, tb.sy), (tb.ex, tb.ey))
        return max(0.0, d_cc - 0.5 * (ta.width + tb.width))

    if ka == "track" and kb == "pad":
        ta, poly = ga, gb
        d = segment_to_polygon_distance((ta.sx, ta.sy), (ta.ex, ta.ey), poly)
        return max(0.0, d - 0.5 * ta.width)

    if ka == "track" and kb == "via":
        ta, v = ga, gb
        d = point_to_segment_distance(v.center, (ta.sx, ta.sy), (ta.ex, ta.ey))
        return max(0.0, d - 0.5 * ta.width - 0.5 * v.diameter)

    if ka == "track" and kb == "pour":
        ta, pr = ga, gb
        best = math.inf
        a, b = (ta.sx, ta.sy), (ta.ex, ta.ey)
        for ring in pr.polygons:
            if segment_intersects_polygon(a, b, ring):
                if not pr.voids:
                    return 0.0
                # Check if segment midpoint is strictly inside a void
                mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)
                if point_in_pour(mid, pr) or point_in_pour(a, pr) or point_in_pour(b, pr):
                    return 0.0
                for void in pr.voids:
                    best = min(best, segment_to_polygon_edge_distance(a, b, void))
            else:
                best = min(best, segment_to_polygon_edge_distance(a, b, ring))
        return max(0.0, best - 0.5 * ta.width)

    if ka == "pad" and kb == "pad":
        return _poly_to_poly_dist(ga, gb)

    if ka == "pad" and kb == "via":
        poly, v = ga, gb
        if point_in_polygon(v.center, poly):
            return 0.0
        return max(0.0, point_to_polygon_edge_distance(v.center, poly) - 0.5 * v.diameter)

    if ka == "pad" and kb == "pour":
        poly, pr = ga, gb
        best = math.inf
        for ring in pr.polygons:
            if _polygons_intersect(poly, ring):
                if not pr.voids:
                    return 0.0
                if any(point_in_pour(pt, pr) for pt in poly):
                    return 0.0
                for void in pr.voids:
                    for i in range(len(poly)):
                        best = min(best, segment_to_polygon_edge_distance(poly[i], poly[(i + 1) % len(poly)], void))
            else:
                best = min(best, _poly_to_poly_dist(poly, ring))
        return max(0.0, best)

    if ka == "via" and kb == "via":
        va, vb = ga, gb
        return max(0.0, point_to_point_distance(va.center, vb.center) - 0.5 * (va.diameter + vb.diameter))

    if ka == "via" and kb == "pour":
        v, pr = ga, gb
        best = math.inf
        if point_in_pour(v.center, pr):
            return 0.0
        for ring in pr.polygons:
            best = min(best, point_to_polygon_edge_distance(v.center, ring))
        for void in pr.voids:
            best = min(best, point_to_polygon_edge_distance(v.center, void))
        return max(0.0, best - 0.5 * v.diameter)

    if ka == "pour" and kb == "pour":
        pra, prb = ga, gb
        best = math.inf
        for ra in pra.polygons:
            for rb in prb.polygons:
                best = min(best, _poly_to_poly_dist(ra, rb))
        return max(0.0, best)

    return math.inf


def _check_isolation_barrier_and_hv_clearance(
    board: BoardData, raw: Dict[str, Any], cfg: SIConfig
) -> List[Finding]:
    """TI SLLA284G / ADI AN-1109 / TI SLUP419: isolation barrier keepout & HV clearance."""
    findings: List[Finding] = []
    scale = board.unit_scale

    raw_barriers = raw.get("isolation_barriers") or raw.get("isolation_keepouts") or []
    for idx, rb in enumerate(raw_barriers if isinstance(raw_barriers, list) else []):
        if not isinstance(rb, dict):
            continue
        bid = str(rb.get("id") or f"barrier_{idx}")
        poly: Optional[Polygon] = None
        if rb.get("polygon"):
            poly = _as_polygon(rb["polygon"], scale)
        elif rb.get("bbox") and len(rb["bbox"]) == 4:
            poly = bbox_to_polygon([float(v) * scale for v in rb["bbox"]])
        if not poly or len(poly) < 3:
            continue
        owner_refs = {str(r) for r in (rb.get("owner_refs") or [])}
        layers_raw = rb.get("layers")
        target_layers: Optional[Set[str]] = None
        if isinstance(layers_raw, list) and layers_raw:
            target_layers = {canonical_layer_name(str(l)) for l in layers_raw}

        def _layer_in_scope(lyr: str) -> bool:
            return target_layers is None or canonical_layer_name(lyr) in target_layers

        # Check pours intruding into barrier
        for pr in board.pours:
            if not _layer_in_scope(pr.layer):
                continue
            for p_ring in pr.polygons:
                hit = any(point_in_polygon(pt, poly) for pt in p_ring) or any(
                    point_in_polygon(pt, p_ring) for pt in poly
                )
                if not hit:
                    n_p = len(p_ring)
                    for i in range(n_p):
                        if segment_intersects_polygon(p_ring[i], p_ring[(i + 1) % n_p], poly):
                            hit = True
                            break
                if hit:
                    c_pt = poly[0]
                    findings.append(
                        Finding(
                            check="isolation_barrier_and_hv_clearance",
                            severity="ERROR",
                            net=pr.net or "POUR",
                            layer=pr.layer,
                            message=(
                                f"Copper pour {pr.id} ({pr.net}) on {pr.layer} intrudes into "
                                f"isolation barrier {bid} (violates isolation keepout)"
                            ),
                            coords_mm=[[round(c_pt[0], 4), round(c_pt[1], 4)]],
                            details={"subcheck": "isolation_barrier_pour", "barrier_id": bid, "pour_id": pr.id},
                        )
                    )
                    break

        # Check traces intruding into barrier
        for tr in board.tracks:
            if not _layer_in_scope(tr.layer):
                continue
            if segment_intersects_polygon((tr.sx, tr.sy), (tr.ex, tr.ey), poly):
                mid = ((tr.sx + tr.ex) * 0.5, (tr.sy + tr.ey) * 0.5)
                findings.append(
                    Finding(
                        check="isolation_barrier_and_hv_clearance",
                        severity="ERROR",
                        net=tr.net,
                        layer=tr.layer,
                        message=(
                            f"Trace {tr.id} ({tr.net}) on {tr.layer} crosses isolation barrier {bid}"
                        ),
                        coords_mm=[[round(mid[0], 4), round(mid[1], 4)]],
                        details={"subcheck": "isolation_barrier_trace", "barrier_id": bid, "track_id": tr.id},
                    )
                )

        # Check vias intruding into barrier
        for v in board.vias:
            if point_in_polygon(v.center, poly) or point_to_polygon_edge_distance(v.center, poly) < v.diameter * 0.5:
                findings.append(
                    Finding(
                        check="isolation_barrier_and_hv_clearance",
                        severity="ERROR",
                        net=v.net,
                        layer="ALL",
                        message=f"Via {v.id} ({v.net}) intrudes into isolation barrier {bid}",
                        coords_mm=[[round(v.x, 4), round(v.y, 4)]],
                        details={"subcheck": "isolation_barrier_via", "barrier_id": bid, "via_id": v.id},
                    )
                )

        # Check non-owner pads intruding into barrier (full copper boundary, not center only)
        for pad in board.pads:
            if pad.comp and pad.comp in owner_refs:
                continue
            if not pad.is_through_hole and not _layer_in_scope(pad.layer):
                continue
            pad_poly = _pad_polygon(pad)
            if _polygons_intersect(pad_poly, poly):
                findings.append(
                    Finding(
                        check="isolation_barrier_and_hv_clearance",
                        severity="ERROR",
                        net=pad.net,
                        layer="ALL" if pad.is_through_hole else pad.layer,
                        message=f"Pad {pad.id} ({pad.comp}/{pad.net}) copper boundary intrudes into isolation barrier {bid}",
                        coords_mm=[[round(pad.x, 4), round(pad.y, 4)]],
                        details={"subcheck": "isolation_barrier_pad", "barrier_id": bid, "pad_id": pad.id},
                    )
                )

    # Check explicit HV clearance rules across all copper primitives (track, pad, via, pour)
    raw_hv = raw.get("hv_rules") or []
    if isinstance(raw_hv, list) and raw_hv:
        all_layers: Set[str] = set()
        for tr in board.tracks:
            all_layers.add(tr.layer)
        for pad in board.pads:
            all_layers.add(pad.layer)
        for pr in board.pours:
            all_layers.add(pr.layer)
        for lyr in board.stackup:
            all_layers.add(lyr.name)
        if not all_layers and board.vias:
            all_layers.add("Top")

        for r_idx, rule in enumerate(raw_hv):
            if not isinstance(rule, dict):
                continue
            net_a = str(rule.get("net_a") or "")
            net_b = str(rule.get("net_b") or "")
            min_clr = float(rule.get("min_clearance_mm") or 0.0)
            if not net_a or not net_b or min_clr <= 0:
                continue
            for lyr in sorted(all_layers):
                prims_a: List[Tuple[str, str, Any, Point]] = []
                prims_b: List[Tuple[str, str, Any, Point]] = []

                for tr in board.tracks:
                    if tr.layer != lyr:
                        continue
                    mid = ((tr.sx + tr.ex) * 0.5, (tr.sy + tr.ey) * 0.5)
                    if tr.net == net_a:
                        prims_a.append(("track", tr.id, tr, mid))
                    elif tr.net == net_b:
                        prims_b.append(("track", tr.id, tr, mid))

                for pad in board.pads:
                    if not pad.is_through_hole and pad.layer != lyr:
                        continue
                    if pad.net == net_a:
                        prims_a.append(("pad", pad.id, _pad_polygon(pad), pad.center))
                    elif pad.net == net_b:
                        prims_b.append(("pad", pad.id, _pad_polygon(pad), pad.center))

                for v in board.vias:
                    if not _via_spans_layer(v, lyr, board):
                        continue
                    if v.net == net_a:
                        prims_a.append(("via", v.id, v, v.center))
                    elif v.net == net_b:
                        prims_b.append(("via", v.id, v, v.center))

                for pr in board.pours:
                    if pr.layer != lyr or not pr.polygons:
                        continue
                    c_pt = pr.polygons[0][0]
                    if pr.net == net_a:
                        prims_a.append(("pour", pr.id, pr, c_pt))
                    elif pr.net == net_b:
                        prims_b.append(("pour", pr.id, pr, c_pt))

                if not prims_a or not prims_b:
                    continue

                worst_gap: Optional[float] = None
                worst_pt: Optional[Point] = None
                worst_pair: Tuple[str, str] = ("", "")
                for pa in prims_a:
                    for pb in prims_b:
                        gap = _prim_clearance(pa, pb)
                        if worst_gap is None or gap < worst_gap:
                            worst_gap = gap
                            worst_pt = pa[3]
                            worst_pair = (f"{pa[0]}:{pa[1]}", f"{pb[0]}:{pb[1]}")
                if worst_gap is not None and worst_gap + 1e-6 < min_clr:
                    findings.append(
                        Finding(
                            check="isolation_barrier_and_hv_clearance",
                            severity="ERROR",
                            net=f"{net_a},{net_b}",
                            layer=lyr,
                            message=(
                                f"HV clearance between {net_a} ({worst_pair[0]}) and {net_b} ({worst_pair[1]}) "
                                f"on {lyr} is {worst_gap:.3f} mm (< required {min_clr:.3f} mm)"
                            ),
                            coords_mm=[[round(worst_pt[0], 4), round(worst_pt[1], 4)]] if worst_pt else [],
                            details={
                                "subcheck": "hv_clearance",
                                "net_a": net_a,
                                "net_b": net_b,
                                "primitive_a": worst_pair[0],
                                "primitive_b": worst_pair[1],
                                "measured_gap_mm": round(worst_gap, 4),
                                "min_clearance_mm": min_clr,
                            },
                        )
                    )
    return findings


def _check_kelvin_sense_noise_crossing(
    board: BoardData, cfg: SIConfig
) -> List[Finding]:
    """TI SLVAFJ3 §2.3: Kelvin current-sense / FB nets must not cross SW/BST/gate-drive noise."""
    findings: List[Finding] = []
    kelvin_tracks = [
        tr for tr in board.tracks
        if tr.net and not is_ground_net(tr.net) and _KELVIN_NET_RE.search(tr.net)
    ]
    sw_tracks = [
        tr for tr in board.tracks
        if tr.net and not is_ground_net(tr.net) and _SW_AGGRESSOR_RE.search(tr.net)
    ]
    sw_pours = [
        pr for pr in board.pours
        if pr.net and not is_ground_net(pr.net) and _SW_AGGRESSOR_RE.search(pr.net)
    ]
    inductor_comps = [
        c for c in board.components
        if re.match(r"^L\d+", c.ref, re.IGNORECASE)
        or (c.comp_type or "").strip().lower() in ("inductor", "choke", "l")
    ]
    if not kelvin_tracks or (not sw_tracks and not sw_pours and not inductor_comps):
        return findings

    # Build layer adjacency map from stackup
    adj_layers: Dict[str, Set[str]] = defaultdict(set)
    for i, lyr in enumerate(board.stackup):
        if i > 0:
            adj_layers[lyr.name].add(board.stackup[i - 1].name)
        if i + 1 < len(board.stackup):
            adj_layers[lyr.name].add(board.stackup[i + 1].name)

    for kt in kelvin_tracks:
        # Check against noisy switching pours (same or adjacent layer)
        for sp in sw_pours:
            same_l = kt.layer == sp.layer
            adj_l = sp.layer in adj_layers.get(kt.layer, set())
            if not (same_l or adj_l):
                continue
            for ring in sp.polygons:
                if segment_intersects_polygon((kt.sx, kt.sy), (kt.ex, kt.ey), ring):
                    mid = ((kt.sx + kt.ex) * 0.5, (kt.sy + kt.ey) * 0.5)
                    findings.append(
                        Finding(
                            check="kelvin_sense_noise_crossing",
                            severity="ERROR" if same_l else "WARN",
                            net=kt.net,
                            layer=kt.layer,
                            message=(
                                f"Kelvin/sense trace {kt.id} ({kt.net}) on {kt.layer} crosses "
                                f"noisy switching pour {sp.net} on {sp.layer}"
                            ),
                            coords_mm=[[round(mid[0], 4), round(mid[1], 4)]],
                            details={
                                "sense_track_id": kt.id,
                                "aggressor_net": sp.net,
                                "aggressor_layer": sp.layer,
                                "same_layer": same_l,
                            },
                        )
                    )
                    break

        # Check against noisy switching traces (same or adjacent layer)
        for st in sw_tracks:
            if st.net == kt.net:
                continue
            same_l = kt.layer == st.layer
            adj_l = st.layer in adj_layers.get(kt.layer, set())
            if not (same_l or adj_l):
                continue
            crosses = segments_intersect((kt.sx, kt.sy), (kt.ex, kt.ey), (st.sx, st.sy), (st.ex, st.ey))
            d_min = 0.0 if crosses else min(
                point_to_segment_distance((kt.sx, kt.sy), (st.sx, st.sy), (st.ex, st.ey)),
                point_to_segment_distance((kt.ex, kt.ey), (st.sx, st.sy), (st.ex, st.ey)),
                point_to_segment_distance((st.sx, st.sy), (kt.sx, kt.sy), (kt.ex, kt.ey)),
                point_to_segment_distance((st.ex, st.ey), (kt.sx, kt.sy), (kt.ex, kt.ey)),
            )
            if crosses or d_min < cfg.kelvin_sw_clearance_mm:
                mid = ((kt.sx + kt.ex) * 0.5, (kt.sy + kt.ey) * 0.5)
                findings.append(
                    Finding(
                        check="kelvin_sense_noise_crossing",
                        severity="ERROR" if (crosses or same_l) else "WARN",
                        net=kt.net,
                        layer=kt.layer,
                        message=(
                            f"Kelvin/sense trace {kt.id} ({kt.net}, {kt.layer}) "
                            f"{'crosses' if crosses else f'is {d_min:.2f} mm from'} "
                            f"switching node {st.net} ({st.layer})"
                        ),
                        coords_mm=[[round(mid[0], 4), round(mid[1], 4)]],
                        details={
                            "sense_track_id": kt.id,
                            "aggressor_net": st.net,
                            "aggressor_layer": st.layer,
                            "crosses": crosses,
                            "distance_mm": round(d_min, 4),
                        },
                    )
                )

        # Check Kelvin/FB/sense traces crossing or within 1.0 mm of inductor (L*) bodies
        for ind in inductor_comps:
            same_l = canonical_layer_name(kt.layer) == canonical_layer_name(ind.layer)
            adj_l = canonical_layer_name(ind.layer) in adj_layers.get(canonical_layer_name(kt.layer), set())
            if not (same_l or adj_l):
                continue
            ind_pads = [p for p in board.pads if p.comp == ind.ref]
            if len(ind_pads) >= 2:
                xs = [p.x - p.width * 0.5 for p in ind_pads] + [p.x + p.width * 0.5 for p in ind_pads]
                ys = [p.y - p.height * 0.5 for p in ind_pads] + [p.y + p.height * 0.5 for p in ind_pads]
                body = bbox_to_polygon([min(xs), min(ys), max(xs), max(ys)])
            else:
                body = bbox_to_polygon([ind.x - 1.5, ind.y - 1.5, ind.x + 1.5, ind.y + 1.5])
            d_ind = segment_to_polygon_distance((kt.sx, kt.sy), (kt.ex, kt.ey), body)
            if d_ind < 1.0 - EPS:
                crosses_ind = d_ind <= EPS
                mid = ((kt.sx + kt.ex) * 0.5, (kt.sy + kt.ey) * 0.5)
                findings.append(
                    Finding(
                        check="kelvin_sense_noise_crossing",
                        severity="ERROR" if (crosses_ind and same_l) else "WARN",
                        net=kt.net,
                        layer=kt.layer,
                        message=(
                            f"Kelvin/sense trace {kt.id} ({kt.net}, {kt.layer}) "
                            f"{'crosses' if crosses_ind else f'is {d_ind:.2f} mm from'} "
                            f"inductor {ind.ref} ({ind.layer}) body"
                        ),
                        coords_mm=[[round(mid[0], 4), round(mid[1], 4)]],
                        details={
                            "subcheck": "kelvin_near_inductor",
                            "sense_track_id": kt.id,
                            "inductor_ref": ind.ref,
                            "inductor_layer": ind.layer,
                            "distance_mm": round(d_ind, 4),
                            "crosses": crosses_ind,
                        },
                    )
                )
    return findings


def _extract_panel_rotation_deg(raw: Dict[str, Any]) -> float:
    for container in (raw, raw.get("fabrication"), raw.get("board")):
        if not isinstance(container, dict):
            continue
        for k in ("panel_rotation_deg", "panelRotationDeg", "panel_angle_deg", "artwork_rotation_deg"):
            if container.get(k) is not None:
                try:
                    return abs(float(container[k]))
                except (TypeError, ValueError):
                    pass
    return 0.0


def _layer_has_spread_glass(raw: Dict[str, Any], layers_used: Set[str]) -> Optional[str]:
    """Return matched spread/tight glass style string if all used layers are covered.

    Per-layer weave overrides in ``stackup`` take precedence over board-level
    ``glass_style`` so a board-level spread-glass setting never blanket-exempts
    a layer with an explicit non-spread glass style.
    """
    board_style: Optional[str] = None
    for container in (raw, raw.get("fabrication"), raw.get("board")):
        if isinstance(container, dict):
            for k in ("glass_style", "glassStyle", "weave_style", "weave"):
                val = container.get(k)
                if val:
                    board_style = str(val)
                    break
        if board_style is not None:
            break

    raw_stackup = _extract_stackup_list(raw.get("stackup"))
    layer_styles: Dict[str, str] = {}
    if raw_stackup:
        total_layers = len(raw_stackup)
        explicit_styles: List[Tuple[int, str]] = []
        for idx, entry in enumerate(raw_stackup):
            style_val = ""
            for k in ("glass_style", "glassStyle", "weave_style", "weave", "prepreg_glass", "core_glass"):
                if entry.get(k):
                    style_val = str(entry[k])
                    break
            if not style_val:
                continue
            explicit_styles.append((idx, style_val))
            name = canonical_layer_name(str(entry.get("name") or entry.get("layer") or ""), total_layers=total_layers)
            if name:
                layer_styles[name] = style_val

        # Propagate from adjacent dielectric/plane layers only when neighbor lacks explicit override
        for idx, style_val in explicit_styles:
            for nb_idx in (idx - 1, idx + 1):
                if 0 <= nb_idx < len(raw_stackup) and isinstance(raw_stackup[nb_idx], dict):
                    nb_name = canonical_layer_name(
                        str(raw_stackup[nb_idx].get("name") or raw_stackup[nb_idx].get("layer") or ""),
                        total_layers=total_layers,
                    )
                    if nb_name and nb_name not in layer_styles:
                        layer_styles[nb_name] = style_val

    if not layers_used:
        return None
    matched_styles: List[str] = []
    for lyr in layers_used:
        canon = canonical_layer_name(lyr)
        if canon in layer_styles:
            st = layer_styles[canon]
        elif board_style is not None:
            st = board_style
        else:
            return None
        if not (st and _SPREAD_GLASS_RE.search(st)):
            return None
        matched_styles.append(st)
    return matched_styles[0] if matched_styles else None


def _extract_dp_data_rate_gbps(raw: Dict[str, Any], dp: DiffPair) -> Optional[float]:
    raw_dps = raw.get("diffPairs")
    if raw_dps is None:
        raw_dps = raw.get("diff_pairs") or []
    if isinstance(raw_dps, dict) and isinstance(raw_dps.get("result"), list):
        raw_dps = raw_dps["result"]
    if not isinstance(raw_dps, list):
        return None
    for item in raw_dps:
        if not isinstance(item, dict):
            continue
        nm = str(item.get("name") or "").strip()
        pos = str(item.get("pos") or item.get("posNet") or item.get("positiveNet") or item.get("p") or "").strip()
        neg = str(item.get("neg") or item.get("negNet") or item.get("negativeNet") or item.get("n") or "").strip()
        if nm == dp.name or (pos == dp.pos_net and neg == dp.neg_net):
            for k in ("data_rate_gbps", "dataRateGbps", "rate_gbps", "speed_gbps", "bitrate_gbps", "gbps"):
                if item.get(k) is not None:
                    try:
                        return float(item[k])
                    except (TypeError, ValueError):
                        pass
    return None


def _classify_weave_speed_tier(dp: DiffPair, rate_gbps: Optional[float]) -> Tuple[str, str]:
    """Return (tier, basis) where tier is 'low' (<5G), 'hs' (5-10G), or 'uhs' (>=10G)."""
    if rate_gbps is not None:
        if rate_gbps < 5.0:
            return "low", f"{rate_gbps:.2f} Gbps (< 5 Gbps)"
        if rate_gbps < 10.0:
            return "hs", f"{rate_gbps:.2f} Gbps (5-10 Gbps)"
        return "uhs", f"{rate_gbps:.2f} Gbps (>= 10 Gbps)"
    tokens = f"{dp.name} {dp.pos_net} {dp.neg_net}"
    if _LOW_SPEED_WEAVE_EXEMPT_RE.search(tokens):
        return "low", "protocol<5Gbps"
    if _UHS_10G_PLUS_WEAVE_RE.search(tokens):
        return "uhs", "protocol>=10Gbps"
    if _UHS_WEAVE_RE.search(tokens):
        return "hs", "protocol_5-10Gbps"
    return "low", "generic_non_hs"


def _check_fiber_weave_skew_risk(
    board: BoardData, raw: Dict[str, Any], cfg: SIConfig
) -> List[Finding]:
    """TI SPRAAR7J §2.1 / Intel PDG / NVIDIA DG: speed-tiered fiber-weave skew check with material & panel exemptions."""
    findings: List[Finding] = []
    if not board.diff_pairs:
        return findings

    panel_rot = _extract_panel_rotation_deg(raw)
    if panel_rot >= cfg.fiber_weave_panel_rotation_min_deg:
        if cfg.report_info:
            findings.append(
                Finding(
                    check="fiber_weave_skew_risk",
                    severity="INFO",
                    net="BOARD",
                    layer="ALL",
                    message=(
                        f"Fiber-weave skew mitigated at panel level (panel_rotation_deg={panel_rot:.1f} deg "
                        f">= {cfg.fiber_weave_panel_rotation_min_deg:.1f} deg)"
                    ),
                    coords_mm=[],
                    details={"exempt_reason": "panel_rotation", "panel_rotation_deg": panel_rot},
                )
            )
        return findings

    tracks_by_net: Dict[str, List[Track]] = defaultdict(list)
    for tr in board.tracks:
        if tr.net:
            tracks_by_net[tr.net].append(tr)

    tol_deg = cfg.fiber_weave_ortho_tol_deg
    for dp in board.diff_pairs:
        rate_gbps = _extract_dp_data_rate_gbps(raw, dp)
        tier, basis = _classify_weave_speed_tier(dp, rate_gbps)
        if tier == "low":
            continue

        pair_tracks = tracks_by_net.get(dp.pos_net, []) + tracks_by_net.get(dp.neg_net, [])
        if not pair_tracks:
            continue

        layers_used = {tr.layer for tr in pair_tracks if tr.layer}
        spread_glass = _layer_has_spread_glass(raw, layers_used)
        if spread_glass:
            if cfg.report_info:
                sample_tr = pair_tracks[0]
                findings.append(
                    Finding(
                        check="fiber_weave_skew_risk",
                        severity="INFO",
                        net=f"{dp.pos_net},{dp.neg_net}",
                        layer=sample_tr.layer,
                        message=(
                            f"Diff pair {dp.name} ({basis}) mitigated by spread/tight glass style '{spread_glass}'"
                        ),
                        coords_mm=[[round(sample_tr.sx, 4), round(sample_tr.sy, 4)]],
                        details={
                            "diff_pair": dp.name,
                            "speed_tier": tier,
                            "exempt_reason": "spread_glass",
                            "glass_style": spread_glass,
                        },
                    )
                )
            continue

        total_len = 0.0
        ortho_len = 0.0
        for tr in pair_tracks:
            seg_len = tr.length
            if seg_len <= 1e-6:
                continue
            total_len += seg_len
            ang = abs(math.degrees(math.atan2(tr.ey - tr.sy, tr.ex - tr.sx))) % 90.0
            if ang <= tol_deg or abs(ang - 90.0) <= tol_deg:
                ortho_len += seg_len
        # Average per leg (divide by 2 since both P and N are summed)
        per_leg_total = total_len * 0.5
        per_leg_ortho = ortho_len * 0.5
        if per_leg_total <= 1e-6:
            continue
        ortho_ratio = per_leg_ortho / per_leg_total
        min_len = cfg.fiber_weave_uhs_min_len_mm if tier == "uhs" else cfg.fiber_weave_min_len_mm
        sev = "ERROR" if tier == "uhs" else "WARN"
        if per_leg_ortho >= min_len and ortho_ratio >= cfg.fiber_weave_min_ratio:
            sample_tr = pair_tracks[0]
            findings.append(
                Finding(
                    check="fiber_weave_skew_risk",
                    severity=sev,
                    net=f"{dp.pos_net},{dp.neg_net}",
                    layer=sample_tr.layer,
                    message=(
                        f"{'Ultra-high-speed' if tier == 'uhs' else 'High-speed'} diff pair {dp.name} "
                        f"({basis}) has {per_leg_ortho:.1f} mm/leg ({ortho_ratio * 100:.0f}%) routed strictly "
                        f"orthogonal (0/90 deg, limit {min_len:.1f} mm); use spread glass (1067/1078/3313/2113), "
                        f"panel rotation (>=7 deg), or 7-35 deg zig-zag routing (TI SPRAAR7J)"
                    ),
                    coords_mm=[[round(sample_tr.sx, 4), round(sample_tr.sy, 4)]],
                    details={
                        "diff_pair": dp.name,
                        "speed_tier": tier,
                        "speed_basis": basis,
                        "data_rate_gbps": rate_gbps,
                        "per_leg_ortho_mm": round(per_leg_ortho, 2),
                        "per_leg_total_mm": round(per_leg_total, 2),
                        "ortho_ratio": round(ortho_ratio, 3),
                        "threshold_mm": min_len,
                    },
                )
            )
    return findings
