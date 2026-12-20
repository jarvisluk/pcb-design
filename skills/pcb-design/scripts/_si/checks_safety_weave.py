"""ESD/TVS routing order, HV isolation barrier, Kelvin sense noise crossing, and fiber-weave skew checks."""

from __future__ import annotations

import math
import re
from collections import defaultdict
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from .geometry import (
    bbox_to_polygon,
    point_in_polygon,
    point_to_point_distance,
    point_to_polygon_edge_distance,
    point_to_segment_distance,
    segment_intersects_polygon,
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
from .parsing import _as_polygon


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

            # (b) Check for long dead-end T-stub to TVS pad (instead of flow-through)
            if net_tracks:
                snap = 0.15
                touching = [
                    tr
                    for tr in net_tracks
                    if tr.layer == tp.layer
                    and (
                        point_to_point_distance((tr.sx, tr.sy), tp.center) <= max(snap, tp.width * 0.6)
                        or point_to_point_distance((tr.ex, tr.ey), tp.center) <= max(snap, tp.width * 0.6)
                    )
                ]
                # Flow-through has >= 2 tracks meeting at the TVS pad (or pad sits mid-segment)
                mid_pass = any(
                    tr.layer == tp.layer
                    and point_to_segment_distance(tp.center, (tr.sx, tr.sy), (tr.ex, tr.ey)) <= max(snap, tp.width * 0.5)
                    and point_to_point_distance((tr.sx, tr.sy), tp.center) > max(snap, tp.width * 0.6)
                    and point_to_point_distance((tr.ex, tr.ey), tp.center) > max(snap, tp.width * 0.6)
                    for tr in net_tracks
                )
                if len(touching) == 1 and not mid_pass:
                    stub_tr = touching[0]
                    stub_len = stub_tr.length
                    if stub_len > cfg.tvs_stub_warn_mm:
                        sev = "ERROR" if stub_len > cfg.tvs_stub_error_mm else "WARN"
                        findings.append(
                            Finding(
                                check="esd_tvs_path_via_and_stub",
                                severity=sev,
                                net=net,
                                layer=tp.layer,
                                message=(
                                    f"ESD/TVS {tp.comp} on net {net} is fed by a {stub_len:.2f} mm T-stub "
                                    f"(> {cfg.tvs_stub_warn_mm:.2f} mm; route flow-through directly across TVS pad)"
                                ),
                                coords_mm=[[round(tp.x, 4), round(tp.y, 4)]],
                                details={
                                    "subcheck": "tvs_stub_too_long",
                                    "tvs_ref": tp.comp,
                                    "stub_length_mm": round(stub_len, 3),
                                    "threshold_mm": cfg.tvs_stub_warn_mm,
                                },
                            )
                        )
    return findings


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

        # Check non-owner pads intruding into barrier
        for pad in board.pads:
            if pad.comp and pad.comp in owner_refs:
                continue
            if not _layer_in_scope(pad.layer):
                continue
            if point_in_polygon(pad.center, poly):
                findings.append(
                    Finding(
                        check="isolation_barrier_and_hv_clearance",
                        severity="ERROR",
                        net=pad.net,
                        layer=pad.layer,
                        message=f"Pad {pad.id} ({pad.comp}/{pad.net}) intrudes into isolation barrier {bid}",
                        coords_mm=[[round(pad.x, 4), round(pad.y, 4)]],
                        details={"subcheck": "isolation_barrier_pad", "barrier_id": bid, "pad_id": pad.id},
                    )
                )

    # Check explicit HV clearance rules
    raw_hv = raw.get("hv_rules") or []
    if isinstance(raw_hv, list) and raw_hv:
        tracks_by_layer: Dict[str, List[Track]] = defaultdict(list)
        for tr in board.tracks:
            tracks_by_layer[tr.layer].append(tr)

        for r_idx, rule in enumerate(raw_hv):
            if not isinstance(rule, dict):
                continue
            net_a = str(rule.get("net_a") or "")
            net_b = str(rule.get("net_b") or "")
            min_clr = float(rule.get("min_clearance_mm") or 0.0)
            if not net_a or not net_b or min_clr <= 0:
                continue
            for lyr, l_tracks in sorted(tracks_by_layer.items()):
                ta_list = [t for t in l_tracks if t.net == net_a]
                tb_list = [t for t in l_tracks if t.net == net_b]
                if not ta_list or not tb_list:
                    continue
                worst_gap: Optional[float] = None
                worst_pt: Optional[Point] = None
                for ta in ta_list:
                    for tb in tb_list:
                        if segments_intersect((ta.sx, ta.sy), (ta.ex, ta.ey), (tb.sx, tb.sy), (tb.ex, tb.ey)):
                            d_cc = 0.0
                        else:
                            d_cc = min(
                                point_to_segment_distance((ta.sx, ta.sy), (tb.sx, tb.sy), (tb.ex, tb.ey)),
                                point_to_segment_distance((ta.ex, ta.ey), (tb.sx, tb.sy), (tb.ex, tb.ey)),
                                point_to_segment_distance((tb.sx, tb.sy), (ta.sx, ta.sy), (ta.ex, ta.ey)),
                                point_to_segment_distance((tb.ex, tb.ey), (ta.sx, ta.sy), (ta.ex, ta.ey)),
                            )
                        gap = max(0.0, d_cc - 0.5 * (ta.width + tb.width))
                        if worst_gap is None or gap < worst_gap:
                            worst_gap = gap
                            worst_pt = ((ta.sx + ta.ex) * 0.5, (ta.sy + ta.ey) * 0.5)
                if worst_gap is not None and worst_gap + 1e-6 < min_clr:
                    findings.append(
                        Finding(
                            check="isolation_barrier_and_hv_clearance",
                            severity="ERROR",
                            net=f"{net_a},{net_b}",
                            layer=lyr,
                            message=(
                                f"HV clearance between {net_a} and {net_b} on {lyr} is {worst_gap:.3f} mm "
                                f"(< required {min_clr:.3f} mm)"
                            ),
                            coords_mm=[[round(worst_pt[0], 4), round(worst_pt[1], 4)]] if worst_pt else [],
                            details={
                                "subcheck": "hv_clearance",
                                "net_a": net_a,
                                "net_b": net_b,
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
    if not kelvin_tracks or (not sw_tracks and not sw_pours):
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
    """Return matched spread/tight glass style string if all used layers are covered."""
    for container in (raw, raw.get("fabrication"), raw.get("board")):
        if isinstance(container, dict):
            for k in ("glass_style", "glassStyle", "weave_style", "weave"):
                val = container.get(k)
                if val and _SPREAD_GLASS_RE.search(str(val)):
                    return str(val)
    raw_stackup = raw.get("stackup")
    if not isinstance(raw_stackup, list) or not raw_stackup:
        return None

    # Build per-layer glass style map (including adjacent dielectric entries in stackup)
    layer_styles: Dict[str, str] = {}
    for idx, entry in enumerate(raw_stackup):
        if not isinstance(entry, dict):
            continue
        style_val = ""
        for k in ("glass_style", "glassStyle", "weave_style", "weave", "prepreg_glass", "core_glass"):
            if entry.get(k):
                style_val = str(entry[k])
                break
        if not style_val:
            continue
        name = canonical_layer_name(str(entry.get("name") or entry.get("layer") or ""))
        if name:
            layer_styles[name] = style_val
        # Also propagate from adjacent dielectric/plane layer to neighboring signal layers
        for nb_idx in (idx - 1, idx + 1):
            if 0 <= nb_idx < len(raw_stackup) and isinstance(raw_stackup[nb_idx], dict):
                nb_name = canonical_layer_name(str(raw_stackup[nb_idx].get("name") or raw_stackup[nb_idx].get("layer") or ""))
                if nb_name and nb_name not in layer_styles:
                    layer_styles[nb_name] = style_val

    if not layers_used or not layer_styles:
        return None
    matched_styles: List[str] = []
    for lyr in layers_used:
        canon = canonical_layer_name(lyr)
        st = layer_styles.get(canon, "")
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
