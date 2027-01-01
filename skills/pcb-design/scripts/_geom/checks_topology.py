"""Trace topology & geometry checks (closed_loop, bad_angle, narrow_serpentine, micro_segment_staircase, same_net_overlap, dangling_trace_stub)."""

from __future__ import annotations

import fnmatch
import math
import re
from collections import defaultdict
from typing import Any

from .geometry import (
    _circle_to_pad_edge_dist,
    _group_connected_segments,
    _pad_local_coords,
    _proper_seg_crossing,
    _pt_in_same_net_pour,
    _pt_near_any_via,
    _pt_near_pad,
    _pt_to_seg_dist_sq,
    _round_pt,
    _run_terminal_endpoints,
    _seg_to_seg_dist,
    _segs_share_endpoint,
    _split_t_junctions,
    _weighted_median_width,
)
from .models import CheckConfig, Component, DiffPair, EPS, Finding, MIL_TO_MM, Pad, Pour, RF_ANTENNA_STUB_EXEMPT_RE, Segment, Via
from .nets import _manifest_net_classes, is_gnd_net, is_high_speed_or_rf, is_power_net


def _extract_fundamental_cycles(
    edges_list: list[tuple[int, int, Segment]],
    node_coords: list[tuple[str, float, float]],
    min_perimeter: float,
) -> list[tuple[list[Segment], list[list[float]], float]]:
    """Extract fundamental cycles from an undirected multigraph using BFS spanning tree."""
    adj: dict[int, list[tuple[int, int, Segment]]] = defaultdict(list)
    for eid, (u, v, s) in enumerate(edges_list):
        adj[u].append((v, eid, s))
        adj[v].append((u, eid, s))

    visited: set[int] = set()
    tree_parent: dict[int, tuple[int | None, int | None]] = {}
    depth: dict[int, int] = {}
    tree_edges: set[int] = set()

    for start in list(adj.keys()):
        if start in visited:
            continue
        queue = [start]
        visited.add(start)
        tree_parent[start] = (None, None)
        depth[start] = 0
        qi = 0
        while qi < len(queue):
            cur = queue[qi]
            qi += 1
            for nxt, eid, _ in adj[cur]:
                if nxt not in visited:
                    visited.add(nxt)
                    tree_parent[nxt] = (cur, eid)
                    depth[nxt] = depth[cur] + 1
                    tree_edges.add(eid)
                    queue.append(nxt)

    cycles: list[tuple[list[Segment], list[list[float]], float]] = []
    for eid, (u, v, _) in enumerate(edges_list):
        if eid in tree_edges:
            continue
        path_u: list[tuple[int, int]] = []
        path_v: list[tuple[int, int]] = []
        a, b = u, v
        while depth[a] > depth[b]:
            pa, peid = tree_parent[a]
            assert pa is not None and peid is not None
            path_u.append((a, peid))
            a = pa
        while depth[b] > depth[a]:
            pb, peid = tree_parent[b]
            assert pb is not None and peid is not None
            path_v.append((b, peid))
            b = pb
        while a != b:
            pa, peid_a = tree_parent[a]
            pb, peid_b = tree_parent[b]
            assert pa is not None and peid_a is not None
            assert pb is not None and peid_b is not None
            path_u.append((a, peid_a))
            path_v.append((b, peid_b))
            a, b = pa, pb

        cycle_eids = [eid] + [e for _, e in path_u] + [e for _, e in reversed(path_v)]
        cycle_segs = [edges_list[e][2] for e in cycle_eids]
        perimeter = sum(cs.length for cs in cycle_segs)
        if perimeter < min_perimeter:
            continue
        cycle_nodes = [u] + [n for n, _ in path_u] + [a] + [n for n, _ in reversed(path_v)]
        coords = [_round_pt(node_coords[n][1], node_coords[n][2]) for n in cycle_nodes]
        cycles.append((cycle_segs, coords, perimeter))

    return cycles


def check_closed_loops(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    config: CheckConfig,
    diff_net_set: set[str] | None = None,
) -> list[Finding]:
    findings: list[Finding] = []
    snap = config.snap_tol_mm

    for net, raw_segs in sorted(segments_by_net.items()):
        if len(raw_segs) < 2:
            continue

        net_classes = _manifest_net_classes(config)
        net_is_gnd = is_gnd_net(net, net_classes.get("gnd"))
        net_is_pwr = is_power_net(net, config.power_net_patterns, net_classes.get("signal"))
        net_class = "gnd" if net_is_gnd else ("power" if net_is_pwr else "signal")

        # Split T-junctions per layer once for both passes
        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in raw_segs:
            segs_by_layer[s.layer].append(s)
        split_by_layer: dict[str, list[Segment]] = {
            layer: _split_t_junctions(layer_segs, snap)
            for layer, layer_segs in segs_by_layer.items()
        }

        # ------------------------------------------------------------------
        # Pass A: Pure same-layer trace-only closed loops on ALL nets
        # (including GND & power; ignores copper pours, vias, and pads)
        # ------------------------------------------------------------------
        same_layer_cycle_seg_sets: set[frozenset[str]] = set()
        for layer, layer_segs in sorted(split_by_layer.items()):
            if len(layer_segs) < 2:
                continue
            l_nodes: list[tuple[str, float, float]] = []
            l_buckets: dict[tuple[int, int], list[int]] = defaultdict(list)

            def get_layer_node(x: float, y: float) -> int:
                gx = int(round(x / snap))
                gy = int(round(y / snap))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for nid in l_buckets.get((gx + dx, gy + dy), ()):
                            _, nx, ny = l_nodes[nid]
                            if math.hypot(nx - x, ny - y) <= snap:
                                return nid
                nid = len(l_nodes)
                l_nodes.append((layer, x, y))
                l_buckets[(gx, gy)].append(nid)
                return nid

            l_edges: list[tuple[int, int, Segment]] = []
            for s in layer_segs:
                u = get_layer_node(s.sx, s.sy)
                v = get_layer_node(s.ex, s.ey)
                if u != v:
                    l_edges.append((u, v, s))

            for cycle_segs, coords, perimeter in _extract_fundamental_cycles(
                l_edges, l_nodes, config.min_loop_perimeter_mm
            ):
                same_layer_cycle_seg_sets.add(frozenset(cs.seg_id for cs in cycle_segs))
                if net_class == "signal" or config.strict_power_loops:
                    sev = "ERROR"
                else:
                    sev = "WARN"
                findings.append(
                    Finding(
                        check="closed_loop",
                        severity=sev,
                        net=net,
                        layer=layer,
                        message=(
                            f"Same-layer trace-only closed loop on {net_class} net {net} "
                            f"layer {layer} ({len(cycle_segs)} segments, perimeter {perimeter:.2f} mm)"
                        ),
                        coords_mm=coords,
                        details={
                            "loop_type": "same_layer_trace_loop",
                            "net_class": net_class,
                            "segment_count": len(cycle_segs),
                            "perimeter_mm": round(perimeter, 3),
                            "layers": [layer],
                            "segment_ids": [cs.seg_id for cs in cycle_segs],
                        },
                    )
                )

        # ------------------------------------------------------------------
        # Pass B: Multi-layer via-bridged / pad-bridged closed loops
        # (Signal & diff-pair nets by default; excludes GND so stitching
        #  arrays never false-alarm. For power nets when --include-power-loops
        #  is off, still detect 2-node via-bridged parallel power loops with
        #  narrow/wide branch mismatch while keeping stitching arrays exempt.)
        # ------------------------------------------------------------------
        if net_is_gnd:
            continue
        pwr_mismatch_only = net_is_pwr and not config.include_power_loops

        net_segs: list[Segment] = []
        for layer_segs in split_by_layer.values():
            net_segs.extend(layer_segs)

        node_coords: list[tuple[str, float, float]] = []
        layer_buckets: dict[tuple[str, int, int], list[int]] = defaultdict(list)

        def get_node(layer: str, x: float, y: float) -> int:
            gx = int(round(x / snap))
            gy = int(round(y / snap))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for nid in layer_buckets.get((layer, gx + dx, gy + dy), ()):
                        _, nx, ny = node_coords[nid]
                        if math.hypot(nx - x, ny - y) <= snap:
                            return nid
            nid = len(node_coords)
            node_coords.append((layer, x, y))
            layer_buckets[(layer, gx, gy)].append(nid)
            return nid

        parent: list[int] = []

        def ensure_uf() -> None:
            while len(parent) < len(node_coords):
                parent.append(len(parent))

        def find(a: int) -> int:
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def union(a: int, b: int) -> None:
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[rb] = ra

        raw_edges: list[tuple[int, int, Segment]] = []
        for s in net_segs:
            u = get_node(s.layer, s.sx, s.sy)
            v = get_node(s.layer, s.ex, s.ey)
            if u != v:
                raw_edges.append((u, v, s))
        ensure_uf()

        # Connect nodes across layers at via locations
        via_bridge_roots_raw: list[int] = []
        for via in vias_by_net.get(net, []):
            via_tol = max(snap * 2.0, via.diameter * 0.5)
            matched: list[int] = []
            for nid, (_, nx, ny) in enumerate(node_coords):
                if math.hypot(nx - via.x, ny - via.y) <= via_tol:
                    matched.append(nid)
            if len(matched) >= 2:
                via_bridge_roots_raw.append(matched[0])
            for other in matched[1:]:
                union(matched[0], other)

        # Connect nodes landing on the same pad (catches pad-bridged loops)
        for pad in pads_by_net.get(net, []):
            rx = max(pad.width * 0.5, 0.15) + snap
            ry = max(pad.height * 0.5, 0.15) + snap
            matched = []
            for nid, (nlayer, nx, ny) in enumerate(node_coords):
                if not pad.is_through_hole and nlayer != pad.layer:
                    continue
                if abs(nx - pad.x) <= rx and abs(ny - pad.y) <= ry:
                    matched.append(nid)
            for other in matched[1:]:
                union(matched[0], other)

        via_bridge_roots = {find(nid) for nid in via_bridge_roots_raw}
        edges_list: list[tuple[int, int, Segment]] = []
        for u, v, s in raw_edges:
            ru, rv = find(u), find(v)
            if ru == rv:
                continue
            edges_list.append((ru, rv, s))

        # Precompute connected-component via-bridge counts so 3+-via stitching meshes stay exempt
        comp_parent: dict[int, int] = {}

        def comp_find(x: int) -> int:
            comp_parent.setdefault(x, x)
            while comp_parent[x] != x:
                comp_parent[x] = comp_parent[comp_parent[x]]
                x = comp_parent[x]
            return x

        for ru, rv, _ in edges_list:
            ra, rb = comp_find(ru), comp_find(rv)
            if ra != rb:
                comp_parent[rb] = ra

        bridges_by_comp: dict[int, set[int]] = defaultdict(set)
        for br in via_bridge_roots:
            bridges_by_comp[comp_find(br)].add(br)

        # Compute length-weighted nominal width for power net mismatch check
        net_valid_segs = [s for s in raw_segs if s.width > 0]
        pwr_nominal_w = _weighted_median_width(net_valid_segs) if (pwr_mismatch_only and net_valid_segs) else 0.0

        for cycle_segs, coords, perimeter in _extract_fundamental_cycles(
            edges_list, node_coords, config.min_loop_perimeter_mm
        ):
            seg_set = frozenset(cs.seg_id for cs in cycle_segs)
            if seg_set in same_layer_cycle_seg_sets:
                continue
            cycle_layers = sorted({cs.layer for cs in cycle_segs})
            # Skip single-layer cycles already covered by Pass A
            if len(cycle_layers) == 1 and any(
                prev <= seg_set or seg_set <= prev for prev in same_layer_cycle_seg_sets
            ):
                continue

            if pwr_mismatch_only:
                # Only flag 2-node via-bridged multi-layer parallel power loops
                # with a narrow/wide branch width mismatch (stitching arrays stay exempt).
                if len(cycle_layers) < 2:
                    continue
                # Find unique union-find roots touching via bridges in this cycle
                cycle_seg_ids = seg_set
                cycle_roots: set[int] = set()
                for ru, rv, s in edges_list:
                    if s.seg_id in cycle_seg_ids:
                        cycle_roots.add(ru)
                        cycle_roots.add(rv)
                bridge_roots_in_cycle = cycle_roots & via_bridge_roots
                if len(bridge_roots_in_cycle) != 2:
                    continue
                comp_id = comp_find(next(iter(bridge_roots_in_cycle)))
                if len(bridges_by_comp.get(comp_id, set())) > 2:
                    continue
                # Group cycle segments by layer and compare branch widths
                by_layer_w: dict[str, list[Segment]] = defaultdict(list)
                for cs in cycle_segs:
                    if cs.width > 0:
                        by_layer_w[cs.layer].append(cs)
                if len(by_layer_w) < 2:
                    continue
                branch_min_w: dict[str, float] = {
                    ly: min(s.width for s in lsegs) for ly, lsegs in by_layer_w.items()
                }
                branch_avg_w: dict[str, float] = {
                    ly: sum(s.width * s.length for s in lsegs) / max(sum(s.length for s in lsegs), 1e-9)
                    for ly, lsegs in by_layer_w.items()
                }
                w_min = min(branch_min_w.values())
                w_max = max(branch_avg_w.values())
                below_ratio = w_max > 0 and w_min < 0.85 * w_max
                below_nominal = pwr_nominal_w > 0 and (w_min + config.width_tol_mm < pwr_nominal_w)
                if not (below_ratio or below_nominal):
                    continue
                findings.append(
                    Finding(
                        check="closed_loop",
                        severity="WARN",
                        net=net,
                        layer=",".join(cycle_layers),
                        message=(
                            f"Parallel power width mismatch loop on {net} "
                            f"(layers {','.join(cycle_layers)}, min branch {w_min:.3f} mm vs "
                            f"max branch {w_max:.3f} mm, nominal {pwr_nominal_w:.3f} mm, "
                            f"perimeter {perimeter:.2f} mm)"
                        ),
                        coords_mm=coords,
                        details={
                            "loop_type": "parallel_power_width_mismatch_loop",
                            "net_class": net_class,
                            "segment_count": len(cycle_segs),
                            "perimeter_mm": round(perimeter, 3),
                            "layers": cycle_layers,
                            "min_branch_width_mm": round(w_min, 4),
                            "max_branch_width_mm": round(w_max, 4),
                            "nominal_width_mm": round(pwr_nominal_w, 4),
                            "width_ratio": round(w_min / max(w_max, 1e-9), 4),
                            "branch_min_widths_mm": {k: round(v, 4) for k, v in sorted(branch_min_w.items())},
                            "segment_ids": [cs.seg_id for cs in cycle_segs],
                        },
                    )
                )
                continue

            findings.append(
                Finding(
                    check="closed_loop",
                    severity="ERROR",
                    net=net,
                    layer=",".join(cycle_layers),
                    message=(
                        f"Multi-layer/pad-bridged closed loop on {net_class} net {net} "
                        f"({len(cycle_segs)} segments, perimeter {perimeter:.2f} mm, "
                        f"layers {','.join(cycle_layers)})"
                    ),
                    coords_mm=coords,
                    details={
                        "loop_type": "multilayer_or_pad_loop",
                        "net_class": net_class,
                        "segment_count": len(cycle_segs),
                        "perimeter_mm": round(perimeter, 3),
                        "layers": cycle_layers,
                        "segment_ids": [cs.seg_id for cs in cycle_segs],
                    },
                )
            )

        # ------------------------------------------------------------------
        # Pass C: Multi-layer 2D self-crossing S-hooks on signal nets
        # (Catches double-via S-hook detours where a trace crosses over its
        #  own path on another layer near a local via transition.)
        # ------------------------------------------------------------------
        if not net_is_gnd and not net_is_pwr and len(split_by_layer) >= 2:
            net_vias_list = vias_by_net.get(net, [])
            net_pads_list = pads_by_net.get(net, [])
            if len(net_vias_list) >= 2:
                via_clear = max(snap * 2.0, 0.28)
                layer_names = sorted(split_by_layer.keys())
                seen_cross_pts: list[tuple[float, float]] = []
                is_crit_net = is_high_speed_or_rf(net, diff_net_set or set())
                for li in range(len(layer_names)):
                    for lj in range(li + 1, len(layer_names)):
                        for s1 in split_by_layer[layer_names[li]]:
                            if s1.length < 0.08:
                                continue
                            for s2 in split_by_layer[layer_names[lj]]:
                                if s2.length < 0.08:
                                    continue
                                if (
                                    max(s1.sx, s1.ex) + 1e-6 < min(s2.sx, s2.ex)
                                    or max(s2.sx, s2.ex) + 1e-6 < min(s1.sx, s1.ex)
                                    or max(s1.sy, s1.ey) + 1e-6 < min(s2.sy, s2.ey)
                                    or max(s2.sy, s2.ey) + 1e-6 < min(s1.sy, s1.ey)
                                ):
                                    continue
                                denom = s1.dx * s2.dy - s1.dy * s2.dx
                                if abs(denom) <= 1e-9:
                                    continue
                                rx = s2.sx - s1.sx
                                ry = s2.sy - s1.sy
                                t1 = (rx * s2.dy - ry * s2.dx) / denom
                                t2 = (rx * s1.dy - ry * s1.dx) / denom
                                if not (-1e-6 <= t1 <= 1.0 + 1e-6 and -1e-6 <= t2 <= 1.0 + 1e-6):
                                    continue
                                ix = s1.sx + max(0.0, min(1.0, t1)) * s1.dx
                                iy = s1.sy + max(0.0, min(1.0, t1)) * s1.dy
                                if any(
                                    math.hypot(ix - v.x, iy - v.y) <= max(v.diameter * 0.5 + 0.05, via_clear)
                                    for v in net_vias_list
                                ):
                                    continue
                                if any(
                                    abs(lx) <= p.width * 0.5 + 0.08 and abs(ly) <= p.height * 0.5 + 0.08
                                    for p in net_pads_list
                                    for lx, ly in (_pad_local_coords(ix, iy, p),)
                                ):
                                    continue
                                near_vias = [v for v in net_vias_list if math.hypot(ix - v.x, iy - v.y) <= 3.5]
                                if len(near_vias) < 2:
                                    continue
                                if any(math.hypot(ix - px, iy - py) <= 0.15 for px, py in seen_cross_pts):
                                    continue
                                seen_cross_pts.append((ix, iy))
                                sev_cross = "ERROR" if (is_crit_net or config.strict_angles) else "WARN"
                                findings.append(
                                    Finding(
                                        check="closed_loop",
                                        severity=sev_cross,
                                        net=net,
                                        layer=f"{layer_names[li]},{layer_names[lj]}",
                                        message=(
                                            f"Multi-layer 2D self-crossing S-hook on {net} "
                                            f"({layer_names[li]} vs {layer_names[lj]}) at ({ix:.2f}, {iy:.2f}) mm"
                                        ),
                                        coords_mm=[_round_pt(ix, iy)],
                                        details={
                                            "loop_type": "multilayer_self_crossing_hook",
                                            "net_class": net_class,
                                            "layers": [layer_names[li], layer_names[lj]],
                                            "segment_ids": [s1.seg_id, s2.seg_id],
                                        },
                                    )
                                )

    return findings


def _seg_axis_deviation_deg(s: Segment) -> float:
    """Angle in [0, 45] deg from the nearest orthogonal (0/90 deg) axis."""
    ang = abs(math.degrees(math.atan2(s.ey - s.sy, s.ex - s.sx))) % 90.0
    return min(ang, 90.0 - ang)


def _seg_inside_pad_rect(s: Segment, layer: str, net_pads: list[Pad], margin: float = 0.03) -> bool:
    """Return True if segment lies wholly within a single same-net pad's copper box."""
    for p in net_pads:
        if not p.is_through_hole and p.layer != layer:
            continue
        rx = p.width * 0.5 + margin
        ry = p.height * 0.5 + margin
        lsx, lsy = _pad_local_coords(s.sx, s.sy, p)
        lex, ley = _pad_local_coords(s.ex, s.ey, p)
        if abs(lsx) <= rx and abs(lsy) <= ry and abs(lex) <= rx and abs(ley) <= ry:
            return True
    return False


def _seg_off_45_deviation_deg(s: Segment) -> float:
    """Smallest deviation in [0, 22.5] deg from 0/45/90 deg axes."""
    dev_orth = _seg_axis_deviation_deg(s)
    return min(dev_orth, abs(dev_orth - 45.0))


def _is_fiber_weave_mitigation_bend(
    s1: Segment,
    s2: Segment,
    angle_deg: float,
    is_critical: bool,
    layer_weave_seg_count: int,
    config: CheckConfig,
) -> bool:
    if not (config.allow_fiber_weave_angles and is_critical):
        return False
    if layer_weave_seg_count < config.weave_min_segments:
        return False
    if angle_deg < config.weave_min_bend_angle_deg - EPS:
        return False
    a1 = _seg_axis_deviation_deg(s1)
    a2 = _seg_axis_deviation_deg(s2)
    w_min = config.weave_angle_min_deg - config.angle_tol_deg
    w_max = config.weave_angle_max_deg + config.angle_tol_deg
    in_weave_1 = w_min <= a1 <= w_max
    in_weave_2 = w_min <= a2 <= w_max
    if not (in_weave_1 or in_weave_2):
        return False
    # Allow zig-zag (both in weave band) or transition from/to orthogonal/45 deg
    def _ok_partner(a: float) -> bool:
        return (w_min <= a <= w_max) or (a <= config.angle_tol_deg) or (abs(a - 45.0) <= config.angle_tol_deg)

    return _ok_partner(a1) and _ok_partner(a2)


def _seg_dir_mod180(s: Segment) -> float:
    """Undirected segment orientation in [0, 180) deg."""
    return math.degrees(math.atan2(s.ey - s.sy, s.ex - s.sx)) % 180.0


def _angle_diff_mod180(a: float, b: float) -> float:
    """Smallest undirected angle difference in [0, 90] deg."""
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


def _has_asymmetric_diff_partner_oblique(
    net: str,
    layer: str,
    s1: Segment,
    s2: Segment,
    partner_by_net: dict[str, tuple[str, DiffPair]],
    segments_by_net: dict[str, list[Segment]],
    config: CheckConfig,
) -> tuple[bool, str, str]:
    """Return (True, partner_net, pair_name) when a diff-pair leg uses a 7-35 deg
    oblique segment while its coupled same-layer partner leg has nearby trace(s)
    without a matching parallel oblique segment (i.e. one leg angles while the
    partner runs straight or non-parallel)."""
    if net not in partner_by_net:
        return False, "", ""
    partner_net, dp = partner_by_net[net]
    partner_segs = [
        ps
        for ps in segments_by_net.get(partner_net, [])
        if ps.layer == layer and ps.length >= 0.25
    ]
    if not partner_segs:
        return False, partner_net, dp.name

    w_min = config.weave_angle_min_deg - config.angle_tol_deg
    w_max = config.weave_angle_max_deg + config.angle_tol_deg
    oblique_segs = [
        s
        for s in (s1, s2)
        if s.length >= 0.25 and (w_min <= _seg_axis_deviation_deg(s) <= w_max)
    ]
    if not oblique_segs:
        return False, partner_net, dp.name

    angle_match_tol = max(config.weave_pair_angle_tol_deg, 0.25)
    for os in oblique_segs:
        w_nom = dp.width_mm or os.width or 0.15
        s_nom = dp.spacing_mm or w_nom
        couple_radius = max(2.5, 4.0 * (w_nom + s_nom))
        nearby = [ps for ps in partner_segs if _seg_to_seg_dist(os, ps) <= couple_radius]
        if not nearby:
            continue
        os_dir = _seg_dir_mod180(os)
        has_parallel_partner = any(
            _angle_diff_mod180(os_dir, _seg_dir_mod180(ps)) <= angle_match_tol
            for ps in nearby
        )
        if not has_parallel_partner:
            return True, partner_net, dp.name
    return False, partner_net, dp.name


def check_bad_angles(
    segments_by_net: dict[str, list[Segment]],
    diff_net_set: set[str],
    config: CheckConfig,
    pads_by_net: dict[str, list[Pad]] | None = None,
    vias_by_net: dict[str, list[Via]] | None = None,
    diff_pairs: list[DiffPair] | None = None,
    all_pads: list[Pad] | None = None,
) -> list[Finding]:
    findings: list[Finding] = []
    snap = config.snap_tol_mm
    tol = config.angle_tol_deg
    net_classes = _manifest_net_classes(config)
    partner_by_net: dict[str, tuple[str, DiffPair]] = {}
    for dp in diff_pairs or []:
        partner_by_net[dp.pos_net] = (dp.neg_net, dp)
        partner_by_net[dp.neg_net] = (dp.pos_net, dp)

    w_min_band = config.weave_angle_min_deg - tol
    w_max_band = config.weave_angle_max_deg + tol

    pads_by_comp_layer: dict[tuple[str, str], list[Pad]] = defaultdict(list)
    pad_pool = all_pads if all_pads is not None else [
        p for plist in (pads_by_net or {}).values() for p in plist
    ]
    for p in pad_pool:
        if p.comp:
            pads_by_comp_layer[(p.comp, p.layer)].append(p)

    for net, raw_segs in sorted(segments_by_net.items()):
        is_critical = is_high_speed_or_rf(net, diff_net_set)
        is_dc_or_gnd = is_gnd_net(net, net_classes.get("gnd")) or is_power_net(
            net, config.power_net_patterns, net_classes.get("signal")
        )
        net_pads = (pads_by_net or {}).get(net, [])
        net_vias = (vias_by_net or {}).get(net, [])
        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in raw_segs:
            if s.length > 1e-5:
                segs_by_layer[s.layer].append(s)

        for layer, segs in sorted(segs_by_layer.items()):
            layer_weave_seg_count = sum(
                1
                for s in segs
                if s.length >= 0.25 and (w_min_band <= _seg_axis_deviation_deg(s) <= w_max_band)
            )
            vertex_exempt_seg_ids: set[str] = set()
            vertex_flagged_seg_ids: set[str] = set()

            # Group endpoints into vertices using ALL segments first so short segments
            # don't distort a 3-way T-junction into a false 2-way bend.
            nodes: list[tuple[float, float]] = []
            node_vecs: list[list[tuple[float, float, Segment]]] = []
            buckets: dict[tuple[int, int], list[int]] = defaultdict(list)
            seg_endpoints_nid: dict[str, tuple[int, int]] = {}

            def add_endpoint(x: float, y: float, vx: float, vy: float, seg: Segment) -> int:
                gx = int(round(x / snap))
                gy = int(round(y / snap))
                target = -1
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for nid in buckets.get((gx + dx, gy + dy), ()):
                            nx, ny = nodes[nid]
                            if math.hypot(nx - x, ny - y) <= snap:
                                target = nid
                                break
                        if target >= 0:
                            break
                    if target >= 0:
                        break
                if target < 0:
                    target = len(nodes)
                    nodes.append((x, y))
                    node_vecs.append([])
                    buckets[(gx, gy)].append(target)
                mag = math.hypot(vx, vy)
                if mag > 1e-9:
                    node_vecs[target].append((vx / mag, vy / mag, seg))
                return target

            for s in segs:
                u_nid = add_endpoint(s.sx, s.sy, s.ex - s.sx, s.ey - s.sy, s)
                v_nid = add_endpoint(s.ex, s.ey, s.sx - s.ex, s.sy - s.ey, s)
                seg_endpoints_nid[s.seg_id] = (u_nid, v_nid)

            for nid, vecs in enumerate(node_vecs):
                if len(vecs) < 2:
                    continue
                nx, ny = nodes[nid]

                if len(vecs) == 2:
                    (u1x, u1y, s1), (u2x, u2y, s2) = vecs
                    dot = max(-1.0, min(1.0, u1x * u2x + u1y * u2y))
                    angle = math.degrees(math.acos(dot))

                    # C1: Catch < min_angle_seg_mm acute micro-hooks before length skip
                    if s1.length < config.min_angle_seg_mm or s2.length < config.min_angle_seg_mm:
                        if (
                            angle < 90.0 - tol
                            and min(s1.length, s2.length) >= config.acute_micro_hook_min_mm
                            and max(s1.length, s2.length) >= config.min_angle_seg_mm
                            and not (
                                _seg_inside_pad_rect(s1, layer, net_pads)
                                and _seg_inside_pad_rect(s2, layer, net_pads)
                            )
                        ):
                            vertex_flagged_seg_ids.update((s1.seg_id, s2.seg_id))
                            findings.append(
                                Finding(
                                    check="bad_angle",
                                    severity="ERROR",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"acute_micro_hook ({angle:.1f} deg) on net {net} "
                                        f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm"
                                    ),
                                    coords_mm=[_round_pt(nx, ny)],
                                    details={
                                        "angle_deg": round(angle, 2),
                                        "kind": "acute_micro_hook",
                                        "is_critical_net": is_critical,
                                        "segment_ids": [s1.seg_id, s2.seg_id],
                                    },
                                )
                            )
                        continue

                    if abs(angle - 180.0) <= tol or abs(angle - 135.0) <= tol:
                        continue
                    if not config.strict_angles and angle >= config.near_straight_angle_deg - EPS:
                        vertex_exempt_seg_ids.update((s1.seg_id, s2.seg_id))
                        if config.report_info:
                            findings.append(
                                Finding(
                                    check="bad_angle",
                                    severity="INFO",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"near_straight_bend ({angle:.1f} deg) on net {net} "
                                        f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm (exempt)"
                                    ),
                                    coords_mm=[_round_pt(nx, ny)],
                                    details={
                                        "angle_deg": round(angle, 2),
                                        "kind": "near_straight_bend",
                                        "exempt_reason": "near_straight_angle",
                                        "is_critical_net": is_critical,
                                        "segment_ids": [s1.seg_id, s2.seg_id],
                                    },
                                )
                            )
                        continue
                    if (
                        is_critical
                        and net in partner_by_net
                        and (
                            (w_min_band <= _seg_axis_deviation_deg(s1) <= w_max_band)
                            or (w_min_band <= _seg_axis_deviation_deg(s2) <= w_max_band)
                        )
                    ):
                        is_asym_diff, asym_partner, asym_pair = _has_asymmetric_diff_partner_oblique(
                            net, layer, s1, s2, partner_by_net, segments_by_net, config
                        )
                        if is_asym_diff:
                            vertex_flagged_seg_ids.update((s1.seg_id, s2.seg_id))
                            findings.append(
                                Finding(
                                    check="bad_angle",
                                    severity="ERROR",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"asymmetric_diff_oblique_bend ({angle:.1f} deg) on diff-pair net {net} "
                                        f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm: partner net {asym_partner} "
                                        f"has nearby non-parallel/straight trace (both P/N legs must angle together "
                                        f"or stay straight together)"
                                    ),
                                    coords_mm=[_round_pt(nx, ny)],
                                    details={
                                        "angle_deg": round(angle, 2),
                                        "kind": "asymmetric_diff_oblique_bend",
                                        "is_critical_net": is_critical,
                                        "diff_pair": asym_pair,
                                        "partner_net": asym_partner,
                                        "segment_ids": [s1.seg_id, s2.seg_id],
                                    },
                                )
                            )
                            continue
                    if _is_fiber_weave_mitigation_bend(
                        s1, s2, angle, is_critical, layer_weave_seg_count, config
                    ):
                        vertex_exempt_seg_ids.update((s1.seg_id, s2.seg_id))
                        if config.report_info:
                            findings.append(
                                Finding(
                                    check="bad_angle",
                                    severity="INFO",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"fiber_weave_mitigation_angle ({angle:.1f} deg) on net {net} "
                                        f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm (exempt)"
                                    ),
                                    coords_mm=[_round_pt(nx, ny)],
                                    details={
                                        "angle_deg": round(angle, 2),
                                        "kind": "fiber_weave_mitigation_angle",
                                        "exempt_reason": "fiber_weave_mitigation",
                                        "is_critical_net": is_critical,
                                        "segment_ids": [s1.seg_id, s2.seg_id],
                                    },
                                )
                            )
                        continue
                    # Exempt non-acute, non-90-deg short (< angle_fanout_long_leg_mm) off-grid pad/via entry jogs
                    # on non-critical nets inside angle_fanout_mm.
                    near_fanout_pad = _pt_near_pad(nx, ny, layer, net_pads, config.angle_fanout_mm)
                    near_fanout_via = any(
                        math.hypot(nx - v.x, ny - v.y) <= max(v.diameter * 0.5, config.angle_fanout_mm)
                        for v in net_vias
                    )
                    short_stub_fanout = min(s1.length, s2.length) < config.angle_fanout_long_leg_mm
                    if (
                        not config.strict_angles
                        and not is_critical
                        and angle > 90.0 + tol
                        and config.angle_fanout_mm > 0
                        and short_stub_fanout
                        and (near_fanout_pad or near_fanout_via)
                    ):
                        if s1.length <= s2.length:
                            vertex_exempt_seg_ids.add(s1.seg_id)
                        else:
                            vertex_exempt_seg_ids.add(s2.seg_id)
                        if config.report_info:
                            findings.append(
                                Finding(
                                    check="bad_angle",
                                    severity="INFO",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"fanout_angle_jog ({angle:.1f} deg) on net {net} "
                                        f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm (exempt)"
                                    ),
                                    coords_mm=[_round_pt(nx, ny)],
                                    details={
                                        "angle_deg": round(angle, 2),
                                        "kind": "fanout_angle_jog",
                                        "exempt_reason": "pad_or_via_fanout",
                                        "is_critical_net": is_critical,
                                        "segment_ids": [s1.seg_id, s2.seg_id],
                                    },
                                )
                            )
                        continue
                    if angle < 90.0 - tol:
                        kind = "acute_angle"
                        sev = "ERROR"
                    elif abs(angle - 90.0) <= tol:
                        if is_dc_or_gnd and not config.strict_angles:
                            if config.report_info:
                                findings.append(
                                    Finding(
                                        check="bad_angle",
                                        severity="INFO",
                                        net=net,
                                        layer=layer,
                                        message=(
                                            f"dc_gnd_right_angle_90 ({angle:.1f} deg) on net {net} "
                                            f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm (exempt)"
                                        ),
                                        coords_mm=[_round_pt(nx, ny)],
                                        details={
                                            "angle_deg": round(angle, 2),
                                            "kind": "right_angle_90",
                                            "exempt_reason": "dc_or_gnd_net",
                                            "is_critical_net": is_critical,
                                            "segment_ids": [s1.seg_id, s2.seg_id],
                                        },
                                    )
                                )
                            continue
                        kind = "right_angle_90"
                        sev = "ERROR" if (is_critical or config.strict_angles) else "WARN"
                    else:
                        kind = "non_45_bend"
                        sev = "ERROR" if (is_critical or config.strict_angles) else "WARN"
                    vertex_flagged_seg_ids.update((s1.seg_id, s2.seg_id))
                    findings.append(
                        Finding(
                            check="bad_angle",
                            severity=sev,
                            net=net,
                            layer=layer,
                            message=(
                                f"{kind} ({angle:.1f} deg) on net {net} layer {layer} "
                                f"at ({nx:.2f}, {ny:.2f}) mm"
                            ),
                            coords_mm=[_round_pt(nx, ny)],
                            details={
                                "angle_deg": round(angle, 2),
                                "kind": kind,
                                "is_critical_net": is_critical,
                                "segment_ids": [s1.seg_id, s2.seg_id],
                            },
                        )
                    )
                else:
                    # Multi-way junction (T-junction or star): check cyclic adjacent pairs.
                    # Allow clean 90-degree T-taps when a collinear 180-deg trunk exists.
                    valid_vecs = [v for v in vecs if v[2].length >= config.min_angle_seg_mm]
                    if len(valid_vecs) < 2:
                        continue
                    ordered = sorted(valid_vecs, key=lambda item: math.atan2(item[1], item[0]))
                    has_collinear = False
                    for i in range(len(ordered)):
                        for j in range(i + 1, len(ordered)):
                            d = max(-1.0, min(1.0, ordered[i][0] * ordered[j][0] + ordered[i][1] * ordered[j][1]))
                            if abs(math.degrees(math.acos(d)) - 180.0) <= tol:
                                has_collinear = True
                                break
                        if has_collinear:
                            break
                    for i in range(len(ordered)):
                        u1x, u1y, s1 = ordered[i]
                        u2x, u2y, s2 = ordered[(i + 1) % len(ordered)]
                        a1 = math.atan2(u1y, u1x)
                        a2 = math.atan2(u2y, u2x)
                        diff = math.degrees((a2 - a1) % (2.0 * math.pi))
                        if diff < 90.0 - tol and diff >= 0.0:
                            # Exempt <= 0.8 mm pad/via teardrops at T/X junctions
                            min_leg = min(s1.length, s2.length)
                            if (
                                min_leg <= config.teardrop_max_len_mm + EPS
                                and (
                                    _pt_near_pad(nx, ny, layer, net_pads, config.teardrop_max_len_mm)
                                    or _pt_near_any_via(nx, ny, net_vias, config.teardrop_max_len_mm)
                                )
                            ):
                                continue
                            vertex_flagged_seg_ids.update((s1.seg_id, s2.seg_id))
                            findings.append(
                                Finding(
                                    check="bad_angle",
                                    severity="ERROR",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"acute_junction ({diff:.1f} deg) on net {net} "
                                        f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm"
                                    ),
                                    coords_mm=[_round_pt(nx, ny)],
                                    details={
                                        "angle_deg": round(diff, 2),
                                        "kind": "acute_junction",
                                        "is_critical_net": is_critical,
                                        "has_collinear_trunk": has_collinear,
                                        "segment_ids": [s1.seg_id, s2.seg_id],
                                    },
                                )
                            )
                        elif (
                            diff > 90.0 + tol
                            and diff < 180.0 - tol
                            and abs(diff - 135.0) > tol
                            and (is_critical or config.strict_angles or not is_dc_or_gnd)
                        ):
                            findings.append(
                                Finding(
                                    check="bad_angle",
                                    severity="ERROR" if (is_critical or config.strict_angles) else "WARN",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"non_45_junction_tap ({diff:.1f} deg) on net {net} "
                                        f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm"
                                    ),
                                    coords_mm=[_round_pt(nx, ny)],
                                    details={
                                        "angle_deg": round(diff, 2),
                                        "kind": "non_45_junction_tap",
                                        "is_critical_net": is_critical,
                                        "has_collinear_trunk": has_collinear,
                                        "segment_ids": [s1.seg_id, s2.seg_id],
                                    },
                                )
                            )

            # Rectangular SMD pad 45-degree oblique exit detection
            rect_smd_pads = [
                p
                for p in net_pads
                if not p.is_through_hole
                and p.layer == layer
                and p.width > 0
                and p.height > 0
                and (p.shape or "").lower() not in ("circle", "round", "ellipse")
            ]
            if rect_smd_pads:
                seen_pad_exits: set[tuple[str, str]] = set()
                for s in segs:
                    if s.length < config.min_angle_seg_mm:
                        continue
                    for px, py, ox, oy in ((s.sx, s.sy, s.ex, s.ey), (s.ex, s.ey, s.sx, s.sy)):
                        for p in rect_smd_pads:
                            key = (p.pad_id, s.seg_id)
                            if key in seen_pad_exits:
                                continue
                            lx, ly = _pad_local_coords(px, py, p)
                            if abs(lx) > p.width * 0.5 + snap or abs(ly) > p.height * 0.5 + snap:
                                continue
                            # Segment must extend beyond the pad boundary
                            olx, oly = _pad_local_coords(ox, oy, p)
                            if abs(olx) <= p.width * 0.5 + snap and abs(oly) <= p.height * 0.5 + snap:
                                continue
                            # Angle of exit vector in pad-local frame relative to nearest orthogonal axis
                            dx_l = olx - lx
                            dy_l = oly - ly
                            ang_mod90 = abs(math.degrees(math.atan2(dy_l, dx_l))) % 90.0
                            axis_dev = min(ang_mod90, 90.0 - ang_mod90)
                            if axis_dev > 2.0:
                                seen_pad_exits.add(key)
                                pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
                                min_pitch: float | None = None
                                if p.comp:
                                    comp_peers = [
                                        q for q in pads_by_comp_layer.get((p.comp, p.layer), [])
                                        if q.pad_id != p.pad_id
                                    ]
                                    if comp_peers:
                                        min_pitch = min(math.hypot(p.x - q.x, p.y - q.y) for q in comp_peers)
                                is_fine_pitch = min_pitch is not None and min_pitch <= 0.65 + EPS
                                if is_fine_pitch or config.strict_angles:
                                    sev = "ERROR"
                                elif is_critical:
                                    sev = "WARN"
                                else:
                                    sev = "INFO"
                                # Only suppress standalone non_45_segment when this finding is already ERROR
                                # or lies in the 45-degree band (30-60 deg) so non-fine-pitch arbitrary angles
                                # are never silently downgraded from non_45_segment ERROR to pad_oblique_exit INFO.
                                if 30.0 <= axis_dev <= 60.0 or sev == "ERROR":
                                    vertex_flagged_seg_ids.add(s.seg_id)
                                details_ob: dict[str, Any] = {
                                    "angle_deg": round(axis_dev, 2),
                                    "kind": "pad_oblique_exit",
                                    "pad_id": p.pad_id,
                                    "pad_label": pad_label,
                                    "is_critical_net": is_critical,
                                    "is_fine_pitch": is_fine_pitch,
                                    "segment_ids": [s.seg_id],
                                }
                                if min_pitch is not None:
                                    details_ob["pad_pitch_mm"] = round(min_pitch, 4)
                                findings.append(
                                    Finding(
                                        check="bad_angle",
                                        severity=sev,
                                        net=net,
                                        layer=layer,
                                        message=(
                                            f"pad_oblique_exit ({axis_dev:.1f} deg off pad axis) on net {net} "
                                            f"layer {layer} exiting rectangular SMD pad {pad_label} at ({px:.2f}, {py:.2f}) mm"
                                            + (f" (fine-pitch {min_pitch:.3f} mm <= 0.65 mm)" if is_fine_pitch and min_pitch is not None else "")
                                        ),
                                        coords_mm=[_round_pt(px, py)],
                                        details=details_ob,
                                    )
                                )

            # C2: Short-bevel foldback / hairpin hooks (two consecutive same-sign bends across a short bevel)
            for s_mid in segs:
                mid_floor = max(3.0 * max(s_mid.width, 0.10), config.foldback_min_mid_mm)
                if s_mid.length < config.acute_micro_hook_min_mm or s_mid.length >= mid_floor:
                    continue
                u_nid, v_nid = seg_endpoints_nid.get(s_mid.seg_id, (-1, -1))
                if u_nid < 0 or v_nid < 0 or u_nid == v_nid:
                    continue
                if len(node_vecs[u_nid]) != 2 or len(node_vecs[v_nid]) != 2:
                    continue
                sa_list = [item[2] for item in node_vecs[u_nid] if item[2].seg_id != s_mid.seg_id]
                sc_list = [item[2] for item in node_vecs[v_nid] if item[2].seg_id != s_mid.seg_id]
                if not sa_list or not sc_list:
                    continue
                sa, sc = sa_list[0], sc_list[0]
                if sa.length < 0.15 or sc.length < 0.15:
                    continue
                if (
                    _seg_inside_pad_rect(sa, layer, net_pads)
                    and _seg_inside_pad_rect(s_mid, layer, net_pads)
                    and _seg_inside_pad_rect(sc, layer, net_pads)
                ):
                    continue
                ux, uy = nodes[u_nid]
                vx, vy = nodes[v_nid]
                a_far = (sa.sx, sa.sy) if math.hypot(sa.ex - ux, sa.ey - uy) <= snap else (sa.ex, sa.ey)
                c_far = (sc.ex, sc.ey) if math.hypot(sc.sx - vx, sc.sy - vy) <= snap else (sc.sx, sc.sy)
                d1x, d1y = ux - a_far[0], uy - a_far[1]
                d2x, d2y = vx - ux, vy - uy
                d3x, d3y = c_far[0] - vx, c_far[1] - vy
                l1, l2, l3 = math.hypot(d1x, d1y), math.hypot(d2x, d2y), math.hypot(d3x, d3y)
                if l1 <= 1e-9 or l2 <= 1e-9 or l3 <= 1e-9:
                    continue
                cross1 = d1x * d2y - d1y * d2x
                cross2 = d2x * d3y - d2y * d3x
                if cross1 * cross2 <= 1e-12:
                    continue
                dot_ac = max(-1.0, min(1.0, (d1x * d3x + d1y * d3y) / (l1 * l3)))
                turn_deg = math.degrees(math.acos(dot_ac))
                if turn_deg >= 135.0 - tol:
                    sev_fb = (
                        "ERROR"
                        if (is_critical or config.strict_angles or turn_deg >= 165.0 - tol)
                        else "WARN"
                    )
                    vertex_flagged_seg_ids.update((sa.seg_id, s_mid.seg_id, sc.seg_id))
                    findings.append(
                        Finding(
                            check="bad_angle",
                            severity=sev_fb,
                            net=net,
                            layer=layer,
                            message=(
                                f"short_bevel_foldback (turn {turn_deg:.1f} deg across {s_mid.length:.3f} mm bevel) "
                                f"on net {net} layer {layer} at ({ux:.2f}, {uy:.2f})->({vx:.2f}, {vy:.2f}) mm"
                            ),
                            coords_mm=[_round_pt(ux, uy), _round_pt(vx, vy)],
                            details={
                                "turn_deg": round(turn_deg, 2),
                                "mid_length_mm": round(s_mid.length, 4),
                                "kind": "short_bevel_foldback",
                                "is_critical_net": is_critical,
                                "segment_ids": [sa.seg_id, s_mid.seg_id, sc.seg_id],
                            },
                        )
                    )

            # A: Single-segment / unflagged non-0/45/90 arbitrary oblique segments
            for s in segs:
                if s.length < config.min_angle_seg_mm:
                    continue
                if s.seg_id in vertex_exempt_seg_ids or s.seg_id in vertex_flagged_seg_ids:
                    continue
                if s.length <= config.pad_stub_exempt_max_len_mm and _seg_inside_pad_rect(s, layer, net_pads):
                    continue
                dev45 = _seg_off_45_deviation_deg(s)
                eff_tol = min(tol, config.long_seg_angle_tol_deg) if s.length >= config.long_seg_angle_check_mm else tol
                if dev45 > eff_tol:
                    raw_ang = math.degrees(math.atan2(s.ey - s.sy, s.ex - s.sx))
                    if (
                        is_critical
                        or config.strict_angles
                        or (
                            not RF_ANTENNA_STUB_EXEMPT_RE.search(net)
                            and (
                                (s.length >= 0.50 and dev45 > 8.0)
                                or (s.length >= 1.00 and dev45 >= 5.0)
                            )
                        )
                    ):
                        sev_seg = "ERROR"
                    else:
                        sev_seg = "WARN"
                    mx, my = 0.5 * (s.sx + s.ex), 0.5 * (s.sy + s.ey)
                    findings.append(
                        Finding(
                            check="bad_angle",
                            severity=sev_seg,
                            net=net,
                            layer=layer,
                            message=(
                                f"non_45_segment ({raw_ang:.1f} deg, off-axis {dev45:.1f} deg, L={s.length:.2f} mm) "
                                f"on net {net} layer {layer} at ({mx:.2f}, {my:.2f}) mm"
                            ),
                            coords_mm=[_round_pt(s.sx, s.sy), _round_pt(s.ex, s.ey)],
                            details={
                                "angle_deg": round(raw_ang, 2),
                                "off_45_deg": round(dev45, 2),
                                "length_mm": round(s.length, 3),
                                "kind": "non_45_segment",
                                "is_critical_net": is_critical,
                                "segment_ids": [s.seg_id],
                            },
                        )
                    )

    return findings


def check_narrow_serpentine(
    segments_by_net: dict[str, list[Segment]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    cos_limit = math.cos(math.radians(config.serpentine_parallel_deg))
    snap = config.snap_tol_mm

    for net, raw_segs in sorted(segments_by_net.items()):
        if is_gnd_net(net) or is_power_net(net, config.power_net_patterns):
            continue
        is_critical = is_high_speed_or_rf(net, diff_net_set)
        net_pads = pads_by_net.get(net, [])

        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in raw_segs:
            if s.length >= 0.15:
                segs_by_layer[s.layer].append(s)

        for layer, segs in sorted(segs_by_layer.items()):
            if len(segs) < 2:
                continue
            # Build simple adjacency (segments sharing an endpoint)
            adj_pairs: set[tuple[int, int]] = set()
            for i in range(len(segs)):
                si = segs[i]
                for j in range(i + 1, len(segs)):
                    sj = segs[j]
                    if (
                        math.hypot(si.sx - sj.sx, si.sy - sj.sy) <= snap
                        or math.hypot(si.sx - sj.ex, si.sy - sj.ey) <= snap
                        or math.hypot(si.ex - sj.sx, si.ey - sj.sy) <= snap
                        or math.hypot(si.ex - sj.ex, si.ey - sj.ey) <= snap
                    ):
                        adj_pairs.add((i, j))

            for i in range(len(segs)):
                si = segs[i]
                li = si.length
                uix, uiy = si.dx / li, si.dy / li
                for j in range(i + 1, len(segs)):
                    if (i, j) in adj_pairs:
                        continue
                    sj = segs[j]
                    lj = sj.length
                    ujx, ujy = sj.dx / lj, sj.dy / lj
                    # Parallel or anti-parallel check
                    if abs(uix * ujx + uiy * ujy) < cos_limit:
                        continue

                    w_avg = 0.5 * (si.width + sj.width) if (si.width > 0 and sj.width > 0) else max(si.width, sj.width, 0.12)
                    max_center = (config.serpentine_min_gap_w + 1.0) * w_avg

                    # Quick bounding-box reject
                    if (
                        max(si.sx, si.ex) + max_center < min(sj.sx, sj.ex)
                        or max(sj.sx, sj.ex) + max_center < min(si.sx, si.ex)
                        or max(si.sy, si.ey) + max_center < min(sj.sy, sj.ey)
                        or max(sj.sy, sj.ey) + max_center < min(si.sy, si.ey)
                    ):
                        continue

                    # Compute longitudinal overlap along si direction
                    p1 = (sj.sx - si.sx) * uix + (sj.sy - si.sy) * uiy
                    p2 = (sj.ex - si.sx) * uix + (sj.ey - si.sy) * uiy
                    ov_lo = max(0.0, min(p1, p2))
                    ov_hi = min(li, max(p1, p2))
                    overlap = ov_hi - ov_lo
                    if overlap < max(0.25, 1.5 * w_avg):
                        continue

                    center_dist = _seg_to_seg_dist(si, sj)
                    edge_gap = center_dist - w_avg
                    min_gap_mm = config.serpentine_min_gap_w * w_avg
                    if edge_gap >= min_gap_mm:
                        continue

                    # Skip if both segments are entirely inside pad fanout zone
                    mid_ix, mid_iy = 0.5 * (si.sx + si.ex), 0.5 * (si.sy + si.ey)
                    mid_jx, mid_jy = 0.5 * (sj.sx + sj.ex), 0.5 * (sj.sy + sj.ey)
                    if _pt_near_pad(mid_ix, mid_iy, layer, net_pads, config.pad_fanout_mm) and _pt_near_pad(
                        mid_jx, mid_jy, layer, net_pads, config.pad_fanout_mm
                    ):
                        continue

                    sev = "ERROR" if is_critical else "WARN"
                    findings.append(
                        Finding(
                            check="narrow_serpentine",
                            severity=sev,
                            net=net,
                            layer=layer,
                            message=(
                                f"Tight same-net parallel/serpentine coupling on net {net} layer {layer}: "
                                f"edge gap {edge_gap:.3f} mm (< {config.serpentine_min_gap_w:g}W = {min_gap_mm:.3f} mm, "
                                f"overlap {overlap:.2f} mm)"
                            ),
                            coords_mm=[_round_pt(mid_ix, mid_iy), _round_pt(mid_jx, mid_jy)],
                            details={
                                "edge_gap_mm": round(edge_gap, 4),
                                "center_dist_mm": round(center_dist, 4),
                                "trace_width_mm": round(w_avg, 4),
                                "min_gap_mm": round(min_gap_mm, 4),
                                "overlap_mm": round(overlap, 3),
                                "segment_ids": [si.seg_id, sj.seg_id],
                            },
                        )
                    )

    return findings


def _merge_collinear_segments(
    segs: list[Segment],
    snap: float,
    angle_tol_deg: float,
    width_tol_mm: float,
) -> list[Segment]:
    """Merge consecutive collinear same-width segments sharing degree-2 vertices."""
    if len(segs) < 2:
        return segs
    cos_collinear = math.cos(math.radians(max(angle_tol_deg, 1.0)))
    working = list(segs)
    changed = True
    while changed:
        changed = False
        nodes: list[tuple[float, float]] = []
        buckets: dict[tuple[int, int], list[int]] = defaultdict(list)
        adj: dict[int, list[tuple[int, int]]] = defaultdict(list)  # nid -> [(seg_idx, end_flag 0=s,1=e)]

        def get_node(x: float, y: float) -> int:
            gx = int(round(x / snap))
            gy = int(round(y / snap))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for nid in buckets.get((gx + dx, gy + dy), ()):
                        nx, ny = nodes[nid]
                        if math.hypot(nx - x, ny - y) <= snap:
                            return nid
            nid = len(nodes)
            nodes.append((x, y))
            buckets[(gx, gy)].append(nid)
            return nid

        for idx, s in enumerate(working):
            u = get_node(s.sx, s.sy)
            v = get_node(s.ex, s.ey)
            if u == v:
                continue
            adj[u].append((idx, 0))
            adj[v].append((idx, 1))

        merged_indices: set[int] = set()
        new_segs: list[Segment] = []
        for nid, inc in adj.items():
            if len(inc) != 2:
                continue
            (i1, e1), (i2, e2) = inc
            if i1 == i2 or i1 in merged_indices or i2 in merged_indices:
                continue
            s1, s2 = working[i1], working[i2]
            if abs(s1.width - s2.width) > width_tol_mm:
                continue
            # Far endpoints relative to shared vertex nid
            p1x, p1y = (s1.ex, s1.ey) if e1 == 0 else (s1.sx, s1.sy)
            p2x, p2y = (s2.ex, s2.ey) if e2 == 0 else (s2.sx, s2.sy)
            nx, ny = nodes[nid]
            v1x, v1y = p1x - nx, p1y - ny
            v2x, v2y = p2x - nx, p2y - ny
            l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
            if l1 <= 1e-9 or l2 <= 1e-9:
                continue
            # Opposing unit vectors from shared vertex => 180 deg straight line
            dot = (v1x * v2x + v1y * v2y) / (l1 * l2)
            if dot <= -cos_collinear:
                merged_indices.add(i1)
                merged_indices.add(i2)
                new_segs.append(
                    Segment(
                        seg_id=s1.seg_id,
                        net=s1.net,
                        layer=s1.layer,
                        sx=p1x,
                        sy=p1y,
                        ex=p2x,
                        ey=p2y,
                        width=0.5 * (s1.width + s2.width),
                    )
                )
                changed = True

        if changed:
            for idx, s in enumerate(working):
                if idx not in merged_indices:
                    new_segs.append(s)
            working = new_segs
    return working


def _is_clean_45_bevel_group(
    group: list[Segment],
    all_layer_segs: list[Segment],
    snap: float,
    angle_tol_deg: float,
    thresh_fn,
) -> bool:
    """Return True if a short <=3-segment group is a clean 135-deg chamfer/bump flanked by long trunks."""
    if len(group) > 3:
        return False
    group_ids = {id(s) for s in group}
    long_segs = [s for s in all_layer_segs if id(s) not in group_ids and s.length >= thresh_fn(s)]
    if not long_segs:
        return False

    # Check both terminal endpoints of the micro-group touch a long trunk segment
    # AND join smoothly (135 deg or 180 deg, never 90 deg or acute).
    terminals = _run_terminal_endpoints(group, snap)
    if len(terminals) != 2:
        return False
    ang_tol = max(angle_tol_deg, 3.0)
    for tx, ty in terminals:
        group_seg = next(
            (
                s for s in group
                if math.hypot(tx - s.sx, ty - s.sy) <= snap or math.hypot(tx - s.ex, ty - s.ey) <= snap
            ),
            None,
        )
        if group_seg is None:
            return False
        g_far = (group_seg.ex, group_seg.ey) if math.hypot(tx - group_seg.sx, ty - group_seg.sy) <= snap else (group_seg.sx, group_seg.sy)
        gvx, gvy = g_far[0] - tx, g_far[1] - ty
        gl = math.hypot(gvx, gvy)
        if gl <= 1e-9:
            return False
        matched_smooth_trunk = False
        for ls in long_segs:
            if math.hypot(tx - ls.sx, ty - ls.sy) <= snap:
                l_far = (ls.ex, ls.ey)
            elif math.hypot(tx - ls.ex, ty - ls.ey) <= snap:
                l_far = (ls.sx, ls.sy)
            else:
                continue
            lvx, lvy = l_far[0] - tx, l_far[1] - ty
            ll = math.hypot(lvx, lvy)
            if ll <= 1e-9:
                continue
            dot = max(-1.0, min(1.0, (gvx * lvx + gvy * lvy) / (gl * ll)))
            join_ang = math.degrees(math.acos(dot))
            if abs(join_ang - 135.0) <= ang_tol or abs(join_ang - 180.0) <= ang_tol:
                matched_smooth_trunk = True
                break
        if not matched_smooth_trunk:
            return False

    # Verify all internal bends in the group are smooth 135-deg bends with consistent turn sign
    turn_signs: list[int] = []
    for i in range(len(group)):
        s1 = group[i]
        for j in range(i + 1, len(group)):
            s2 = group[j]
            shared: tuple[float, float] | None = None
            if math.hypot(s1.sx - s2.sx, s1.sy - s2.sy) <= snap:
                shared, p1, p2 = (s1.sx, s1.sy), (s1.ex, s1.ey), (s2.ex, s2.ey)
            elif math.hypot(s1.sx - s2.ex, s1.sy - s2.ey) <= snap:
                shared, p1, p2 = (s1.sx, s1.sy), (s1.ex, s1.ey), (s2.sx, s2.sy)
            elif math.hypot(s1.ex - s2.sx, s1.ey - s2.sy) <= snap:
                shared, p1, p2 = (s1.ex, s1.ey), (s1.sx, s1.sy), (s2.ex, s2.ey)
            elif math.hypot(s1.ex - s2.ex, s1.ey - s2.ey) <= snap:
                shared, p1, p2 = (s1.ex, s1.ey), (s1.sx, s1.sy), (s2.sx, s2.sy)
            else:
                continue
            v1x, v1y = p1[0] - shared[0], p1[1] - shared[1]
            v2x, v2y = p2[0] - shared[0], p2[1] - shared[1]
            l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
            if l1 <= 1e-9 or l2 <= 1e-9:
                return False
            dot = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (l1 * l2)))
            ang = math.degrees(math.acos(dot))
            if abs(ang - 135.0) > max(angle_tol_deg, 3.0):
                return False
            cross = v1x * v2y - v1y * v2x
            if abs(cross) > 1e-9:
                turn_signs.append(1 if cross > 0 else -1)

    if len(turn_signs) >= 2 and len(set(turn_signs)) > 1:
        return False
    return True


def check_micro_segment_staircase(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    snap = config.snap_tol_mm
    min_run = max(2, config.micro_seg_run_len)

    def _seg_thresh(s: Segment) -> float:
        return max(config.micro_seg_min_mm, config.micro_seg_w_mult * s.width)

    for net, net_segs in sorted(segments_by_net.items()):
        if is_gnd_net(net):
            continue
        is_critical = is_high_speed_or_rf(net, diff_net_set)
        net_pads = pads_by_net.get(net, [])
        net_vias = vias_by_net.get(net, [])

        by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in net_segs:
            by_layer[s.layer].append(s)

        for layer, raw_layer_segs in sorted(by_layer.items()):
            layer_segs = _merge_collinear_segments(
                raw_layer_segs, snap, config.angle_tol_deg, config.width_tol_mm
            )
            micros: list[Segment] = []
            for s in layer_segs:
                thresh = _seg_thresh(s)
                if s.length <= thresh + 1e-6:
                    micros.append(s)

            if len(micros) < min_run:
                continue

            for group in _group_connected_segments(micros, snap):
                if len(group) < min_run:
                    continue
                if len(group) <= 2 and all(
                    _pt_near_pad(0.5 * (s.sx + s.ex), 0.5 * (s.sy + s.ey), layer, net_pads, 0.35)
                    or _pt_near_any_via(0.5 * (s.sx + s.ex), 0.5 * (s.sy + s.ey), net_vias, 0.25)
                    for s in group
                ):
                    continue
                if _is_clean_45_bevel_group(
                    group, layer_segs, snap, config.angle_tol_deg, _seg_thresh
                ):
                    continue
                total_len = sum(s.length for s in group)
                sev = "ERROR" if (is_critical or len(group) >= 4) else "WARN"
                findings.append(
                    Finding(
                        check="micro_segment_staircase",
                        severity=sev,
                        net=net,
                        layer=layer,
                        message=(
                            f"Staircase/micro-segment run on net {net} layer {layer}: "
                            f"{len(group)} consecutive segments (total {total_len:.2f} mm)"
                        ),
                        coords_mm=[
                            _round_pt(group[0].sx, group[0].sy),
                            _round_pt(group[-1].ex, group[-1].ey),
                        ],
                        details={
                            "segment_count": len(group),
                            "total_length_mm": round(total_len, 3),
                            "segment_lengths_mm": [round(s.length, 3) for s in group],
                            "segment_ids": [s.seg_id for s in group],
                            "is_critical_net": is_critical,
                        },
                    )
                )
    return findings


def check_same_net_overlap(
    segments_by_net: dict[str, list[Segment]],
    config: CheckConfig,
) -> list[Finding]:
    """Detect non-identical same-net same-layer overlapping copper segments.

    Runs across ALL nets including power and GND (only skips zero-length or
    identical-ID artifacts). Classifies hits into:
      - subsumed_narrow_under_wide (ERROR): narrow trace copper lies fully inside wide trace span
      - collinear_duplicate        (ERROR): near-zero offset, equal width duplicate copper
      - partial_parallel_overlap   (ERROR/WARN): overlapping copper edges side-by-side
        (ERROR when edge_gap < -0.005 mm and overlap > 0.05 mm on non-power/GND nets)
    """
    findings: list[Finding] = []
    cos_limit = math.cos(math.radians(config.overlap_angle_deg))
    wtol = config.width_tol_mm

    for net, raw_segs in sorted(segments_by_net.items()):
        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in raw_segs:
            if s.length > 1e-5:
                segs_by_layer[s.layer].append(s)

        for layer, segs in sorted(segs_by_layer.items()):
            n = len(segs)
            if n < 2:
                continue

            for i in range(n):
                si = segs[i]
                li = si.length
                for j in range(i + 1, n):
                    sj = segs[j]
                    if si.seg_id == sj.seg_id:
                        continue
                    lj = sj.length

                    # Use the longer segment as projection axis for stability
                    if li >= lj:
                        s_ref, l_ref, s_oth = si, li, sj
                    else:
                        s_ref, l_ref, s_oth = sj, lj, si

                    w_wide = max(si.width, sj.width)
                    w_narrow = min(si.width, sj.width)
                    max_center = 0.5 * (w_wide + w_narrow)

                    # Quick bounding-box reject
                    if (
                        max(si.sx, si.ex) + max_center < min(sj.sx, sj.ex) - EPS
                        or max(sj.sx, sj.ex) + max_center < min(si.sx, si.ex) - EPS
                        or max(si.sy, si.ey) + max_center < min(sj.sy, sj.ey) - EPS
                        or max(sj.sy, sj.ey) + max_center < min(si.sy, si.ey) - EPS
                    ):
                        continue

                    urx, ury = s_ref.dx / l_ref, s_ref.dy / l_ref
                    uox, uoy = s_oth.dx / s_oth.length, s_oth.dy / s_oth.length

                    # Near-parallel / collinear check (angle diff <= overlap_angle_deg)
                    if abs(urx * uox + ury * uoy) < cos_limit:
                        continue

                    # Longitudinal overlap along reference segment axis
                    p1 = (s_oth.sx - s_ref.sx) * urx + (s_oth.sy - s_ref.sy) * ury
                    p2 = (s_oth.ex - s_ref.sx) * urx + (s_oth.ey - s_ref.sy) * ury
                    ov_lo = max(0.0, min(p1, p2))
                    ov_hi = min(l_ref, max(p1, p2))
                    overlap = ov_hi - ov_lo
                    if overlap <= EPS:
                        continue
                    if overlap < 0.2 and (w_narrow <= 0.0 or overlap < 1.0 * w_narrow):
                        continue

                    # Centerline distance measured at midpoint of overlap interval
                    t_mid = 0.5 * (ov_lo + ov_hi)
                    mx = s_ref.sx + t_mid * urx
                    my = s_ref.sy + t_mid * ury
                    d2, qx, qy, _ = _pt_to_seg_dist_sq(mx, my, s_oth)
                    center_dist = math.sqrt(d2)

                    if center_dist > max_center + EPS:
                        continue

                    # Classify overlap defect
                    edge_gap = center_dist - max_center
                    width_diff = w_wide - w_narrow
                    is_pwr_or_gnd = is_gnd_net(net) or is_power_net(net, config.power_net_patterns)
                    if width_diff > wtol and (center_dist + 0.5 * w_narrow <= 0.5 * w_wide + EPS):
                        kind = "subsumed_narrow_under_wide"
                        sev = "ERROR"
                    elif width_diff <= wtol and center_dist <= max(0.05, 0.25 * w_narrow):
                        kind = "collinear_duplicate"
                        sev = "ERROR"
                    else:
                        kind = "partial_parallel_overlap"
                        if edge_gap < -0.005 and overlap > 0.05 and not is_pwr_or_gnd:
                            sev = "ERROR"
                        else:
                            sev = "WARN"

                    mid_x = 0.5 * (mx + qx)
                    mid_y = 0.5 * (my + qy)
                    findings.append(
                        Finding(
                            check="same_net_overlap",
                            severity=sev,
                            net=net,
                            layer=layer,
                            message=(
                                f"Same-net overlap ({kind}) on net {net} layer {layer}: "
                                f"{si.seg_id} (w={si.width:.3f} mm) & {sj.seg_id} (w={sj.width:.3f} mm), "
                                f"overlap={overlap:.2f} mm, center_dist={center_dist:.3f} mm, "
                                f"edge_gap={edge_gap:.3f} mm"
                            ),
                            coords_mm=[_round_pt(mid_x, mid_y)],
                            details={
                                "kind": kind,
                                "segment_ids": [si.seg_id, sj.seg_id],
                                "w_wide_mm": round(w_wide, 4),
                                "w_narrow_mm": round(w_narrow, 4),
                                "overlap_mm": round(overlap, 3),
                                "center_dist_mm": round(center_dist, 4),
                                "max_center_dist_mm": round(max_center, 4),
                                "edge_gap_mm": round(edge_gap, 4),
                            },
                        )
                    )

    return findings


def check_cross_layer_same_net_overlap(
    segments_by_net: dict[str, list[Segment]],
    config: CheckConfig,
) -> list[Finding]:
    """Detect same-net traces overlapping or running tightly parallel on different copper layers.

    Skips GND nets (to avoid false positives on ground planes and stitching).
    For non-GND same-net segment pairs with s1.layer != s2.layer:
      - Angle difference <= config.overlap_angle_deg (default 5.0 deg)
      - Axial projection overlap >= 0.30 mm (filters short via fanout stubs)
      - edge_gap = center_dist - 0.5 * (w1 + w2) <= 0.0 mm -> ERROR (direct overlap)
      - 0.0 < edge_gap <= 0.15 mm and overlap >= 0.80 mm -> WARN (tight parallel fold-back)
    """
    findings: list[Finding] = []
    cos_limit = math.cos(math.radians(config.overlap_angle_deg))
    net_classes = _manifest_net_classes(config)
    gnd_patterns = net_classes.get("gnd")
    min_overlap_err = 0.30
    min_overlap_warn = 0.80
    max_edge_gap_warn = 0.15

    for net, raw_segs in sorted(segments_by_net.items()):
        if is_gnd_net(net, gnd_patterns):
            continue
        segs = [s for s in raw_segs if s.length > 1e-5]
        n = len(segs)
        if n < 2:
            continue

        for i in range(n):
            si = segs[i]
            li = si.length
            for j in range(i + 1, n):
                sj = segs[j]
                if si.layer == sj.layer or si.seg_id == sj.seg_id:
                    continue
                lj = sj.length

                max_center = 0.5 * (si.width + sj.width)
                bbox_margin = max_center + max_edge_gap_warn
                if (
                    max(si.sx, si.ex) + bbox_margin < min(sj.sx, sj.ex) - EPS
                    or max(sj.sx, sj.ex) + bbox_margin < min(si.sx, si.ex) - EPS
                    or max(si.sy, si.ey) + bbox_margin < min(sj.sy, sj.ey) - EPS
                    or max(sj.sy, sj.ey) + bbox_margin < min(si.sy, si.ey) - EPS
                ):
                    continue

                if li >= lj:
                    s_ref, l_ref, s_oth = si, li, sj
                else:
                    s_ref, l_ref, s_oth = sj, lj, si

                urx, ury = s_ref.dx / l_ref, s_ref.dy / l_ref
                uox, uoy = s_oth.dx / s_oth.length, s_oth.dy / s_oth.length
                if abs(urx * uox + ury * uoy) < cos_limit:
                    continue

                p1 = (s_oth.sx - s_ref.sx) * urx + (s_oth.sy - s_ref.sy) * ury
                p2 = (s_oth.ex - s_ref.sx) * urx + (s_oth.ey - s_ref.sy) * ury
                ov_lo = max(0.0, min(p1, p2))
                ov_hi = min(l_ref, max(p1, p2))
                overlap = ov_hi - ov_lo
                if overlap < min_overlap_err - EPS:
                    continue

                t_mid = 0.5 * (ov_lo + ov_hi)
                mx = s_ref.sx + t_mid * urx
                my = s_ref.sy + t_mid * ury
                d2, qx, qy, _ = _pt_to_seg_dist_sq(mx, my, s_oth)
                center_dist = math.sqrt(d2)
                edge_gap = center_dist - max_center

                if edge_gap <= EPS:
                    sev = "ERROR"
                    kind = "direct_overlap"
                elif edge_gap <= max_edge_gap_warn + EPS and overlap >= min_overlap_warn - EPS:
                    sev = "WARN"
                    kind = "near_parallel"
                else:
                    continue

                la, lb = sorted((si.layer, sj.layer))
                layer_pair = f"{la}/{lb}"
                mid_x = 0.5 * (mx + qx)
                mid_y = 0.5 * (my + qy)
                findings.append(
                    Finding(
                        check="cross_layer_same_net_overlap",
                        severity=sev,
                        net=net,
                        layer=layer_pair,
                        message=(
                            f"Cross-layer same-net overlap ({kind}) on net {net} layers {layer_pair}: "
                            f"{si.seg_id} ({si.layer}, w={si.width:.3f} mm) & "
                            f"{sj.seg_id} ({sj.layer}, w={sj.width:.3f} mm), "
                            f"overlap={overlap:.2f} mm, center_dist={center_dist:.3f} mm, "
                            f"edge_gap={edge_gap:.3f} mm"
                        ),
                        coords_mm=[_round_pt(mid_x, mid_y)],
                        details={
                            "kind": kind,
                            "layers": [si.layer, sj.layer],
                            "segment_ids": [si.seg_id, sj.seg_id],
                            "w1_mm": round(si.width, 4),
                            "w2_mm": round(sj.width, 4),
                            "overlap_mm": round(overlap, 3),
                            "center_dist_mm": round(center_dist, 4),
                            "edge_gap_mm": round(edge_gap, 4),
                        },
                    )
                )

    return findings


def check_self_crossing(
    segments_by_net: dict[str, list[Segment]],
    config: CheckConfig,
) -> list[Finding]:
    """Flag proper interior-to-interior X-crossings between non-adjacent same-(net, layer) segments."""
    findings: list[Finding] = []
    tol = config.snap_tol_mm
    cell = max(tol * 20.0, 1.0)
    net_classes = _manifest_net_classes(config)

    for net, raw_segs in sorted(segments_by_net.items()):
        if len(raw_segs) < 2:
            continue
        net_is_gnd = is_gnd_net(net, net_classes.get("gnd"))
        net_is_pwr = is_power_net(net, config.power_net_patterns, net_classes.get("signal"))
        net_class = "gnd" if net_is_gnd else ("power" if net_is_pwr else "signal")
        sev = "WARN" if (net_is_gnd or net_is_pwr) else "ERROR"

        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in raw_segs:
            segs_by_layer[s.layer].append(s)

        for layer, layer_segs in sorted(segs_by_layer.items()):
            if len(layer_segs) < 2:
                continue
            grid: dict[tuple[int, int], list[int]] = defaultdict(list)
            for idx, s in enumerate(layer_segs):
                x0 = int(math.floor((min(s.sx, s.ex) - tol) / cell))
                x1 = int(math.floor((max(s.sx, s.ex) + tol) / cell))
                y0 = int(math.floor((min(s.sy, s.ey) - tol) / cell))
                y1 = int(math.floor((max(s.sy, s.ey) + tol) / cell))
                for gx in range(x0, x1 + 1):
                    for gy in range(y0, y1 + 1):
                        grid[(gx, gy)].append(idx)

            checked_pairs: set[tuple[int, int]] = set()
            for idxs in grid.values():
                if len(idxs) < 2:
                    continue
                for pos_a in range(len(idxs)):
                    i = idxs[pos_a]
                    for pos_b in range(pos_a + 1, len(idxs)):
                        j = idxs[pos_b]
                        if i == j:
                            continue
                        pair = (i, j) if i < j else (j, i)
                        if pair in checked_pairs:
                            continue
                        checked_pairs.add(pair)
                        sa, sb = layer_segs[pair[0]], layer_segs[pair[1]]
                        if _segs_share_endpoint(sa, sb, tol):
                            continue
                        hit = _proper_seg_crossing(sa, sb, eps=0.001)
                        if hit is None:
                            continue
                        t, u, ix, iy = hit
                        findings.append(
                            Finding(
                                check="self_crossing",
                                severity=sev,
                                net=net,
                                layer=layer,
                                message=(
                                    f"Self-crossing on {net_class} net {net} layer {layer} "
                                    f"at ({ix:.3f}, {iy:.3f}) mm: {sa.seg_id} x {sb.seg_id} "
                                    f"(t={t:.4f}, u={u:.4f})"
                                ),
                                coords_mm=[_round_pt(ix, iy)],
                                details={
                                    "net_class": net_class,
                                    "crossing_mm": _round_pt(ix, iy),
                                    "segment_ids": [sa.seg_id, sb.seg_id],
                                    "t": round(t, 4),
                                    "u": round(u, 4),
                                },
                            )
                        )

    return findings


def _split_segments_t_and_x(
    segs: list[Segment],
    tol: float,
) -> list[tuple[Segment, str]]:
    """Split same-net same-layer segments at both T-junctions and interior X-crossings.

    Returns ``(sub_segment, original_seg_id)`` tuples so findings report original EDA IDs.
    """
    if len(segs) <= 1:
        return [(s, s.seg_id) for s in segs]

    tol2 = tol * tol
    split_params: dict[int, list[float]] = defaultdict(list)

    cell = max(tol * 20.0, 1.0)
    grid: dict[tuple[int, int], list[int]] = defaultdict(list)
    bboxes: list[tuple[float, float, float, float]] = []
    for idx, s in enumerate(segs):
        x0 = min(s.sx, s.ex) - tol
        x1 = max(s.sx, s.ex) + tol
        y0 = min(s.sy, s.ey) - tol
        y1 = max(s.sy, s.ey) + tol
        bboxes.append((x0, y0, x1, y1))
        for gx in range(int(math.floor(x0 / cell)), int(math.floor(x1 / cell)) + 1):
            for gy in range(int(math.floor(y0 / cell)), int(math.floor(y1 / cell)) + 1):
                grid[(gx, gy)].append(idx)

    # Pass 1: T-junction splits (endpoint of one segment landing on interior of another)
    for idx, s in enumerate(segs):
        for px, py in ((s.sx, s.sy), (s.ex, s.ey)):
            key = (int(math.floor(px / cell)), int(math.floor(py / cell)))
            for other_idx in grid.get(key, ()):
                if other_idx == idx:
                    continue
                other = segs[other_idx]
                d2, _, _, t = _pt_to_seg_dist_sq(px, py, other)
                if d2 <= tol2 and 0.0 < t < 1.0:
                    if t * other.length > tol and (1.0 - t) * other.length > tol:
                        split_params[other_idx].append(t)

    # Pass 2: X-crossing splits (strict interior-to-interior intersection)
    checked_pairs: set[tuple[int, int]] = set()
    for bucket in grid.values():
        if len(bucket) < 2:
            continue
        for i_pos in range(len(bucket)):
            i = bucket[i_pos]
            ax0, ay0, ax1, ay1 = bboxes[i]
            s1 = segs[i]
            for j_pos in range(i_pos + 1, len(bucket)):
                j = bucket[j_pos]
                pair = (i, j) if i < j else (j, i)
                if pair in checked_pairs:
                    continue
                checked_pairs.add(pair)
                bx0, by0, bx1, by1 = bboxes[j]
                if ax1 < bx0 or bx1 < ax0 or ay1 < by0 or by1 < ay0:
                    continue
                s2 = segs[j]
                denom = s1.dx * s2.dy - s1.dy * s2.dx
                if abs(denom) <= 1e-9:
                    continue
                rx = s2.sx - s1.sx
                ry = s2.sy - s1.sy
                t1 = (rx * s2.dy - ry * s2.dx) / denom
                t2 = (rx * s1.dy - ry * s1.dx) / denom
                if 0.0 < t1 < 1.0 and 0.0 < t2 < 1.0:
                    if (
                        t1 * s1.length > tol
                        and (1.0 - t1) * s1.length > tol
                        and t2 * s2.length > tol
                        and (1.0 - t2) * s2.length > tol
                    ):
                        split_params[i].append(t1)
                        split_params[j].append(t2)

    if not split_params:
        return [(s, s.seg_id) for s in segs]

    out: list[tuple[Segment, str]] = []
    for idx, s in enumerate(segs):
        ts = split_params.get(idx)
        if not ts:
            out.append((s, s.seg_id))
            continue
        dedup_ts: list[float] = []
        for t in sorted(ts):
            if not dedup_ts or (t - dedup_ts[-1]) * s.length > tol:
                dedup_ts.append(t)
        prev_t = 0.0
        for sub_i, t in enumerate(dedup_ts + [1.0]):
            x1 = s.sx + prev_t * s.dx
            y1 = s.sy + prev_t * s.dy
            x2 = s.sx + t * s.dx
            y2 = s.sy + t * s.dy
            if math.hypot(x2 - x1, y2 - y1) > 1e-4:
                out.append(
                    (
                        Segment(
                            seg_id=f"{s.seg_id}_p{sub_i}",
                            net=s.net,
                            layer=s.layer,
                            sx=x1,
                            sy=y1,
                            ex=x2,
                            ey=y2,
                            width=s.width,
                        ),
                        s.seg_id,
                    )
                )
            prev_t = t
    return out


def _is_dangling_stub_exempt_net(net: str, config: CheckConfig) -> bool:
    if RF_ANTENNA_STUB_EXEMPT_RE.search(net):
        return True
    for pat in config.dangling_stub_exempt_patterns:
        if fnmatch.fnmatch(net.lower(), pat.lower()):
            return True
    return False


def _node_anchor_type(
    x: float,
    y: float,
    seg_w: float,
    layer: str,
    net_pads: list[Pad],
    net_vias: list[Via],
    net_pours: list[Pour],
    snap: float,
    other_segs: list[Segment] | None = None,
    self_orig_ids: set[str] | None = None,
) -> str | None:
    """Return anchor kind ('pad', 'via', 'pour', 'track_body', 'track_body_marginal')
    if (x, y) on `layer` terminates on or grazes a legal same-net anchor."""
    tol = max(snap, seg_w * 0.5, 0.05)
    for p in net_pads:
        if not p.is_through_hole and p.layer != layer:
            continue
        default_half = 0.25 if (p.width <= 0.0 and p.height <= 0.0) else 0.15
        rx = max(p.width * 0.5, default_half) + tol
        ry = max(p.height * 0.5, default_half) + tol
        if abs(x - p.x) <= rx and abs(y - p.y) <= ry:
            return "pad"
    for v in net_vias:
        r = max(v.diameter * 0.5, 0.15) + tol
        if math.hypot(x - v.x, y - v.y) <= r:
            return "via"
    if net_pours and _pt_in_same_net_pour(x, y, layer, net_pours, tol):
        return "pour"
    if other_segs:
        skip_ids = self_orig_ids or set()
        marginal = False
        for other in other_segs:
            if other.layer != layer or other.seg_id in skip_ids or other.length <= 1e-4:
                continue
            d = math.sqrt(_pt_to_seg_dist_sq(x, y, other)[0])
            other_w = other.width if other.width > 0 else 0.0
            half_sum = 0.5 * (seg_w + other_w)
            min_overlap = max(0.05, 0.25 * min(seg_w, other_w))
            if d <= half_sum - min_overlap + EPS:
                return "track_body"
            if d <= half_sum + EPS:
                marginal = True
        if marginal:
            return "track_body_marginal"
    return None


def check_dangling_trace_stub(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    pours: list[Pour],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    """Detect dead-end dangling trace stubs (T/X-junction overshoots and unanchored ends)."""
    findings: list[Finding] = []
    snap = config.snap_tol_mm
    split_tol = max(snap, 0.025)

    pours_by_net: dict[str, list[Pour]] = defaultdict(list)
    for pr in pours:
        pours_by_net[pr.net].append(pr)

    has_board_anchors = bool(
        any(pads_by_net.values()) or any(vias_by_net.values()) or pours
    )
    geometryless_pour_layers = {
        pr.layer for pr in pours if pr.polygon is None and pr.bbox is None
    }
    geometryless_pour_nets = {
        pr.net for pr in pours if pr.polygon is None and pr.bbox is None
    }
    net_classes = _manifest_net_classes(config)

    for net, net_segs in sorted(segments_by_net.items()):
        if not net_segs or _is_dangling_stub_exempt_net(net, config):
            continue

        is_crit = is_high_speed_or_rf(net, diff_net_set)
        is_pwr_or_gnd = is_gnd_net(net, net_classes.get("gnd")) or is_power_net(
            net, config.power_net_patterns, net_classes.get("signal")
        )
        net_pads = pads_by_net.get(net, [])
        net_vias = vias_by_net.get(net, [])
        net_pours = pours_by_net.get(net, [])

        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in net_segs:
            if s.length > 1e-4:
                segs_by_layer[s.layer].append(s)

        for layer, layer_segs in sorted(segs_by_layer.items()):
            split_items = _split_segments_t_and_x(layer_segs, split_tol)
            if not split_items:
                continue

            # Cluster endpoints into graph nodes
            nodes: list[tuple[float, float]] = []
            node_max_w: list[float] = []
            buckets: dict[tuple[int, int], list[int]] = defaultdict(list)
            adj: dict[int, list[tuple[int, int, Segment, str]]] = defaultdict(list)

            def get_node(x: float, y: float, w: float) -> int:
                gx = int(round(x / snap))
                gy = int(round(y / snap))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for nid in buckets.get((gx + dx, gy + dy), ()):
                            nx, ny = nodes[nid]
                            if math.hypot(nx - x, ny - y) <= snap:
                                if w > node_max_w[nid]:
                                    node_max_w[nid] = w
                                return nid
                nid = len(nodes)
                nodes.append((x, y))
                node_max_w.append(w)
                buckets[(gx, gy)].append(nid)
                return nid

            for eid, (seg, orig_id) in enumerate(split_items):
                u = get_node(seg.sx, seg.sy, seg.width)
                v = get_node(seg.ex, seg.ey, seg.width)
                if u == v:
                    continue
                adj[u].append((v, eid, seg, orig_id))
                adj[v].append((u, eid, seg, orig_id))

            # Precompute anchor status per node (including same-layer, same-net track_body)
            anchors: list[str | None] = [
                _node_anchor_type(
                    nodes[nid][0],
                    nodes[nid][1],
                    node_max_w[nid],
                    layer,
                    net_pads,
                    net_vias,
                    net_pours,
                    snap,
                    other_segs=layer_segs,
                    self_orig_ids={orig_id for _, _, _, orig_id in adj[nid]},
                )
                for nid in range(len(nodes))
            ]

            visited_eids: set[int] = set()

            # S1: Detect short floating parasitic micro-segment islands piggybacking on a parallel
            # same-net track_body (both ends anchored only to track_body / track_body_marginal,
            # zero pad/via anchors, total_len <= 1.0 mm).
            seen_comp_eids: set[int] = set()
            for start_nid in range(len(nodes)):
                if not adj[start_nid]:
                    continue
                if all(eid in seen_comp_eids for _, eid, _, _ in adj[start_nid]):
                    continue
                comp_nodes: set[int] = set()
                comp_eids: list[int] = []
                comp_segs: list[Segment] = []
                comp_orig_ids: list[str] = []
                seen_comp_orig: set[str] = set()
                stack = [start_nid]
                comp_nodes.add(start_nid)
                while stack:
                    cn = stack.pop()
                    for nxt, eid, seg, orig_id in adj[cn]:
                        if eid not in seen_comp_eids:
                            seen_comp_eids.add(eid)
                            comp_eids.append(eid)
                            comp_segs.append(seg)
                            if orig_id not in seen_comp_orig:
                                seen_comp_orig.add(orig_id)
                                comp_orig_ids.append(orig_id)
                        if nxt not in comp_nodes:
                            comp_nodes.add(nxt)
                            stack.append(nxt)

                if not comp_eids or len(comp_orig_ids) > 2:
                    continue
                total_len = sum(s.length for s in comp_segs)
                if total_len > 1.0 + EPS:
                    continue
                if any(anchors[n] in ("pad", "via") for n in comp_nodes):
                    continue
                if not all(anchors[n] in ("track_body", "track_body_marginal") for n in comp_nodes):
                    continue

                # Determine which parent segments each node touches on the same layer.
                comp_orig_set = set(comp_orig_ids)
                node_parents: list[list[tuple[Segment, float]]] = []
                for n in comp_nodes:
                    nx, ny = nodes[n]
                    nw = node_max_w[n]
                    parents: list[tuple[Segment, float]] = []
                    for other in layer_segs:
                        if other.layer != layer or other.seg_id in comp_orig_set or other.length <= 1e-4:
                            continue
                        d = math.sqrt(_pt_to_seg_dist_sq(nx, ny, other)[0])
                        other_w = other.width if other.width > 0 else 0.0
                        half_sum = 0.5 * (nw + other_w)
                        if d <= half_sum + EPS:
                            parents.append((other, d))
                    node_parents.append(parents)

                if not node_parents or any(not ps for ps in node_parents):
                    continue

                shared_parent_ids = set(p.seg_id for p, _ in node_parents[0])
                for ps in node_parents[1:]:
                    shared_parent_ids &= {p.seg_id for p, _ in ps}

                is_parasitic = bool(shared_parent_ids)
                if not is_parasitic:
                    # Check if the short chain piggybacks parallel to adjacent parent segments
                    # (within <= 2 * max(w) and within ~30 deg of parent direction).
                    cos_par = math.cos(math.radians(30.0))
                    all_parallel_close = True
                    for cs in comp_segs:
                        cux = (cs.ex - cs.sx) / cs.length
                        cuy = (cs.ey - cs.sy) / cs.length
                        matched_parent = False
                        for ps in node_parents:
                            for p_seg, p_dist in ps:
                                p_ux = (p_seg.ex - p_seg.sx) / p_seg.length
                                p_uy = (p_seg.ey - p_seg.sy) / p_seg.length
                                max_w = max(cs.width, p_seg.width, 0.05)
                                if abs(cux * p_ux + cuy * p_uy) >= cos_par and p_dist <= 2.0 * max_w + EPS:
                                    matched_parent = True
                                    break
                            if matched_parent:
                                break
                        if not matched_parent:
                            all_parallel_close = False
                            break
                    is_parasitic = all_parallel_close

                if is_parasitic:
                    visited_eids.update(comp_eids)
                    first_n = next(iter(comp_nodes))
                    fx, fy = nodes[first_n]
                    findings.append(
                        Finding(
                            check="dangling_trace_stub",
                            severity="ERROR",
                            net=net,
                            layer=layer,
                            message=(
                                f"Floating parasitic micro-segment island on net {net} layer {layer}: "
                                f"total_length={total_len:.3f} mm at ({fx:.2f}, {fy:.2f}) mm "
                                f"piggybacking on parallel same-net track body ({len(comp_orig_ids)} seg(s))"
                            ),
                            coords_mm=[_round_pt(fx, fy)],
                            details={
                                "kind": "parasitic_micro_segment",
                                "total_length_mm": round(total_len, 4),
                                "stub_length_mm": round(total_len, 4),
                                "tip_mm": _round_pt(fx, fy),
                                "parent_segment_ids": sorted(shared_parent_ids)
                                if shared_parent_ids
                                else sorted({p.seg_id for ps in node_parents for p, _ in ps}),
                                "segment_ids": comp_orig_ids,
                            },
                        )
                    )

            for tip_nid in range(len(nodes)):
                if len(adj[tip_nid]) != 1:
                    continue
                tip_anchor = anchors[tip_nid]
                tip_is_marginal = tip_anchor == "track_body_marginal"
                if tip_is_marginal:
                    tx_m, ty_m = nodes[tip_nid]
                    _, first_eid_m, first_seg_m, first_orig_m = adj[tip_nid][0]
                    # Peek along the dead-end chain first; if this is a real stub
                    # (length >= error threshold), fall through and report it as ERROR
                    # instead of swallowing it as a marginal-overlap WARN.
                    peek_cur = tip_nid
                    peek_prev = -1
                    peek_len = 0.0
                    peek_seen: set[int] = set()
                    peek_stopped_at = "floating"
                    while True:
                        peek_next = None
                        for pnxt, peid, pseg, _ in adj[peek_cur]:
                            if peid == peek_prev:
                                continue
                            peek_next = (pnxt, peid, pseg)
                            break
                        if peek_next is None or peek_next[1] in peek_seen:
                            break
                        pnxt, peid, pseg = peek_next
                        peek_seen.add(peid)
                        peek_len += pseg.length
                        if anchors[pnxt] is not None:
                            peek_stopped_at = f"anchor_{anchors[pnxt]}"
                            break
                        if len(adj[pnxt]) != 2:
                            peek_stopped_at = "junction" if len(adj[pnxt]) >= 3 else "floating"
                            break
                        peek_cur = pnxt
                        peek_prev = peid
                    err_thr = (
                        config.dangling_stub_hs_error_mm
                        if is_crit
                        else config.dangling_stub_normal_error_mm
                    )
                    if peek_stopped_at == "anchor_pad" or peek_len < err_thr:
                        visited_eids.add(first_eid_m)
                        findings.append(
                            Finding(
                                check="dangling_trace_stub",
                                severity="WARN",
                                net=net,
                                layer=layer,
                                message=(
                                    f"Trace endpoint on net {net} layer {layer} at ({tx_m:.2f}, {ty_m:.2f}) mm "
                                    f"grazes same-net track body (marginal copper overlap / centerline offset)"
                                ),
                                coords_mm=[_round_pt(tx_m, ty_m)],
                                details={
                                    "kind": "marginal_track_body_overlap",
                                    "tip_mm": _round_pt(tx_m, ty_m),
                                    "segment_width_mm": round(first_seg_m.width, 4),
                                    "segment_ids": [first_orig_m],
                                },
                            )
                        )
                        continue
                tip_in_pour_halo = False
                tip_is_pour = tip_anchor == "pour"
                if tip_is_pour:
                    tx_c, ty_c = nodes[tip_nid]
                    # A pour polygon ignores pad clearance/thermal-relief voids.
                    # If a dead-end tip has NO pad/via/junction anchor and lies inside
                    # a nearby pad's clearance halo (<= 0.6 mm from pad edge), treat it
                    # as an unanchored dangling stub inside the pour void!
                    for p in net_pads:
                        if not p.is_through_hole and p.layer != layer:
                            continue
                        if _circle_to_pad_edge_dist(tx_c, ty_c, 0.0, p) <= 0.6:
                            tip_in_pour_halo = True
                            break
                if tip_anchor is not None and not tip_is_pour and not tip_is_marginal:
                    continue
                _, first_eid, _, _ = adj[tip_nid][0]
                if first_eid in visited_eids:
                    continue

                # Walk back along degree-2 chain until hitting a junction, anchor, or other end
                cur = tip_nid
                prev_eid = -1
                stub_len = 0.0
                orig_ids: list[str] = []
                seen_orig: set[str] = set()
                chain_eids: list[int] = []
                stopped_at = "floating"
                root_nid = tip_nid

                while True:
                    next_edge = None
                    for nxt, eid, seg, orig_id in adj[cur]:
                        if eid == prev_eid:
                            continue
                        next_edge = (nxt, eid, seg, orig_id)
                        break
                    if next_edge is None:
                        stopped_at = "floating"
                        root_nid = cur
                        break

                    nxt, eid, seg, orig_id = next_edge
                    if eid in visited_eids:
                        stopped_at = "junction"
                        root_nid = cur
                        break
                    chain_eids.append(eid)
                    visited_eids.add(eid)
                    stub_len += seg.length
                    if orig_id not in seen_orig:
                        seen_orig.add(orig_id)
                        orig_ids.append(orig_id)

                    root_nid = nxt
                    if anchors[nxt] is not None:
                        stopped_at = f"anchor_{anchors[nxt]}"
                        break
                    deg_nxt = len(adj[nxt])
                    if deg_nxt >= 3:
                        stopped_at = "junction"
                        break
                    if deg_nxt == 1:
                        stopped_at = "floating"
                        break
                    cur = nxt
                    prev_eid = eid

                # In tracks-only boards (no pads/vias/pours), only report provable T/X-junction stubs
                if not has_board_anchors and stopped_at == "floating":
                    continue
                if stub_len < config.dangling_stub_min_warn_mm:
                    continue
                # If tip only matched pour inside a pad halo, only flag when the other end is a pad
                # (a one-ended stub exiting a pad into its clearance void).
                if tip_in_pour_halo and stopped_at != "anchor_pad":
                    continue
                # S2: Dead-end stub inside same-net pour off a via/junction/track (not a pad-to-pour
                # escape or pour-only fixture). Exclude tiny < 0.20 mm thermal-spoke stubs.
                tip_dead_end_in_pour = False
                if tip_is_pour and not tip_in_pour_halo:
                    if stub_len >= 0.20 and stopped_at in (
                        "anchor_via",
                        "junction",
                        "anchor_track_body",
                        "anchor_track_body_marginal",
                    ):
                        tip_dead_end_in_pour = True
                    else:
                        continue

                if tip_in_pour_halo:
                    kind = "dangling_stub_in_pour_void"
                elif tip_dead_end_in_pour:
                    kind = "dangling_in_pour_stub"
                elif stopped_at == "junction":
                    kind = "dangling_branch_stub"
                elif stopped_at.startswith("anchor_"):
                    kind = "dangling_end_stub"
                else:
                    kind = "floating_isolated_trace"

                possible_unexported_pour = (
                    not tip_in_pour_halo
                    and not tip_dead_end_in_pour
                    and is_pwr_or_gnd
                    and not is_crit
                    and stopped_at != "floating"
                    and stopped_at != "anchor_pad"
                    and (layer in geometryless_pour_layers or net in geometryless_pour_nets)
                    and not any(pr.layer == layer for pr in net_pours)
                )
                if tip_in_pour_halo or tip_dead_end_in_pour:
                    sev = "ERROR"
                    threshold = (
                        0.20
                        if tip_dead_end_in_pour
                        else (config.dangling_stub_hs_error_mm if is_crit else config.dangling_stub_normal_error_mm)
                    )
                elif is_crit:
                    sev = "ERROR" if stub_len > config.dangling_stub_hs_error_mm else "WARN"
                    threshold = config.dangling_stub_hs_error_mm
                elif possible_unexported_pour:
                    sev = "WARN"
                    threshold = config.dangling_stub_normal_error_mm
                else:
                    sev = "ERROR" if stub_len >= config.dangling_stub_normal_error_mm else "WARN"
                    threshold = config.dangling_stub_normal_error_mm

                tx, ty = nodes[tip_nid]
                rx, ry = nodes[root_nid]
                details_obj: dict[str, Any] = {
                    "kind": kind,
                    "stub_length_mm": round(stub_len, 4),
                    "tip_mm": _round_pt(tx, ty),
                    "root_mm": _round_pt(rx, ry),
                    "stopped_at": stopped_at,
                    "is_critical_net": is_crit,
                    "error_threshold_mm": threshold,
                    "segment_ids": orig_ids,
                }
                if possible_unexported_pour:
                    details_obj["possible_unexported_pour_anchor"] = True
                findings.append(
                    Finding(
                        check="dangling_trace_stub",
                        severity=sev,
                        net=net,
                        layer=layer,
                        message=(
                            f"Dangling trace stub ({kind}) on net {net} layer {layer}: "
                            f"length={stub_len:.2f} mm, dead-end tip at ({tx:.2f}, {ty:.2f}) mm "
                            f"(root at ({rx:.2f}, {ry:.2f}) mm, {len(orig_ids)} seg(s))"
                        ),
                        coords_mm=[_round_pt(tx, ty), _round_pt(rx, ry)],
                        details=details_obj,
                    )
                )

    return findings


def _build_unbranched_chains(
    layer_segs: list[Segment],
    layer: str,
    net_pads: list[Pad],
    net_vias: list[Via],
    snap: float,
) -> list[list[tuple[Segment, tuple[float, float], tuple[float, float]]]]:
    """Build ordered unbranched same-layer track chains, breaking at pads/vias/T-junctions."""
    if not layer_segs:
        return []

    nodes: list[tuple[float, float]] = []

    def _node_id(x: float, y: float) -> int:
        for idx, (nx, ny) in enumerate(nodes):
            if math.hypot(x - nx, y - ny) <= snap:
                return idx
        nodes.append((x, y))
        return len(nodes) - 1

    adj: dict[int, list[tuple[int, int]]] = defaultdict(list)
    edges: list[tuple[int, int, Segment]] = []
    for s in layer_segs:
        if s.length <= EPS:
            continue
        u = _node_id(s.sx, s.sy)
        v = _node_id(s.ex, s.ey)
        if u == v:
            continue
        eid = len(edges)
        edges.append((u, v, s))
        adj[u].append((eid, v))
        adj[v].append((eid, u))

    if not edges:
        return []

    # Break chains at endpoints, T-junctions/branches (deg != 2), pads, and vias
    break_nodes: set[int] = set()
    for nid, (nx, ny) in enumerate(nodes):
        if len(adj[nid]) != 2:
            break_nodes.add(nid)
            continue
        if _pt_near_pad(nx, ny, layer, net_pads, snap):
            break_nodes.add(nid)
            continue
        if _pt_near_any_via(nx, ny, net_vias, snap):
            break_nodes.add(nid)

    visited: set[int] = set()
    chains: list[list[tuple[Segment, tuple[float, float], tuple[float, float]]]] = []

    def _walk(start_node: int, first_eid: int) -> None:
        chain: list[tuple[Segment, tuple[float, float], tuple[float, float]]] = []
        curr = start_node
        eid = first_eid
        while eid not in visited:
            visited.add(eid)
            u, v, s = edges[eid]
            nxt = v if curr == u else u
            chain.append((s, nodes[curr], nodes[nxt]))
            curr = nxt
            if curr in break_nodes:
                break
            next_edge = None
            for cand_eid, _ in adj[curr]:
                if cand_eid not in visited:
                    next_edge = cand_eid
                    break
            if next_edge is None:
                break
            eid = next_edge
        if chain:
            chains.append(chain)

    # First walk from every break node so chains are ordered end-to-end
    for bn in sorted(break_nodes):
        for eid, _ in adj[bn]:
            if eid not in visited:
                _walk(bn, eid)

    # Then any remaining pure closed loops
    for eid, (u, _, _) in enumerate(edges):
        if eid not in visited:
            _walk(u, eid)

    return chains


def _chain_bend_metrics(
    chain: list[tuple[Segment, tuple[float, float], tuple[float, float]]],
) -> tuple[list[float], list[int]]:
    """Return interior bend angles (deg, 180=straight, 135=45deg chamfer) and turn signs."""
    angles: list[float] = []
    signs: list[int] = []
    for i in range(len(chain) - 1):
        _, p0, p1 = chain[i]
        _, _, p2 = chain[i + 1]
        v1x, v1y = p0[0] - p1[0], p0[1] - p1[1]
        v2x, v2y = p2[0] - p1[0], p2[1] - p1[1]
        l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
        if l1 <= EPS or l2 <= EPS:
            angles.append(180.0)
            signs.append(0)
            continue
        dot = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (l1 * l2)))
        ang = math.degrees(math.acos(dot))
        angles.append(ang)
        cross = (-v1x) * v2y - (-v1y) * v2x
        if abs(cross) > 1e-9:
            signs.append(1 if cross > 0 else -1)
        else:
            signs.append(0)
    return angles, signs


def _is_periodic_diff_meander(
    lengths: list[float],
    angles: list[float],
    signs: list[int],
) -> bool:
    """Return True if a differential-pair chain looks like a regular periodic trombone meander."""
    if len(lengths) < 5 or len(angles) < 4:
        return False
    # Regular meanders use mostly 90 deg or 135 deg bends with alternating pair turns
    nz_signs = [s for s in signs if s != 0]
    if len(nz_signs) < 4:
        return False
    sign_flips = sum(1 for i in range(len(nz_signs) - 1) if nz_signs[i] != nz_signs[i + 1])
    if sign_flips < 2:
        return False
    # Check amplitude/spacing regularity: interior odd/even step lengths should have low CV
    evens = [lengths[i] for i in range(1, len(lengths) - 1, 2)]
    odds = [lengths[i] for i in range(2, len(lengths) - 1, 2)]
    for group in (evens, odds):
        if len(group) >= 2:
            mean = sum(group) / len(group)
            if mean <= EPS:
                return False
            var = sum((x - mean) ** 2 for x in group) / len(group)
            cv = math.sqrt(var) / mean
            if cv > 0.25:
                return False
    # Bends should cluster tightly near 90 deg or 135 deg
    regular_bends = sum(
        1 for a in angles if abs(a - 90.0) <= 10.0 or abs(a - 135.0) <= 10.0
    )
    return regular_bends >= max(3, int(0.8 * len(angles)))


def check_staircase_routing(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    """Detect fragmented staircase / sawtooth / micro-jog routing chains.

    Builds unbranched same-layer, same-net track chains (breaking at pads, vias,
    and T-junctions) and flags:
      1. Consecutive short-segment staircase runs (>= staircase_min_run_len
         segments each < staircase_short_seg_mm with >= 2 bends, including
         135 deg obtuse turns ignored by bad_angle).
      2. High-density fragmented chains (>= staircase_density_min_short short
         segments, median length < staircase_density_median_mm, high bend count),
         consolidating chains bridged by 1-2 short/moderate segments.
    Excludes GND nets, RF antenna/coil nets, <=2-segment pad fanout stubs,
    and regular periodic differential-pair length-matching meanders.
    """
    findings: list[Finding] = []
    snap = config.snap_tol_mm
    short_mm = config.staircase_short_seg_mm
    short_mil = short_mm / MIL_TO_MM
    min_run = max(3, config.staircase_min_run_len)
    dens_min_short = max(4, config.staircase_density_min_short)
    dens_median_mm = config.staircase_density_median_mm

    for net, net_segs in sorted(segments_by_net.items()):
        if is_gnd_net(net):
            continue
        if RF_ANTENNA_STUB_EXEMPT_RE.search(net):
            continue
        is_critical = is_high_speed_or_rf(net, diff_net_set)
        is_diff = net in diff_net_set
        net_pads = pads_by_net.get(net, [])
        net_vias = vias_by_net.get(net, [])

        by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in net_segs:
            by_layer[s.layer].append(s)

        for layer, raw_layer_segs in sorted(by_layer.items()):
            layer_segs = _merge_collinear_segments(
                raw_layer_segs, snap, config.angle_tol_deg, config.width_tol_mm
            )
            chains = _build_unbranched_chains(layer_segs, layer, net_pads, net_vias, snap)

            for chain in chains:
                if len(chain) <= 2:
                    continue
                lengths = [s.length for s, _, _ in chain]
                angles, signs = _chain_bend_metrics(chain)
                bend_count = sum(1 for a in angles if a <= 172.0)
                short_indices = [i for i, L in enumerate(lengths) if L < short_mm]
                short_count = len(short_indices)
                sorted_lens = sorted(lengths)
                n_len = len(sorted_lens)
                median_mm = (
                    sorted_lens[n_len // 2]
                    if n_len % 2 == 1
                    else 0.5 * (sorted_lens[n_len // 2 - 1] + sorted_lens[n_len // 2])
                )

                # Mode 1: whole-chain high-density fragmented staircase
                # (catches chains like SPI_NSS with 21 short segs + 1-2 short bridges)
                chain_density_hit = (
                    short_count >= dens_min_short
                    and median_mm < dens_median_mm
                    and bend_count >= max(4, short_count - 1)
                )

                matched_ranges: list[tuple[int, int, str]] = []
                if chain_density_hit:
                    if not (is_diff and _is_periodic_diff_meander(lengths, angles, signs)):
                        matched_ranges.append((0, len(chain), "fragmented_chain"))
                else:
                    # Mode 2: contiguous sub-runs of >= min_run short segments with >= 2 bends
                    i = 0
                    while i < len(chain):
                        if lengths[i] >= short_mm:
                            i += 1
                            continue
                        j = i
                        while j < len(chain) and lengths[j] < short_mm:
                            j += 1
                        if j - i >= min_run:
                            sub_lens = lengths[i:j]
                            sub_angles = angles[i : j - 1]
                            sub_signs = signs[i : j - 1]
                            sub_bends = sum(1 for a in sub_angles if a <= 172.0)
                            if sub_bends >= 2 and not (
                                is_diff and _is_periodic_diff_meander(sub_lens, sub_angles, sub_signs)
                            ):
                                matched_ranges.append((i, j, "consecutive_micro_jog"))
                        i = j

                for start_i, end_i, kind in matched_ranges:
                    sub = chain[start_i:end_i]
                    sub_lens = lengths[start_i:end_i]
                    sub_angles = angles[start_i : end_i - 1]
                    sub_signs = signs[start_i : end_i - 1]
                    sub_short = sum(1 for L in sub_lens if L < short_mm)
                    sub_bends = sum(1 for a in sub_angles if a <= 172.0)
                    turn_135_count = sum(1 for a in sub_angles if 125.0 <= a <= 145.0)
                    nz_signs = [s for s in sub_signs if s != 0]
                    alt_turns = sum(
                        1 for k in range(len(nz_signs) - 1) if nz_signs[k] != nz_signs[k + 1]
                    )
                    total_mm = sum(sub_lens)
                    total_mil = total_mm / MIL_TO_MM
                    s_sorted = sorted(sub_lens)
                    m_len = len(s_sorted)
                    med_mm = (
                        s_sorted[m_len // 2]
                        if m_len % 2 == 1
                        else 0.5 * (s_sorted[m_len // 2 - 1] + s_sorted[m_len // 2])
                    )
                    med_mil = med_mm / MIL_TO_MM
                    sx, sy = sub[0][1]
                    ex, ey = sub[-1][2]
                    sev = "ERROR" if is_critical else "WARN"
                    findings.append(
                        Finding(
                            check="staircase_routing",
                            severity=sev,
                            net=net,
                            layer=layer,
                            message=(
                                f"Staircase/micro-jog chain ({kind}) on net {net} layer {layer}: "
                                f"{len(sub)} segments ({sub_short} < {short_mil:.0f} mil), "
                                f"total {total_mm:.2f} mm ({total_mil:.1f} mil), "
                                f"median {med_mil:.1f} mil, {sub_bends} bends "
                                f"({sx:.2f}, {sy:.2f}) -> ({ex:.2f}, {ey:.2f}) mm"
                            ),
                            coords_mm=[_round_pt(sx, sy), _round_pt(ex, ey)],
                            details={
                                "kind": kind,
                                "segment_count": len(sub),
                                "short_segment_count": sub_short,
                                "total_length_mm": round(total_mm, 3),
                                "total_length_mil": round(total_mil, 1),
                                "median_length_mm": round(med_mm, 3),
                                "median_length_mil": round(med_mil, 1),
                                "bend_count": sub_bends,
                                "turn_135_count": turn_135_count,
                                "alternating_turns": alt_turns,
                                "start_mm": _round_pt(sx, sy),
                                "end_mm": _round_pt(ex, ey),
                                "segment_ids": [seg.seg_id for seg, _, _ in sub],
                                "is_critical_net": is_critical,
                            },
                        )
                    )

    return findings


def _matching_pour_ids(
    x: float,
    y: float,
    layer: str,
    layer_pours: list[Pour],
    tol: float = 0.0,
) -> list[str]:
    """Return pour_ids of same-net pours on ``layer`` containing (x, y)."""
    matched: list[str] = []
    for pr in layer_pours:
        if _pt_in_same_net_pour(x, y, layer, [pr], tol):
            matched.append(pr.pour_id)
    return matched


def check_same_net_trace_in_pour(
    segments_by_net: dict[str, list[Segment]],
    pours: list[Pour],
    pads_by_net: dict[str, list[Pad]],
    vias_by_net: dict[str, list[Via]],
    config: CheckConfig,
) -> list[Finding]:
    """Detect redundant same-net traces routed inside a same-net copper pour on the same layer.

    Traces routed over a same-net copper pour are usually unnecessary and can override
    pour-avoided regions (foreign-net antipads/clearance moats, keepout cutouts) or
    bridge pad thermal-relief spokes.

    Exempts:
      - Boundary entry/termination taps whose length inside the pour is < ``pour_trace_min_len_mm``
        (default 0.5 mm).
      - Short pad/via fanout bridges (<= ``pour_trace_fanout_mm``, default 1.5 mm) with at
        least one terminal touching a same-net pad or via (logged as INFO under --report-info).
      - Nets matching ``pour_trace_exempt_patterns`` (--pour-trace-exempt-nets).
    """
    if not pours:
        return []

    findings: list[Finding] = []
    snap = config.snap_tol_mm
    pours_by_net_layer: dict[tuple[str, str], list[Pour]] = defaultdict(list)
    for pr in pours:
        pours_by_net_layer[(pr.net, pr.layer)].append(pr)

    # Pre-index all pads & vias for thermal-relief bridge and foreign clearance hazard checks
    all_pads_by_layer: dict[str, list[Pad]] = defaultdict(list)
    th_pads: list[Pad] = []
    for net_pads in pads_by_net.values():
        for p in net_pads:
            if p.is_through_hole:
                th_pads.append(p)
            else:
                all_pads_by_layer[p.layer].append(p)
    all_vias: list[Via] = [v for vlist in vias_by_net.values() for v in vlist]

    for (net, layer), layer_pours in sorted(pours_by_net_layer.items()):
        net_segs = [s for s in segments_by_net.get(net, []) if s.layer == layer and s.length > 1e-4]
        if not net_segs:
            continue

        if any(fnmatch.fnmatchcase(net.lower(), pat.lower()) for pat in config.pour_trace_exempt_patterns):
            if config.report_info:
                findings.append(
                    Finding(
                        check="same_net_trace_in_pour",
                        severity="INFO",
                        net=net,
                        layer=layer,
                        message=f"Exempt same-net traces inside pour on {net} layer {layer} (--pour-trace-exempt-nets)",
                        coords_mm=[],
                        details={"kind": "exempt_net_pattern", "pour_ids": [p.pour_id for p in layer_pours]},
                    )
                )
            continue

        inside_segs: list[Segment] = []
        seg_inside_len: dict[str, float] = {}
        seg_pour_ids: dict[str, set[str]] = {}

        for s in net_segs:
            n_samples = max(3, min(41, int(math.ceil(s.length / 0.25)) + 1))
            hit_count = 0
            hit_pours: set[str] = set()
            for i in range(n_samples):
                t = i / (n_samples - 1)
                px = s.sx + t * s.dx
                py = s.sy + t * s.dy
                pids = _matching_pour_ids(px, py, layer, layer_pours, tol=0.0)
                if pids:
                    hit_count += 1
                    hit_pours.update(pids)
            if hit_count == 0:
                continue
            in_len = s.length * (hit_count / n_samples)
            if in_len >= 0.05:
                inside_segs.append(s)
                seg_inside_len[s.seg_id] = in_len
                seg_pour_ids[s.seg_id] = hit_pours

        if not inside_segs:
            continue

        net_pads = pads_by_net.get(net, [])
        net_vias = vias_by_net.get(net, [])
        layer_pads = all_pads_by_layer.get(layer, []) + th_pads
        foreign_pads = [p for p in layer_pads if p.net != net]
        foreign_vias = [v for v in all_vias if v.net != net]
        same_layer_pads = [p for p in net_pads if p.is_through_hole or p.layer == layer]

        for run in _group_connected_segments(inside_segs, snap):
            total_in_len = sum(seg_inside_len[s.seg_id] for s in run)
            total_run_len = sum(s.length for s in run)
            if total_in_len < config.pour_trace_min_len_mm - EPS:
                continue

            pour_ids = sorted({pid for s in run for pid in seg_pour_ids[s.seg_id]})
            terminals = _run_terminal_endpoints(run, snap)

            # Detect specific hazards FIRST (before any short-bridge exemption):
            # bridging same-net pad thermal reliefs or cutting near foreign-net
            # pad/via clearance zones where the pour intentionally pulls back.
            bridged_pads: list[str] = []
            near_foreign: list[str] = []
            foreign_moat_margin_mm = 0.40

            for s in run:
                half_w = max(s.width, 0.10) * 0.5
                for p in same_layer_pads:
                    pr = max(p.width, p.height, 0.20) * 0.5 + half_w
                    d2, _, _, t = _pt_to_seg_dist_sq(p.x, p.y, s)
                    if d2 <= pr * pr and 0.05 < t < 0.95:
                        label = f"{p.comp}.{p.num}" if p.comp and p.num else p.pad_id
                        if label not in bridged_pads:
                            bridged_pads.append(label)
                for fp in foreign_pads:
                    edge_dist = math.sqrt(_pt_to_seg_dist_sq(fp.x, fp.y, s)[0]) - (
                        max(fp.width, fp.height, 0.20) * 0.5 + half_w
                    )
                    if edge_dist <= foreign_moat_margin_mm:
                        label = f"pad:{fp.net}" + (f"({fp.comp}.{fp.num})" if fp.comp and fp.num else "")
                        if label not in near_foreign:
                            near_foreign.append(label)
                for fv in foreign_vias:
                    edge_dist = math.sqrt(_pt_to_seg_dist_sq(fv.x, fv.y, s)[0]) - (
                        max(fv.diameter, 0.30) * 0.5 + half_w
                    )
                    if edge_dist <= foreign_moat_margin_mm:
                        label = f"via:{fv.net}({fv.via_id})"
                        if label not in near_foreign:
                            near_foreign.append(label)

            hazards: list[str] = []
            if bridged_pads:
                hazards.append("thermal_relief_bridge")
            if near_foreign:
                hazards.append("foreign_clearance_moat_intrusion")

            # Exempt short pad/via fanout bridges ONLY when:
            # 1) No thermal-relief / foreign-clearance moat hazards exist
            # 2) BOTH ends of the run are anchored to real non-pour entities (pad/via)
            #    so a one-ended dangling stub inside a pour void is never exempted.
            if not hazards and total_in_len <= config.pour_trace_fanout_mm + EPS:
                both_ends_anchored = len(terminals) >= 2 and all(
                    _pt_near_pad(tx, ty, layer, net_pads, config.snap_tol_mm + 0.15)
                    or _pt_near_any_via(tx, ty, net_vias, config.snap_tol_mm + 0.15)
                    for tx, ty in terminals
                )
                if both_ends_anchored:
                    if config.report_info:
                        findings.append(
                            Finding(
                                check="same_net_trace_in_pour",
                                severity="INFO",
                                net=net,
                                layer=layer,
                                message=(
                                    f"Short pad/via pour bridge on {net} layer {layer} "
                                    f"({total_in_len:.2f} mm inside {', '.join(pour_ids)}, exempt)"
                                ),
                                coords_mm=[_round_pt(tx, ty) for tx, ty in terminals[:2]],
                                details={
                                    "kind": "pad_via_pour_bridge",
                                    "exempt_reason": "short_pad_via_bridge",
                                    "inside_length_mm": round(total_in_len, 3),
                                    "total_run_length_mm": round(total_run_len, 3),
                                    "segment_count": len(run),
                                    "pour_ids": pour_ids,
                                    "segment_ids": [s.seg_id for s in run],
                                },
                            )
                        )
                    continue

            kind = "pour_thermal_or_clearance_override" if hazards else "redundant_same_net_trace_in_pour"
            sev = "ERROR" if config.strict_pour_traces else "WARN"
            hazard_note = ""
            if hazards:
                parts: list[str] = []
                if bridged_pads:
                    parts.append(f"may bridge thermal relief on {', '.join(bridged_pads[:3])}")
                if near_foreign:
                    parts.append(f"cuts near foreign clearance zone ({', '.join(near_foreign[:3])})")
                hazard_note = f" [{'; '.join(parts)}]"

            coords = [_round_pt(terminals[0][0], terminals[0][1])]
            if len(terminals) >= 2:
                coords.append(_round_pt(terminals[-1][0], terminals[-1][1]))

            findings.append(
                Finding(
                    check="same_net_trace_in_pour",
                    severity=sev,
                    net=net,
                    layer=layer,
                    message=(
                        f"Same-net trace routed inside same-net pour on {net} layer {layer}: "
                        f"{total_in_len:.2f} mm inside {', '.join(pour_ids)} "
                        f"({len(run)} segment{'s' if len(run) != 1 else ''}){hazard_note}"
                    ),
                    coords_mm=coords,
                    details={
                        "kind": kind,
                        "inside_length_mm": round(total_in_len, 3),
                        "total_run_length_mm": round(total_run_len, 3),
                        "segment_count": len(run),
                        "pour_ids": pour_ids,
                        "segment_ids": [s.seg_id for s in run],
                        "hazards": hazards,
                        "bridged_same_net_pads": bridged_pads,
                        "near_foreign_objects": near_foreign,
                    },
                )
            )

    return findings


_SMALL_PASSIVE_REF_RE = re.compile(r"^(?:R|C|L|FB)\d+$", re.IGNORECASE)
_SMALL_PASSIVE_PKG_RE = re.compile(r"(?:0201|0402|R0201|R0402|C0201|C0402|L0201|L0402)", re.IGNORECASE)
_NAMED_GND_DOMAIN_RE = re.compile(r"^(?:A|D|P|S|CHASSIS|EARTH)?_?GND\d*$", re.IGNORECASE)


def check_pad_entry_thermal_symmetry(
    segments_by_net: dict[str, list[Segment]],
    pads: list[Pad],
    pours: list[Pour],
    components: list[Component],
    config: CheckConfig,
) -> list[Finding]:
    """Flag severe pad-entry trace width ratio > 2.0x on 2-pin 0201/0402 passives (tombstoning risk)."""
    comp_by_ref = {c.ref: c for c in components}
    pads_by_comp: dict[str, list[Pad]] = defaultdict(list)
    for p in pads:
        if p.comp and not p.is_through_hole:
            pads_by_comp[p.comp].append(p)

    pours_by_net: dict[str, list[Pour]] = defaultdict(list)
    for pr in pours:
        pours_by_net[pr.net].append(pr)

    findings: list[Finding] = []
    for ref, cpads in sorted(pads_by_comp.items()):
        if len(cpads) != 2:
            continue
        if not _SMALL_PASSIVE_REF_RE.match(ref.strip()):
            continue
        comp = comp_by_ref.get(ref)
        pkg = comp.package if comp is not None else ""
        is_small = bool(pkg and _SMALL_PASSIVE_PKG_RE.search(pkg))
        if not is_small:
            # Fallback heuristic: both pads small and close together (0201/0402)
            p1, p2 = cpads
            cc_dist = math.hypot(p1.x - p2.x, p1.y - p2.y)
            max_pdim = max(p1.width, p1.height, p2.width, p2.height)
            if cc_dist <= 1.2 and max_pdim <= 0.85:
                is_small = True
        if not is_small:
            continue

        def _entry_width(p: Pad) -> float:
            w = 0.0
            net_segs = segments_by_net.get(p.net, [])
            for s in net_segs:
                if s.layer != p.layer or s.width <= 0:
                    continue
                if _pt_near_pad(s.sx, s.sy, p.layer, [p], 0.1) or _pt_near_pad(s.ex, s.ey, p.layer, [p], 0.1):
                    w = max(w, s.width)
            # Check direct pour without thermal relief
            for pr in pours_by_net.get(p.net, []):
                if pr.layer != p.layer:
                    continue
                if pr.connect_mode in ("spoke", "thermal_relief", "relief"):
                    continue
                if _pt_in_same_net_pour(p.x, p.y, p.layer, [pr], 0.05):
                    w = max(w, max(p.width, p.height, 1.0))
            return w

        p1, p2 = cpads
        w1 = _entry_width(p1)
        w2 = _entry_width(p2)
        if w1 <= 0 or w2 <= 0:
            continue
        ratio = max(w1, w2) / min(w1, w2)
        if ratio > 2.0 + EPS:
            findings.append(
                Finding(
                    check="pad_entry_thermal_symmetry",
                    severity="WARN",
                    net=f"{p1.net}/{p2.net}",
                    layer=p1.layer,
                    message=(
                        f"Passive {ref} ({pkg or '0201/0402'}) has asymmetric pad-entry copper width "
                        f"({w1:.3f} mm vs {w2:.3f} mm, ratio {ratio:.2f}x > 2.0x; tombstoning risk)"
                    ),
                    coords_mm=[_round_pt(0.5 * (p1.x + p2.x), 0.5 * (p1.y + p2.y))],
                    details={
                        "comp": ref,
                        "package": pkg,
                        "pad1_width_mm": round(w1, 4),
                        "pad2_width_mm": round(w2, 4),
                        "ratio": round(ratio, 3),
                    },
                )
            )
    return findings


def check_agnd_pgnd_single_point_tie(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads: list[Pad],
    pours: list[Pour],
    config: CheckConfig,
) -> list[Finding]:
    """Warn if >= 2 distinct named ground domains (e.g. AGND/PGND) have > 1 separated tie point (> 2.0 mm)."""
    all_nets = set(segments_by_net.keys()) | set(vias_by_net.keys()) | {p.net for p in pads if p.net} | {pr.net for pr in pours if pr.net}
    gnd_domains = sorted(n for n in all_nets if _NAMED_GND_DOMAIN_RE.match(n.strip()))
    if len(gnd_domains) < 2:
        return []

    tie_pts: list[tuple[float, float]] = []
    # 1. Overlapping vias between different ground domains
    for i in range(len(gnd_domains)):
        n1 = gnd_domains[i]
        vs1 = vias_by_net.get(n1, [])
        for j in range(i + 1, len(gnd_domains)):
            n2 = gnd_domains[j]
            vs2 = vias_by_net.get(n2, [])
            for v1 in vs1:
                for v2 in vs2:
                    if math.hypot(v1.x - v2.x, v1.y - v2.y) <= (v1.diameter + v2.diameter) * 0.5 + 0.05:
                        tie_pts.append((0.5 * (v1.x + v2.x), 0.5 * (v1.y + v2.y)))

    # 2. Same-layer touching/overlapping segments between different ground domains
    for i in range(len(gnd_domains)):
        n1 = gnd_domains[i]
        ss1 = segments_by_net.get(n1, [])
        for j in range(i + 1, len(gnd_domains)):
            n2 = gnd_domains[j]
            ss2 = segments_by_net.get(n2, [])
            for s1 in ss1:
                for s2 in ss2:
                    if s1.layer != s2.layer:
                        continue
                    d = _seg_to_seg_dist(s1, s2)
                    if d <= (s1.width + s2.width) * 0.5 + 0.05:
                        tie_pts.append((0.25 * (s1.sx + s1.ex + s2.sx + s2.ex), 0.25 * (s1.sy + s1.ey + s2.sy + s2.ey)))

    # 3. Overlapping pads between different ground domains
    gnd_pads = [p for p in pads if p.net in gnd_domains]
    for i in range(len(gnd_pads)):
        p1 = gnd_pads[i]
        for j in range(i + 1, len(gnd_pads)):
            p2 = gnd_pads[j]
            if p1.net == p2.net:
                continue
            if not (p1.is_through_hole or p2.is_through_hole) and p1.layer != p2.layer:
                continue
            if math.hypot(p1.x - p2.x, p1.y - p2.y) <= max(p1.width, p1.height, p2.width, p2.height) * 0.5 + 0.1:
                tie_pts.append((0.5 * (p1.x + p2.x), 0.5 * (p1.y + p2.y)))

    if len(tie_pts) < 2:
        return []

    # Cluster tie points separated by <= 2.0 mm
    clusters: list[tuple[float, float]] = []
    for tx, ty in tie_pts:
        if not any(math.hypot(tx - cx, ty - cy) <= 2.0 for cx, cy in clusters):
            clusters.append((tx, ty))

    if len(clusters) <= 1:
        return []

    return [
        Finding(
            check="agnd_pgnd_single_point_tie",
            severity="WARN",
            net="/".join(gnd_domains),
            layer="ALL",
            message=(
                f"Multiple ground-domain tie points ({len(clusters)} clusters > 2.0 mm apart) "
                f"between {', '.join(gnd_domains)} (keep single-point star tie)"
            ),
            coords_mm=[_round_pt(cx, cy) for cx, cy in clusters],
            details={
                "ground_domains": gnd_domains,
                "tie_cluster_count": len(clusters),
            },
        )
    ]


def _build_layer_graph(
    segs: list[Segment],
    snap: float,
) -> tuple[list[tuple[float, float]], list[list[tuple[int, Segment, float, float]]]]:
    """Build same-layer undirected graph clustering endpoints within `snap`.

    Each adjacency entry on node `u` is `(v, seg, dir_x, dir_y)` where `(dir_x, dir_y)`
    is the unit vector pointing FROM `u` TO `v` along `seg`.
    """
    nodes: list[tuple[float, float]] = []
    adj: list[list[tuple[int, Segment, float, float]]] = []
    buckets: dict[tuple[int, int], list[int]] = defaultdict(list)

    def get_nid(x: float, y: float) -> int:
        gx = int(round(x / snap))
        gy = int(round(y / snap))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for nid in buckets.get((gx + dx, gy + dy), ()):
                    nx, ny = nodes[nid]
                    if math.hypot(nx - x, ny - y) <= snap:
                        return nid
        nid = len(nodes)
        nodes.append((x, y))
        adj.append([])
        buckets[(gx, gy)].append(nid)
        return nid

    for s in segs:
        if s.length <= 1e-5:
            continue
        u = get_nid(s.sx, s.sy)
        v = get_nid(s.ex, s.ey)
        if u == v:
            continue
        ux = (s.ex - s.sx) / s.length
        uy = (s.ey - s.sy) / s.length
        adj[u].append((v, s, ux, uy))
        adj[v].append((u, s, -ux, -uy))

    return nodes, adj


def check_micro_jog_kink(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    """Detect small Z-shaped micro-jog / S-doglegs and 2-segment micro-angle kinks.

    Pass 1 (3-segment Z-dogleg on degree-2 vertex chains):
      s1 and s3 nearly parallel (angle_diff <= 5.0 deg, same forward direction),
      len(s2) <= max(0.60, 3.0 * width), and lateral offset
      d_perp = len(s2) * sin(angle(s1, s2)) in (0.02 mm, 0.45 mm].

    Pass 2 (2-segment micro-angle kink):
      a short segment (len < 0.35 mm) meets a neighbor at a degree-2 vertex with
      small deflection (2.0 deg < deflection < 25.0 deg), excluding internal
      pad-center alignment segments fully inside a single same-net pad bbox.
    """
    findings: list[Finding] = []
    snap = config.snap_tol_mm
    net_classes = _manifest_net_classes(config)

    for net, raw_segs in sorted(segments_by_net.items()):
        if is_gnd_net(net, net_classes.get("gnd")):
            continue
        is_critical = is_high_speed_or_rf(net, diff_net_set)
        sev = "ERROR" if is_critical else "WARN"
        net_pads = pads_by_net.get(net, [])

        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in raw_segs:
            if s.length > 1e-5:
                segs_by_layer[s.layer].append(s)

        for layer, raw_layer_segs in sorted(segs_by_layer.items()):
            split_segs = _split_t_junctions(raw_layer_segs, snap)
            nodes, adj = _build_layer_graph(split_segs, snap)

            # Pass 1: 3-segment Z-shaped micro-jog / S-dogleg (s1, s2, s3)
            seen_mid_sids: set[str] = set()
            flagged_mid_sids: set[str] = set()
            for u, u_inc in enumerate(adj):
                if len(u_inc) != 2:
                    continue
                for v, s2, d2x, d2y in u_inc:
                    if s2.seg_id in seen_mid_sids:
                        continue
                    v_inc = adj[v]
                    if len(v_inc) != 2:
                        continue
                    seen_mid_sids.add(s2.seg_id)

                    other_u = [item for item in u_inc if item[1].seg_id != s2.seg_id]
                    other_v = [item for item in v_inc if item[1].seg_id != s2.seg_id]
                    if not other_u or not other_v:
                        continue
                    _, s1, o1x, o1y = other_u[0]
                    _, s3, o3x, o3y = other_v[0]
                    if s1.seg_id == s3.seg_id:
                        continue

                    # Forward direction along chain: -> u -> s2 -> v ->
                    d1x, d1y = -o1x, -o1y
                    d3x, d3y = o3x, o3y
                    # Require same forward direction (Z-dogleg, not U-turn / meander)
                    if d1x * d3x + d1y * d3y <= 0.0:
                        continue

                    ang_diff_13 = _angle_diff_mod180(
                        _seg_dir_mod180(s1), _seg_dir_mod180(s3)
                    )
                    if ang_diff_13 > 5.0 + EPS:
                        continue

                    w = s2.width if s2.width > 0 else max(s1.width, s3.width, 0.15)
                    max_mid_len = max(0.60, 3.0 * w)
                    if s2.length > max_mid_len + EPS:
                        continue

                    sin_12 = abs(d1x * d2y - d1y * d2x)
                    d_perp = s2.length * sin_12
                    if not (0.02 < d_perp <= 0.45 + EPS):
                        continue

                    if _seg_inside_pad_rect(s2, layer, net_pads, margin=0.03):
                        continue

                    flagged_mid_sids.add(s2.seg_id)
                    ux, uy = nodes[u]
                    vx, vy = nodes[v]
                    findings.append(
                        Finding(
                            check="micro_jog_kink",
                            severity=sev,
                            net=net,
                            layer=layer,
                            message=(
                                f"micro_jog_kink (Z-dogleg, mid={s2.length:.3f} mm, "
                                f"offset={d_perp:.3f} mm, parallel_diff={ang_diff_13:.1f} deg) "
                                f"on net {net} layer {layer} at ({ux:.2f}, {uy:.2f}) mm"
                            ),
                            coords_mm=[_round_pt(ux, uy), _round_pt(vx, vy)],
                            details={
                                "kind": "z_micro_jog",
                                "middle_length_mm": round(s2.length, 4),
                                "lateral_offset_mm": round(d_perp, 4),
                                "parallel_diff_deg": round(ang_diff_13, 2),
                                "max_middle_length_mm": round(max_mid_len, 4),
                                "is_critical_net": is_critical,
                                "segment_ids": [s1.seg_id, s2.seg_id, s3.seg_id],
                            },
                        )
                    )

            # Pass 2: 2-segment micro-angle kink (short segment < 0.35 mm, 2..25 deg deflection)
            for nid, inc in enumerate(adj):
                if len(inc) != 2:
                    continue
                (_, s1, o1x, o1y), (_, s2, o2x, o2y) = inc
                if s1.seg_id == s2.seg_id:
                    continue
                if s1.seg_id in flagged_mid_sids or s2.seg_id in flagged_mid_sids:
                    continue
                short_seg = s1 if s1.length <= s2.length else s2
                if short_seg.length >= 0.35:
                    continue
                dot = max(-1.0, min(1.0, o1x * o2x + o1y * o2y))
                interior_angle = math.degrees(math.acos(dot))
                deflection = 180.0 - interior_angle
                if not (2.0 < deflection < 25.0):
                    continue
                # Exclude internal pad-center alignment segments fully inside the pad bbox
                if _seg_inside_pad_rect(short_seg, layer, net_pads, margin=0.03):
                    continue
                nx, ny = nodes[nid]
                findings.append(
                    Finding(
                        check="micro_jog_kink",
                        severity=sev,
                        net=net,
                        layer=layer,
                        message=(
                            f"micro_jog_kink (micro_angle_kink, deflection={deflection:.1f} deg, "
                            f"short={short_seg.length:.3f} mm) on net {net} layer {layer} "
                            f"at ({nx:.2f}, {ny:.2f}) mm"
                        ),
                        coords_mm=[_round_pt(nx, ny)],
                        details={
                            "kind": "micro_angle_kink",
                            "deflection_deg": round(deflection, 2),
                            "interior_angle_deg": round(interior_angle, 2),
                            "short_length_mm": round(short_seg.length, 4),
                            "is_critical_net": is_critical,
                            "segment_ids": [s1.seg_id, s2.seg_id],
                        },
                    )
                )

    return findings


def check_highspeed_90deg_bend(
    segments_by_net: dict[str, list[Segment]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    """Detect unchamfered 90-deg bends ([85, 95] deg) at degree-2 vertices on HS/diff-pair nets."""
    findings: list[Finding] = []
    snap = config.snap_tol_mm
    net_classes = _manifest_net_classes(config)

    for net, raw_segs in sorted(segments_by_net.items()):
        if is_gnd_net(net, net_classes.get("gnd")):
            continue
        if not is_high_speed_or_rf(net, diff_net_set):
            continue
        net_pads = pads_by_net.get(net, [])

        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in raw_segs:
            if s.length > 1e-5:
                segs_by_layer[s.layer].append(s)

        for layer, raw_layer_segs in sorted(segs_by_layer.items()):
            split_segs = _split_t_junctions(raw_layer_segs, snap)
            nodes, adj = _build_layer_graph(split_segs, snap)
            for nid, inc in enumerate(adj):
                if len(inc) != 2:
                    continue
                (_, s1, o1x, o1y), (_, s2, o2x, o2y) = inc
                if s1.seg_id == s2.seg_id:
                    continue
                nx, ny = nodes[nid]
                in_pad = False
                for p in net_pads:
                    if not p.is_through_hole and p.layer != layer:
                        continue
                    lx, ly = _pad_local_coords(nx, ny, p)
                    if abs(lx) <= p.width * 0.5 + 0.03 and abs(ly) <= p.height * 0.5 + 0.03:
                        in_pad = True
                        break
                if in_pad:
                    continue
                dot = max(-1.0, min(1.0, o1x * o2x + o1y * o2y))
                angle = math.degrees(math.acos(dot))
                if 85.0 <= angle <= 95.0:
                    findings.append(
                        Finding(
                            check="highspeed_90deg_bend",
                            severity="ERROR",
                            net=net,
                            layer=layer,
                            message=(
                                f"Unchamfered {angle:.1f} deg bend on high-speed/diff-pair net "
                                f"{net} layer {layer} at ({nx:.2f}, {ny:.2f}) mm"
                            ),
                            coords_mm=[_round_pt(nx, ny)],
                            details={
                                "angle_deg": round(angle, 2),
                                "is_diff_pair": net in diff_net_set,
                                "segment_ids": [s1.seg_id, s2.seg_id],
                            },
                        )
                    )

    return findings
