"""Inter-net crosstalk spacing (3W/5W), via stub length, and differential-pair local skew checks."""

from __future__ import annotations

from collections import defaultdict
import math
from typing import Any, Callable, Dict, List, Optional, Sequence, Set, Tuple

from _pcb_common import point_to_segment_dist as _common_point_to_segment_dist

from .models import (
    MM_PER_MIL,
    NetSpeedTier,
    SEVERITY_RANK,
    SPEED_OF_LIGHT_MM_GHZ,
    STRICT_SKEW_RE,
    _P2BoardData,
    _P2DiffPair,
    _P2Finding,
    _P2Pad,
    _P2SIConfig,
    _P2SIReport,
    _P2TrackSegment,
    _P2Via,
    _diff_pair_map,
    _is_clock_or_periodic_net,
    _is_hs_or_rf_or_clock_net,
    _is_power_or_gnd_net,
    classify_net_speed_tier,
)


def _point_near_same_net_pad(
    x: float,
    y: float,
    layer: str,
    net: str,
    pads_by_net_layer: Dict[Tuple[str, str], List[Tuple[float, float]]],
    pads_by_net_all: Dict[str, List[Tuple[float, float]]],
    radius_mm: float,
) -> bool:
    r2 = radius_mm * radius_mm
    for px, py in pads_by_net_layer.get((net, layer), ()):
        if (x - px) ** 2 + (y - py) ** 2 <= r2:
            return True
    for px, py in pads_by_net_all.get(net, ()):
        if (x - px) ** 2 + (y - py) ** 2 <= r2:
            return True
    return False


def _segment_pair_overlap(
    s1: _P2TrackSegment,
    s2: _P2TrackSegment,
    angle_tol_deg: float,
) -> Optional[Tuple[float, float, Tuple[float, float]]]:
    """Return (L_par, d_cc, overlap_midpoint) if near-parallel and overlapping."""
    dx1, dy1 = s1.x2 - s1.x1, s1.y2 - s1.y1
    dx2, dy2 = s2.x2 - s2.x1, s2.y2 - s2.y1
    l1 = math.hypot(dx1, dy1)
    l2 = math.hypot(dx2, dy2)
    if l1 <= 1e-9 or l2 <= 1e-9:
        return None

    ux1, uy1 = dx1 / l1, dy1 / l1
    ux2, uy2 = dx2 / l2, dy2 / l2
    cos_a = max(0.0, min(1.0, abs(ux1 * ux2 + uy1 * uy2)))
    angle_deg = math.degrees(math.acos(cos_a))
    if angle_deg > angle_tol_deg:
        return None

    # Project s2 endpoints onto s1's local frame (origin at s1 start)
    rx1, ry1 = s2.x1 - s1.x1, s2.y1 - s1.y1
    rx2, ry2 = s2.x2 - s1.x1, s2.y2 - s1.y1
    t2a = rx1 * ux1 + ry1 * uy1
    t2b = rx2 * ux1 + ry2 * uy1
    n2a = -rx1 * uy1 + ry1 * ux1
    n2b = -rx2 * uy1 + ry2 * ux1

    t_lo = max(0.0, min(t2a, t2b))
    t_hi = min(l1, max(t2a, t2b))
    l_par = t_hi - t_lo
    if l_par <= 0.0:
        return None

    t_mid = 0.5 * (t_lo + t_hi)
    # Interpolate s2's signed perpendicular offset at t_mid
    dt = t2b - t2a
    if abs(dt) > 1e-9:
        frac = (t_mid - t2a) / dt
        frac = max(0.0, min(1.0, frac))
        n_mid = n2a + frac * (n2b - n2a)
    else:
        n_mid = 0.5 * (n2a + n2b)

    d_cc = abs(n_mid)
    mx1 = s1.x1 + t_mid * ux1
    my1 = s1.y1 + t_mid * uy1
    mx2 = mx1 - n_mid * uy1
    my2 = my1 + n_mid * ux1
    midpoint = (0.5 * (mx1 + mx2), 0.5 * (my1 + my2))
    return l_par, d_cc, midpoint


def inter_net_crosstalk_spacing(
    board: _P2BoardData,
    config: Optional[_P2SIConfig] = None,
) -> List[_P2Finding]:
    """Check same-layer parallel inter-net trace clearance (TI SLLA414 §4.1, 3W/5W)."""
    cfg = config or _P2SIConfig()
    dp_map = _diff_pair_map(board)

    # Index pads for fast fanout exclusion
    pads_by_net_layer: Dict[Tuple[str, str], List[Tuple[float, float]]] = defaultdict(list)
    pads_by_net_all: Dict[str, List[Tuple[float, float]]] = defaultdict(list)
    for p in board.pads:
        if p.layers or p.layer.upper() in ("ALL", "MULTI", "*"):
            if p.layers:
                for ly in p.layers:
                    if ly.upper() in ("ALL", "*"):
                        pads_by_net_all[p.net].append((p.x, p.y))
                    else:
                        pads_by_net_layer[(p.net, ly)].append((p.x, p.y))
            else:
                pads_by_net_all[p.net].append((p.x, p.y))
        else:
            pads_by_net_layer[(p.net, p.layer)].append((p.x, p.y))

    # Group eligible signal segments by layer
    segs_by_layer: Dict[str, List[_P2TrackSegment]] = defaultdict(list)
    for seg in board.tracks:
        if seg.length_mm <= 1e-6:
            continue
        if _is_power_or_gnd_net(seg.net, board):
            continue
        segs_by_layer[seg.layer].append(seg)

    findings: List[_P2Finding] = []
    cell = max(0.5, cfg.grid_cell_mm)

    for layer in sorted(segs_by_layer.keys()):
        segs = segs_by_layer[layer]
        if len(segs) < 2:
            continue

        # Determine conservative search expansion margin for spatial grid
        max_w = max(s.width_mm for s in segs)
        margin = max(
            cfg.diff_vs_clock_min_mm,
            cfg.diff_vs_other_min_mm,
            cfg.diff_vs_clock_w_mult * max_w,
            cfg.se_hs_3w_mult * max_w,
        ) + max_w

        grid: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        for idx, s in enumerate(segs):
            gx_min = int(math.floor((min(s.x1, s.x2) - margin) / cell))
            gx_max = int(math.floor((max(s.x1, s.x2) + margin) / cell))
            gy_min = int(math.floor((min(s.y1, s.y2) - margin) / cell))
            gy_max = int(math.floor((max(s.y1, s.y2) + margin) / cell))
            for gx in range(gx_min, gx_max + 1):
                for gy in range(gy_min, gy_max + 1):
                    grid[(gx, gy)].append(idx)

        seen_pairs: Set[Tuple[int, int]] = set()
        # Accumulate violating parallel overlaps per (net_pair, rule_name) so
        # chained short collinear segments cannot bypass min_parallel_len_mm.
        # Entry: list of (t_lo, t_hi, ux, uy, origin_x, origin_y, gap, req_gap, d_cc, w_max, severity, mid)
        accum: Dict[Tuple[Tuple[str, str], str], List[Tuple[float, float, float, float, float, float, float, float, float, float, str, Tuple[float, float]]]] = defaultdict(list)

        for bucket in grid.values():
            n_b = len(bucket)
            if n_b < 2:
                continue
            for bi in range(n_b):
                i = bucket[bi]
                s1 = segs[i]
                for bj in range(bi + 1, n_b):
                    j = bucket[bj]
                    pair_key = (i, j) if i < j else (j, i)
                    if pair_key in seen_pairs:
                        continue
                    seen_pairs.add(pair_key)

                    s2 = segs[j]
                    if s1.net == s2.net:
                        continue

                    # Skip P/N of the same differential pair
                    dp1 = dp_map.get(s1.net)
                    dp2 = dp_map.get(s2.net)
                    if dp1 is not None and dp1 == dp2:
                        continue

                    overlap = _segment_pair_overlap(s1, s2, cfg.parallel_angle_deg)
                    if overlap is None:
                        continue
                    l_par, d_cc, mid = overlap
                    if l_par <= 1e-6:
                        continue

                    # _P2Pad-fanout exclusion zone around same-net pads
                    if cfg.pad_fanout_excl_mm > 0.0:
                        if _point_near_same_net_pad(
                            mid[0], mid[1], layer, s1.net,
                            pads_by_net_layer, pads_by_net_all, cfg.pad_fanout_excl_mm,
                        ) or _point_near_same_net_pad(
                            mid[0], mid[1], layer, s2.net,
                            pads_by_net_layer, pads_by_net_all, cfg.pad_fanout_excl_mm,
                        ):
                            continue

                    w_max = max(s1.width_mm, s2.width_mm)
                    gap = d_cc - 0.5 * (s1.width_mm + s2.width_mm)

                    is_dp1 = dp1 is not None
                    is_dp2 = dp2 is not None
                    is_clk1 = _is_clock_or_periodic_net(s1.net, board)
                    is_clk2 = _is_clock_or_periodic_net(s2.net, board)
                    is_hs1 = _is_hs_or_rf_or_clock_net(s1.net, board, dp_map)
                    is_hs2 = _is_hs_or_rf_or_clock_net(s2.net, board, dp_map)

                    severity: Optional[str] = None
                    rule_name = ""
                    req_gap = 0.0

                    if (is_dp1 and is_clk2) or (is_dp2 and is_clk1):
                        rule_name = "diff_vs_clock_5W_50mil"
                        req_gap = max(cfg.diff_vs_clock_w_mult * w_max, cfg.diff_vs_clock_min_mm)
                        if gap < req_gap:
                            severity = "ERROR" if gap < cfg.diff_vs_clock_error_mm else "WARN"
                    elif is_dp1 or is_dp2:
                        rule_name = "diff_vs_signal_5W_30mil"
                        req_gap = max(cfg.diff_vs_other_w_mult * w_max, cfg.diff_vs_other_min_mm)
                        if gap < req_gap:
                            severity = "ERROR" if gap < cfg.diff_vs_other_error_w_mult * w_max else "WARN"
                    elif is_hs1 or is_hs2:
                        rule_name = "se_hs_3W"
                        req_gap = (cfg.se_hs_3w_mult - 1.0) * w_max  # d_cc >= 3W => gap >= 2W
                        if gap < req_gap:
                            severity = "WARN"

                    if severity is None:
                        continue

                    nets_sorted = tuple(sorted((s1.net, s2.net)))
                    # Canonicalize direction of s1 into half-plane for interval merging
                    dx1, dy1 = s1.x2 - s1.x1, s1.y2 - s1.y1
                    l1 = math.hypot(dx1, dy1)
                    ux, uy = dx1 / l1, dy1 / l1
                    if ux < -1e-9 or (abs(ux) <= 1e-9 and uy < 0.0):
                        ux, uy = -ux, -uy
                    t_mid = mid[0] * ux + mid[1] * uy
                    accum[(nets_sorted, rule_name)].append(
                        (
                            t_mid - 0.5 * l_par,
                            t_mid + 0.5 * l_par,
                            ux,
                            uy,
                            mid[0],
                            mid[1],
                            gap,
                            req_gap,
                            d_cc,
                            w_max,
                            severity,
                            mid,
                        )
                    )

        for (nets_sorted, rule_name), entries in sorted(accum.items()):
            # Cluster entries with compatible direction (within angle_tol_deg) and
            # merge overlapping/contiguous 1D intervals along their run axis.
            used = [False] * len(entries)
            for idx_e, seed in enumerate(entries):
                if used[idx_e]:
                    continue
                used[idx_e] = True
                ux0, uy0 = seed[2], seed[3]
                cluster = [seed]
                for idx_f in range(idx_e + 1, len(entries)):
                    if used[idx_f]:
                        continue
                    cand = entries[idx_f]
                    cos_a = max(0.0, min(1.0, abs(ux0 * cand[2] + uy0 * cand[3])))
                    if math.degrees(math.acos(cos_a)) <= cfg.parallel_angle_deg:
                        used[idx_f] = True
                        cluster.append(cand)

                # Merge 1D intervals along (ux0, uy0)
                intervals: List[Tuple[float, float]] = []
                for e in cluster:
                    half = 0.5 * (e[1] - e[0])
                    t_c = e[4] * ux0 + e[5] * uy0
                    intervals.append((t_c - half, t_c + half))
                intervals.sort()
                merged_len = 0.0
                cur_lo, cur_hi = intervals[0]
                for lo, hi in intervals[1:]:
                    if lo <= cur_hi + 0.05:
                        cur_hi = max(cur_hi, hi)
                    else:
                        merged_len += cur_hi - cur_lo
                        cur_lo, cur_hi = lo, hi
                merged_len += cur_hi - cur_lo

                if merged_len < cfg.min_parallel_len_mm:
                    continue

                # Pick worst (smallest gap, highest severity) entry for reporting
                worst = min(cluster, key=lambda e: (SEVERITY_RANK.get(e[10], 9), e[6]))
                gap, req_gap, d_cc, w_max, severity, mid = (
                    worst[6], worst[7], worst[8], worst[9], worst[10], worst[11]
                )
                findings.append(
                    _P2Finding(
                        check="inter_net_crosstalk_spacing",
                        severity=severity,
                        message=(
                            f"{nets_sorted[0]} vs {nets_sorted[1]} on {layer}: "
                            f"gap {gap:.3f} mm < {req_gap:.3f} mm ({rule_name}) "
                            f"over {merged_len:.2f} mm parallel run"
                        ),
                        nets=nets_sorted,
                        layer=layer,
                        coord_mm=mid,
                        metrics={
                            "rule": rule_name,
                            "gap_mm": round(gap, 4),
                            "required_gap_mm": round(req_gap, 4),
                            "center_to_center_mm": round(d_cc, 4),
                            "parallel_len_mm": round(merged_len, 4),
                            "segment_pair_count": len(cluster),
                            "w_max_mm": round(w_max, 4),
                        },
                        recommendation=(
                            f"Increase edge-to-edge clearance between {nets_sorted[0]} and "
                            f"{nets_sorted[1]} to >= {req_gap:.3f} mm or reduce parallel overlap "
                            f"below {cfg.min_parallel_len_mm:.1f} mm."
                        ),
                    )
                )

    findings.sort(
        key=lambda f: (
            SEVERITY_RANK.get(f.severity, 9),
            f.layer,
            f.nets,
            f.metrics.get("gap_mm", 0.0),
            f.coord_mm or (0.0, 0.0),
        )
    )
    return findings


def _resolve_stackup_z(
    stackup: Sequence[_P2StackupLayer],
    default_er_eff: float,
) -> Tuple[Dict[str, float], float, float, float]:
    """Return (layer_z_mm, z_top, z_bottom, er_eff) or empty dict if insufficient data."""
    if not stackup:
        return {}, 0.0, 0.0, default_er_eff

    er_values = [ly.er for ly in stackup if ly.er is not None and ly.er > 0]
    er_eff = sum(er_values) / len(er_values) if er_values else default_er_eff

    has_explicit_z = any(ly.z_mm is not None for ly in stackup)
    layer_z: Dict[str, float] = {}

    if has_explicit_z:
        for ly in stackup:
            if ly.z_mm is not None and ly.layer_type.lower() in ("copper", "signal", "plane", ""):
                layer_z[ly.name] = float(ly.z_mm)
    else:
        has_thickness = any(
            (ly.thickness_mm > 0.0 or ly.dielectric_below_mm > 0.0) for ly in stackup
        )
        if not has_thickness:
            return {}, 0.0, 0.0, er_eff
        z_cur = 0.0
        for ly in stackup:
            lt = ly.layer_type.lower()
            if lt in ("copper", "signal", "plane", ""):
                layer_z[ly.name] = z_cur + 0.5 * ly.thickness_mm
                z_cur += ly.thickness_mm + ly.dielectric_below_mm
            else:
                z_cur += ly.thickness_mm + ly.dielectric_below_mm

    if len(layer_z) < 2:
        return {}, 0.0, 0.0, er_eff

    z_vals = list(layer_z.values())
    return layer_z, min(z_vals), max(z_vals), er_eff


def _is_through_via(via: _P2Via, top_layer: str, bottom_layer: str) -> bool:
    span = via.layer_span.strip().lower()
    if span == "through":
        return True
    if via.start_layer and via.end_layer:
        ends = {via.start_layer, via.end_layer}
        if ends == {top_layer, bottom_layer}:
            return True
    return False


def _point_to_segment_dist(
    px: float, py: float, x1: float, y1: float, x2: float, y2: float
) -> float:
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def via_stub_length(
    board: _P2BoardData,
    config: Optional[_P2SIConfig] = None,
) -> List[_P2Finding]:
    """Check through-hole via unused stub length and quarter-wave resonance."""
    cfg = config or _P2SIConfig()
    layer_z, z_top, z_bottom, er_eff = _resolve_stackup_z(board.stackup, cfg.default_er_eff)

    if not layer_z:
        if cfg.report_info:
            return [
                _P2Finding(
                    check="via_stub_length",
                    severity="INFO",
                    message="Skipped via_stub_length: no stackup Z-height or thickness data provided.",
                    recommendation="Provide stackup layers with z_mm or thickness_mm/dielectric_below_mm.",
                )
            ]
        return []

    sorted_layers = sorted(layer_z.items(), key=lambda kv: kv[1])
    top_layer = sorted_layers[0][0]
    bottom_layer = sorted_layers[-1][0]

    dp_map = _diff_pair_map(board)

    tracks_by_net: Dict[str, List[_P2TrackSegment]] = defaultdict(list)
    for t in board.tracks:
        if t.layer in layer_z:
            tracks_by_net[t.net].append(t)

    pads_by_net: Dict[str, List[_P2Pad]] = defaultdict(list)
    for p in board.pads:
        pads_by_net[p.net].append(p)

    findings: List[_P2Finding] = []
    for via in board.vias:
        if not _is_hs_or_rf_or_clock_net(via.net, board, dp_map):
            continue
        if _is_power_or_gnd_net(via.net, board):
            continue
        if not _is_through_via(via, top_layer, bottom_layer):
            continue

        connect_r = 0.5 * max(via.diameter_mm, via.drill_mm) + cfg.via_connect_tol_mm
        connected: Set[str] = set()

        for t in tracks_by_net.get(via.net, ()):
            d = _point_to_segment_dist(via.x, via.y, t.x1, t.y1, t.x2, t.y2)
            if d <= connect_r + 0.5 * t.width_mm:
                connected.add(t.layer)

        for p in pads_by_net.get(via.net, ()):
            if math.hypot(via.x - p.x, via.y - p.y) <= connect_r:
                for ly in layer_z:
                    if p.on_layer(ly):
                        connected.add(ly)

        if not connected:
            continue

        is_single_layer_via = len(connected) == 1
        z_min = min(layer_z[ly] for ly in connected)
        z_max = max(layer_z[ly] for ly in connected)
        stub_top = max(0.0, z_min - z_top)
        stub_bottom = max(0.0, z_bottom - z_max)
        raw_stub_mm = max(stub_top, stub_bottom)
        backdrill_mm = via.backdrill_depth_mm if (via.backdrill_depth_mm is not None and via.backdrill_depth_mm > 0) else 0.0
        stub_len_mm = max(0.0, raw_stub_mm - backdrill_mm)

        if stub_len_mm <= cfg.stub_warn_mm:
            continue

        stub_len_mil = stub_len_mm / MM_PER_MIL
        f_res_ghz = SPEED_OF_LIGHT_MM_GHZ / (4.0 * stub_len_mm * math.sqrt(er_eff))
        severity = "ERROR" if stub_len_mm > cfg.stub_error_mm else "WARN"
        stub_side = "top" if stub_top >= stub_bottom else "bottom"

        # Check quarter-wave resonance against Nyquist if data_rate_gbps is available on matching diff pair
        data_rate_gbps: Optional[float] = None
        for dp in board.diff_pairs:
            if via.net in (dp.pos_net, dp.neg_net) and dp.data_rate_gbps is not None:
                data_rate_gbps = dp.data_rate_gbps
                break
        nyquist_ghz: Optional[float] = None
        resonance_margin_ghz: Optional[float] = None
        if data_rate_gbps is not None and data_rate_gbps > 0:
            nyquist_ghz = data_rate_gbps * 0.5
            resonance_margin_ghz = f_res_ghz - nyquist_ghz
            if f_res_ghz <= nyquist_ghz:
                severity = "ERROR"

        bd_note = f", backdrilled {backdrill_mm:.3f} mm" if backdrill_mm > 0 else ""
        nyq_note = (
            f" vs Nyquist {nyquist_ghz:.2f} GHz"
            if nyquist_ghz is not None
            else ""
        )
        metrics: Dict[str, Any] = {
            "stub_len_mm": round(stub_len_mm, 4),
            "stub_len_mil": round(stub_len_mil, 2),
            "raw_stub_mm": round(raw_stub_mm, 4),
            "backdrill_depth_mm": round(backdrill_mm, 4) if backdrill_mm > 0 else None,
            "f_res_ghz": round(f_res_ghz, 3),
            "er_eff": round(er_eff, 3),
            "connected_layers": sorted(connected),
            "stub_side": stub_side,
            "single_layer_via": is_single_layer_via,
        }
        if nyquist_ghz is not None:
            metrics["data_rate_gbps"] = round(data_rate_gbps, 3)  # type: ignore[arg-type]
            metrics["nyquist_ghz"] = round(nyquist_ghz, 3)
            metrics["resonance_margin_ghz"] = round(resonance_margin_ghz, 3)  # type: ignore[arg-type]

        findings.append(
            _P2Finding(
                check="via_stub_length",
                severity=severity,
                message=(
                    f"_P2Via on {via.net} at ({via.x:.2f}, {via.y:.2f}) has "
                    f"{stub_len_mm:.3f} mm ({stub_len_mil:.1f} mil) {stub_side} stub{bd_note} "
                    f"(f_res ~ {f_res_ghz:.2f} GHz{nyq_note}, connected {sorted(connected)})"
                    + (" [single-layer via]" if is_single_layer_via else "")
                ),
                nets=(via.net,),
                layer=f"{top_layer}-{bottom_layer}",
                coord_mm=(via.x, via.y),
                metrics=metrics,
                recommendation=(
                    "Recommend back-drilling, switching to a blind/buried via, or "
                    "routing to an outer layer to keep stub <= 0.381 mm (15 mil)."
                ),
            )
        )

    findings.sort(
        key=lambda f: (
            SEVERITY_RANK.get(f.severity, 9),
            -f.metrics.get("stub_len_mm", 0.0),
            f.nets,
            f.coord_mm or (0.0, 0.0),
        )
    )
    return findings


def _reconstruct_ordered_path(
    tracks: Sequence[_P2TrackSegment],
    vias: Sequence[_P2Via],
    snap_mm: float,
) -> Tuple[List[Tuple[float, float]], List[float]]:
    """Reconstruct an ordered 2D polyline (vertices, cumulative_lengths) for one net."""
    if not tracks:
        return [], []

    # Snap endpoint coordinates into nodes
    nodes: List[Tuple[float, float]] = []

    def get_node(x: float, y: float) -> int:
        for idx, (nx, ny) in enumerate(nodes):
            if math.hypot(x - nx, y - ny) <= snap_mm:
                return idx
        nodes.append((x, y))
        return len(nodes) - 1

    adj: Dict[int, List[Tuple[int, float]]] = defaultdict(list)
    for t in tracks:
        if t.length_mm <= 1e-6:
            continue
        u = get_node(t.x1, t.y1)
        v = get_node(t.x2, t.y2)
        if u == v:
            continue
        adj[u].append((v, t.length_mm))
        adj[v].append((u, t.length_mm))

    # Connect nearby nodes that share a via on this net (e.g. layer transitions)
    for via in vias:
        near = [
            idx
            for idx, (nx, ny) in enumerate(nodes)
            if math.hypot(via.x - nx, via.y - ny) <= max(snap_mm, 0.5 * via.diameter_mm)
        ]
        for a_i in range(len(near)):
            for b_i in range(a_i + 1, len(near)):
                u, v = near[a_i], near[b_i]
                if not any(nb == v for nb, _ in adj[u]):
                    adj[u].append((v, 0.0))
                    adj[v].append((u, 0.0))

    if not adj:
        return [], []

    # Pick degree-1 endpoints as candidate starts; fall back to sorted nodes
    endpoints = sorted(
        [n for n, nbs in adj.items() if len(nbs) == 1],
        key=lambda n: (nodes[n][0], nodes[n][1]),
    )
    if not endpoints:
        endpoints = sorted(adj.keys(), key=lambda n: (nodes[n][0], nodes[n][1]))

    # Walk from each candidate endpoint to find the longest simple path
    best_path: List[int] = []
    best_len = -1.0

    def walk_longest(start: int) -> Tuple[List[int], float]:
        # Fast greedy walk with preference for unvisited longest continuation
        path = [start]
        visited = {start}
        total = 0.0
        cur = start
        while True:
            cands = [(nb, w) for nb, w in adj[cur] if nb not in visited]
            if not cands:
                break
            # Prefer continuing straight along the longest branch if branching
            cands.sort(key=lambda item: (-item[1], nodes[item[0]][0], nodes[item[0]][1]))
            nxt, w = cands[0]
            visited.add(nxt)
            path.append(nxt)
            total += w
            cur = nxt
        return path, total

    for ep in endpoints[:8]:  # bounded for performance on heavily branched nets
        p, length = walk_longest(ep)
        if length > best_len:
            best_len = length
            best_path = p

    if len(best_path) < 2:
        return [], []

    verts = [nodes[i] for i in best_path]
    cum_lens = [0.0]
    for i in range(1, len(verts)):
        d = math.hypot(verts[i][0] - verts[i - 1][0], verts[i][1] - verts[i - 1][1])
        cum_lens.append(cum_lens[-1] + d)
    return verts, cum_lens


def _sample_polyline(
    verts: Sequence[Tuple[float, float]],
    cum_lens: Sequence[float],
    step_mm: float,
) -> List[Tuple[float, float, float]]:
    """Return list of (x, y, cum_len) sampled along polyline every step_mm."""
    total = cum_lens[-1]
    if total <= 1e-6:
        return [(verts[0][0], verts[0][1], 0.0)]

    samples: List[Tuple[float, float, float]] = []
    s = 0.0
    seg_idx = 0
    while s <= total:
        while seg_idx < len(cum_lens) - 2 and cum_lens[seg_idx + 1] < s:
            seg_idx += 1
        s0, s1 = cum_lens[seg_idx], cum_lens[seg_idx + 1]
        ds = s1 - s0
        frac = (s - s0) / ds if ds > 1e-9 else 0.0
        x = verts[seg_idx][0] + frac * (verts[seg_idx + 1][0] - verts[seg_idx][0])
        y = verts[seg_idx][1] + frac * (verts[seg_idx + 1][1] - verts[seg_idx][1])
        samples.append((x, y, s))
        s += step_mm

    if samples[-1][2] < total - 1e-6:
        samples.append((verts[-1][0], verts[-1][1], total))
    return samples


def _project_point_to_polyline_cumlen(
    px: float,
    py: float,
    verts: Sequence[Tuple[float, float]],
    cum_lens: Sequence[float],
    min_s: float = 0.0,
) -> float:
    """Return cumulative arc length >= min_s at the closest point on the polyline to (px, py)."""
    best_d2 = float("inf")
    best_s = max(0.0, min_s)
    for i in range(len(verts) - 1):
        s0, s1 = cum_lens[i], cum_lens[i + 1]
        if s1 < min_s - 1e-9:
            continue
        x1, y1 = verts[i]
        x2, y2 = verts[i + 1]
        dx, dy = x2 - x1, y2 - y1
        l2 = dx * dx + dy * dy
        ds = s1 - s0
        t_min = 0.0
        if s0 < min_s and ds > 1e-9:
            t_min = max(0.0, min(1.0, (min_s - s0) / ds))
        if l2 <= 1e-12:
            t = t_min
        else:
            t = max(t_min, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
        cx = x1 + t * dx
        cy = y1 + t * dy
        d2 = (px - cx) ** 2 + (py - cy) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_s = s0 + t * ds
    return best_s


def _local_skew_threshold_mm(dp: _P2DiffPair, config: _P2SIConfig) -> float:
    if config.local_skew_max_mm is not None:
        return config.local_skew_max_mm
    label = f"{dp.interface} {dp.name} {dp.pos_net} {dp.neg_net}"
    if STRICT_SKEW_RE.search(label):
        return config.local_skew_hs_mm
    return config.local_skew_generic_mm


def diff_pair_local_skew(
    board: _P2BoardData,
    config: Optional[_P2SIConfig] = None,
) -> List[_P2Finding]:
    """Check intra-pair local skew along routed differential pairs (TI SLLA414 §3.3)."""
    cfg = config or _P2SIConfig()
    if not board.diff_pairs:
        return []

    tracks_by_net: Dict[str, List[_P2TrackSegment]] = defaultdict(list)
    for t in board.tracks:
        tracks_by_net[t.net].append(t)

    vias_by_net: Dict[str, List[_P2Via]] = defaultdict(list)
    for v in board.vias:
        vias_by_net[v.net].append(v)

    findings: List[_P2Finding] = []
    step = max(0.5, cfg.local_skew_sample_step_mm)

    for dp in sorted(board.diff_pairs, key=lambda d: (d.name, d.pos_net, d.neg_net)):
        p_tracks = tracks_by_net.get(dp.pos_net)
        n_tracks = tracks_by_net.get(dp.neg_net)
        if not p_tracks or not n_tracks:
            continue

        verts_p, cum_p = _reconstruct_ordered_path(p_tracks, vias_by_net.get(dp.pos_net, ()), cfg.endpoint_snap_mm)
        verts_n, cum_n = _reconstruct_ordered_path(n_tracks, vias_by_net.get(dp.neg_net, ()), cfg.endpoint_snap_mm)
        if len(verts_p) < 2 or len(verts_n) < 2:
            continue

        # Align traversal directions so both start at the same physical end
        d_same = (
            math.hypot(verts_p[0][0] - verts_n[0][0], verts_p[0][1] - verts_n[0][1])
            + math.hypot(verts_p[-1][0] - verts_n[-1][0], verts_p[-1][1] - verts_n[-1][1])
        )
        d_flip = (
            math.hypot(verts_p[0][0] - verts_n[-1][0], verts_p[0][1] - verts_n[-1][1])
            + math.hypot(verts_p[-1][0] - verts_n[0][0], verts_p[-1][1] - verts_n[0][1])
        )
        if d_flip < d_same:
            verts_n = list(reversed(verts_n))
            total_n_rev = cum_n[-1]
            cum_n = [total_n_rev - s for s in reversed(cum_n)]

        total_p = cum_p[-1]
        total_n = cum_n[-1]
        total_end_skew = abs(total_p - total_n)

        samples_p = _sample_polyline(verts_p, cum_p, step)
        max_local_skew = 0.0
        worst_coord: Tuple[float, float] = (verts_p[0][0], verts_p[0][1])
        worst_s_p = 0.0

        last_s_n = 0.0
        for x, y, s_p in samples_p:
            s_n = _project_point_to_polyline_cumlen(x, y, verts_n, cum_n, min_s=last_s_n)
            last_s_n = s_n
            local_skew = abs(s_p - s_n)
            if local_skew > max_local_skew:
                max_local_skew = local_skew
                worst_coord = (x, y)
                worst_s_p = s_p

        threshold = _local_skew_threshold_mm(dp, cfg)
        if max_local_skew <= threshold:
            continue

        late_compensation = total_end_skew <= threshold
        dp_netclass = dp.speed_tier or dp.interface
        pos_tier = classify_net_speed_tier(
            dp.pos_net,
            net_speed_tiers=board.net_speed_tiers,
            netclass=dp_netclass,
            diff_nets={dp.pos_net, dp.neg_net},
        )
        neg_tier = classify_net_speed_tier(
            dp.neg_net,
            net_speed_tiers=board.net_speed_tiers,
            netclass=dp_netclass,
            diff_nets={dp.pos_net, dp.neg_net},
        )
        if pos_tier == NetSpeedTier.STATIC_OR_COIL and neg_tier == NetSpeedTier.STATIC_OR_COIL:
            dp_tier = NetSpeedTier.STATIC_OR_COIL
            severity = "INFO"
        else:
            dp_tier = (
                NetSpeedTier.HIGH_SPEED
                if NetSpeedTier.HIGH_SPEED in (pos_tier, neg_tier)
                else NetSpeedTier.STANDARD
            )
            severity = "ERROR" if max_local_skew > 2.0 * threshold else "WARN"
        pair_label = dp.name or f"{dp.pos_net}/{dp.neg_net}"

        late_note = " (compensated too late near the far end)" if late_compensation else ""
        metrics: Dict[str, Any] = {
            "max_local_skew_mm": round(max_local_skew, 4),
            "total_end_skew_mm": round(total_end_skew, 4),
            "threshold_mm": round(threshold, 4),
            "worst_coord_mm": [round(worst_coord[0], 4), round(worst_coord[1], 4)],
            "worst_offset_along_pair_mm": round(worst_s_p, 4),
            "late_compensation": late_compensation,
            "total_len_p_mm": round(total_p, 4),
            "total_len_n_mm": round(total_n, 4),
            "speed_tier": dp_tier.value,
        }
        if dp_tier == NetSpeedTier.STATIC_OR_COIL:
            metrics["downgraded_reason"] = "static_or_coil"
        findings.append(
            _P2Finding(
                check="diff_pair_local_skew",
                severity=severity,
                message=(
                    f"Pair {pair_label}: max local skew {max_local_skew:.3f} mm > "
                    f"{threshold:.3f} mm at ({worst_coord[0]:.2f}, {worst_coord[1]:.2f}), "
                    f"total end skew {total_end_skew:.3f} mm{late_note}"
                ),
                nets=(dp.pos_net, dp.neg_net),
                coord_mm=worst_coord,
                metrics=metrics,
                recommendation=(
                    "Add serpentine length matching as close to the mismatch source as possible "
                    "so intra-pair skew does not accumulate along the route (TI SLLA414 §3.3)."
                ),
            )
        )

    findings.sort(
        key=lambda f: (
            SEVERITY_RANK.get(f.severity, 9),
            -f.metrics.get("max_local_skew_mm", 0.0),
            f.nets,
        )
    )
    return findings


def inter_layer_broadside_crosstalk(
    board: _P2BoardData,
    config: Optional[_P2SIConfig] = None,
) -> List[_P2Finding]:
    """P1: Flag parallel overlapping HS/clock/analog traces on adjacent signal layers with no intervening plane."""
    cfg = config or _P2SIConfig()
    if len(board.stackup) < 2 or len(board.tracks) < 2:
        return []

    adj_signal_pairs: List[Tuple[str, str]] = []
    for i in range(len(board.stackup) - 1):
        la = board.stackup[i]
        lb = board.stackup[i + 1]
        if la.layer_type.lower() == "signal" and lb.layer_type.lower() == "signal":
            adj_signal_pairs.append((la.name, lb.name))
    if not adj_signal_pairs:
        return []

    dp_map = _diff_pair_map(board)
    segs_by_layer: Dict[str, List[_P2TrackSegment]] = defaultdict(list)
    for seg in board.tracks:
        if seg.length_mm <= 1e-6 or _is_power_or_gnd_net(seg.net, board):
            continue
        segs_by_layer[seg.layer].append(seg)

    findings: List[_P2Finding] = []
    seen_net_layer_pairs: Set[Tuple[str, str, str, str]] = set()
    for l_a, l_b in adj_signal_pairs:
        segs_a = segs_by_layer.get(l_a, [])
        segs_b = segs_by_layer.get(l_b, [])
        if not segs_a or not segs_b:
            continue
        for sa in segs_a:
            for sb in segs_b:
                if sa.net == sb.net:
                    continue
                dpa = dp_map.get(sa.net)
                dpb = dp_map.get(sb.net)
                if dpa is not None and dpa == dpb:
                    continue
                if not (_is_hs_or_rf_or_clock_net(sa.net, board, dp_map) or _is_hs_or_rf_or_clock_net(sb.net, board, dp_map)):
                    continue
                overlap = _segment_pair_overlap(sa, sb, cfg.parallel_angle_deg)
                if overlap is None:
                    continue
                l_par, d_cc, mid = overlap
                w_max = max(sa.width_mm, sb.width_mm)
                if l_par >= cfg.min_parallel_len_mm and d_cc < 2.0 * w_max:
                    nets_sorted = tuple(sorted((sa.net, sb.net)))
                    key = (nets_sorted[0], nets_sorted[1], l_a, l_b)
                    if key in seen_net_layer_pairs:
                        continue
                    seen_net_layer_pairs.add(key)
                    findings.append(
                        _P2Finding(
                            check="inter_layer_broadside_crosstalk",
                            severity="WARN",
                            message=(
                                f"Broadside coupling between {nets_sorted[0]} ({l_a}) and "
                                f"{nets_sorted[1]} ({l_b}): parallel overlap {l_par:.2f} mm "
                                f"with lateral offset {d_cc:.3f} mm (< 2W = {2.0 * w_max:.3f} mm)"
                            ),
                            nets=nets_sorted,
                            layer=f"{l_a}/{l_b}",
                            coord_mm=mid,
                            metrics={
                                "parallel_len_mm": round(l_par, 4),
                                "lateral_offset_mm": round(d_cc, 4),
                                "threshold_mm": round(2.0 * w_max, 4),
                                "w_max_mm": round(w_max, 4),
                            },
                            recommendation="Route adjacent signal layers orthogonally or insert a reference plane between them.",
                        )
                    )
    return findings


def _is_5g_or_strict_dp(dp: _P2DiffPair) -> bool:
    if dp.data_rate_gbps is not None:
        return dp.data_rate_gbps >= 5.0
    label = f"{dp.interface} {dp.name} {dp.pos_net} {dp.neg_net}"
    return bool(STRICT_SKEW_RE.search(label))


def diff_pair_breakout_and_meander_5w(
    board: _P2BoardData,
    config: Optional[_P2SIConfig] = None,
) -> List[_P2Finding]:
    """P1: Flag uncoupled diff-pair breakout > 6.35 mm and meander self-spacing < 5W (>= 5 Gbps) or < 3W."""
    cfg = config or _P2SIConfig()
    if not board.diff_pairs:
        return []

    tracks_by_net: Dict[str, List[_P2TrackSegment]] = defaultdict(list)
    for t in board.tracks:
        if t.length_mm > 1e-6:
            tracks_by_net[t.net].append(t)

    vias_by_net: Dict[str, List[_P2Via]] = defaultdict(list)
    for v in board.vias:
        vias_by_net[v.net].append(v)

    findings: List[_P2Finding] = []
    for dp in sorted(board.diff_pairs, key=lambda d: (d.name, d.pos_net, d.neg_net)):
        p_tracks = tracks_by_net.get(dp.pos_net, [])
        n_tracks = tracks_by_net.get(dp.neg_net, [])
        if not p_tracks or not n_tracks:
            continue

        pair_label = dp.name or f"{dp.pos_net}/{dp.neg_net}"
        w_nom = dp.width_mm if dp.width_mm is not None else max(p_tracks[0].width_mm, n_tracks[0].width_mm)
        coupled_cc_max = (
            2.0 * (dp.width_mm + dp.spacing_mm)
            if (dp.width_mm is not None and dp.spacing_mm is not None)
            else max(3.0 * w_nom, 0.6)
        )

        # (a) Uncoupled breakout check (> 6.35 mm from start/end)
        verts_p, cum_p = _reconstruct_ordered_path(p_tracks, vias_by_net.get(dp.pos_net, ()), cfg.endpoint_snap_mm)
        verts_n, cum_n = _reconstruct_ordered_path(n_tracks, vias_by_net.get(dp.neg_net, ()), cfg.endpoint_snap_mm)
        if len(verts_p) >= 2 and len(verts_n) >= 2:
            d_same = (
                math.hypot(verts_p[0][0] - verts_n[0][0], verts_p[0][1] - verts_n[0][1])
                + math.hypot(verts_p[-1][0] - verts_n[-1][0], verts_p[-1][1] - verts_n[-1][1])
            )
            d_flip = (
                math.hypot(verts_p[0][0] - verts_n[-1][0], verts_p[0][1] - verts_n[-1][1])
                + math.hypot(verts_p[-1][0] - verts_n[0][0], verts_p[-1][1] - verts_n[0][1])
            )
            if d_flip < d_same:
                verts_n = list(reversed(verts_n))
                total_n_rev = cum_n[-1]
                cum_n = [total_n_rev - s for s in reversed(cum_n)]

            samples_p = _sample_polyline(verts_p, cum_p, 0.5)
            # Check leading uncoupled run from start
            lead_uncoupled = 0.0
            for x, y, s_p in samples_p:
                min_d = min(
                    _point_to_segment_dist(x, y, verts_n[i][0], verts_n[i][1], verts_n[i + 1][0], verts_n[i + 1][1])
                    for i in range(len(verts_n) - 1)
                )
                if min_d > coupled_cc_max:
                    lead_uncoupled = s_p
                else:
                    break
            # Check trailing uncoupled run from end
            trail_uncoupled = 0.0
            total_p = cum_p[-1]
            for x, y, s_p in reversed(samples_p):
                min_d = min(
                    _point_to_segment_dist(x, y, verts_n[i][0], verts_n[i][1], verts_n[i + 1][0], verts_n[i + 1][1])
                    for i in range(len(verts_n) - 1)
                )
                if min_d > coupled_cc_max:
                    trail_uncoupled = total_p - s_p
                else:
                    break
            worst_breakout = max(lead_uncoupled, trail_uncoupled)
            if worst_breakout > 6.35:
                end_pt = verts_p[0] if lead_uncoupled >= trail_uncoupled else verts_p[-1]
                findings.append(
                    _P2Finding(
                        check="diff_pair_breakout_and_meander_5w",
                        severity="WARN",
                        message=(
                            f"Pair {pair_label}: uncoupled breakout length {worst_breakout:.2f} mm "
                            f"exceeds 6.35 mm (0.25 in) limit"
                        ),
                        nets=(dp.pos_net, dp.neg_net),
                        coord_mm=end_pt,
                        metrics={
                            "subcheck": "uncoupled_breakout",
                            "breakout_len_mm": round(worst_breakout, 4),
                            "limit_mm": 6.35,
                            "coupled_cc_max_mm": round(coupled_cc_max, 4),
                        },
                        recommendation="Bring P and N legs into tight coupled spacing within 6.35 mm (0.25 in) of package pads.",
                    )
                )

        # (b) Meander self-spacing check (5W for >= 5 Gbps / STRICT_SKEW_RE, 3W for lower speeds)
        is_hs = _is_5g_or_strict_dp(dp)
        mult = 5.0 if is_hs else 3.0
        for leg_net, leg_segs in ((dp.pos_net, p_tracks), (dp.neg_net, n_tracks)):
            if len(leg_segs) < 3:
                continue
            found_meander = False
            for i in range(len(leg_segs)):
                if found_meander:
                    break
                si = leg_segs[i]
                for j in range(i + 1, len(leg_segs)):
                    sj = leg_segs[j]
                    if si.layer != sj.layer:
                        continue
                    # Skip segments that share an endpoint (directly connected)
                    if (
                        math.hypot(si.x1 - sj.x1, si.y1 - sj.y1) <= cfg.endpoint_snap_mm
                        or math.hypot(si.x1 - sj.x2, si.y1 - sj.y2) <= cfg.endpoint_snap_mm
                        or math.hypot(si.x2 - sj.x1, si.y2 - sj.y1) <= cfg.endpoint_snap_mm
                        or math.hypot(si.x2 - sj.x2, si.y2 - sj.y2) <= cfg.endpoint_snap_mm
                    ):
                        continue
                    overlap = _segment_pair_overlap(si, sj, cfg.parallel_angle_deg)
                    if overlap is None:
                        continue
                    l_par, d_cc, mid = overlap
                    if l_par < 0.5:
                        continue
                    w_max = max(si.width_mm, sj.width_mm)
                    gap = d_cc - 0.5 * (si.width_mm + sj.width_mm)
                    req_gap = mult * w_max
                    if gap < req_gap - 1e-6:
                        findings.append(
                            _P2Finding(
                                check="diff_pair_breakout_and_meander_5w",
                                severity="WARN",
                                message=(
                                    f"Pair {pair_label} ({leg_net}) meander self-spacing gap {gap:.3f} mm "
                                    f"< {mult:.0f}W ({req_gap:.3f} mm)"
                                ),
                                nets=(leg_net,),
                                layer=si.layer,
                                coord_mm=mid,
                                metrics={
                                    "subcheck": "meander_self_spacing",
                                    "gap_mm": round(gap, 4),
                                    "required_gap_mm": round(req_gap, 4),
                                    "w_mult": mult,
                                    "w_max_mm": round(w_max, 4),
                                    "is_high_speed": is_hs,
                                },
                                recommendation=f"Increase serpentine meander spacing to >= {mult:.0f}W ({req_gap:.3f} mm).",
                            )
                        )
                        found_meander = True
                        break
    return findings


def _inter_pair_budget_mm(group_name: str, dp: _P2DiffPair, er_eff: float) -> Tuple[float, str]:
    label = f"{group_name} {dp.interface} {dp.name}".upper()
    if "PCIE" in label:
        return 13.97, "PCIe 550 mil (13.97 mm)"
    if "MIPI" in label:
        v_mm_per_ns = SPEED_OF_LIGHT_MM_GHZ / math.sqrt(max(1.0, er_eff))
        budget = 0.040 * v_mm_per_ns  # 40 ps
        return budget, f"MIPI 40 ps ({budget:.2f} mm)"
    if "DDR" in label or "LPDDR" in label:
        if "CA" in label or "CK" in label or "CMD" in label or "ADDR" in label:
            return 1.0, "DDR4 CA/CK (1.00 mm)"
        return 0.5, "DDR4 DQ (0.50 mm)"
    return 5.0, "default (5.00 mm)"


def diff_pair_inter_pair_skew(
    board: _P2BoardData,
    config: Optional[_P2SIConfig] = None,
) -> List[_P2Finding]:
    """P1: Check inter-pair length/delay skew across diff pairs sharing an explicit bus_group."""
    cfg = config or _P2SIConfig()
    if not board.diff_pairs:
        return []

    groups: Dict[str, List[_P2DiffPair]] = defaultdict(list)
    for dp in board.diff_pairs:
        bg = dp.bus_group.strip()
        if bg:
            groups[bg].append(dp)
    if not groups:
        return []

    len_by_net: Dict[str, float] = defaultdict(float)
    for t in board.tracks:
        len_by_net[t.net] += t.length_mm

    _, _, _, er_eff = _resolve_stackup_z(board.stackup, cfg.default_er_eff)
    findings: List[_P2Finding] = []
    for bg, dps in sorted(groups.items()):
        if len(dps) < 2:
            continue
        pair_lens: List[Tuple[str, float]] = []
        for dp in dps:
            lp = len_by_net.get(dp.pos_net, 0.0)
            ln = len_by_net.get(dp.neg_net, 0.0)
            if lp <= 0.0 and ln <= 0.0:
                continue
            avg_l = 0.5 * (lp + ln) if (lp > 0 and ln > 0) else max(lp, ln)
            pair_lens.append((dp.name or f"{dp.pos_net}/{dp.neg_net}", avg_l))
        if len(pair_lens) < 2:
            continue
        min_pair, min_len = min(pair_lens, key=lambda kv: kv[1])
        max_pair, max_len = max(pair_lens, key=lambda kv: kv[1])
        skew_mm = max_len - min_len
        budget_mm, basis = _inter_pair_budget_mm(bg, dps[0], er_eff)
        if skew_mm > budget_mm + 1e-6:
            findings.append(
                _P2Finding(
                    check="diff_pair_inter_pair_skew",
                    severity="WARN",
                    message=(
                        f"Bus group '{bg}': inter-pair skew {skew_mm:.3f} mm "
                        f"({max_pair}={max_len:.2f} mm - {min_pair}={min_len:.2f} mm) "
                        f"exceeds {basis}"
                    ),
                    nets=(max_pair, min_pair),
                    metrics={
                        "bus_group": bg,
                        "inter_pair_skew_mm": round(skew_mm, 4),
                        "budget_mm": round(budget_mm, 4),
                        "budget_basis": basis,
                        "max_pair": max_pair,
                        "max_len_mm": round(max_len, 4),
                        "min_pair": min_pair,
                        "min_len_mm": round(min_len, 4),
                    },
                    recommendation=f"Length-match pairs in bus_group '{bg}' within {basis}.",
                )
            )
    return findings


_P2CHECKS: Dict[str, Callable[[_P2BoardData, _P2SIConfig], List[_P2Finding]]] = {
    "inter_net_crosstalk_spacing": inter_net_crosstalk_spacing,
    "inter_layer_broadside_crosstalk": inter_layer_broadside_crosstalk,
    "via_stub_length": via_stub_length,
    "diff_pair_local_skew": diff_pair_local_skew,
    "diff_pair_breakout_and_meander_5w": diff_pair_breakout_and_meander_5w,
    "diff_pair_inter_pair_skew": diff_pair_inter_pair_skew,
}


def _P2run_checks(
    board: _P2BoardData,
    config: Optional[_P2SIConfig] = None,
    only: Optional[Iterable[str]] = None,
) -> _P2SIReport:
    cfg = config or _P2SIConfig()
    selected = list(only) if only else list(_P2CHECKS.keys())
    unknown = [c for c in selected if c not in _P2CHECKS]
    if unknown:
        raise ValueError(f"Unknown check(s): {', '.join(sorted(unknown))}")

    all_findings: List[_P2Finding] = []
    for name in selected:
        all_findings.extend(_P2CHECKS[name](board, cfg))

    return _P2SIReport(findings=all_findings, checks_run=selected)
