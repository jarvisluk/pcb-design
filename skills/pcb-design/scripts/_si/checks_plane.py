"""Reference-plane split crossing, return-via transition, plane-edge/20H, and antipad slot checks."""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from .geometry import (
    bbox_to_polygon,
    point_in_cutouts,
    point_in_polygon,
    point_in_pour,
    point_to_point_distance,
    point_to_polygon_edge_distance,
    point_to_segment_distance,
    polygon_area,
    polygon_bbox,
    sample_segment,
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
    NetSpeedTier,
    Point,
    Pour,
    StackupLayer,
    Track,
    Via,
    _P1Config,
    _P1Finding,
    _nets_match,
    canonical_layer_name,
    classify_net_speed_tier,
    is_capacitor,
    is_ground_net,
    is_high_speed_net,
    is_power_net,
)


def _dielectric_between(a: StackupLayer, b: StackupLayer, stackup: Sequence[StackupLayer]) -> Optional[float]:
    if a.z_mm is not None and b.z_mm is not None:
        return abs(b.z_mm - a.z_mm)
    lo, hi = sorted((a.index, b.index))
    total = 0.0
    found_any = False
    for idx in range(lo, hi):
        d = stackup[idx].dielectric_below_mm
        if d is not None:
            total += d
            found_any = True
    return total if found_any else None


def adjacent_reference_layers(
    signal_layer: str,
    board: BoardData,
) -> List[Tuple[StackupLayer, Optional[float]]]:
    """Return adjacent reference plane layers sorted by dielectric distance (closest first)."""
    canon = canonical_layer_name(signal_layer)
    by_name = board.layer_by_name()
    if canon not in by_name:
        return []
    sig = by_name[canon]

    # Layers that have pours or are typed "plane"
    pour_layers = {canonical_layer_name(p.layer) for p in board.pours}
    candidates: List[Tuple[StackupLayer, Optional[float]]] = []
    for direction in (-1, 1):
        idx = sig.index + direction
        while 0 <= idx < len(board.stackup):
            lyr = board.stackup[idx]
            if lyr.layer_type == "plane" or canonical_layer_name(lyr.name) in pour_layers:
                h = _dielectric_between(sig, lyr, board.stackup)
                candidates.append((lyr, h))
                break
            idx += direction

    candidates.sort(
        key=lambda pair: (
            pair[1] if pair[1] is not None else math.inf,
            abs(pair[0].index - sig.index),
            pair[0].index,
        )
    )
    return candidates


def _pours_on_layer(board: BoardData, layer: str) -> List[Pour]:
    canon = canonical_layer_name(layer)
    return [p for p in board.pours if canonical_layer_name(p.layer) == canon]


def _pour_at_point(pt: Point, pours_on_layer: Sequence[Pour], cutouts: Sequence[Cutout], layer: str) -> Optional[Pour]:
    if point_in_cutouts(pt, cutouts, layer):
        return None
    for pour in pours_on_layer:
        if point_in_pour(pt, pour):
            return pour
    return None


def _find_stitching_cap(
    pt: Point,
    net_a: str,
    net_b: str,
    components: Sequence[Component],
    radius_mm: float,
) -> Optional[Component]:
    best: Optional[Tuple[float, Component]] = None
    for comp in components:
        if not is_capacitor(comp):
            continue
        has_a = any(_nets_match(n, net_a) for n in comp.nets)
        has_b = any(_nets_match(n, net_b) for n in comp.nets)
        if not (has_a and has_b):
            continue
        d = point_to_point_distance(pt, comp.center)
        if d <= radius_mm + EPS:
            if best is None or d < best[0]:
                best = (d, comp)
    return best[1] if best is not None else None


def check_reference_plane_split_crossing(
    board: BoardData,
    config: _P1Config = _P1Config(),
) -> List[_P1Finding]:
    """Detect HS/clock/RF/diff-pair traces crossing plane splits, voids, or cutouts."""
    has_pour_geom = any(bool(p.polygons) for p in board.pours)
    if not has_pour_geom and not board.cutouts:
        return []

    diff_nets = board.diff_net_set()
    findings: List[_P1Finding] = []

    for track in sorted(board.tracks, key=lambda t: (t.net, t.layer, t.id)):
        critical = is_high_speed_net(track.net, diff_nets)
        if not critical:
            continue

        adj_layers = adjacent_reference_layers(track.layer, board)
        if not adj_layers:
            continue

        # Select primary reference layer: prefer closest layer that has pours; else closest layer
        ref_layer: Optional[StackupLayer] = None
        for lyr, _h in adj_layers:
            if _pours_on_layer(board, lyr.name):
                ref_layer = lyr
                break
        if ref_layer is None:
            ref_layer = adj_layers[0][0]

        pours_on_ref = _pours_on_layer(board, ref_layer.name)
        samples = sample_segment(track.start, track.end, config.sample_step_mm)
        if not samples:
            continue

        # Map each sample to matching Pour (or None if void/cutout/unpoured)
        matched: List[Optional[Pour]] = [
            _pour_at_point(pt, pours_on_ref, board.cutouts, ref_layer.name)
            for pt in samples
        ]

        # If there are no pours on the reference layer at all, only check cutout crossings
        if not pours_on_ref:
            cutout_flags = [point_in_cutouts(pt, board.cutouts, ref_layer.name) for pt in samples]
            step_len = track.length / max(1, len(samples) - 1)
            i = 0
            while i < len(cutout_flags):
                if cutout_flags[i]:
                    j = i
                    while j + 1 < len(cutout_flags) and cutout_flags[j + 1]:
                        j += 1
                    gap_len = (j - i) * step_len
                    if gap_len > config.void_gap_width_mult * track.width + EPS:
                        mid_pt = samples[(i + j) // 2]
                        findings.append(
                            _P1Finding(
                                rule="reference_plane_split_crossing",
                                severity="ERROR",
                                net=track.net,
                                layer=track.layer,
                                location=mid_pt,
                                message=(
                                    f"Track {track.id} ({track.net}) on {track.layer} crosses "
                                    f"cutout/slot gap of {gap_len:.2f} mm on {ref_layer.name}"
                                ),
                                details={
                                    "kind": "void_or_cutout_crossing",
                                    "track_id": track.id,
                                    "ref_layer": ref_layer.name,
                                    "gap_length_mm": round(gap_len, 4),
                                    "threshold_mm": round(config.void_gap_width_mult * track.width, 4),
                                },
                            )
                        )
                    i = j + 1
                else:
                    i += 1
            continue

        step_len = track.length / max(1, len(samples) - 1)

        # (a) Detect split-plane crossings between consecutive non-None pour regions
        prev_pour: Optional[Pour] = None
        prev_idx: int = -1
        for idx, pour in enumerate(matched):
            if pour is None:
                continue
            if prev_pour is not None and (pour.net != prev_pour.net or pour.id != prev_pour.id):
                cross_pt = (
                    (samples[prev_idx][0] + samples[idx][0]) * 0.5,
                    (samples[prev_idx][1] + samples[idx][1]) * 0.5,
                )
                cap = None
                if not _nets_match(prev_pour.net, pour.net):
                    cap = _find_stitching_cap(
                        cross_pt,
                        prev_pour.net,
                        pour.net,
                        board.components,
                        config.stitching_cap_radius_mm,
                    )
                if cap is not None:
                    severity = "WARN"
                    msg = (
                        f"Track {track.id} ({track.net}) crosses split plane "
                        f"{prev_pour.net}->{pour.net} on {ref_layer.name} "
                        f"(stitching cap {cap.ref} within {config.stitching_cap_radius_mm:.2f} mm)"
                    )
                    details: Dict[str, Any] = {
                        "kind": "split_plane_crossing",
                        "track_id": track.id,
                        "ref_layer": ref_layer.name,
                        "from_net": prev_pour.net,
                        "to_net": pour.net,
                        "from_pour_id": prev_pour.id,
                        "to_pour_id": pour.id,
                        "stitching_cap_ref": cap.ref,
                    }
                else:
                    severity = "ERROR" if critical else "WARN"
                    msg = (
                        f"Track {track.id} ({track.net}) crosses split plane "
                        f"{prev_pour.net}({prev_pour.id})->{pour.net}({pour.id}) on {ref_layer.name} "
                        f"with no stitching capacitor within {config.stitching_cap_radius_mm:.2f} mm"
                    )
                    details = {
                        "kind": "split_plane_crossing",
                        "track_id": track.id,
                        "ref_layer": ref_layer.name,
                        "from_net": prev_pour.net,
                        "to_net": pour.net,
                        "from_pour_id": prev_pour.id,
                        "to_pour_id": pour.id,
                        "stitching_cap_ref": None,
                    }
                findings.append(
                    _P1Finding(
                        rule="reference_plane_split_crossing",
                        severity=severity,
                        net=track.net,
                        layer=track.layer,
                        location=cross_pt,
                        message=msg,
                        details=details,
                    )
                )
            prev_pour = pour
            prev_idx = idx

        # (b) Detect void / cutout / unpoured gap crossings > 1.5 * trace_width
        i = 0
        while i < len(matched):
            if matched[i] is None:
                j = i
                while j + 1 < len(matched) and matched[j + 1] is None:
                    j += 1
                gap_len = (j - i) * step_len
                # Account for single isolated sample gap when step_len > 1.5 * width
                if i == j and i > 0 and j < len(matched) - 1:
                    gap_len = step_len
                if gap_len > config.void_gap_width_mult * track.width + EPS:
                    mid_pt = samples[(i + j) // 2]
                    is_cut = point_in_cutouts(mid_pt, board.cutouts, ref_layer.name)
                    findings.append(
                        _P1Finding(
                            rule="reference_plane_split_crossing",
                            severity="ERROR" if critical else "WARN",
                            net=track.net,
                            layer=track.layer,
                            location=mid_pt,
                            message=(
                                f"Track {track.id} ({track.net}) on {track.layer} crosses "
                                f"{'cutout' if is_cut else 'void/gap'} of {gap_len:.2f} mm on {ref_layer.name} "
                                f"(limit {config.void_gap_width_mult * track.width:.2f} mm)"
                            ),
                            details={
                                "kind": "void_or_cutout_crossing",
                                "track_id": track.id,
                                "ref_layer": ref_layer.name,
                                "gap_length_mm": round(gap_len, 4),
                                "threshold_mm": round(config.void_gap_width_mult * track.width, 4),
                                "in_cutout": is_cut,
                            },
                        )
                    )
                i = j + 1
            else:
                i += 1

    return findings


def _via_connected_layers(via: Via, board: BoardData) -> List[str]:
    layers: Set[str] = set()
    tol = max(via.diameter * 0.5, 0.2) + 0.05
    for t in board.tracks:
        if not _nets_match(t.net, via.net):
            continue
        if (
            point_to_point_distance(via.center, t.start) <= tol
            or point_to_point_distance(via.center, t.end) <= tol
            or point_to_segment_distance(via.center, t.start, t.end) <= tol
        ):
            layers.add(canonical_layer_name(t.layer))
    if len(layers) < 2 and via.start_layer and via.end_layer:
        s = canonical_layer_name(via.start_layer)
        e = canonical_layer_name(via.end_layer)
        if s and e and s != e:
            layers.add(s)
            layers.add(e)
    by_name = board.layer_by_name()
    return sorted(
        layers,
        key=lambda ln: (by_name[ln].index if ln in by_name else 999, ln),
    )


def _ref_plane_net_for_layer(pt: Point, signal_layer: str, board: BoardData) -> Optional[str]:
    adj = adjacent_reference_layers(signal_layer, board)
    if not adj:
        return None
    for lyr, _h in adj:
        pours_on_ref = _pours_on_layer(board, lyr.name)
        if pours_on_ref:
            pour = _pour_at_point(pt, pours_on_ref, board.cutouts, lyr.name)
            if pour is not None and pour.net:
                return pour.net
        if lyr.net:
            return lyr.net
    return None


def _is_symmetric_return_pair(
    p_via: Via,
    n_via: Via,
    ret_vias: Sequence[Via],
) -> bool:
    if len(ret_vias) < 2:
        return False
    mx = (p_via.x + n_via.x) * 0.5
    my = (p_via.y + n_via.y) * 0.5
    vx = n_via.x - p_via.x
    vy = n_via.y - p_via.y
    vlen = math.hypot(vx, vy)
    if vlen <= EPS:
        return len(ret_vias) >= 2

    # Check opposite sides along the P-N axis (dot product) OR perpendicular axis (cross product)
    dots = [(rv.x - mx) * vx + (rv.y - my) * vy for rv in ret_vias]
    crosses = [(rv.x - mx) * vy - (rv.y - my) * vx for rv in ret_vias]
    has_pos_dot = any(d > EPS for d in dots)
    has_neg_dot = any(d < -EPS for d in dots)
    if has_pos_dot and has_neg_dot:
        return True
    has_pos_cross = any(c > EPS for c in crosses)
    has_neg_cross = any(c < -EPS for c in crosses)
    if has_pos_cross and has_neg_cross:
        return True
    return False


def check_ref_plane_transition_return(
    board: BoardData,
    config: _P1Config = _P1Config(),
) -> List[_P1Finding]:
    """Check return-path continuity for HS and diff-pair vias transitioning layers."""
    diff_nets = board.diff_net_set()
    dp_partner: Dict[str, Tuple[DiffPair, str]] = {}
    for dp in board.diff_pairs:
        dp_partner[dp.pos_net] = (dp, dp.neg_net)
        dp_partner[dp.neg_net] = (dp, dp.pos_net)

    hs_vias: List[Tuple[Via, List[str]]] = []
    for via in sorted(board.vias, key=lambda v: (v.net, v.id)):
        if not is_high_speed_net(via.net, diff_nets):
            continue
        conn = _via_connected_layers(via, board)
        if len(conn) >= 2:
            hs_vias.append((via, conn))

    findings: List[_P1Finding] = []
    handled_ids: Set[str] = set()

    # First pass: handle matched differential pair via pairs
    for via, conn in hs_vias:
        if via.id in handled_ids or via.net not in dp_partner:
            continue
        dp, partner_net = dp_partner[via.net]
        best_partner: Optional[Tuple[float, Via, List[str]]] = None
        for other, other_conn in hs_vias:
            if other.id in handled_ids or other.id == via.id:
                continue
            if not _nets_match(other.net, partner_net):
                continue
            d = point_to_point_distance(via.center, other.center)
            if d <= config.diff_via_pair_max_mm + EPS:
                if best_partner is None or d < best_partner[0]:
                    best_partner = (d, other, other_conn)

        if best_partner is None:
            continue

        partner = best_partner[1]
        handled_ids.add(via.id)
        handled_ids.add(partner.id)

        mid: Point = ((via.x + partner.x) * 0.5, (via.y + partner.y) * 0.5)
        ref_before = _ref_plane_net_for_layer(mid, conn[0], board)
        ref_after = _ref_plane_net_for_layer(mid, conn[-1], board)

        if ref_before and ref_after and not _nets_match(ref_before, ref_after):
            # Case B: Different-potential reference planes
            cap = _find_stitching_cap(mid, ref_before, ref_after, board.components, config.stitching_cap_radius_mm)
            if cap is None:
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="ERROR",
                        net=dp.name,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=mid,
                        message=(
                            f"Diff pair {dp.name} vias ({via.id}, {partner.id}) change reference "
                            f"plane {ref_before}->{ref_after} with no stitching cap within "
                            f"{config.stitching_cap_radius_mm:.2f} mm"
                        ),
                        details={
                            "kind": "missing_plane_stitching_cap",
                            "diff_pair": dp.name,
                            "via_ids": [via.id, partner.id],
                            "ref_before": ref_before,
                            "ref_after": ref_after,
                        },
                    )
                )
        else:
            # Case A: Same-potential reference plane (default to GND if unknown)
            ref_net = ref_before or ref_after or "GND"
            ret_vias = [
                rv
                for rv in board.vias
                if rv.id not in (via.id, partner.id)
                and (_nets_match(rv.net, ref_net) or (is_ground_net(ref_net) and is_ground_net(rv.net)))
                and point_to_point_distance(mid, rv.center) <= config.return_via_warn_mm + EPS
            ]
            if not ret_vias:
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="ERROR",
                        net=dp.name,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=mid,
                        message=(
                            f"Diff pair {dp.name} vias ({via.id}, {partner.id}) have 0 {ref_net} "
                            f"return vias within {config.return_via_warn_mm:.2f} mm"
                        ),
                        details={
                            "kind": "missing_return_via",
                            "diff_pair": dp.name,
                            "via_ids": [via.id, partner.id],
                            "ref_net": ref_net,
                            "return_via_count": 0,
                        },
                    )
                )
            elif not _is_symmetric_return_pair(via, partner, ret_vias):
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="WARN",
                        net=dp.name,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=mid,
                        message=(
                            f"Diff pair {dp.name} vias ({via.id}, {partner.id}) lack symmetric "
                            f"dual {ref_net} return vias within {config.return_via_warn_mm:.2f} mm "
                            f"(found {len(ret_vias)})"
                        ),
                        details={
                            "kind": "asymmetric_diff_return_vias",
                            "diff_pair": dp.name,
                            "via_ids": [via.id, partner.id],
                            "ref_net": ref_net,
                            "return_via_count": len(ret_vias),
                            "return_via_ids": sorted(rv.id for rv in ret_vias),
                        },
                    )
                )

    # Second pass: single-ended HS vias
    for via, conn in hs_vias:
        if via.id in handled_ids:
            continue
        ref_before = _ref_plane_net_for_layer(via.center, conn[0], board)
        ref_after = _ref_plane_net_for_layer(via.center, conn[-1], board)

        if ref_before and ref_after and not _nets_match(ref_before, ref_after):
            cap = _find_stitching_cap(
                via.center,
                ref_before,
                ref_after,
                board.components,
                config.stitching_cap_radius_mm,
            )
            if cap is None:
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="ERROR",
                        net=via.net,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=via.center,
                        message=(
                            f"Via {via.id} ({via.net}) changes reference plane "
                            f"{ref_before}->{ref_after} with no stitching cap within "
                            f"{config.stitching_cap_radius_mm:.2f} mm"
                        ),
                        details={
                            "kind": "missing_plane_stitching_cap",
                            "via_id": via.id,
                            "ref_before": ref_before,
                            "ref_after": ref_after,
                        },
                    )
                )
        else:
            ref_net = ref_before or ref_after or "GND"
            nearest_d = math.inf
            nearest_id: Optional[str] = None
            for rv in board.vias:
                if rv.id == via.id:
                    continue
                if not (_nets_match(rv.net, ref_net) or (is_ground_net(ref_net) and is_ground_net(rv.net))):
                    continue
                d = point_to_point_distance(via.center, rv.center)
                if d < nearest_d:
                    nearest_d = d
                    nearest_id = rv.id
            if nearest_d > config.return_via_error_mm + EPS:
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="ERROR",
                        net=via.net,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=via.center,
                        message=(
                            f"Via {via.id} ({via.net}) has no {ref_net} return via within "
                            f"{config.return_via_error_mm:.2f} mm"
                            + (f" (nearest {nearest_d:.2f} mm)" if math.isfinite(nearest_d) else "")
                        ),
                        details={
                            "kind": "missing_return_via",
                            "via_id": via.id,
                            "ref_net": ref_net,
                            "nearest_return_via_id": nearest_id,
                            "nearest_return_via_mm": round(nearest_d, 4) if math.isfinite(nearest_d) else None,
                        },
                    )
                )
            elif nearest_d > config.return_via_warn_mm + EPS:
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="WARN",
                        net=via.net,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=via.center,
                        message=(
                            f"Via {via.id} ({via.net}) nearest {ref_net} return via ({nearest_id}) "
                            f"is {nearest_d:.2f} mm away (recommended <= {config.return_via_warn_mm:.2f} mm)"
                        ),
                        details={
                            "kind": "distant_return_via",
                            "via_id": via.id,
                            "ref_net": ref_net,
                            "nearest_return_via_id": nearest_id,
                            "nearest_return_via_mm": round(nearest_d, 4),
                        },
                    )
                )

    return findings


def check_plane_edge_clearance(
    board: BoardData,
    config: _P1Config = _P1Config(),
) -> List[_P1Finding]:
    """Check HS/clock/diff-pair trace clearance to reference plane edges and board outline."""
    diff_nets = board.diff_net_set()
    findings: List[_P1Finding] = []

    for track in sorted(board.tracks, key=lambda t: (t.net, t.layer, t.id)):
        if not is_high_speed_net(track.net, diff_nets):
            continue

        adj = adjacent_reference_layers(track.layer, board)
        h_mm = config.default_h_mm
        ref_layer: Optional[StackupLayer] = None
        if adj:
            for lyr, h in adj:
                if _pours_on_layer(board, lyr.name):
                    ref_layer = lyr
                    if h is not None and h > 0:
                        h_mm = h
                    break
            if ref_layer is None:
                ref_layer = adj[0][0]
                if adj[0][1] is not None and adj[0][1] > 0:
                    h_mm = adj[0][1]

        warn_mm = max(config.edge_h_mult * h_mm, config.edge_clearance_mm)
        err_mm = config.edge_error_mm

        # (a) Reference plane polygon edge clearance
        if ref_layer is not None:
            pours_on_ref = _pours_on_layer(board, ref_layer.name)
            if pours_on_ref:
                samples = sample_segment(track.start, track.end, config.sample_step_mm)
                outside_pt: Optional[Point] = None
                for pt in samples:
                    if not any(point_in_pour(pt, p) for p in pours_on_ref):
                        outside_pt = pt
                        break
                if outside_pt is not None:
                    findings.append(
                        _P1Finding(
                            rule="plane_edge_clearance",
                            severity="ERROR",
                            net=track.net,
                            layer=track.layer,
                            location=outside_pt,
                            message=(
                                f"Track {track.id} ({track.net}) extends outside reference plane "
                                f"on {ref_layer.name}"
                            ),
                            details={
                                "kind": "outside_reference_plane",
                                "track_id": track.id,
                                "ref_layer": ref_layer.name,
                                "h_mm": round(h_mm, 4),
                                "warn_threshold_mm": round(warn_mm, 4),
                            },
                        )
                    )
                else:
                    min_edge_d = math.inf
                    for pour in pours_on_ref:
                        for ring in pour.polygons:
                            d = segment_to_polygon_edge_distance(track.start, track.end, ring)
                            if d < min_edge_d:
                                min_edge_d = d
                    if min_edge_d < err_mm - EPS:
                        findings.append(
                            _P1Finding(
                                rule="plane_edge_clearance",
                                severity="ERROR",
                                net=track.net,
                                layer=track.layer,
                                location=track.midpoint,
                                message=(
                                    f"Track {track.id} ({track.net}) is {min_edge_d:.3f} mm from "
                                    f"{ref_layer.name} plane edge (< {err_mm:.2f} mm)"
                                ),
                                details={
                                    "kind": "reference_plane_edge",
                                    "track_id": track.id,
                                    "ref_layer": ref_layer.name,
                                    "clearance_mm": round(min_edge_d, 4),
                                    "h_mm": round(h_mm, 4),
                                    "warn_threshold_mm": round(warn_mm, 4),
                                },
                            )
                        )
                    elif min_edge_d < warn_mm - EPS:
                        findings.append(
                            _P1Finding(
                                rule="plane_edge_clearance",
                                severity="WARN",
                                net=track.net,
                                layer=track.layer,
                                location=track.midpoint,
                                message=(
                                    f"Track {track.id} ({track.net}) is {min_edge_d:.3f} mm from "
                                    f"{ref_layer.name} plane edge (recommended >= {warn_mm:.2f} mm, 3H)"
                                ),
                                details={
                                    "kind": "reference_plane_edge",
                                    "track_id": track.id,
                                    "ref_layer": ref_layer.name,
                                    "clearance_mm": round(min_edge_d, 4),
                                    "h_mm": round(h_mm, 4),
                                    "warn_threshold_mm": round(warn_mm, 4),
                                },
                            )
                        )

        # (b) Board outline clearance
        if board.board_outline is not None and len(board.board_outline) >= 3:
            outside_bo = (
                not point_in_polygon(track.start, board.board_outline)
                or not point_in_polygon(track.end, board.board_outline)
            )
            bo_d = segment_to_polygon_edge_distance(track.start, track.end, board.board_outline)
            if outside_bo or bo_d < err_mm - EPS:
                findings.append(
                    _P1Finding(
                        rule="plane_edge_clearance",
                        severity="ERROR",
                        net=track.net,
                        layer=track.layer,
                        location=track.midpoint,
                        message=(
                            f"Track {track.id} ({track.net}) "
                            + ("extends outside board outline" if outside_bo else f"is {bo_d:.3f} mm from board outline (< {err_mm:.2f} mm)")
                        ),
                        details={
                            "kind": "board_outline_edge",
                            "track_id": track.id,
                            "clearance_mm": 0.0 if outside_bo else round(bo_d, 4),
                            "h_mm": round(h_mm, 4),
                            "warn_threshold_mm": round(warn_mm, 4),
                        },
                    )
                )
            elif bo_d < warn_mm - EPS:
                findings.append(
                    _P1Finding(
                        rule="plane_edge_clearance",
                        severity="WARN",
                        net=track.net,
                        layer=track.layer,
                        location=track.midpoint,
                        message=(
                            f"Track {track.id} ({track.net}) is {bo_d:.3f} mm from board outline "
                            f"(recommended >= {warn_mm:.2f} mm, 3H)"
                        ),
                        details={
                            "kind": "board_outline_edge",
                            "track_id": track.id,
                            "clearance_mm": round(bo_d, 4),
                            "h_mm": round(h_mm, 4),
                            "warn_threshold_mm": round(warn_mm, 4),
                        },
                    )
                )

    # Optional 20H check (INFO only when report_info=True)
    if config.report_info:
        findings.extend(_check_twenty_h_rule(board, config))

    return findings


def _check_twenty_h_rule(board: BoardData, config: _P1Config) -> List[_P1Finding]:
    findings: List[_P1Finding] = []
    by_name = board.layer_by_name()
    gnd_pours = [p for p in board.pours if is_ground_net(p.net) and p.polygons]
    pwr_pours = [p for p in board.pours if is_power_net(p.net) and p.polygons]

    for gnd in sorted(gnd_pours, key=lambda p: (p.layer, p.id)):
        g_lyr = by_name.get(canonical_layer_name(gnd.layer))
        if g_lyr is None:
            continue
        for pwr in sorted(pwr_pours, key=lambda p: (p.layer, p.id)):
            p_lyr = by_name.get(canonical_layer_name(pwr.layer))
            if p_lyr is None or p_lyr.index == g_lyr.index:
                continue
            if abs(p_lyr.index - g_lyr.index) != 1:
                continue
            h_pg = _dielectric_between(g_lyr, p_lyr, board.stackup)
            if h_pg is None or h_pg <= 0:
                continue
            target_inset = min(config.twenty_h_mult * h_pg, config.twenty_h_max_inset_mm)
            g_ring = gnd.polygons[0]
            p_ring = pwr.polygons[0]
            extends_outside = any(not point_in_polygon(v, g_ring) for v in p_ring)
            if extends_outside:
                min_inset = -1.0
            else:
                min_inset = min(point_to_polygon_edge_distance(v, g_ring) for v in p_ring)
            if extends_outside or min_inset < target_inset - EPS:
                findings.append(
                    _P1Finding(
                        rule="plane_edge_clearance",
                        severity="INFO",
                        net=pwr.net,
                        layer=pwr.layer,
                        location=p_ring[0] if p_ring else None,
                        message=(
                            f"20H rule: PWR plane {pwr.net} ({pwr.layer}) "
                            + (
                                f"extends outside GND plane ({gnd.layer})"
                                if extends_outside
                                else f"inset is {min_inset:.3f} mm (< target {target_inset:.2f} mm)"
                            )
                        ),
                        details={
                            "kind": "twenty_h_rule",
                            "pwr_pour_id": pwr.id,
                            "gnd_pour_id": gnd.id,
                            "h_pwr_gnd_mm": round(h_pg, 4),
                            "target_inset_mm": round(target_inset, 4),
                            "actual_inset_mm": None if extends_outside else round(min_inset, 4),
                        },
                    )
                )
    return findings


def _via_passes_through_layer(via: Via, layer_name: str, board: BoardData) -> bool:
    if not via.start_layer or not via.end_layer:
        return True  # assume through-hole via
    by_name = board.layer_by_name()
    s_lyr = by_name.get(canonical_layer_name(via.start_layer))
    e_lyr = by_name.get(canonical_layer_name(via.end_layer))
    t_lyr = by_name.get(canonical_layer_name(layer_name))
    if s_lyr is None or e_lyr is None or t_lyr is None:
        return True
    lo, hi = sorted((s_lyr.index, e_lyr.index))
    return lo <= t_lyr.index <= hi


def _cluster_antipads(vias: Sequence[Via], gap_mm: float) -> Tuple[List[List[Via]], List[Tuple[Via, Via]]]:
    n = len(vias)
    parent = list(range(n))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    spine_edges: List[Tuple[Via, Via]] = []
    for i in range(n):
        vi = vias[i]
        ri = vi.antipad_radius
        for j in range(i + 1, n):
            vj = vias[j]
            rj = vj.antipad_radius
            d = point_to_point_distance(vi.center, vj.center)
            if d <= ri + rj + gap_mm + EPS:
                union(i, j)
                spine_edges.append((vi, vj))

    groups: Dict[int, List[Via]] = {}
    for i in range(n):
        root = find(i)
        groups.setdefault(root, []).append(vias[i])

    clusters = [
        sorted(members, key=lambda v: v.id)
        for members in groups.values()
    ]
    clusters.sort(key=lambda grp: grp[0].id)
    return clusters, spine_edges


def check_antipad_slot_crossing(
    board: BoardData,
    config: _P1Config = _P1Config(),
) -> List[_P1Finding]:
    """Detect HS/diff-pair traces crossing merged anti-pad slots (>= 3 clustered vias)."""
    diff_nets = board.diff_net_set()
    findings: List[_P1Finding] = []

    # Group eligible tracks by their primary adjacent reference layer
    tracks_by_ref_layer: Dict[str, List[Track]] = {}
    track_tiers: Dict[str, NetSpeedTier] = {}
    for track in sorted(board.tracks, key=lambda t: (t.net, t.layer, t.id)):
        tier = classify_net_speed_tier(
            track.net,
            net_speed_tiers=board.net_speed_tiers,
            diff_nets=diff_nets,
        )
        if tier == NetSpeedTier.STANDARD:
            continue
        track_tiers[track.id] = tier
        adj = adjacent_reference_layers(track.layer, board)
        if not adj:
            continue
        # Prefer the closest adjacent layer that has pours; fall back to closest reference layer
        ref_layer: Optional[StackupLayer] = None
        for lyr, _h in adj:
            if _pours_on_layer(board, lyr.name):
                ref_layer = lyr
                break
        if ref_layer is None:
            ref_layer = adj[0][0]
        tracks_by_ref_layer.setdefault(ref_layer.name, []).append(track)

    by_name = board.layer_by_name()
    for ref_layer_name in sorted(tracks_by_ref_layer.keys()):
        lyr = by_name.get(canonical_layer_name(ref_layer_name))
        pours_on_ref = _pours_on_layer(board, ref_layer_name)
        ref_nets: Set[str] = set()
        if lyr and lyr.net:
            ref_nets.add(lyr.net.upper())
        for p in pours_on_ref:
            if p.net:
                ref_nets.add(p.net.upper())

        # Collect all non-reference-net vias passing through this layer
        slot_vias = [
            v
            for v in board.vias
            if _via_passes_through_layer(v, ref_layer_name, board)
            and (
                (v.net.upper() not in ref_nets)
                if ref_nets
                else (not is_ground_net(v.net))
            )
        ]
        if len(slot_vias) < config.antipad_cluster_warn_count:
            continue

        clusters, spine_edges = _cluster_antipads(slot_vias, config.antipad_cluster_gap_mm)
        for cluster in clusters:
            if len(cluster) < config.antipad_cluster_warn_count:
                continue
            cluster_ids = {v.id for v in cluster}
            cluster_edges = [
                (a, b) for (a, b) in spine_edges if a.id in cluster_ids and b.id in cluster_ids
            ]

            for track in tracks_by_ref_layer[ref_layer_name]:
                hit_vias = [
                    v
                    for v in cluster
                    if point_to_segment_distance(v.center, track.start, track.end)
                    <= v.antipad_radius + config.antipad_trace_proximity_mm + EPS
                ]
                near_spine = any(
                    segments_intersect(track.start, track.end, a.center, b.center)
                    or point_to_segment_distance(a.center, track.start, track.end) <= a.antipad_radius + config.antipad_trace_proximity_mm
                    for a, b in cluster_edges
                )
                if len(hit_vias) >= 2 and near_spine:
                    tier = track_tiers.get(track.id, NetSpeedTier.HIGH_SPEED)
                    if tier == NetSpeedTier.STATIC_OR_COIL:
                        severity = "INFO"
                    else:
                        severity = (
                            "ERROR"
                            if len(cluster) >= config.antipad_cluster_error_count
                            else "WARN"
                        )
                    cx = sum(v.x for v in hit_vias) / len(hit_vias)
                    cy = sum(v.y for v in hit_vias) / len(hit_vias)
                    details: Dict[str, Any] = {
                        "track_id": track.id,
                        "ref_layer": ref_layer_name,
                        "cluster_size": len(cluster),
                        "cluster_via_ids": [v.id for v in cluster],
                        "crossed_via_ids": sorted(v.id for v in hit_vias),
                        "speed_tier": tier.value,
                    }
                    if tier == NetSpeedTier.STATIC_OR_COIL:
                        details["downgraded_reason"] = "static_or_coil"
                    findings.append(
                        _P1Finding(
                            rule="antipad_slot_crossing",
                            severity=severity,
                            net=track.net,
                            layer=track.layer,
                            location=(cx, cy),
                            message=(
                                f"Track {track.id} ({track.net}) crosses merged anti-pad slot "
                                f"of {len(cluster)} vias on {ref_layer_name} "
                                f"(intersects {len(hit_vias)} anti-pads)"
                            ),
                            details=details,
                        )
                    )

    return findings


def _segment_to_segment_distance(a1: Point, a2: Point, b1: Point, b2: Point) -> float:
    if segments_intersect(a1, a2, b1, b2):
        return 0.0
    return min(
        point_to_segment_distance(a1, b1, b2),
        point_to_segment_distance(a2, b1, b2),
        point_to_segment_distance(b1, a1, a2),
        point_to_segment_distance(b2, a1, a2),
    )


def check_via_antipad_grazing(
    board: BoardData,
    config: _P1Config = _P1Config(),
) -> List[_P1Finding]:
    """Detect HS/diff-pair traces grazing foreign non-GND signal via antipads.

    Complements antipad_slot_crossing (which targets >= 3 inline vias) by flagging:
      1. Merged 2-via peanut antipad grazing: pairs of foreign non-GND vias within
         <= merged_antipad_pair_max_mm (default 1.05 mm) where a trace passes within
         < merged_antipad_graze_mm (default 0.65 mm) -> WARN (kind="merged_2via_antipad").
      2. Single foreign signal via antipad grazing: trace passes within
         < antipad_graze_mm (default 0.48 mm) of a foreign non-GND via center:
         < antipad_graze_error_mm (default 0.35 mm) -> ERROR, else WARN
         (kind="single_via_antipad").
    """
    diff_nets = board.diff_net_set()
    dp_members: Dict[str, Set[str]] = {}
    for dp in board.diff_pairs:
        group = {n.strip().upper() for n in (dp.pos_net, dp.neg_net) if n}
        for n in group:
            dp_members.setdefault(n, set()).update(group)

    def _exempt_nets(net: str) -> Set[str]:
        up = net.strip().upper()
        out = {up}
        if up in dp_members:
            out.update(dp_members[up])
        return out

    # Pre-filter candidate non-GND vias
    non_gnd_vias = [v for v in sorted(board.vias, key=lambda v: v.id) if not is_ground_net(v.net)]
    if not non_gnd_vias:
        return []

    # Precompute close 2-via pairs (merged peanut antipads)
    pair_max = config.merged_antipad_pair_max_mm
    close_pairs: List[Tuple[Via, Via, float]] = []
    for i in range(len(non_gnd_vias)):
        va = non_gnd_vias[i]
        for j in range(i + 1, len(non_gnd_vias)):
            vb = non_gnd_vias[j]
            d_pair = point_to_point_distance(va.center, vb.center)
            if d_pair <= pair_max + EPS:
                close_pairs.append((va, vb, d_pair))

    graze_warn = config.antipad_graze_mm
    graze_err = config.antipad_graze_error_mm
    merged_warn = config.merged_antipad_graze_mm

    best_single: Dict[Tuple[str, str], Tuple[float, Track, Via, Optional[str], str]] = {}
    best_merged: Dict[Tuple[str, Tuple[str, str]], Tuple[float, Track, Via, Via, float, Optional[str], str]] = {}

    for track in sorted(board.tracks, key=lambda t: (t.net, t.layer, t.id)):
        tier = classify_net_speed_tier(
            track.net,
            net_speed_tiers=board.net_speed_tiers,
            diff_nets=diff_nets,
        )
        if tier != NetSpeedTier.HIGH_SPEED:
            continue

        exempt = _exempt_nets(track.net)
        adj = adjacent_reference_layers(track.layer, board)
        ref_layer_name: Optional[str] = None
        if adj:
            for lyr, _h in adj:
                if _pours_on_layer(board, lyr.name):
                    ref_layer_name = lyr.name
                    break
            if ref_layer_name is None:
                ref_layer_name = adj[0][0].name

        tx_min = min(track.sx, track.ex)
        tx_max = max(track.sx, track.ex)
        ty_min = min(track.sy, track.ey)
        ty_max = max(track.sy, track.ey)
        net_key = track.net.strip().upper()

        # 1. Single foreign non-GND signal via grazing
        for via in non_gnd_vias:
            if via.net.strip().upper() in exempt:
                continue
            if (
                via.x < tx_min - graze_warn
                or via.x > tx_max + graze_warn
                or via.y < ty_min - graze_warn
                or via.y > ty_max + graze_warn
            ):
                continue
            if ref_layer_name is not None and not _via_passes_through_layer(via, ref_layer_name, board):
                continue
            d = point_to_segment_distance(via.center, track.start, track.end)
            if d < graze_warn - EPS:
                key = (net_key, via.id)
                prev = best_single.get(key)
                if prev is None or d < prev[0]:
                    best_single[key] = (d, track, via, ref_layer_name, tier.value)

        # 2. Merged 2-via peanut antipad grazing
        for va, vb, pair_d in close_pairs:
            if va.net.strip().upper() in exempt or vb.net.strip().upper() in exempt:
                continue
            if (
                max(va.x, vb.x) < tx_min - merged_warn
                or min(va.x, vb.x) > tx_max + merged_warn
                or max(va.y, vb.y) < ty_min - merged_warn
                or min(va.y, vb.y) > ty_max + merged_warn
            ):
                continue
            if ref_layer_name is not None and not (
                _via_passes_through_layer(va, ref_layer_name, board)
                and _via_passes_through_layer(vb, ref_layer_name, board)
            ):
                continue
            d = _segment_to_segment_distance(track.start, track.end, va.center, vb.center)
            if d < merged_warn - EPS:
                pair_ids = (va.id, vb.id) if va.id <= vb.id else (vb.id, va.id)
                key = (net_key, pair_ids)
                prev = best_merged.get(key)
                if prev is None or d < prev[0]:
                    best_merged[key] = (d, track, va, vb, pair_d, ref_layer_name, tier.value)

    findings: List[_P1Finding] = []

    for (_net_key, _pair_ids), (d, track, va, vb, pair_d, ref_layer_name, tier_val) in sorted(
        best_merged.items(), key=lambda kv: (kv[1][0], kv[0][0], kv[0][1])
    ):
        mid: Point = ((va.x + vb.x) * 0.5, (va.y + vb.y) * 0.5)
        layer_info = f" on {ref_layer_name}" if ref_layer_name else ""
        findings.append(
            _P1Finding(
                rule="via_antipad_grazing",
                severity="WARN",
                net=track.net,
                layer=track.layer,
                location=mid,
                message=(
                    f"Track {track.id} ({track.net}) passes {d:.3f} mm from merged 2-via "
                    f"antipad slot ({va.id} [{va.net}], {vb.id} [{vb.net}], spacing {pair_d:.3f} mm)"
                    f"{layer_info} (threshold {merged_warn:.2f} mm)"
                ),
                details={
                    "kind": "merged_2via_antipad",
                    "track_id": track.id,
                    "ref_layer": ref_layer_name,
                    "via_ids": [va.id, vb.id],
                    "via_nets": [va.net, vb.net],
                    "via_pair_spacing_mm": round(pair_d, 4),
                    "distance_mm": round(d, 4),
                    "threshold_mm": round(merged_warn, 4),
                    "speed_tier": tier_val,
                },
            )
        )

    for (_net_key, _via_id), (d, track, via, ref_layer_name, tier_val) in sorted(
        best_single.items(), key=lambda kv: (kv[1][0], kv[0][0], kv[0][1])
    ):
        severity = "ERROR" if d < graze_err - EPS else "WARN"
        thresh = graze_err if severity == "ERROR" else graze_warn
        layer_info = f" on {ref_layer_name}" if ref_layer_name else ""
        findings.append(
            _P1Finding(
                rule="via_antipad_grazing",
                severity=severity,
                net=track.net,
                layer=track.layer,
                location=via.center,
                message=(
                    f"Track {track.id} ({track.net}) passes {d:.3f} mm from foreign signal via "
                    f"{via.id} ({via.net}){layer_info} (threshold {thresh:.2f} mm)"
                ),
                details={
                    "kind": "single_via_antipad",
                    "track_id": track.id,
                    "ref_layer": ref_layer_name,
                    "via_id": via.id,
                    "via_net": via.net,
                    "distance_mm": round(d, 4),
                    "threshold_mm": round(thresh, 4),
                    "warn_threshold_mm": round(graze_warn, 4),
                    "error_threshold_mm": round(graze_err, 4),
                    "speed_tier": tier_val,
                },
            )
        )

    return findings


def run_si_part1_checks(
    board: BoardData,
    config: _P1Config = _P1Config(),
) -> List[_P1Finding]:
    """Run all five SI Part 1 checks and return deterministically sorted findings."""
    findings: List[_P1Finding] = []
    findings.extend(check_reference_plane_split_crossing(board, config))
    findings.extend(check_ref_plane_transition_return(board, config))
    findings.extend(check_plane_edge_clearance(board, config))
    findings.extend(check_antipad_slot_crossing(board, config))
    findings.extend(check_via_antipad_grazing(board, config))

    sev_rank = {"ERROR": 0, "WARN": 1, "INFO": 2}
    findings.sort(
        key=lambda f: (
            sev_rank.get(f.severity, 9),
            f.rule,
            f.net or "",
            f.layer or "",
            round(f.location[0], 4) if f.location else 0.0,
            round(f.location[1], 4) if f.location else 0.0,
            f.message,
        )
    )
    return findings
