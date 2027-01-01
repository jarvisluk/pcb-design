"""Via topology/DFM checks and special-net (crystal, SW/BST) checks."""

from __future__ import annotations

import fnmatch
import math
import re
from collections import defaultdict

from typing import Any

from .checks_dfm import _detect_bga_comps, _detect_layer_count, _is_exposed_thermal_pad
from .checks_width import is_high_power_net_name, resolve_rail_currents
from .geometry import (
    _circle_to_pad_edge_dist,
    _pad_aabb_half_extents,
    _pad_local_coords,
    _point_to_seg_dist,
    _pt_in_same_net_pour,
    _round_pt,
    _via_connected_pads,
    _via_connected_track_layers,
)
from .models import (
    CRYSTAL_NET_RE,
    CheckConfig,
    Component,
    DEFAULT_DIFF_SKEW_RULES,
    DiffPair,
    EPS,
    Finding,
    HIGH_SPEED_NET_RE,
    MIL_TO_MM,
    Pad,
    Pour,
    SW_BST_NET_RE,
    Segment,
    Via,
)
from .nets import (
    _manifest_net_classes,
    _match_diff_rule,
    _match_manifest_diff_rule,
    _match_via_count_limit,
    is_gnd_net,
    is_high_speed_or_rf,
    is_power_net,
)


_TEST_PAD_REF_RE = re.compile(r"^(?:TP|TEST|TESTPOINT)\d*$", re.IGNORECASE)


def _is_test_pad_no_paste(p: Pad) -> bool:
    """Strict AND check: pad must be a test pad AND have no solder paste.

    Never relies on net name alone so soldered SMD pads named SWCLK/TP* with
    paste stay ERROR on drill_in_pad.
    """
    is_tp = p.is_test_pad or bool(p.comp and _TEST_PAD_REF_RE.match(p.comp.strip()))
    no_paste = (p.has_paste is False) or (p.has_paste is None and p.is_test_pad)
    return is_tp and no_paste


def _via_on_thermal_pad(via: Via, pads: list[Pad], min_dim_mm: float) -> bool:
    for p in pads:
        if max(p.width, p.height) < min_dim_mm and (p.width * p.height) < (min_dim_mm * min_dim_mm):
            continue
        rx = p.width * 0.5 + 0.2
        ry = p.height * 0.5 + 0.2
        if abs(via.x - p.x) <= rx and abs(via.y - p.y) <= ry:
            return True
    return False


def check_close_redundant_vias(
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    thresh = config.via_dup_dist_mm

    net_classes = _manifest_net_classes(config)
    for net, vias in sorted(vias_by_net.items()):
        if len(vias) < 2:
            continue

        is_gnd = is_gnd_net(net, net_classes.get("gnd"))
        is_pwr = is_power_net(net, config.power_net_patterns, net_classes.get("signal"))
        is_allowed_multi = any(
            fnmatch.fnmatchcase(net.upper(), pat.upper())
            for pat in config.allow_multi_via_patterns
        )
        is_critical = is_high_speed_or_rf(net, diff_net_set)
        net_pads = pads_by_net.get(net, [])

        for i in range(len(vias)):
            v1 = vias[i]
            for j in range(i + 1, len(vias)):
                v2 = vias[j]
                dist = math.hypot(v1.x - v2.x, v1.y - v2.y)
                if dist >= thresh:
                    continue

                exempt_reason: str | None = None
                if is_gnd:
                    exempt_reason = "gnd_stitching"
                elif is_pwr or is_allowed_multi:
                    exempt_reason = "power_via_array"
                elif _via_on_thermal_pad(v1, net_pads, config.thermal_pad_min_dim_mm) or _via_on_thermal_pad(
                    v2, net_pads, config.thermal_pad_min_dim_mm
                ):
                    exempt_reason = "thermal_pad_via_array"

                if exempt_reason is not None:
                    if config.report_info:
                        findings.append(
                            Finding(
                                check="close_redundant_via",
                                severity="INFO",
                                net=net,
                                layer=f"{v1.layer_span}|{v2.layer_span}",
                                message=(
                                    f"Intentional multi-via ({exempt_reason}) on net {net}: "
                                    f"dist {dist:.3f} mm"
                                ),
                                coords_mm=[_round_pt(v1.x, v1.y), _round_pt(v2.x, v2.y)],
                                details={
                                    "distance_mm": round(dist, 4),
                                    "via_ids": [v1.via_id, v2.via_id],
                                    "exempt_reason": exempt_reason,
                                },
                            )
                        )
                    continue

                same_span = v1.layer_span == v2.layer_span
                if is_critical or dist < 0.8:
                    sev = "ERROR"
                else:
                    sev = "WARN"

                findings.append(
                    Finding(
                        check="close_redundant_via",
                        severity=sev,
                        net=net,
                        layer=v1.layer_span if same_span else f"{v1.layer_span}|{v2.layer_span}",
                        message=(
                            f"Close/redundant same-net vias on net {net}: "
                            f"dist {dist:.3f} mm (< {thresh:.2f} mm), "
                            f"spans ({v1.layer_span}, {v2.layer_span}) "
                            f"at ({v1.x:.2f}, {v1.y:.2f}) & ({v2.x:.2f}, {v2.y:.2f}) mm"
                        ),
                        coords_mm=[_round_pt(v1.x, v1.y), _round_pt(v2.x, v2.y)],
                        details={
                            "distance_mm": round(dist, 4),
                            "threshold_mm": thresh,
                            "same_layer_span": same_span,
                            "layer_spans": [v1.layer_span, v2.layer_span],
                            "via_ids": [v1.via_id, v2.via_id],
                            "is_critical_net": is_critical,
                        },
                    )
                )

    return findings


def check_diff_pair_via_asymmetry(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    snap = config.snap_tol_mm

    for dp in diff_pairs:
        p_vias = vias_by_net.get(dp.pos_net, [])
        n_vias = vias_by_net.get(dp.neg_net, [])
        if not p_vias and not n_vias:
            continue

        probe = f"{dp.name} {dp.pos_net} {dp.neg_net}"
        _, manifest_rule = _match_manifest_diff_rule([dp.name, dp.pos_net, dp.neg_net], config)
        manifest_cls = str((manifest_rule or {}).get("class") or "").strip().lower()
        _, skew_rule = _match_diff_rule(probe, DEFAULT_DIFF_SKEW_RULES)
        is_usb2 = (manifest_cls == "usb2") if manifest_cls else (skew_rule == "usb2")
        # Respect an explicit tighter --diff-via-pair-max-dist-mm (< 2.0 default) even on USB 2.0
        if is_usb2 and config.diff_via_pair_max_dist_mm >= 2.0 - EPS:
            max_dist = config.diff_via_pair_usb2_max_dist_mm
        else:
            max_dist = config.diff_via_pair_max_dist_mm

        # 1. Via count mismatch
        if len(p_vias) != len(n_vias):
            all_coords = [_round_pt(v.x, v.y) for v in (p_vias + n_vias)]
            findings.append(
                Finding(
                    check="diff_pair_via_asymmetry",
                    severity="ERROR",
                    net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                    layer="ALL",
                    message=(
                        f"Diff pair {dp.name} via count mismatch: "
                        f"{dp.pos_net}={len(p_vias)}, {dp.neg_net}={len(n_vias)}"
                    ),
                    coords_mm=all_coords,
                    details={
                        "kind": "via_count_mismatch",
                        "pair_name": dp.name,
                        "pos_net": dp.pos_net,
                        "neg_net": dp.neg_net,
                        "pos_via_count": len(p_vias),
                        "neg_via_count": len(n_vias),
                        "pos_via_ids": [v.via_id for v in p_vias],
                        "neg_via_ids": [v.via_id for v in n_vias],
                    },
                )
            )

        if not p_vias or not n_vias:
            continue

        # 2. Greedy nearest-neighbor pairing by Euclidean distance
        candidates: list[tuple[float, int, int]] = []
        for i, vp in enumerate(p_vias):
            for j, vn in enumerate(n_vias):
                candidates.append((math.hypot(vp.x - vn.x, vp.y - vn.y), i, j))
        candidates.sort(key=lambda item: item[0])

        used_p: set[int] = set()
        used_n: set[int] = set()
        p_segs = segments_by_net.get(dp.pos_net, [])
        n_segs = segments_by_net.get(dp.neg_net, [])

        for dist, i, j in candidates:
            if i in used_p or j in used_n:
                continue
            used_p.add(i)
            used_n.add(j)
            vp = p_vias[i]
            vn = n_vias[j]

            if dist > max_dist:
                findings.append(
                    Finding(
                        check="diff_pair_via_asymmetry",
                        severity="ERROR",
                        net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                        layer=vp.layer_span if vp.layer_span == vn.layer_span else f"{vp.layer_span}|{vn.layer_span}",
                        message=(
                            f"Diff pair {dp.name} unmatched/asymmetric vias: "
                            f"{dp.pos_net} ({vp.via_id}) and {dp.neg_net} ({vn.via_id}) "
                            f"are {dist:.2f} mm ({dist / MIL_TO_MM:.1f} mil) apart "
                            f"(> {max_dist:.2f} mm limit)"
                        ),
                        coords_mm=[_round_pt(vp.x, vp.y), _round_pt(vn.x, vn.y)],
                        details={
                            "kind": "unmatched_via_distance",
                            "pair_name": dp.name,
                            "pos_net": dp.pos_net,
                            "neg_net": dp.neg_net,
                            "distance_mm": round(dist, 4),
                            "distance_mil": round(dist / MIL_TO_MM, 2),
                            "threshold_mm": max_dist,
                            "pos_via_id": vp.via_id,
                            "neg_via_id": vn.via_id,
                        },
                    )
                )
            else:
                # Check paired layer transition parity
                p_layers = sorted(_via_connected_track_layers(vp, p_segs, snap))
                n_layers = sorted(_via_connected_track_layers(vn, n_segs, snap))
                span_mismatch = vp.layer_span != vn.layer_span
                track_layer_mismatch = bool(p_layers and n_layers and p_layers != n_layers)
                if span_mismatch or track_layer_mismatch:
                    findings.append(
                        Finding(
                            check="diff_pair_via_asymmetry",
                            severity="ERROR",
                            net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                            layer=f"{','.join(p_layers) or vp.layer_span}|{','.join(n_layers) or vn.layer_span}",
                            message=(
                                f"Diff pair {dp.name} paired via layer transition mismatch: "
                                f"{dp.pos_net} ({vp.via_id}: span={vp.layer_span}, layers={p_layers}) vs "
                                f"{dp.neg_net} ({vn.via_id}: span={vn.layer_span}, layers={n_layers})"
                            ),
                            coords_mm=[_round_pt(vp.x, vp.y), _round_pt(vn.x, vn.y)],
                            details={
                                "kind": "layer_transition_mismatch",
                                "pair_name": dp.name,
                                "pos_net": dp.pos_net,
                                "neg_net": dp.neg_net,
                                "distance_mm": round(dist, 4),
                                "pos_layer_span": vp.layer_span,
                                "neg_layer_span": vn.layer_span,
                                "pos_track_layers": p_layers,
                                "neg_track_layers": n_layers,
                                "pos_via_id": vp.via_id,
                                "neg_via_id": vn.via_id,
                            },
                        )
                    )

    return findings


def check_signal_via_count_limit(
    vias_by_net: dict[str, list[Via]],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    net_classes = _manifest_net_classes(config)
    for net, vias in sorted(vias_by_net.items()):
        if not vias or is_gnd_net(net, net_classes.get("gnd")) or is_power_net(net, config.power_net_patterns, net_classes.get("signal")):
            continue
        limit, rule_name = _match_via_count_limit(net, config)
        if limit is None:
            continue
        if len(vias) > limit:
            findings.append(
                Finding(
                    check="signal_via_count_limit",
                    severity="ERROR",
                    net=net,
                    layer="ALL",
                    message=(
                        f"Net {net} has {len(vias)} vias, exceeding limit of {limit} "
                        f"(rule={rule_name})"
                    ),
                    coords_mm=[_round_pt(v.x, v.y) for v in vias],
                    details={
                        "via_count": len(vias),
                        "max_vias": limit,
                        "rule": rule_name,
                        "via_ids": [v.via_id for v in vias],
                    },
                )
            )
    return findings


def check_gnd_stitching_via_distance(
    vias: list[Via],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    net_classes = _manifest_net_classes(config)
    gnd_vias = [v for v in vias if is_gnd_net(v.net, net_classes.get("gnd"))]
    if not gnd_vias:
        if config.report_info and vias:
            findings.append(
                Finding(
                    check="gnd_stitching_via_distance",
                    severity="INFO",
                    net="ALL",
                    layer="ALL",
                    message="Skipped gnd_stitching_via_distance: no GND vias present in board export",
                )
            )
        return findings

    err_mm = config.gnd_stitch_error_mm
    warn_mm = config.gnd_stitch_hs_warn_mm

    for v in sorted(vias, key=lambda item: (item.net, item.via_id)):
        if is_gnd_net(v.net, net_classes.get("gnd")) or is_power_net(v.net, config.power_net_patterns, net_classes.get("signal")):
            continue
        if any(
            fnmatch.fnmatchcase(v.net.upper(), pat.upper())
            for pat in config.gnd_stitch_exempt_patterns
        ):
            continue

        nearest_gnd = min(gnd_vias, key=lambda gv: math.hypot(v.x - gv.x, v.y - gv.y))
        dist_mm = math.hypot(v.x - nearest_gnd.x, v.y - nearest_gnd.y)
        dist_mil = dist_mm / MIL_TO_MM
        is_hs = is_high_speed_or_rf(v.net, diff_net_set)

        if dist_mm > err_mm:
            sev = "ERROR"
            limit_mm = err_mm
        elif is_hs and dist_mm > warn_mm:
            sev = "WARN"
            limit_mm = warn_mm
        else:
            continue

        findings.append(
            Finding(
                check="gnd_stitching_via_distance",
                severity=sev,
                net=v.net,
                layer=v.layer_span,
                message=(
                    f"Signal via {v.via_id} on net {v.net} is {dist_mm:.2f} mm "
                    f"({dist_mil:.1f} mil) from nearest GND via {nearest_gnd.via_id} "
                    f"(> {limit_mm:.2f} mm / {limit_mm / MIL_TO_MM:.1f} mil"
                    f"{', high-speed/diff-pair' if is_hs else ''})"
                ),
                coords_mm=[_round_pt(v.x, v.y), _round_pt(nearest_gnd.x, nearest_gnd.y)],
                details={
                    "via_id": v.via_id,
                    "nearest_gnd_via_id": nearest_gnd.via_id,
                    "nearest_gnd_net": nearest_gnd.net,
                    "distance_mm": round(dist_mm, 4),
                    "distance_mil": round(dist_mil, 2),
                    "threshold_mm": limit_mm,
                    "threshold_mil": round(limit_mm / MIL_TO_MM, 1),
                    "is_high_speed_or_diff": is_hs,
                },
            )
        )
    return findings


def check_single_layer_via_stub(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    snap = config.snap_tol_mm

    net_classes = _manifest_net_classes(config)
    for net, net_vias in sorted(vias_by_net.items()):
        if not net_vias or is_gnd_net(net, net_classes.get("gnd")) or is_power_net(net, config.power_net_patterns, net_classes.get("signal")):
            continue
        net_segs = segments_by_net.get(net, [])
        net_pads = pads_by_net.get(net, [])
        is_hs = is_high_speed_or_rf(net, diff_net_set)

        for v in net_vias:
            track_layers = _via_connected_track_layers(v, net_segs, snap)
            if len(track_layers) != 1:
                continue
            only_layer = next(iter(track_layers))
            touching_pads = _via_connected_pads(v, net_pads, snap)
            # Exempt if clearly connected to an opposite/different-layer pad or through-hole pad
            if any(p.is_through_hole or p.layer != only_layer for p in touching_pads):
                continue
            findings.append(
                Finding(
                    check="single_layer_via_stub",
                    severity="WARN",
                    net=net,
                    layer=only_layer,
                    message=(
                        f"Suspected stub/unrouted via {v.via_id} on net {net}: "
                        f"touches tracks on only layer {only_layer} with no opposite-side pad "
                        f"at ({v.x:.2f}, {v.y:.2f}) mm"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={
                        "via_id": v.via_id,
                        "layer": only_layer,
                        "layer_span": v.layer_span,
                        "is_high_speed_or_diff": is_hs,
                        "same_layer_pad_ids": [p.pad_id for p in touching_pads],
                    },
                )
            )
    return findings


def check_power_plane_via_transition(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    pours: list[Pour],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    if not pours:
        return []

    net_classes = _manifest_net_classes(config)
    non_gnd_pours_by_layer: dict[str, list[Pour]] = defaultdict(list)
    for pr in pours:
        if not is_gnd_net(pr.net, net_classes.get("gnd")):
            non_gnd_pours_by_layer[pr.layer].append(pr)
    if not non_gnd_pours_by_layer:
        return []

    findings: list[Finding] = []
    snap = config.snap_tol_mm

    for net, net_vias in sorted(vias_by_net.items()):
        if not net_vias or is_gnd_net(net, net_classes.get("gnd")) or is_power_net(
            net, config.power_net_patterns, net_classes.get("signal")
        ):
            continue
        if not is_high_speed_or_rf(net, diff_net_set):
            continue
        net_segs = segments_by_net.get(net, [])
        net_pads = pads_by_net.get(net, [])
        for v in net_vias:
            connected_layers = _via_connected_track_layers(v, net_segs, snap)
            for p in _via_connected_pads(v, net_pads, snap):
                if not p.is_through_hole:
                    connected_layers.add(p.layer)
            via_tol = max(snap, v.diameter * 0.5 + 0.15)
            hit_layers: list[str] = []
            hit_pours: list[Pour] = []
            for l in sorted(connected_layers):
                layer_pours = non_gnd_pours_by_layer.get(l, [])
                matched = [
                    pr for pr in layer_pours
                    if _pt_in_same_net_pour(v.x, v.y, l, [pr], via_tol)
                ]
                if matched:
                    hit_layers.append(l)
                    hit_pours.extend(matched)
            if not hit_layers:
                continue
            pour_nets = sorted({pr.net for pr in hit_pours})
            has_geom = any(pr.polygon is not None or pr.bbox is not None for pr in hit_pours)
            findings.append(
                Finding(
                    check="power_plane_via_transition",
                    severity="WARN",
                    net=net,
                    layer=",".join(hit_layers),
                    message=(
                        f"High-speed/diff-pair via {v.via_id} on net {net} transitions onto "
                        f"non-GND/mixed power layer(s) {','.join(hit_layers)} "
                        f"(pours: {','.join(pour_nets)})"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={
                        "via_id": v.via_id,
                        "layers": hit_layers,
                        "power_pour_nets": pour_nets,
                        "pour_geometry_present": has_geom,
                    },
                )
            )
    return findings


def check_via_pad_clearance(
    vias: list[Via],
    pads: list[Pad],
    config: CheckConfig,
) -> list[Finding]:
    if not vias or not pads:
        return []
    findings: list[Finding] = []
    clr = config.via_pad_clearance_mm

    net_classes = _manifest_net_classes(config)
    for v in vias:
        v_is_pwr_or_gnd = is_gnd_net(v.net, net_classes.get("gnd")) or is_power_net(
            v.net, config.power_net_patterns, net_classes.get("signal")
        )
        vr = v.diameter * 0.5
        hr = v.hole * 0.5
        for p in pads:
            same_net = bool(v.net and p.net and v.net == p.net)
            # For GND/power vias, only skip same-net pad clearances (never foreign-net pads!).
            if v_is_pwr_or_gnd and same_net:
                continue
            # Quick bbox reject accounting for pad rotation
            hx, hy = _pad_aabb_half_extents(p)
            if (
                abs(v.x - p.x) > hx + vr + clr
                or abs(v.y - p.y) > hy + vr + clr
            ):
                continue
            # Exempt intentional thermal-pad via arrays on same net
            if (
                same_net
                and max(p.width, p.height) >= config.thermal_pad_min_dim_mm
                and (p.width * p.height) >= (config.thermal_pad_min_dim_mm ** 2)
            ):
                continue
            copper_gap = _circle_to_pad_edge_dist(v.x, v.y, vr, p)
            if copper_gap >= clr - EPS:
                continue
            drill_gap = _circle_to_pad_edge_dist(v.x, v.y, hr, p)
            pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
            if drill_gap < 0.0:
                if same_net and v.via_fill == "pofv":
                    sev = "INFO"
                    kind = "drill_in_pad_pofv"
                elif same_net and _is_test_pad_no_paste(p):
                    sev = "WARN"
                    kind = "drill_in_pad"
                else:
                    sev = "ERROR"
                    kind = "drill_in_pad" if same_net else "drill_intrusion_foreign_pad"
            elif copper_gap <= 0.0 and not same_net:
                sev = "ERROR"
                kind = "via_short_foreign_pad"
            else:
                sev = "WARN"
                kind = "same_net_via_in_pad" if same_net else "via_to_pad_clearance"
            findings.append(
                Finding(
                    check="via_pad_clearance",
                    severity=sev,
                    net=v.net,
                    layer=p.layer,
                    message=(
                        f"{kind} for via {v.via_id} (net {v.net}) vs pad {pad_label} (net {p.net}): "
                        f"copper gap {copper_gap:.3f} mm (< {clr:.2f} mm), drill gap {drill_gap:.3f} mm"
                    ),
                    coords_mm=[_round_pt(v.x, v.y), _round_pt(p.x, p.y)],
                    details={
                        "kind": kind,
                        "via_id": v.via_id,
                        "pad_id": p.pad_id,
                        "pad_net": p.net,
                        "same_net": same_net,
                        "copper_gap_mm": round(copper_gap, 4),
                        "drill_gap_mm": round(drill_gap, 4),
                        "threshold_mm": clr,
                        "test_pad_no_paste": bool(same_net and drill_gap < 0.0 and _is_test_pad_no_paste(p)),
                    },
                )
            )
    return findings


def check_via_dfm_limits(
    vias: list[Via],
    pads_by_net: dict[str, list[Pad]],
    config: CheckConfig,
    all_pads: list[Pad] | None = None,
    layer_count: int = 2,
) -> list[Finding]:
    findings: list[Finding] = []
    for v in vias:
        if v.hole > 0 and v.hole + EPS < config.min_via_drill_mm:
            findings.append(
                Finding(
                    check="via_dfm_limits",
                    severity="ERROR",
                    net=v.net,
                    layer=v.layer_span,
                    message=(
                        f"Via {v.via_id} drill {v.hole:.3f} mm < min {config.min_via_drill_mm:.2f} mm"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={"metric": "drill", "via_id": v.via_id, "value_mm": round(v.hole, 4), "min_mm": config.min_via_drill_mm},
                )
            )
        if v.diameter > 0 and v.diameter + EPS < config.min_via_pad_mm:
            findings.append(
                Finding(
                    check="via_dfm_limits",
                    severity="ERROR",
                    net=v.net,
                    layer=v.layer_span,
                    message=(
                        f"Via {v.via_id} outer pad {v.diameter:.3f} mm < min {config.min_via_pad_mm:.2f} mm"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={"metric": "outer_diameter", "via_id": v.via_id, "value_mm": round(v.diameter, 4), "min_mm": config.min_via_pad_mm},
                )
            )
        err_ar = config.error_annular_ring_mm if config.error_annular_ring_mm is not None else config.min_annular_ring_mm
        warn_ar = config.warn_annular_ring_mm
        annular = 0.5 * (v.diameter - v.hole)
        if v.diameter > 0 and v.hole > 0:
            if annular + config.annular_ring_tol_mm < err_ar:
                findings.append(
                    Finding(
                        check="via_dfm_limits",
                        severity="ERROR",
                        net=v.net,
                        layer=v.layer_span,
                        message=(
                            f"Via {v.via_id} annular ring {annular:.3f} mm < min {err_ar:.3f} mm"
                            f" (fab_preset={config.fab_preset})"
                        ),
                        coords_mm=[_round_pt(v.x, v.y)],
                        details={
                            "metric": "annular_ring",
                            "via_id": v.via_id,
                            "value_mm": round(annular, 4),
                            "min_mm": err_ar,
                            "fab_preset": config.fab_preset,
                        },
                    )
                )
            elif annular + config.annular_ring_tol_mm < warn_ar:
                findings.append(
                    Finding(
                        check="via_dfm_limits",
                        severity="WARN",
                        net=v.net,
                        layer=v.layer_span,
                        message=(
                            f"Via {v.via_id} annular ring {annular:.3f} mm < recommended {warn_ar:.3f} mm"
                            f" (fab_preset={config.fab_preset}, error limit {err_ar:.3f} mm)"
                        ),
                        coords_mm=[_round_pt(v.x, v.y)],
                        details={
                            "metric": "annular_ring",
                            "via_id": v.via_id,
                            "value_mm": round(annular, 4),
                            "warn_min_mm": warn_ar,
                            "error_min_mm": err_ar,
                            "fab_preset": config.fab_preset,
                        },
                    )
                )
        if (
            v.plugged is True
            and v.hole > 0.50 + EPS
        ):
            findings.append(
                Finding(
                    check="via_dfm_limits",
                    severity="WARN",
                    net=v.net,
                    layer=v.layer_span,
                    message=(
                        f"Plugged via {v.via_id} drill {v.hole:.3f} mm > 0.50 mm max plugged drill"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={"metric": "plugged_via_drill", "via_id": v.via_id, "value_mm": round(v.hole, 4), "max_mm": 0.50},
                )
            )
        if (
            v.hole > config.max_thermal_via_drill_mm + EPS
            and _via_on_thermal_pad(v, pads_by_net.get(v.net, []), config.thermal_pad_min_dim_mm)
        ):
            findings.append(
                Finding(
                    check="via_dfm_limits",
                    severity="WARN",
                    net=v.net,
                    layer=v.layer_span,
                    message=(
                        f"Thermal-pad via {v.via_id} drill {v.hole:.3f} mm > {config.max_thermal_via_drill_mm:.2f} mm "
                        f"(solder-wicking risk unless POFV filled/capped)"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={"metric": "thermal_via_drill", "via_id": v.via_id, "value_mm": round(v.hole, 4), "max_mm": config.max_thermal_via_drill_mm},
                )
            )
    # PTH component pad annular ring check
    pth_min_ar = 0.15 if layer_count >= 4 else 0.18
    pad_pool = all_pads if all_pads is not None else [p for plist in pads_by_net.values() for p in plist]
    for p in pad_pool:
        if not (p.is_through_hole and p.plated and p.hole_diameter > 0 and p.width > 0 and p.height > 0):
            continue
        pth_ar = 0.5 * (min(p.width, p.height) - p.hole_diameter)
        if pth_ar + config.annular_ring_tol_mm < pth_min_ar:
            pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
            findings.append(
                Finding(
                    check="via_dfm_limits",
                    severity="ERROR",
                    net=p.net,
                    layer=p.layer,
                    message=(
                        f"PTH pad {pad_label} annular ring {pth_ar:.3f} mm < min {pth_min_ar:.2f} mm "
                        f"({layer_count}-layer)"
                    ),
                    coords_mm=[_round_pt(p.x, p.y)],
                    details={
                        "metric": "pth_annular_ring",
                        "pad_id": p.pad_id,
                        "value_mm": round(pth_ar, 4),
                        "min_mm": pth_min_ar,
                        "layer_count": layer_count,
                    },
                )
            )
    return findings


def _crystal_pair_key(net: str) -> tuple[str, str] | None:
    """Return (group_key, 'in'|'out') if net looks like a paired XIN/XOUT crystal net."""
    u = net.upper().strip()
    for suf_in, suf_out in (
        ("_XIN", "_XOUT"),
        ("_X_IN", "_X_OUT"),
        ("_XTAL_IN", "_XTAL_OUT"),
        ("_OSC_IN", "_OSC_OUT"),
        ("_HSE_IN", "_HSE_OUT"),
        ("_LSE_IN", "_LSE_OUT"),
        ("_IN", "_OUT"),
        ("XIN", "XOUT"),
    ):
        if u.endswith(suf_in):
            return (u[: -len(suf_in)] or "XTAL", "in")
        if u.endswith(suf_out):
            return (u[: -len(suf_out)] or "XTAL", "out")
    return None


def _pour_area_mm2(pr: Pour) -> float:
    if pr.polygon is not None and len(pr.polygon) >= 3:
        n = len(pr.polygon)
        area = 0.0
        for i in range(n):
            x1, y1 = pr.polygon[i]
            x2, y2 = pr.polygon[(i + 1) % n]
            area += x1 * y2 - x2 * y1
        return abs(area) * 0.5
    if pr.bbox is not None:
        x0, y0, x1, y1 = pr.bbox
        return abs(x1 - x0) * abs(y1 - y0)
    return 0.0


def _is_outer_layer(layer: str) -> bool:
    return layer.strip().lower() in ("top", "bottom", "toplayer", "bottomlayer", "f.cu", "b.cu", "l1", "l2")


def check_crystal_layout(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    config: CheckConfig,
    pads: list[Pad] | None = None,
    components: list[Component] | None = None,
    pours: list[Pour] | None = None,
) -> list[Finding]:
    findings: list[Finding] = []
    net_classes = _manifest_net_classes(config)
    all_nets = sorted(set(segments_by_net.keys()) | set(vias_by_net.keys()))
    crystal_nets: list[str] = []
    pair_map: dict[str, dict[str, tuple[str, float, set[str]]]] = defaultdict(dict)

    for net in all_nets:
        if is_gnd_net(net, net_classes.get("gnd")) or is_power_net(net, config.power_net_patterns, net_classes.get("signal")):
            continue
        if not CRYSTAL_NET_RE.search(net):
            continue
        crystal_nets.append(net)
        net_vias = vias_by_net.get(net, [])
        if net_vias:
            findings.append(
                Finding(
                    check="crystal_layout_check",
                    severity="ERROR",
                    net=net,
                    layer="ALL",
                    message=f"Crystal/oscillator net {net} has {len(net_vias)} via(s) (must be 0 vias)",
                    coords_mm=[_round_pt(v.x, v.y) for v in net_vias],
                    details={"kind": "crystal_via", "via_count": len(net_vias), "via_ids": [v.via_id for v in net_vias]},
                )
            )
        net_segs = segments_by_net.get(net, [])
        total_len = sum(s.length for s in net_segs)
        if total_len > config.crystal_max_len_mm + EPS:
            findings.append(
                Finding(
                    check="crystal_layout_check",
                    severity="WARN",
                    net=net,
                    layer="ALL",
                    message=(
                        f"Crystal/oscillator net {net} total length {total_len:.2f} mm "
                        f"> {config.crystal_max_len_mm:.2f} mm limit"
                    ),
                    details={"kind": "crystal_length", "total_length_mm": round(total_len, 3), "limit_mm": config.crystal_max_len_mm},
                )
            )
        pk = _crystal_pair_key(net)
        if pk is not None and net_segs:
            grp, side = pk
            pair_map[grp][side] = (net, total_len, {s.layer for s in net_segs})

    # (a) Paired XIN/XOUT length symmetry & same-layer routing
    for grp, sides in sorted(pair_map.items()):
        if "in" not in sides or "out" not in sides:
            continue
        in_net, in_len, in_layers = sides["in"]
        out_net, out_len, out_layers = sides["out"]
        if abs(in_len - out_len) > 2.0 + EPS:
            findings.append(
                Finding(
                    check="crystal_layout_check",
                    severity="WARN",
                    net=f"{in_net}/{out_net}",
                    layer="ALL",
                    message=(
                        f"Crystal pair {in_net}/{out_net} length mismatch: "
                        f"{in_len:.2f} mm vs {out_len:.2f} mm (|dL|={abs(in_len - out_len):.2f} mm > 2.0 mm)"
                    ),
                    details={
                        "kind": "crystal_pair_length_mismatch",
                        "in_net": in_net,
                        "out_net": out_net,
                        "in_length_mm": round(in_len, 3),
                        "out_length_mm": round(out_len, 3),
                    },
                )
            )
        if in_layers and out_layers and not (in_layers & out_layers):
            findings.append(
                Finding(
                    check="crystal_layout_check",
                    severity="WARN",
                    net=f"{in_net}/{out_net}",
                    layer=f"{','.join(sorted(in_layers))}|{','.join(sorted(out_layers))}",
                    message=(
                        f"Crystal pair {in_net}/{out_net} routed on different layers: "
                        f"{sorted(in_layers)} vs {sorted(out_layers)}"
                    ),
                    details={
                        "kind": "crystal_pair_layer_mismatch",
                        "in_net": in_net,
                        "out_net": out_net,
                        "in_layers": sorted(in_layers),
                        "out_layers": sorted(out_layers),
                    },
                )
            )

    # (b) Adjacent-layer keepout beneath crystal component bbox / XIN-XOUT loop
    crystal_net_set = set(crystal_nets)
    comp_by_ref = {c.ref: c for c in (components or ())}
    crystal_comps = [
        c for c in (components or ())
        if re.match(r"^(?:Y|XTAL|X)\d+$", c.ref.strip(), re.IGNORECASE)
    ]
    if crystal_net_set:
        keepout_boxes: list[tuple[float, float, float, float, str, str]] = []  # x0, y0, x1, y1, crystal_layer, label
        for cc in crystal_comps:
            hw, hh = cc.width * 0.5, cc.height * 0.5
            if hw > 0 and hh > 0:
                c_layer = "Top" if cc.side == "top" else ("Bottom" if cc.side == "bottom" else "ALL")
                keepout_boxes.append((cc.x - hw, cc.y - hh, cc.x + hw, cc.y + hh, c_layer, cc.ref))
        if not keepout_boxes:
            for cn in crystal_nets:
                csegs = segments_by_net.get(cn, [])
                if not csegs:
                    continue
                xs = [pt for s in csegs for pt in (s.sx, s.ex)]
                ys = [pt for s in csegs for pt in (s.sy, s.ey)]
                keepout_boxes.append((min(xs), min(ys), max(xs), max(ys), csegs[0].layer, cn))

        seen_keepout: set[tuple[str, str, str]] = set()
        for fnet, fsegs in sorted(segments_by_net.items()):
            if fnet in crystal_net_set:
                continue
            if is_gnd_net(fnet, net_classes.get("gnd")):
                continue
            is_aggressor = bool(SW_BST_NET_RE.match(fnet.strip()) or HIGH_SPEED_NET_RE.search(fnet))
            for s in fsegs:
                sx0, sx1 = min(s.sx, s.ex), max(s.sx, s.ex)
                sy0, sy1 = min(s.sy, s.ey), max(s.sy, s.ey)
                for x0, y0, x1, y1, c_layer, label in keepout_boxes:
                    if c_layer != "ALL" and s.layer == c_layer:
                        continue
                    if sx1 < x0 or sx0 > x1 or sy1 < y0 or sy0 > y1:
                        continue
                    key = (label, fnet, s.layer)
                    if key in seen_keepout:
                        continue
                    seen_keepout.add(key)
                    sev = "ERROR" if is_aggressor else "WARN"
                    findings.append(
                        Finding(
                            check="crystal_layout_check",
                            severity=sev,
                            net=fnet,
                            layer=s.layer,
                            message=(
                                f"Foreign {'aggressor ' if is_aggressor else ''}trace {s.seg_id} (net {fnet}) "
                                f"runs under crystal keepout {label} on layer {s.layer}"
                            ),
                            coords_mm=[_round_pt(0.5 * (s.sx + s.ex), 0.5 * (s.sy + s.ey))],
                            details={
                                "kind": "crystal_keepout_violation",
                                "crystal_label": label,
                                "segment_id": s.seg_id,
                                "is_aggressor": is_aggressor,
                            },
                        )
                    )

    # (c) Crystal and load capacitors on the same board side
    if crystal_comps and pads:
        for cc in crystal_comps:
            if cc.side not in ("top", "bottom"):
                continue
            c_nets = {p.net for p in pads if p.comp == cc.ref and p.net and CRYSTAL_NET_RE.search(p.net)}
            if not c_nets:
                continue
            for p in pads:
                if not p.comp or p.comp == cc.ref or p.net not in c_nets:
                    continue
                if not re.match(r"^C\d+$", p.comp.strip(), re.IGNORECASE):
                    continue
                cap = comp_by_ref.get(p.comp)
                if cap is None or cap.side not in ("top", "bottom"):
                    continue
                if cap.side != cc.side:
                    findings.append(
                        Finding(
                            check="crystal_layout_check",
                            severity="WARN",
                            net=p.net,
                            layer=f"{cc.side}|{cap.side}",
                            message=(
                                f"Crystal {cc.ref} ({cc.side}) and load cap {cap.ref} ({cap.side}) "
                                f"are on opposite board sides"
                            ),
                            coords_mm=[_round_pt(cc.x, cc.y), _round_pt(cap.x, cap.y)],
                            details={
                                "kind": "crystal_load_cap_opposite_side",
                                "crystal_ref": cc.ref,
                                "cap_ref": cap.ref,
                                "crystal_side": cc.side,
                                "cap_side": cap.side,
                            },
                        )
                    )
    return findings


def check_sw_bst_vias(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pours: list[Pour] | None = None,
    pads: list[Pad] | None = None,
    raw: dict[str, Any] | None = None,
    config: CheckConfig | None = None,
) -> list[Finding]:
    findings: list[Finding] = []
    max_sw_area = config.max_sw_area_mm2 if config is not None else 25.0
    sw_area_overrides: dict[str, float] = {}
    if isinstance(raw, dict):
        ps_list = raw.get("power_stages") or raw.get("powerStages") or []
        if isinstance(ps_list, list):
            for ps in ps_list:
                if isinstance(ps, dict) and ps.get("max_sw_area_mm2") is not None:
                    sw_net = str(ps.get("sw_net") or ps.get("net") or "").strip().upper()
                    try:
                        val = float(ps["max_sw_area_mm2"])
                    except (TypeError, ValueError):
                        continue
                    if sw_net:
                        sw_area_overrides[sw_net] = val
                    else:
                        max_sw_area = val

    pours_by_net: dict[str, list[Pour]] = defaultdict(list)
    for pr in pours or ():
        pours_by_net[pr.net].append(pr)

    pads_by_net: dict[str, list[Pad]] = defaultdict(list)
    for p in pads or ():
        pads_by_net[p.net].append(p)

    all_nets = sorted(set(segments_by_net.keys()) | set(vias_by_net.keys()) | set(pours_by_net.keys()))
    for net in all_nets:
        if not SW_BST_NET_RE.match(net.strip()):
            continue
        net_vias = vias_by_net.get(net, [])
        if net_vias:
            findings.append(
                Finding(
                    check="sw_bst_via_check",
                    severity="ERROR",
                    net=net,
                    layer="ALL",
                    message=f"Switching node/bootstrap net {net} has {len(net_vias)} via(s) (keep single-layer, 0 vias)",
                    coords_mm=[_round_pt(v.x, v.y) for v in net_vias],
                    details={"kind": "sw_bst_via", "via_count": len(net_vias), "via_ids": [v.via_id for v in net_vias]},
                )
            )
        layers = sorted({s.layer for s in segments_by_net.get(net, [])})
        if len(layers) > 1:
            findings.append(
                Finding(
                    check="sw_bst_via_check",
                    severity="WARN",
                    net=net,
                    layer=",".join(layers),
                    message=f"Switching node/bootstrap net {net} spans multiple layers: {','.join(layers)}",
                    details={"kind": "sw_bst_multilayer", "layers": layers},
                )
            )
        # SW pour area check
        net_pours = pours_by_net.get(net, [])
        if net_pours:
            total_area = sum(_pour_area_mm2(pr) for pr in net_pours)
            limit = sw_area_overrides.get(net.upper().strip(), max_sw_area)
            if total_area > limit + EPS:
                findings.append(
                    Finding(
                        check="sw_bst_via_check",
                        severity="WARN",
                        net=net,
                        layer=",".join(sorted({pr.layer for pr in net_pours})),
                        message=(
                            f"Switching node {net} pour area {total_area:.1f} mm² > "
                            f"{limit:.1f} mm² limit (EMI antenna risk)"
                        ),
                        details={
                            "kind": "sw_pour_area_excessive",
                            "area_mm2": round(total_area, 2),
                            "limit_mm2": limit,
                        },
                    )
                )
        # Non-Kelvin test-point pads attached to SW
        for p in pads_by_net.get(net, []):
            is_tp = p.is_test_pad or bool(p.comp and _TEST_PAD_REF_RE.match(p.comp.strip()))
            if is_tp and "KELVIN" not in net.upper() and "SENSE" not in net.upper():
                pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
                findings.append(
                    Finding(
                        check="sw_bst_via_check",
                        severity="WARN",
                        net=net,
                        layer=p.layer,
                        message=(
                            f"Test point {pad_label} attached directly to noisy switching node {net}"
                        ),
                        coords_mm=[_round_pt(p.x, p.y)],
                        details={"kind": "sw_test_point_attached", "pad_id": p.pad_id, "comp": p.comp},
                    )
                )
    return findings


def check_drill_to_copper_and_hole_to_hole(
    vias: list[Via],
    pads: list[Pad],
    segments: list[Segment],
    config: CheckConfig,
) -> list[Finding]:
    """Check drill-to-foreign-track (>=0.20 mm via/NPTH, >=0.28 mm PTH) and hole-to-hole (>=0.20 mm)."""
    findings: list[Finding] = []
    # Collect all drilled holes: (x, y, drill_mm, net, kind, label)
    holes: list[tuple[float, float, float, str, str, str]] = []
    for v in vias:
        if v.hole > 0:
            holes.append((v.x, v.y, v.hole, v.net, "via", v.via_id))
    for p in pads:
        if p.is_through_hole and p.hole_diameter > 0:
            kind = "pth" if p.plated else "npth"
            label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
            holes.append((p.x, p.y, p.hole_diameter, p.net, kind, label))

    if not holes:
        return []

    cell = 1.0
    # 1. Hole-to-hole (wall-to-wall >= 0.20 mm for BOTH foreign and same-net)
    min_h2h = 0.20
    hgrid: dict[tuple[int, int], list[int]] = defaultdict(list)
    for idx, (hx, hy, hd, _, _, _) in enumerate(holes):
        reach = hd * 0.5 + min_h2h + 0.1
        x0 = int(math.floor((hx - reach) / cell))
        x1 = int(math.floor((hx + reach) / cell))
        y0 = int(math.floor((hy - reach) / cell))
        y1 = int(math.floor((hy + reach) / cell))
        for gx in range(x0, x1 + 1):
            for gy in range(y0, y1 + 1):
                hgrid[(gx, gy)].append(idx)

    seen_hh: set[tuple[int, int]] = set()
    for bucket in hgrid.values():
        bn = len(bucket)
        if bn < 2:
            continue
        for bi in range(bn):
            i = bucket[bi]
            x1, y1, d1, n1, k1, l1 = holes[i]
            for bj in range(bi + 1, bn):
                j = bucket[bj]
                pk = (i, j) if i < j else (j, i)
                if pk in seen_hh:
                    continue
                seen_hh.add(pk)
                x2, y2, d2, n2, k2, l2 = holes[j]
                gap = math.hypot(x1 - x2, y1 - y2) - (d1 + d2) * 0.5
                if gap + EPS < min_h2h:
                    same_net = bool(n1 and n2 and n1 == n2)
                    findings.append(
                        Finding(
                            check="drill_to_copper_and_hole_to_hole",
                            severity="ERROR",
                            net=n1 if same_net else f"{n1 or 'UNASSIGNED'}/{n2 or 'UNASSIGNED'}",
                            layer="ALL",
                            message=(
                                f"Hole-to-hole wall clearance {gap:.3f} mm < {min_h2h:.2f} mm: "
                                f"{k1} {l1} ({n1}) vs {k2} {l2} ({n2})"
                                + (" (same-net)" if same_net else "")
                            ),
                            coords_mm=[_round_pt(x1, y1), _round_pt(x2, y2)],
                            details={
                                "kind": "hole_to_hole",
                                "hole_a": l1,
                                "hole_b": l2,
                                "same_net": same_net,
                                "gap_mm": round(gap, 4),
                                "threshold_mm": min_h2h,
                            },
                        )
                    )

    # 2. Drill-to-foreign-track
    if segments:
        sgrid: dict[tuple[int, int], list[int]] = defaultdict(list)
        for sidx, s in enumerate(segments):
            reach = s.width * 0.5 + 0.35
            x0 = int(math.floor((min(s.sx, s.ex) - reach) / cell))
            x1 = int(math.floor((max(s.sx, s.ex) + reach) / cell))
            y0 = int(math.floor((min(s.sy, s.ey) - reach) / cell))
            y1 = int(math.floor((max(s.sy, s.ey) + reach) / cell))
            for gx in range(x0, x1 + 1):
                for gy in range(y0, y1 + 1):
                    sgrid[(gx, gy)].append(sidx)

        seen_dt: set[tuple[int, int]] = set()
        for hidx, (hx, hy, hd, hnet, hkind, hlabel) in enumerate(holes):
            req = 0.28 if hkind == "pth" else 0.20
            hr = hd * 0.5
            reach = hr + req + 0.1
            x0 = int(math.floor((hx - reach) / cell))
            x1 = int(math.floor((hx + reach) / cell))
            y0 = int(math.floor((hy - reach) / cell))
            y1 = int(math.floor((hy + reach) / cell))
            for gx in range(x0, x1 + 1):
                for gy in range(y0, y1 + 1):
                    for sidx in sgrid.get((gx, gy), ()):
                        dt_key = (hidx, sidx)
                        if dt_key in seen_dt:
                            continue
                        seen_dt.add(dt_key)
                        s = segments[sidx]
                        if hnet and s.net == hnet:
                            continue
                        d = _point_to_seg_dist(hx, hy, s.sx, s.sy, s.ex, s.ey)
                        gap = d - hr - s.width * 0.5
                        if gap + EPS < req:
                            findings.append(
                                Finding(
                                    check="drill_to_copper_and_hole_to_hole",
                                    severity="ERROR",
                                    net=f"{hnet or 'UNASSIGNED'}/{s.net}",
                                    layer=s.layer,
                                    message=(
                                        f"Drill-to-copper clearance {gap:.3f} mm < {req:.2f} mm on layer {s.layer}: "
                                        f"{hkind} {hlabel} ({hnet}) vs trace {s.seg_id} ({s.net})"
                                    ),
                                    coords_mm=[_round_pt(hx, hy)],
                                    details={
                                        "kind": "drill_to_copper",
                                        "hole_kind": hkind,
                                        "hole_id": hlabel,
                                        "segment_id": s.seg_id,
                                        "gap_mm": round(gap, 4),
                                        "threshold_mm": req,
                                    },
                                )
                            )
    return findings


def _is_blind_or_microvia(v: Via) -> bool:
    sp = (v.layer_span or "").lower()
    if any(tok in sp for tok in ("micro", "blind", "buried", "laser", "uv")):
        return True
    if "->" in sp and "through" not in sp:
        parts = [p.strip() for p in sp.split("->") if p.strip()]
        if len(parts) == 2 and parts[0] != parts[1]:
            return True
    return False


def _stackup_dielectric_mm(raw: dict[str, Any]) -> float | None:
    if not isinstance(raw, dict):
        return None
    st = raw.get("stackup")
    if isinstance(st, dict):
        for k in ("dielectric_mm", "prepreg_mm", "microvia_dielectric_mm"):
            if st.get(k) is not None:
                try:
                    v = float(st[k])
                    if v > 0:
                        return v
                except (TypeError, ValueError):
                    pass
    if isinstance(st, list):
        for item in st:
            if isinstance(item, dict):
                t = str(item.get("type") or item.get("kind") or "").lower()
                if "prepreg" in t or "dielectric" in t:
                    for k in ("thickness_mm", "thickness", "h_mm"):
                        if item.get(k) is not None:
                            try:
                                v = float(item[k])
                                if v > 0:
                                    return v
                            except (TypeError, ValueError):
                                pass
    return None


def check_bga_vip_without_pofv_and_microvia(
    vias: list[Via],
    pads: list[Pad],
    segments: list[Segment],
    components: list[Component],
    raw: dict[str, Any],
    config: CheckConfig,
) -> list[Finding]:
    """Check BGA via-in-pad POFV, dog-bone trace length, microvia drill <= 0.10 mm, and aspect ratio <= 0.75."""
    findings: list[Finding] = []
    bga_refs = _detect_bga_comps(components, pads)
    bga_pads = [p for p in pads if p.comp in bga_refs]

    # 1. BGA VIP without POFV & dog-bone trace length
    if bga_pads and vias:
        vias_by_net: dict[str, list[Via]] = defaultdict(list)
        for v in vias:
            vias_by_net[v.net].append(v)
        segs_by_net: dict[str, list[Segment]] = defaultdict(list)
        for s in segments:
            segs_by_net[s.net].append(s)

        for p in bga_pads:
            if not p.net:
                continue
            pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
            for v in vias_by_net.get(p.net, []):
                dist = math.hypot(v.x - p.x, v.y - p.y)
                if dist > 1.5:
                    continue
                drill_gap = _circle_to_pad_edge_dist(v.x, v.y, v.hole * 0.5, p)
                if drill_gap < 0.0:
                    if v.via_fill != "pofv":
                        findings.append(
                            Finding(
                                check="bga_vip_without_pofv_and_microvia",
                                severity="ERROR",
                                net=p.net,
                                layer=p.layer,
                                message=(
                                    f"BGA pad {pad_label} has via-in-pad {v.via_id} without POFV "
                                    f"(via_fill='{v.via_fill or 'none'}')"
                                ),
                                coords_mm=[_round_pt(v.x, v.y)],
                                details={
                                    "kind": "bga_vip_without_pofv",
                                    "pad_id": p.pad_id,
                                    "via_id": v.via_id,
                                    "via_fill": v.via_fill,
                                },
                            )
                        )
                else:
                    # Dog-bone check: find same-net segment connecting pad and via
                    copper_gap = _circle_to_pad_edge_dist(v.x, v.y, v.diameter * 0.5, p)
                    if 0.0 <= copper_gap < 0.127 - EPS:
                        # Check if connected by a trace segment
                        connected = False
                        dogbone_len = copper_gap
                        for s in segs_by_net.get(p.net, []):
                            if s.layer != p.layer:
                                continue
                            d_p = min(math.hypot(s.sx - p.x, s.sy - p.y), math.hypot(s.ex - p.x, s.ey - p.y))
                            d_v = min(math.hypot(s.sx - v.x, s.sy - v.y), math.hypot(s.ex - v.x, s.ey - v.y))
                            if d_p <= max(p.width, p.height) * 0.5 + 0.15 and d_v <= v.diameter * 0.5 + 0.15:
                                connected = True
                                dogbone_len = min(dogbone_len, s.length) if s.length > 0 else copper_gap
                                break
                        if connected:
                            sev = "ERROR" if dogbone_len + EPS < 0.076 else "WARN"
                            limit = 0.076 if sev == "ERROR" else 0.127
                            findings.append(
                                Finding(
                                    check="bga_vip_without_pofv_and_microvia",
                                    severity=sev,
                                    net=p.net,
                                    layer=p.layer,
                                    message=(
                                        f"BGA dog-bone trace {pad_label}->{v.via_id} length {dogbone_len:.3f} mm "
                                        f"< {limit:.3f} mm"
                                    ),
                                    coords_mm=[_round_pt(p.x, p.y), _round_pt(v.x, v.y)],
                                    details={
                                        "kind": "bga_dogbone_too_short",
                                        "pad_id": p.pad_id,
                                        "via_id": v.via_id,
                                        "dogbone_len_mm": round(dogbone_len, 4),
                                        "limit_mm": limit,
                                    },
                                )
                            )

    # 2. Blind / microvia drill & aspect ratio
    dielectric_mm = _stackup_dielectric_mm(raw)
    for v in vias:
        if not _is_blind_or_microvia(v):
            continue
        if v.hole > 0.10 + EPS:
            findings.append(
                Finding(
                    check="bga_vip_without_pofv_and_microvia",
                    severity="WARN",
                    net=v.net,
                    layer=v.layer_span,
                    message=(
                        f"Microvia/blind via {v.via_id} drill {v.hole:.3f} mm > 0.10 mm typical laser microvia limit"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={
                        "kind": "microvia_drill_limit",
                        "via_id": v.via_id,
                        "drill_mm": round(v.hole, 4),
                        "limit_mm": 0.10,
                    },
                )
            )
        if dielectric_mm is not None and v.hole > 0:
            ar = dielectric_mm / v.hole
            if ar > 0.75 + EPS:
                findings.append(
                    Finding(
                        check="bga_vip_without_pofv_and_microvia",
                        severity="WARN",
                        net=v.net,
                        layer=v.layer_span,
                        message=(
                            f"Microvia {v.via_id} aspect ratio {ar:.2f} > 0.75 "
                            f"(dielectric {dielectric_mm:.3f} mm / drill {v.hole:.3f} mm)"
                        ),
                        coords_mm=[_round_pt(v.x, v.y)],
                        details={
                            "kind": "microvia_aspect_ratio",
                            "via_id": v.via_id,
                            "aspect_ratio": round(ar, 3),
                            "dielectric_mm": dielectric_mm,
                            "drill_mm": round(v.hole, 4),
                            "max_aspect_ratio": 0.75,
                        },
                    )
                )
    return findings


def _thermal_pad_vias(p: Pad, vias: list[Via]) -> list[Via]:
    out: list[Via] = []
    for v in vias:
        if p.net and v.net and v.net != p.net:
            continue
        lx, ly = _pad_local_coords(v.x, v.y, p)
        if abs(lx) <= p.width * 0.5 + 0.15 and abs(ly) <= p.height * 0.5 + 0.15:
            out.append(v)
    return out


def check_thermal_via_array_density(
    vias: list[Via],
    pads: list[Pad],
    components: list[Component],
    config: CheckConfig,
) -> list[Finding]:
    """Flag exposed QFN/DFN/PowerPAD thermal pads with 0 thermal vias."""
    comp_by_ref = {c.ref: c for c in components}
    findings: list[Finding] = []
    for p in pads:
        if not _is_exposed_thermal_pad(p, comp_by_ref, config.thermal_pad_min_dim_mm):
            continue
        tvs = _thermal_pad_vias(p, vias)
        if len(tvs) == 0:
            pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
            findings.append(
                Finding(
                    check="thermal_via_array_density",
                    severity="WARN",
                    net=p.net,
                    layer=p.layer,
                    message=(
                        f"Exposed thermal pad {pad_label} ({p.width:.2f}x{p.height:.2f} mm) has 0 thermal vias"
                    ),
                    coords_mm=[_round_pt(p.x, p.y)],
                    details={
                        "kind": "no_thermal_vias",
                        "pad_id": p.pad_id,
                        "via_count": 0,
                        "area_mm2": round(p.width * p.height, 2),
                    },
                )
            )
    return findings


def check_qfn_thermal_via_pitch_and_tenting(
    vias: list[Via],
    pads: list[Pad],
    pours: list[Pour],
    components: list[Component],
    config: CheckConfig,
) -> list[Finding]:
    """Check thermal via pitch (0.65-1.5 mm), tenting vs POFV, and direct vs spoke pour connection."""
    comp_by_ref = {c.ref: c for c in components}
    findings: list[Finding] = []
    for p in pads:
        if not _is_exposed_thermal_pad(p, comp_by_ref, config.thermal_pad_min_dim_mm):
            continue
        pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
        tvs = _thermal_pad_vias(p, vias)

        # (b) Pitch check when >= 2 vias
        if len(tvs) >= 2:
            nn_dists: list[float] = []
            for i in range(len(tvs)):
                best = min(
                    math.hypot(tvs[i].x - tvs[j].x, tvs[i].y - tvs[j].y)
                    for j in range(len(tvs)) if j != i
                )
                nn_dists.append(best)
            min_pitch = min(nn_dists)
            max_pitch = max(nn_dists)
            if min_pitch + EPS < 0.65 or max_pitch > 1.50 + EPS:
                findings.append(
                    Finding(
                        check="qfn_thermal_via_pitch_and_tenting",
                        severity="WARN",
                        net=p.net,
                        layer=p.layer,
                        message=(
                            f"Thermal pad {pad_label} via pitch out of 0.65-1.50 mm range "
                            f"(min={min_pitch:.2f} mm, max={max_pitch:.2f} mm, n={len(tvs)})"
                        ),
                        coords_mm=[_round_pt(p.x, p.y)],
                        details={
                            "kind": "thermal_via_pitch",
                            "pad_id": p.pad_id,
                            "min_pitch_mm": round(min_pitch, 4),
                            "max_pitch_mm": round(max_pitch, 4),
                            "via_count": len(tvs),
                        },
                    )
                )

        # (c) Tented without POFV (solder voiding risk)
        for v in tvs:
            if v.tented is True and v.via_fill != "pofv":
                findings.append(
                    Finding(
                        check="qfn_thermal_via_pitch_and_tenting",
                        severity="WARN",
                        net=p.net,
                        layer=v.layer_span,
                        message=(
                            f"Thermal via {v.via_id} in pad {pad_label} is tented without POFV "
                            f"(solder voiding / trapped-gas risk)"
                        ),
                        coords_mm=[_round_pt(v.x, v.y)],
                        details={
                            "kind": "thermal_via_tented_no_pofv",
                            "pad_id": p.pad_id,
                            "via_id": v.via_id,
                            "via_fill": v.via_fill,
                        },
                    )
                )

        # (d) Inner/bottom plane spoke/thermal_relief connection under thermal pad
        for pr in pours:
            if pr.net != p.net or pr.layer == p.layer:
                continue
            if pr.connect_mode not in ("spoke", "thermal_relief", "relief"):
                continue
            if _pt_in_same_net_pour(p.x, p.y, pr.layer, [pr], max(p.width, p.height) * 0.5):
                findings.append(
                    Finding(
                        check="qfn_thermal_via_pitch_and_tenting",
                        severity="WARN",
                        net=p.net,
                        layer=pr.layer,
                        message=(
                            f"Thermal pad {pad_label} connects to plane {pr.pour_id} on {pr.layer} "
                            f"with '{pr.connect_mode}' (use solid 360-deg direct connect)"
                        ),
                        coords_mm=[_round_pt(p.x, p.y)],
                        details={
                            "kind": "thermal_plane_spoke_connect",
                            "pad_id": p.pad_id,
                            "pour_id": pr.pour_id,
                            "connect_mode": pr.connect_mode,
                        },
                    )
                )
    return findings


def _cluster_vias_by_radius(vias: list[Via], radius_mm: float = 2.5) -> list[list[Via]]:
    """Group same-net vias into connected components using Euclidean distance <= radius_mm."""
    n = len(vias)
    if n == 0:
        return []
    r2 = radius_mm * radius_mm
    visited = [False] * n
    clusters: list[list[Via]] = []
    for i in range(n):
        if visited[i]:
            continue
        visited[i] = True
        queue = [i]
        comp: list[Via] = []
        while queue:
            cur = queue.pop(0)
            vc = vias[cur]
            comp.append(vc)
            for j in range(n):
                if visited[j]:
                    continue
                vj = vias[j]
                dx = vc.x - vj.x
                dy = vc.y - vj.y
                if dx * dx + dy * dy <= r2:
                    visited[j] = True
                    queue.append(j)
        clusters.append(comp)
    return clusters


def _via_cluster_track_widths_by_layer(
    cluster: list[Via],
    net_segs: list[Segment],
    snap: float,
) -> dict[str, float]:
    """Return mapping of layer -> max same-net segment width touching any via in cluster."""
    max_w_by_layer: dict[str, float] = {}
    for v in cluster:
        tol = max(snap * 2.0, v.diameter * 0.5 + 0.05)
        tol2 = tol * tol
        for s in net_segs:
            d2 = _point_to_seg_dist(v.x, v.y, s.sx, s.sy, s.ex, s.ey) ** 2
            if d2 <= tol2:
                prev = max_w_by_layer.get(s.layer, 0.0)
                if s.width > prev:
                    max_w_by_layer[s.layer] = s.width
    return max_w_by_layer


def check_power_via_ampacity_count(
    vias_by_net: dict[str, list[Via]],
    segments_by_net: dict[str, list[Segment]],
    raw: dict[str, Any],
    config: CheckConfig,
) -> list[Finding]:
    """Check power via ampacity per 2.5 mm via cluster and single-via bottlenecks.

    - For rails with declared or inferred current (`amps`):
        - `cluster_size < ceil(amps / 0.50)` -> ERROR (`kind="power_via_cluster_ampacity"`)
        - `cluster_size < ceil(amps / 0.25)` -> WARN  (`kind="power_via_cluster_ampacity"`)
      Falls back to whole-net count when the rail spans multiple layers with no bridging cluster.
    - Zero-config single-via bottleneck fallback (`kind="power_single_via_bottleneck"`):
      Even without `rail_currents_a`, any power net matching high-power naming/class or carrying
      >= 0.50 mm wide traces on >= 2 layers through an isolated single via (no same-net parallel
      via within 2.5 mm) emits ERROR.
    """
    all_nets = set(segments_by_net.keys()) | set(vias_by_net.keys())
    rail_currents, inferred_nets = resolve_rail_currents(raw, all_nets)
    net_classes = _manifest_net_classes(config)
    snap = config.snap_tol_mm
    cluster_radius_mm = 2.5
    thick_trace_mm = 0.50

    findings: list[Finding] = []
    for net in sorted(all_nets | set(rail_currents.keys())):
        net_segs = segments_by_net.get(net, [])
        net_vias = vias_by_net.get(net, [])
        amps = rail_currents.get(net)
        is_pwr = is_power_net(net, config.power_net_patterns, net_classes.get("signal"))
        is_hp_name = is_high_power_net_name(net)

        if amps is not None and amps > 0:
            err_req = math.ceil(amps / 0.50)
            warn_req = math.ceil(amps / 0.25)
            current_source = "inferred" if net in inferred_nets else "explicit"
            clusters = _cluster_vias_by_radius(net_vias, cluster_radius_mm)
            bridging_clusters: list[tuple[list[Via], list[str]]] = []
            for cl in clusters:
                cl_layers: set[str] = set()
                for v in cl:
                    cl_layers.update(_via_connected_track_layers(v, net_segs, snap))
                if len(cl_layers) >= 2:
                    bridging_clusters.append((cl, sorted(cl_layers)))

            if bridging_clusters:
                for cl, cl_layers in bridging_clusters:
                    actual = len(cl)
                    if actual >= warn_req:
                        continue
                    if actual < err_req:
                        sev = "ERROR"
                        req = err_req
                    else:
                        sev = "WARN"
                        req = warn_req
                    findings.append(
                        Finding(
                            check="power_via_ampacity_count",
                            severity=sev,
                            net=net,
                            layer=",".join(cl_layers),
                            message=(
                                f"Power rail {net} ({amps:.2f} A) via cluster bridging "
                                f"{','.join(cl_layers)} has {actual} parallel via(s), "
                                f"needs >= {err_req} (0.50 A/via ERROR) / {warn_req} (0.25 A/via WARN)"
                            ),
                            coords_mm=[_round_pt(v.x, v.y) for v in cl[:4]],
                            details={
                                "kind": "power_via_cluster_ampacity",
                                "net": net,
                                "current_a": amps,
                                "current_source": current_source,
                                "actual_vias": actual,
                                "required_vias": req,
                                "error_min_vias": err_req,
                                "warn_min_vias": warn_req,
                                "cluster_size": actual,
                                "cluster_layers": cl_layers,
                                "via_ids": [v.via_id for v in cl],
                            },
                        )
                    )
                continue

            # Whole-net fallback when rail spans >= 2 layers or has vias without a detected bridging cluster
            layers = {s.layer for s in net_segs}
            if len(layers) < 2 and len(net_vias) == 0:
                continue
            actual = len(net_vias)
            if actual >= warn_req:
                continue
            sev = "ERROR" if actual < err_req else "WARN"
            req = err_req if sev == "ERROR" else warn_req
            findings.append(
                Finding(
                    check="power_via_ampacity_count",
                    severity=sev,
                    net=net,
                    layer="ALL",
                    message=(
                        f"Power rail {net} ({amps:.2f} A) has {actual} via(s), "
                        f"needs >= {err_req} (0.50 A/via ERROR) / {warn_req} (0.25 A/via WARN)"
                    ),
                    coords_mm=[_round_pt(v.x, v.y) for v in net_vias[:4]],
                    details={
                        "kind": "power_via_cluster_ampacity",
                        "net": net,
                        "current_a": amps,
                        "current_source": current_source,
                        "actual_vias": actual,
                        "required_vias": req,
                        "error_min_vias": err_req,
                        "warn_min_vias": warn_req,
                        "cluster_size": actual,
                        "via_ids": [v.via_id for v in net_vias],
                    },
                )
            )
            continue

        # Zero-config single-via bottleneck fallback for power nets without rail_currents_a
        if not net_vias or not (is_pwr or is_hp_name):
            continue
        has_thick_trace = any(s.width + EPS >= thick_trace_mm for s in net_segs)
        if not (is_hp_name or has_thick_trace):
            continue
        for cl in _cluster_vias_by_radius(net_vias, cluster_radius_mm):
            if len(cl) != 1:
                continue
            w_by_layer = _via_cluster_track_widths_by_layer(cl, net_segs, snap)
            thick_layers = sorted(
                ly for ly, mw in w_by_layer.items() if mw + EPS >= thick_trace_mm
            )
            if len(thick_layers) < 2:
                continue
            v = cl[0]
            findings.append(
                Finding(
                    check="power_via_ampacity_count",
                    severity="ERROR",
                    net=net,
                    layer=",".join(thick_layers),
                    message=(
                        f"Power rail {net} has isolated single via {v.via_id} bridging "
                        f">= {thick_trace_mm:.2f} mm traces on {', '.join(thick_layers)} "
                        f"with no parallel via within {cluster_radius_mm:.1f} mm"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={
                        "kind": "power_single_via_bottleneck",
                        "net": net,
                        "actual_vias": 1,
                        "cluster_size": 1,
                        "cluster_layers": thick_layers,
                        "layer_max_widths_mm": {ly: round(w_by_layer[ly], 4) for ly in thick_layers},
                        "via_ids": [v.via_id],
                    },
                )
            )
    return findings
