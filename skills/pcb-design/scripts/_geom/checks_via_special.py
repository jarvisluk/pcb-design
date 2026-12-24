"""Via topology/DFM checks and special-net (crystal, SW/BST) checks."""

from __future__ import annotations

import fnmatch
import math
import re
from collections import defaultdict

from .geometry import (
    _circle_to_pad_edge_dist,
    _pad_aabb_half_extents,
    _pt_in_same_net_pour,
    _round_pt,
    _via_connected_pads,
    _via_connected_track_layers,
)
from .models import (
    CRYSTAL_NET_RE,
    CheckConfig,
    DEFAULT_DIFF_SKEW_RULES,
    DiffPair,
    EPS,
    Finding,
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
                if same_net and _is_test_pad_no_paste(p):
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
    return findings


def check_crystal_layout(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    net_classes = _manifest_net_classes(config)
    all_nets = sorted(set(segments_by_net.keys()) | set(vias_by_net.keys()))
    for net in all_nets:
        if is_gnd_net(net, net_classes.get("gnd")) or is_power_net(net, config.power_net_patterns, net_classes.get("signal")):
            continue
        if not CRYSTAL_NET_RE.search(net):
            continue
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
    return findings


def check_sw_bst_vias(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
) -> list[Finding]:
    findings: list[Finding] = []
    all_nets = sorted(set(segments_by_net.keys()) | set(vias_by_net.keys()))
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
    return findings
