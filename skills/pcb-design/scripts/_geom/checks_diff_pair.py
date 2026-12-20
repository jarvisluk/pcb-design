"""Differential-pair coupling, skew, and maximum routed length checks."""

from __future__ import annotations

import math
from collections import defaultdict
from typing import Any

from .geometry import (
    _pt_near_any_via,
    _pt_near_pad,
    _pt_to_seg_dist_sq,
    _round_pt,
    _weighted_median_width,
)
from .models import (
    CheckConfig,
    DEFAULT_DIFF_LENGTH_RULES,
    DEFAULT_DIFF_SKEW_RULES,
    DiffPair,
    EPS,
    Finding,
    MIL_TO_MM,
    Pad,
    Segment,
    Via,
)
from .nets import _match_diff_rule, _match_manifest_diff_rule


def check_diff_pairs(
    segments_by_net: dict[str, list[Segment]],
    pads_by_net: dict[str, list[Pad]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
    vias_by_net: dict[str, list[Via]] | None = None,
) -> list[Finding]:
    findings: list[Finding] = []
    step = max(config.diff_sample_step_mm, 0.05)

    for dp in diff_pairs:
        p_segs = segments_by_net.get(dp.pos_net, [])
        m_segs = segments_by_net.get(dp.neg_net, [])
        if not p_segs or not m_segs:
            continue

        pair_pads = pads_by_net.get(dp.pos_net, []) + pads_by_net.get(dp.neg_net, [])
        pair_vias = (vias_by_net or {}).get(dp.pos_net, []) + (vias_by_net or {}).get(dp.neg_net, [])
        m_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for ms in m_segs:
            m_by_layer[ms.layer].append(ms)

        w_nom = dp.width_mm if dp.width_mm else _weighted_median_width(p_segs + m_segs)
        p_total_len = sum(s.length for s in p_segs)
        m_total_len = sum(s.length for s in m_segs)
        pair_skew_mm = abs(p_total_len - m_total_len)
        skew_limit_mm: float | None = None
        if config.diff_skew_max_mm is not None:
            skew_limit_mm = config.diff_skew_max_mm
        else:
            _, manifest_rule = _match_manifest_diff_rule([dp.name, dp.pos_net, dp.neg_net], config)
            if manifest_rule is not None and ("skew_max_mm" in manifest_rule or manifest_rule.get("exempt")):
                if not manifest_rule.get("exempt") and manifest_rule.get("skew_max_mm") is not None:
                    skew_limit_mm = float(manifest_rule["skew_max_mm"])
            else:
                skew_limit_mm, _ = _match_diff_rule(
                    f"{dp.name} {dp.pos_net} {dp.neg_net}", DEFAULT_DIFF_SKEW_RULES
                )
        if skew_limit_mm is None:
            skew_limit_mm = 1.27
        pair_skew_ok = pair_skew_mm <= skew_limit_mm + EPS

        # Sample all P segments outside pad/via fanout
        samples: list[tuple[Segment, float, float, float, float, str | None]] = []
        same_layer_dists: list[float] = []

        for ps in p_segs:
            n_steps = max(1, int(math.ceil(ps.length / step)))
            for k in range(n_steps + 1):
                t = k / n_steps
                px = ps.sx + t * ps.dx
                py = ps.sy + t * ps.dy
                if _pt_near_pad(px, py, ps.layer, pair_pads, config.pad_fanout_mm):
                    continue
                if (
                    config.diff_via_fanout_mm > 0
                    and pair_vias
                    and _pt_near_any_via(px, py, pair_vias, config.diff_via_fanout_mm)
                ):
                    continue
                same_candidates = m_by_layer.get(ps.layer, [])
                best_same = math.inf
                for ms in same_candidates:
                    d2 = _pt_to_seg_dist_sq(px, py, ms)[0]
                    if d2 < best_same:
                        best_same = d2
                best_same_d = math.sqrt(best_same) if math.isfinite(best_same) else math.inf

                best_any = best_same
                best_any_layer: str | None = ps.layer if math.isfinite(best_same) else None
                for ml, ms_list in m_by_layer.items():
                    if ml == ps.layer:
                        continue
                    for ms in ms_list:
                        d2 = _pt_to_seg_dist_sq(px, py, ms)[0]
                        if d2 < best_any:
                            best_any = d2
                            best_any_layer = ml
                best_any_d = math.sqrt(best_any) if math.isfinite(best_any) else math.inf

                samples.append((ps, px, py, best_same_d, best_any_d, best_any_layer))
                if math.isfinite(best_same_d):
                    same_layer_dists.append(best_same_d)

        if not samples:
            continue

        # Determine center-to-center threshold = 2 * (W + S)
        if config.diff_max_dist_mm is not None:
            max_dist = config.diff_max_dist_mm
            nom_pitch = max_dist * 0.5
        elif config.diff_spacing_mm is not None:
            nom_pitch = w_nom + config.diff_spacing_mm
            max_dist = 2.0 * nom_pitch
        elif dp.spacing_mm is not None:
            nom_pitch = w_nom + dp.spacing_mm
            max_dist = 2.0 * nom_pitch
        elif same_layer_dists:
            sorted_d = sorted(same_layer_dists)
            # Use 25th percentile as nominal coupled pitch so partial uncoupling doesn't inflate threshold
            p25 = sorted_d[int(len(sorted_d) * 0.25)]
            nom_pitch = max(w_nom * 1.2, min(p25, w_nom * 4.5))
            max_dist = 2.0 * nom_pitch
        else:
            nom_pitch = 2.0 * w_nom
            max_dist = 2.0 * nom_pitch

        # Group contiguous failing samples per segment/run
        runs: list[dict[str, Any]] = []
        current_run: dict[str, Any] | None = None

        for ps, px, py, same_d, any_d, any_layer in samples:
            if same_d <= max_dist:
                if current_run is not None:
                    runs.append(current_run)
                    current_run = None
                continue

            if any_layer is not None and any_layer != ps.layer and any_d <= max_dist * 1.5:
                kind = "layer_mismatch"
                other_layer = any_layer
            else:
                kind = "uncoupled_spacing"
                other_layer = ps.layer if math.isfinite(same_d) else (any_layer or "NONE")

            if (
                current_run is not None
                and current_run["layer"] == ps.layer
                and current_run["kind"] == kind
                and math.hypot(px - current_run["end"][0], py - current_run["end"][1]) <= step * 2.5
            ):
                current_run["end"] = (px, py)
                current_run["length"] += math.hypot(
                    px - current_run["prev"][0], py - current_run["prev"][1]
                )
                current_run["prev"] = (px, py)
                current_run["dists"].append(same_d if math.isfinite(same_d) else any_d)
                current_run["other_layers"].add(other_layer)
                current_run["seg_ids"].add(ps.seg_id)
            else:
                if current_run is not None:
                    runs.append(current_run)
                current_run = {
                    "layer": ps.layer,
                    "kind": kind,
                    "start": (px, py),
                    "end": (px, py),
                    "prev": (px, py),
                    "length": step,
                    "dists": [same_d if math.isfinite(same_d) else any_d],
                    "other_layers": {other_layer},
                    "seg_ids": {ps.seg_id},
                }

        if current_run is not None:
            runs.append(current_run)

        # Aggregate fragmented runs per (layer, kind) so one uncoupled route does not
        # inflate into dozens of separate ERRORs across pad/via/step gaps.
        grouped_runs: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
        for run in runs:
            if run["length"] < step * 1.5:
                continue
            grouped_runs[(run["layer"], run["kind"])].append(run)

        for (layer, kind), grp in sorted(grouped_runs.items()):
            total_len = sum(r["length"] for r in grp)
            all_dists = [d for r in grp for d in r["dists"]]
            max_d = max(all_dists)
            mean_d = sum(all_dists) / len(all_dists)
            other_ls = sorted({ol for r in grp for ol in r["other_layers"]})
            worst_run = max(grp, key=lambda r: (max(r["dists"]), r["length"]))
            all_seg_ids = {sid for r in grp for sid in r["seg_ids"]}

            eff_kind = kind
            sev = "ERROR"
            if (
                kind == "uncoupled_spacing"
                and pair_skew_ok
                and total_len <= 6.0
                and max_d <= max(6.0 * nom_pitch, max_dist * 2.5)
                and len(all_seg_ids) >= 2
            ):
                eff_kind = "length_tuning_meander"
                sev = "WARN"

            run_note = f", {len(grp)} runs" if len(grp) > 1 else ""
            run_summaries = [
                {
                    "start_mm": _round_pt(*r["start"]),
                    "end_mm": _round_pt(*r["end"]),
                    "length_mm": round(r["length"], 3),
                    "max_dist_mm": round(max(r["dists"]), 3),
                }
                for r in grp[:20]
            ]
            findings.append(
                Finding(
                    check="diff_pair_uncoupled",
                    severity=sev,
                    net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                    layer=layer,
                    message=(
                        f"Diff pair {dp.name} {eff_kind} on layer {layer} "
                        f"(M on {','.join(other_ls)}): total length {total_len:.2f} mm{run_note}, "
                        f"max dist {max_d:.2f} mm > limit {max_dist:.2f} mm"
                    ),
                    coords_mm=[_round_pt(*worst_run["start"]), _round_pt(*worst_run["end"])],
                    details={
                        "pair_name": dp.name,
                        "pos_net": dp.pos_net,
                        "neg_net": dp.neg_net,
                        "kind": eff_kind,
                        "p_layer": layer,
                        "m_layers": other_ls,
                        "run_count": len(grp),
                        "runs": run_summaries,
                        "run_length_mm": round(total_len, 3),
                        "max_dist_mm": round(max_d, 3),
                        "mean_dist_mm": round(mean_d, 3),
                        "threshold_mm": round(max_dist, 3),
                        "nominal_pitch_mm": round(nom_pitch, 3),
                    },
                )
            )

    return findings


def check_diff_pair_skew(
    segments_by_net: dict[str, list[Segment]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    for dp in diff_pairs:
        p_segs = segments_by_net.get(dp.pos_net, [])
        n_segs = segments_by_net.get(dp.neg_net, [])
        if not p_segs or not n_segs:
            continue
        p_len = sum(s.length for s in p_segs)
        n_len = sum(s.length for s in n_segs)
        skew = abs(p_len - n_len)

        if config.diff_skew_max_mm is not None:
            limit_mm, rule_name = config.diff_skew_max_mm, "cli_override"
        else:
            pat_str, manifest_rule = _match_manifest_diff_rule([dp.name, dp.pos_net, dp.neg_net], config)
            if manifest_rule is not None and ("skew_max_mm" in manifest_rule or manifest_rule.get("exempt")):
                if manifest_rule.get("exempt") or manifest_rule.get("skew_max_mm") is None:
                    continue
                limit_mm = float(manifest_rule["skew_max_mm"])
                rule_name = f"manifest:{manifest_rule.get('class') or pat_str}"
            else:
                probe = f"{dp.name} {dp.pos_net} {dp.neg_net}"
                limit_mm, rule_name = _match_diff_rule(probe, DEFAULT_DIFF_SKEW_RULES)
                if limit_mm is None:
                    limit_mm, rule_name = 1.27, "default_50mil"

        if skew > limit_mm + EPS:
            findings.append(
                Finding(
                    check="diff_pair_skew",
                    severity="ERROR",
                    net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                    layer="ALL",
                    message=(
                        f"Diff pair {dp.name} length skew {skew:.3f} mm ({skew / MIL_TO_MM:.1f} mil) "
                        f"exceeds limit {limit_mm:.3f} mm ({limit_mm / MIL_TO_MM:.1f} mil, rule={rule_name}): "
                        f"{dp.pos_net}={p_len:.2f} mm vs {dp.neg_net}={n_len:.2f} mm"
                    ),
                    details={
                        "pair_name": dp.name,
                        "pos_net": dp.pos_net,
                        "neg_net": dp.neg_net,
                        "pos_length_mm": round(p_len, 3),
                        "neg_length_mm": round(n_len, 3),
                        "skew_mm": round(skew, 4),
                        "skew_mil": round(skew / MIL_TO_MM, 2),
                        "limit_mm": limit_mm,
                        "rule": rule_name,
                    },
                )
            )
    return findings


def check_diff_pair_length_limit(
    segments_by_net: dict[str, list[Segment]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    for dp in diff_pairs:
        p_segs = segments_by_net.get(dp.pos_net, [])
        n_segs = segments_by_net.get(dp.neg_net, [])
        if not p_segs and not n_segs:
            continue
        p_len = sum(s.length for s in p_segs)
        n_len = sum(s.length for s in n_segs)
        max_len = max(p_len, n_len)

        if config.diff_length_max_mm is not None:
            limit_mm, rule_name = config.diff_length_max_mm, "cli_override"
        else:
            pat_str, manifest_rule = _match_manifest_diff_rule([dp.name, dp.pos_net, dp.neg_net], config)
            if manifest_rule is not None and ("length_max_mm" in manifest_rule or manifest_rule.get("exempt")):
                if manifest_rule.get("exempt") or manifest_rule.get("length_max_mm") is None:
                    continue
                limit_mm = float(manifest_rule["length_max_mm"])
                rule_name = f"manifest:{manifest_rule.get('class') or pat_str}"
            else:
                probe = f"{dp.name} {dp.pos_net} {dp.neg_net}"
                limit_mm, rule_name = _match_diff_rule(probe, DEFAULT_DIFF_LENGTH_RULES)
                if limit_mm is None:
                    continue

        if max_len > limit_mm + EPS:
            findings.append(
                Finding(
                    check="diff_pair_length_limit",
                    severity="WARN",
                    net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                    layer="ALL",
                    message=(
                        f"Diff pair {dp.name} max leg length {max_len:.2f} mm ({max_len / MIL_TO_MM:.0f} mil) "
                        f"exceeds protocol limit {limit_mm:.2f} mm ({limit_mm / MIL_TO_MM:.0f} mil, rule={rule_name})"
                    ),
                    details={
                        "pair_name": dp.name,
                        "pos_length_mm": round(p_len, 3),
                        "neg_length_mm": round(n_len, 3),
                        "max_length_mm": round(max_len, 3),
                        "limit_mm": limit_mm,
                        "rule": rule_name,
                    },
                )
            )
    return findings
