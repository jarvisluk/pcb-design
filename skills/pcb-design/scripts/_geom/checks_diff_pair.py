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
from .nets import _manifest_net_classes, _match_diff_rule, _match_manifest_diff_rule, _matches_any_glob


def _resolve_diff_protocol_tier(dp: DiffPair, config: CheckConfig) -> tuple[str, str, str]:
    """Fail-closed protocol tier resolver for diff_pair_uncoupled.

    Returns (tier_name, base_severity, source).
    Unclassified USB/diff pairs default to USB2_HS (ERROR).
    Only manifest/netclass-declared USB2_FS or STATIC_OR_COIL relaxes severity.
    """
    _, manifest_rule = _match_manifest_diff_rule([dp.name, dp.pos_net, dp.neg_net], config)
    if manifest_rule is not None:
        raw_tier = str(
            manifest_rule.get("protocol_tier") or manifest_rule.get("class") or ""
        ).strip().upper()
        if raw_tier in ("USB2_FS", "USB_FS"):
            return "USB2_FS", "WARN", "manifest"
        if raw_tier in ("STATIC_OR_COIL", "STATIC", "COIL", "NFC_13M56", "RF_ANTENNA"):
            return "STATIC_OR_COIL", "INFO", "manifest"
        if raw_tier in ("USB2_HS", "USB2", "USB3", "USB3_PCIE_SATA_HDMI", "HDMI", "MIPI", "SUPERSPEED"):
            return "USB2_HS", "ERROR", "manifest"

    nc = _manifest_net_classes(config)
    probe = [dp.name, dp.pos_net, dp.neg_net]
    for cls_key, tier_name, sev in (
        ("usb2_fs", "USB2_FS", "WARN"),
        ("static_or_coil", "STATIC_OR_COIL", "INFO"),
    ):
        pats = nc.get(cls_key, [])
        if pats and any(_matches_any_glob(tok, pats) for tok in probe if tok):
            return tier_name, sev, "net_class"

    return "USB2_HS", "ERROR", "default_fail_closed"


_VIA_BARREL_MM = 0.8  # Approximate Z-axis barrel delay equivalent per through via


def _dedup_segments(segs: list[Segment]) -> list[Segment]:
    """Remove exact duplicate segments (same layer, width, and endpoints in either order)."""
    seen: set[tuple[str, float, float, float, float, float]] = set()
    out: list[Segment] = []
    for s in segs:
        p1 = (round(s.sx, 4), round(s.sy, 4))
        p2 = (round(s.ex, 4), round(s.ey, 4))
        a, b = (p1, p2) if p1 <= p2 else (p2, p1)
        key = (s.layer, round(s.width, 4), a[0], a[1], b[0], b[1])
        if key in seen:
            continue
        seen.add(key)
        out.append(s)
    return out


def _sample_leg_against_partner(
    src_segs: list[Segment],
    partner_by_layer: dict[str, list[Segment]],
    pair_pads: list[Pad],
    pair_vias: list[Via],
    config: CheckConfig,
    step: float,
) -> tuple[list[tuple[Segment, float, float, float, float, str | None]], list[float]]:
    samples: list[tuple[Segment, float, float, float, float, str | None]] = []
    same_layer_dists: list[float] = []
    for ps in src_segs:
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
            same_candidates = partner_by_layer.get(ps.layer, [])
            best_same = math.inf
            for ms in same_candidates:
                d2 = _pt_to_seg_dist_sq(px, py, ms)[0]
                if d2 < best_same:
                    best_same = d2
            best_same_d = math.sqrt(best_same) if math.isfinite(best_same) else math.inf

            best_any = best_same
            best_any_layer: str | None = ps.layer if math.isfinite(best_same) else None
            for ml, ms_list in partner_by_layer.items():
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
    return samples, same_layer_dists


def _collect_uncoupled_runs(
    samples: list[tuple[Segment, float, float, float, float, str | None]],
    max_dist: float,
    step: float,
) -> list[dict[str, Any]]:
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
    return runs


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
        p_segs = _dedup_segments(segments_by_net.get(dp.pos_net, []))
        m_segs = _dedup_segments(segments_by_net.get(dp.neg_net, []))
        if not p_segs and not m_segs:
            continue
        if not p_segs or not m_segs:
            missing = dp.pos_net if not p_segs else dp.neg_net
            present = dp.neg_net if not p_segs else dp.pos_net
            findings.append(
                Finding(
                    check="diff_pair_uncoupled",
                    severity="ERROR",
                    net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                    layer="ALL",
                    message=(
                        f"Diff pair {dp.name} missing leg {missing} "
                        f"(only {present} has routed segments)"
                    ),
                    details={
                        "pair_name": dp.name,
                        "pos_net": dp.pos_net,
                        "neg_net": dp.neg_net,
                        "kind": "missing_diff_pair_leg",
                        "missing_net": missing,
                        "present_net": present,
                    },
                )
            )
            continue

        pair_pads = pads_by_net.get(dp.pos_net, []) + pads_by_net.get(dp.neg_net, [])
        p_vias = (vias_by_net or {}).get(dp.pos_net, [])
        m_vias = (vias_by_net or {}).get(dp.neg_net, [])
        pair_vias = p_vias + m_vias
        p_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for ps in p_segs:
            p_by_layer[ps.layer].append(ps)
        m_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for ms in m_segs:
            m_by_layer[ms.layer].append(ms)

        w_nom = dp.width_mm if dp.width_mm else _weighted_median_width(p_segs + m_segs)
        p_total_len = sum(s.length for s in p_segs) + len(p_vias) * _VIA_BARREL_MM
        m_total_len = sum(s.length for s in m_segs) + len(m_vias) * _VIA_BARREL_MM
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

        # Bidirectional sampling: P -> M and M -> P
        p_samples, p_same_dists = _sample_leg_against_partner(
            p_segs, m_by_layer, pair_pads, pair_vias, config, step
        )
        m_samples, m_same_dists = _sample_leg_against_partner(
            m_segs, p_by_layer, pair_pads, pair_vias, config, step
        )
        same_layer_dists = p_same_dists + m_same_dists
        if not p_samples and not m_samples:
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

        # Group contiguous failing samples per (layer, kind) across both directions,
        # avoiding duplicate findings when P -> M already captured the same (layer, kind).
        p_runs = _collect_uncoupled_runs(p_samples, max_dist, step)
        m_runs = _collect_uncoupled_runs(m_samples, max_dist, step)

        grouped_runs: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
        for run in p_runs:
            if run["length"] >= step * 1.5:
                grouped_runs[(run["layer"], run["kind"])].append(run)
        for run in m_runs:
            if run["length"] < step * 1.5:
                continue
            key = (run["layer"], run["kind"])
            if key not in grouped_runs:
                grouped_runs[key].append(run)
            else:
                # Only append M-leg run if it covers a distinct region far from existing P-leg runs
                mx0, my0 = run["start"]
                mx1, my1 = run["end"]
                m_mid_x, m_mid_y = 0.5 * (mx0 + mx1), 0.5 * (my0 + my1)
                if all(
                    math.hypot(m_mid_x - 0.5 * (pr["start"][0] + pr["end"][0]), m_mid_y - 0.5 * (pr["start"][1] + pr["end"][1]))
                    > max(max_dist * 1.5, 1.5)
                    for pr in grouped_runs[key]
                ):
                    grouped_runs[key].append(run)

        proto_tier, tier_sev, proto_src = _resolve_diff_protocol_tier(dp, config)
        for (layer, kind), grp in sorted(grouped_runs.items()):
            total_len = sum(r["length"] for r in grp)
            all_dists = [d for r in grp for d in r["dists"]]
            max_d = max(all_dists)
            mean_d = sum(all_dists) / len(all_dists)
            other_ls = sorted({ol for r in grp for ol in r["other_layers"]})
            worst_run = max(grp, key=lambda r: (max(r["dists"]), r["length"]))
            all_seg_ids = {sid for r in grp for sid in r["seg_ids"]}

            eff_kind = kind
            sev = tier_sev
            if (
                kind == "uncoupled_spacing"
                and pair_skew_ok
                and total_len <= 3.0
                and max_d <= max(4.0 * nom_pitch, max_dist * 1.8)
                and len(all_seg_ids) >= 2
            ):
                eff_kind = "length_tuning_meander"
                sev = "INFO" if tier_sev == "INFO" else "WARN"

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
                        f"(partner on {','.join(other_ls)}): total length {total_len:.2f} mm{run_note}, "
                        f"max dist {max_d:.2f} mm > limit {max_dist:.2f} mm "
                        f"[tier={proto_tier}]"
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
                        "protocol_tier": proto_tier,
                        "protocol_tier_source": proto_src,
                    },
                )
            )

    return findings


def check_diff_pair_skew(
    segments_by_net: dict[str, list[Segment]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
    vias_by_net: dict[str, list[Via]] | None = None,
) -> list[Finding]:
    findings: list[Finding] = []
    for dp in diff_pairs:
        p_segs = _dedup_segments(segments_by_net.get(dp.pos_net, []))
        n_segs = _dedup_segments(segments_by_net.get(dp.neg_net, []))
        if not p_segs or not n_segs:
            continue
        p_via_count = len((vias_by_net or {}).get(dp.pos_net, []))
        n_via_count = len((vias_by_net or {}).get(dp.neg_net, []))
        p_len = sum(s.length for s in p_segs) + p_via_count * _VIA_BARREL_MM
        n_len = sum(s.length for s in n_segs) + n_via_count * _VIA_BARREL_MM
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
                        "pos_via_count": p_via_count,
                        "neg_via_count": n_via_count,
                        "via_barrel_mm_each": _VIA_BARREL_MM,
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
        p_segs = _dedup_segments(segments_by_net.get(dp.pos_net, []))
        n_segs = _dedup_segments(segments_by_net.get(dp.neg_net, []))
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
            sev = "ERROR" if max_len > limit_mm * 1.2 + EPS else "WARN"
            findings.append(
                Finding(
                    check="diff_pair_length_limit",
                    severity=sev,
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
