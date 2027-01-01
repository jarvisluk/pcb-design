"""Differential-pair coupling, skew, and maximum routed length checks."""

from __future__ import annotations

import math
import re
from collections import defaultdict
from typing import Any

from .geometry import (
    _group_connected_segments,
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
    EXPLICIT_SUPERSPEED_RE,
    Finding,
    MIL_TO_MM,
    NON_USB3_DIFF_RE,
    Pad,
    Segment,
    Via,
)
from .nets import (
    _manifest_net_classes,
    _match_diff_rule,
    _match_manifest_diff_rule,
    _matches_any_glob,
    is_gnd_net,
)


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


_SUPERSPEED_5GBPS_RE = re.compile(
    r"(?:^|[_-])(?:SSTX|SSRX|TX[12]|RX[12]|PCIE|SATA|HDMI|TMDS|MIPI|CSI|DSI|USB3)(?:$|[_-]|[PMN]|[0-9])",
    re.IGNORECASE,
)


def _is_superspeed_diff_pair(dp: DiffPair, config: CheckConfig) -> bool:
    """Return True if diff pair is a >= 5 Gbps high-speed protocol (USB3, PCIe, HDMI, MIPI, SATA)."""
    _, manifest_rule = _match_manifest_diff_rule([dp.name, dp.pos_net, dp.neg_net], config)
    if manifest_rule is not None:
        raw_tier = str(
            manifest_rule.get("protocol_tier") or manifest_rule.get("class") or ""
        ).strip().upper()
        if raw_tier in (
            "USB3",
            "USB3_PCIE_SATA_HDMI",
            "PCIE",
            "SATA",
            "HDMI",
            "TMDS",
            "MIPI",
            "CSI",
            "DSI",
            "SUPERSPEED",
        ):
            return True
        if raw_tier in (
            "USB2",
            "USB2_FS",
            "USB_FS",
            "USB2_HS",
            "STATIC_OR_COIL",
            "STATIC",
            "COIL",
            "NFC_13M56",
            "RF_ANTENNA",
        ):
            return False

    probe = f"{dp.name} {dp.pos_net} {dp.neg_net}"
    if NON_USB3_DIFF_RE.search(probe) and not EXPLICIT_SUPERSPEED_RE.search(probe):
        return False
    return bool(_SUPERSPEED_5GBPS_RE.search(probe))


def _seg_intersects_bbox(
    s: Segment,
    xmin: float,
    ymin: float,
    xmax: float,
    ymax: float,
) -> bool:
    """Return True if segment intersects or lies inside axis-aligned bbox."""
    if max(s.sx, s.ex) < xmin - EPS or min(s.sx, s.ex) > xmax + EPS:
        return False
    if max(s.sy, s.ey) < ymin - EPS or min(s.sy, s.ey) > ymax + EPS:
        return False
    if xmin - EPS <= s.sx <= xmax + EPS and ymin - EPS <= s.sy <= ymax + EPS:
        return True
    if xmin - EPS <= s.ex <= xmax + EPS and ymin - EPS <= s.ey <= ymax + EPS:
        return True

    # Liang-Barsky clipping test for segment crossing through bbox interior
    dx, dy = s.dx, s.dy
    t0, t1 = 0.0, 1.0
    for p, q in (
        (-dx, s.sx - xmin),
        (dx, xmax - s.sx),
        (-dy, s.sy - ymin),
        (dy, ymax - s.sy),
    ):
        if abs(p) <= EPS:
            if q < -EPS:
                return False
        else:
            r = q / p
            if p < 0:
                if r > t1 + EPS:
                    return False
                if r > t0:
                    t0 = r
            else:
                if r < t0 - EPS:
                    return False
                if r < t1:
                    t1 = r
    return t0 <= t1 + EPS


def _minor_bridge_segments_for_leg(
    minor_segs: list[Segment],
    major_segs: list[Segment],
    leg_vias: list[Via],
    snap: float,
) -> list[Segment]:
    """Return minor-layer segments belonging to true major->minor->major bridges (>=2 transition vias)."""
    if not minor_segs or not major_segs or len(leg_vias) < 2:
        return []
    groups = _group_connected_segments(minor_segs, snap=snap)
    bridge_segs: list[Segment] = []
    for grp in groups:
        # Find leg vias that touch both this minor component and at least one major-layer segment
        transition_vias: set[str] = set()
        for v in leg_vias:
            tol = max(snap, v.diameter * 0.5 + 0.15)
            tol2 = tol * tol
            touches_minor = any(_pt_to_seg_dist_sq(v.x, v.y, s)[0] <= tol2 for s in grp)
            if not touches_minor:
                continue
            touches_major = any(_pt_to_seg_dist_sq(v.x, v.y, s)[0] <= tol2 for s in major_segs)
            if touches_major:
                transition_vias.add(v.via_id)
        if len(transition_vias) >= 2:
            bridge_segs.extend(grp)
    return bridge_segs


def check_high_speed_short_via_bridge(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
) -> list[Finding]:
    """Flag >=5 Gbps diff pairs using a short underpass via bridge over lower-speed foreign tracks."""
    findings: list[Finding] = []
    max_len = config.hs_bridge_max_len_mm
    snap = max(config.snap_tol_mm * 2.0, 0.05)

    # Precompute all >= 5 Gbps diff-pair nets for same-tier crossing exemption
    hs_dp_nets: dict[str, set[str]] = {}
    for dp in diff_pairs:
        if _is_superspeed_diff_pair(dp, config):
            hs_dp_nets[dp.name] = {dp.pos_net, dp.neg_net}
    all_hs_nets: set[str] = set().union(*hs_dp_nets.values()) if hs_dp_nets else set()

    # Pre-index non-GND segments by layer for fast bbox crossing lookup
    segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
    for net, segs in segments_by_net.items():
        if is_gnd_net(net):
            continue
        for s in segs:
            segs_by_layer[s.layer].append(s)

    for dp in diff_pairs:
        if dp.name not in hs_dp_nets:
            continue
        p_vias = vias_by_net.get(dp.pos_net, [])
        n_vias = vias_by_net.get(dp.neg_net, [])
        if len(p_vias) < 2 or len(n_vias) < 2:
            continue

        p_segs = _dedup_segments(segments_by_net.get(dp.pos_net, []))
        n_segs = _dedup_segments(segments_by_net.get(dp.neg_net, []))
        if not p_segs or not n_segs:
            continue

        layer_len: dict[str, float] = defaultdict(float)
        for s in p_segs + n_segs:
            layer_len[s.layer] += s.length
        if len(layer_len) != 2:
            continue

        sorted_layers = sorted(layer_len.items(), key=lambda kv: kv[1], reverse=True)
        major_layer, _ = sorted_layers[0]
        minor_layer, _ = sorted_layers[1]

        p_minor = [s for s in p_segs if s.layer == minor_layer]
        p_major = [s for s in p_segs if s.layer == major_layer]
        n_minor = [s for s in n_segs if s.layer == minor_layer]
        n_major = [s for s in n_segs if s.layer == major_layer]
        if not p_minor or not n_minor:
            continue

        p_minor_len = sum(s.length for s in p_minor)
        n_minor_len = sum(s.length for s in n_minor)
        minor_len = 0.5 * (p_minor_len + n_minor_len)
        if minor_len <= EPS or minor_len >= max_len:
            continue

        p_bridge = _minor_bridge_segments_for_leg(p_minor, p_major, p_vias, snap)
        n_bridge = _minor_bridge_segments_for_leg(n_minor, n_major, n_vias, snap)
        if not p_bridge or not n_bridge:
            continue

        bridge_segs = p_bridge + n_bridge
        xmin = min(min(s.sx, s.ex) for s in bridge_segs)
        xmax = max(max(s.sx, s.ex) for s in bridge_segs)
        ymin = min(min(s.sy, s.ey) for s in bridge_segs)
        ymax = max(max(s.sy, s.ey) for s in bridge_segs)
        cx = 0.5 * (xmin + xmax)
        cy = 0.5 * (ymin + ymax)

        own_nets = {dp.pos_net, dp.neg_net}
        crossed_nets: set[str] = set()
        for fs in segs_by_layer.get(major_layer, ()):
            if fs.net in own_nets:
                continue
            if _seg_intersects_bbox(fs, xmin, ymin, xmax, ymax):
                crossed_nets.add(fs.net)

        if not crossed_nets:
            continue

        # Exempt unavoidable same-tier crossing with another >= 5 Gbps diff pair
        if any(net in all_hs_nets for net in crossed_nets):
            continue

        crossed_sorted = sorted(crossed_nets)
        findings.append(
            Finding(
                check="high_speed_short_via_bridge",
                severity="WARN",
                net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                layer=minor_layer,
                message=(
                    f"High-speed diff pair {dp.name} uses short {major_layer}->{minor_layer}->{major_layer} "
                    f"via bridge ({minor_len:.2f} mm < {max_len:.2f} mm) under lower-speed net(s) "
                    f"{', '.join(crossed_sorted)} at ({cx:.2f}, {cy:.2f}) mm [speed_inversion=True]"
                ),
                coords_mm=[_round_pt(cx, cy)],
                details={
                    "pair_name": dp.name,
                    "pos_net": dp.pos_net,
                    "neg_net": dp.neg_net,
                    "major_layer": major_layer,
                    "minor_layer": minor_layer,
                    "minor_length_mm": round(minor_len, 3),
                    "pos_minor_length_mm": round(p_minor_len, 3),
                    "neg_minor_length_mm": round(n_minor_len, 3),
                    "bridge_bbox_mm": [round(xmin, 3), round(ymin, 3), round(xmax, 3), round(ymax, 3)],
                    "crossed_nets": crossed_sorted,
                    "speed_inversion": True,
                    "pos_via_count": len(p_vias),
                    "neg_via_count": len(n_vias),
                },
            )
        )
    return findings


def check_diff_pair_via_inline_orientation(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
) -> list[Finding]:
    """Flag matched P/N diff-pair transition vias oriented nearly inline with adjacent traces."""
    findings: list[Finding] = []
    angle_limit = config.inline_via_angle_deg
    max_via_dist = 3.0
    min_seg_len = 0.25
    snap = max(config.snap_tol_mm * 2.0, 0.05)

    for dp in diff_pairs:
        p_vias = vias_by_net.get(dp.pos_net, [])
        n_vias = vias_by_net.get(dp.neg_net, [])
        if not p_vias or not n_vias:
            continue

        # Greedy 1-to-1 matching of P/N transition vias within <= 3.0 mm
        candidates: list[tuple[float, int, int]] = []
        for pi, vp in enumerate(p_vias):
            for ni, vn in enumerate(n_vias):
                d = math.hypot(vn.x - vp.x, vn.y - vp.y)
                if EPS < d <= max_via_dist + EPS:
                    candidates.append((d, pi, ni))
        candidates.sort()

        used_p: set[int] = set()
        used_n: set[int] = set()
        matched_pairs: list[tuple[Via, Via, float]] = []
        for d, pi, ni in candidates:
            if pi in used_p or ni in used_n:
                continue
            used_p.add(pi)
            used_n.add(ni)
            matched_pairs.append((p_vias[pi], n_vias[ni], d))

        if not matched_pairs:
            continue

        p_segs = _dedup_segments(segments_by_net.get(dp.pos_net, []))
        n_segs = _dedup_segments(segments_by_net.get(dp.neg_net, []))

        for vp, vn, vdist in matched_pairs:
            vx = vn.x - vp.x
            vy = vn.y - vp.y
            tol_p = max(snap, vp.diameter * 0.5 + 0.15)
            tol_n = max(snap, vn.diameter * 0.5 + 0.15)
            tol_p2 = tol_p * tol_p
            tol_n2 = tol_n * tol_n

            for layer in ("Top", "Bottom"):
                adj_segs: list[Segment] = []
                for s in p_segs:
                    if s.layer == layer and s.length >= min_seg_len:
                        if _pt_to_seg_dist_sq(vp.x, vp.y, s)[0] <= tol_p2:
                            adj_segs.append(s)
                for s in n_segs:
                    if s.layer == layer and s.length >= min_seg_len:
                        if _pt_to_seg_dist_sq(vn.x, vn.y, s)[0] <= tol_n2:
                            adj_segs.append(s)

                if not adj_segs:
                    continue

                best_angle = 90.0
                best_seg: Segment | None = None
                for s in adj_segs:
                    dot = abs(vx * s.dx + vy * s.dy)
                    cos_a = max(0.0, min(1.0, dot / (vdist * s.length)))
                    ang = math.degrees(math.acos(cos_a))
                    if ang < best_angle:
                        best_angle = ang
                        best_seg = s

                if best_seg is not None and best_angle < angle_limit - EPS:
                    findings.append(
                        Finding(
                            check="diff_pair_via_inline_orientation",
                            severity="WARN",
                            net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                            layer=layer,
                            message=(
                                f"Diff pair {dp.name} transition vias on {layer} are oriented nearly inline "
                                f"({best_angle:.1f}° < {angle_limit:.1f}°, via_dist={vdist:.2f} mm) "
                                f"at P({vp.x:.2f},{vp.y:.2f}) / N({vn.x:.2f},{vn.y:.2f}) mm"
                            ),
                            coords_mm=[_round_pt(vp.x, vp.y), _round_pt(vn.x, vn.y)],
                            details={
                                "pair_name": dp.name,
                                "pos_net": dp.pos_net,
                                "neg_net": dp.neg_net,
                                "angle_deg": round(best_angle, 2),
                                "threshold_deg": angle_limit,
                                "via_dist_mm": round(vdist, 3),
                                "pos_via": _round_pt(vp.x, vp.y),
                                "neg_via": _round_pt(vn.x, vn.y),
                                "pos_via_id": vp.via_id,
                                "neg_via_id": vn.via_id,
                                "trigger_seg_id": best_seg.seg_id,
                                "trigger_seg_len_mm": round(best_seg.length, 3),
                                "trigger_net": best_seg.net,
                            },
                        )
                    )
    return findings


def check_meander_in_via_crossing_zone(
    segments_by_net: dict[str, list[Segment]],
    pads_by_net: dict[str, list[Pad]],
    vias_by_net: dict[str, list[Via]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
) -> list[Finding]:
    """Flag diff-pair length-tuning meanders passing close to foreign non-GND signal vias."""
    findings: list[Finding] = []
    clearance = config.meander_via_clearance_mm
    step = max(config.diff_sample_step_mm, 0.05)

    # Flatten all foreign non-GND vias once
    signal_vias: list[Via] = []
    for net, vlist in vias_by_net.items():
        if is_gnd_net(net):
            continue
        signal_vias.extend(vlist)
    if not signal_vias:
        return findings

    for dp in diff_pairs:
        p_segs = _dedup_segments(segments_by_net.get(dp.pos_net, []))
        m_segs = _dedup_segments(segments_by_net.get(dp.neg_net, []))
        if not p_segs or not m_segs:
            continue

        pair_pads = pads_by_net.get(dp.pos_net, []) + pads_by_net.get(dp.neg_net, [])
        p_vias = vias_by_net.get(dp.pos_net, [])
        m_vias = vias_by_net.get(dp.neg_net, [])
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

        p_samples, p_same_dists = _sample_leg_against_partner(
            p_segs, m_by_layer, pair_pads, pair_vias, config, step
        )
        m_samples, m_same_dists = _sample_leg_against_partner(
            m_segs, p_by_layer, pair_pads, pair_vias, config, step
        )
        same_layer_dists = p_same_dists + m_same_dists
        if not p_samples and not m_samples:
            continue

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
            p25 = sorted_d[int(len(sorted_d) * 0.25)]
            nom_pitch = max(w_nom * 1.2, min(p25, w_nom * 4.5))
            max_dist = 2.0 * nom_pitch
        else:
            nom_pitch = 2.0 * w_nom
            max_dist = 2.0 * nom_pitch

        p_runs = _collect_uncoupled_runs(p_samples, max_dist, step)
        m_runs = _collect_uncoupled_runs(m_samples, max_dist, step)

        grouped_runs: dict[str, list[dict[str, Any]]] = defaultdict(list)
        for run in p_runs:
            if run["kind"] == "uncoupled_spacing" and run["length"] >= step * 1.5:
                grouped_runs[run["layer"]].append(run)
        for run in m_runs:
            if run["kind"] != "uncoupled_spacing" or run["length"] < step * 1.5:
                continue
            layer = run["layer"]
            if layer not in grouped_runs:
                grouped_runs[layer].append(run)
            else:
                mx0, my0 = run["start"]
                mx1, my1 = run["end"]
                m_mid_x, m_mid_y = 0.5 * (mx0 + mx1), 0.5 * (my0 + my1)
                if all(
                    math.hypot(
                        m_mid_x - 0.5 * (pr["start"][0] + pr["end"][0]),
                        m_mid_y - 0.5 * (pr["start"][1] + pr["end"][1]),
                    )
                    > max(max_dist * 1.5, 1.5)
                    for pr in grouped_runs[layer]
                ):
                    grouped_runs[layer].append(run)

        seg_by_id = {s.seg_id: s for s in p_segs + m_segs}
        own_nets = {dp.pos_net, dp.neg_net}
        foreign_vias = [v for v in signal_vias if v.net not in own_nets]

        for layer, grp in sorted(grouped_runs.items()):
            total_len = sum(r["length"] for r in grp)
            all_dists = [d for r in grp for d in r["dists"]]
            max_d = max(all_dists)
            all_seg_ids = {sid for r in grp for sid in r["seg_ids"]}
            if not (
                pair_skew_ok
                and total_len <= 3.0
                and max_d <= max(4.0 * nom_pitch, max_dist * 1.8)
                and len(all_seg_ids) >= 2
            ):
                continue

            meander_segs = [seg_by_id[sid] for sid in all_seg_ids if sid in seg_by_id]
            closest_by_via: dict[str, tuple[float, Via, Segment]] = {}
            for s in meander_segs:
                for v in foreign_vias:
                    d = math.sqrt(_pt_to_seg_dist_sq(v.x, v.y, s)[0])
                    if d < clearance - EPS:
                        prev = closest_by_via.get(v.via_id)
                        if prev is None or d < prev[0]:
                            closest_by_via[v.via_id] = (d, v, s)

            for _, (d, v, s) in sorted(closest_by_via.items(), key=lambda kv: kv[1][0]):
                findings.append(
                    Finding(
                        check="meander_in_via_crossing_zone",
                        severity="WARN",
                        net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                        layer=layer,
                        message=(
                            f"Diff pair {dp.name} length-tuning meander on {layer} passes {d:.3f} mm "
                            f"(< {clearance:.2f} mm) from foreign via {v.net} at ({v.x:.2f}, {v.y:.2f}) mm"
                        ),
                        coords_mm=[_round_pt(v.x, v.y)],
                        details={
                            "pair_name": dp.name,
                            "pos_net": dp.pos_net,
                            "neg_net": dp.neg_net,
                            "foreign_via_id": v.via_id,
                            "foreign_via_net": v.net,
                            "foreign_via_xy_mm": _round_pt(v.x, v.y),
                            "distance_mm": round(d, 3),
                            "clearance_mm": clearance,
                            "meander_seg_id": s.seg_id,
                            "meander_length_mm": round(total_len, 3),
                        },
                    )
                )
    return findings
