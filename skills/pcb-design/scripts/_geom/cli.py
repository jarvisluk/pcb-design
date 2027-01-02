"""Audit orchestration, CLI argument parsing, and text report formatting."""

from __future__ import annotations

import argparse
import json
import sys
from collections import defaultdict
from dataclasses import asdict
from pathlib import Path
from typing import Any

import _audit_output

from .checks_dfm import (
    _detect_layer_count,
    check_qfn_stencil_window_pane,
    check_solder_mask_bridge_web,
    check_trace_to_trace_pad_clearance,
)
from .checks_diff_pair import (
    check_diff_pair_length_limit,
    check_diff_pair_skew,
    check_diff_pair_via_inline_orientation,
    check_diff_pairs,
    check_high_speed_short_via_bridge,
    check_meander_in_via_crossing_zone,
)
from .checks_mechanical import (
    check_mounting_hole_screw_head_clearance,
    check_trace_to_board_edge_and_slot_clearance,
)
from .checks_placement import (
    check_board_outline_overhang,
    check_component_body_collision,
    check_connector_mating_access,
    check_foreign_pad_in_body,
    check_tall_component_rework_clearance,
    check_th_opposite_side_clearance,
)
from .checks_topology import (
    check_agnd_pgnd_single_point_tie,
    check_bad_angles,
    check_closed_loops,
    check_cross_layer_same_net_overlap,
    check_dangling_trace_stub,
    check_highspeed_90deg_bend,
    check_micro_jog_kink,
    check_micro_segment_staircase,
    check_narrow_serpentine,
    check_pad_entry_thermal_symmetry,
    check_same_net_overlap,
    check_same_net_trace_in_pour,
    check_self_crossing,
    check_staircase_routing,
)
from .checks_via_special import (
    check_bga_vip_without_pofv_and_microvia,
    check_close_redundant_vias,
    check_crystal_layout,
    check_diff_pair_via_asymmetry,
    check_drill_to_copper_and_hole_to_hole,
    check_gnd_stitching_via_distance,
    check_power_plane_via_transition,
    check_power_via_ampacity_count,
    check_qfn_thermal_via_pitch_and_tenting,
    check_signal_via_count_limit,
    check_single_layer_via_stub,
    check_sw_bst_vias,
    check_thermal_via_array_density,
    check_via_dfm_limits,
    check_via_pad_clearance,
)
from .checks_width import (
    check_power_trace_ampacity_ipc2152,
    check_power_neckdown,
    check_trace_width_uniformity,
)
from .models import ALL_CHECKS, CHECK_GROUPS, CheckConfig, FAB_PRESETS, Finding, MIL_TO_MM, Pad, Segment, Via
from .nets import _apply_manifest_exemptions, _apply_manifest_to_config, load_rules_manifest
from .parsing import _parse_via_count_limits_json, parse_board, parse_board_geometry, parse_components, parse_pours


def run_audit(raw: dict[str, Any], config: CheckConfig | None = None) -> dict[str, Any]:
    cfg = _apply_manifest_to_config(config or CheckConfig())
    segments, vias, pads, diff_pairs, units = parse_board(raw, cfg)
    scale = MIL_TO_MM if units == "mil" else 1.0
    pours = parse_pours(raw, scale=scale)
    components = parse_components(raw, scale=scale)
    board_geom = parse_board_geometry(raw, scale=scale)

    # Merge JSON via_count_limits (CLI overrides take precedence over JSON)
    json_limits = _parse_via_count_limits_json(raw)
    if json_limits:
        cfg = CheckConfig(
            **{
                **{f: getattr(cfg, f) for f in cfg.__dataclass_fields__},
                "via_count_limits": list(cfg.via_count_limits) + json_limits,
            }
        )

    segments_by_net: dict[str, list[Segment]] = defaultdict(list)
    for s in segments:
        segments_by_net[s.net].append(s)

    vias_by_net: dict[str, list[Via]] = defaultdict(list)
    for v in vias:
        vias_by_net[v.net].append(v)

    pads_by_net: dict[str, list[Pad]] = defaultdict(list)
    for p in pads:
        pads_by_net[p.net].append(p)

    diff_net_set: set[str] = set()
    for dp in diff_pairs:
        diff_net_set.add(dp.pos_net)
        diff_net_set.add(dp.neg_net)

    findings: list[Finding] = []
    enabled = set(cfg.enabled_checks)

    if "closed_loop" in enabled:
        findings.extend(
            check_closed_loops(
                segments_by_net,
                vias_by_net,
                pads_by_net,
                cfg,
                diff_net_set=diff_net_set,
            )
        )
    if "bad_angle" in enabled:
        findings.extend(
            check_bad_angles(
                segments_by_net,
                diff_net_set,
                cfg,
                pads_by_net=pads_by_net,
                vias_by_net=vias_by_net,
                diff_pairs=diff_pairs,
                all_pads=pads,
            )
        )
    if "diff_pair_uncoupled" in enabled:
        findings.extend(
            check_diff_pairs(
                segments_by_net,
                pads_by_net,
                diff_pairs,
                cfg,
                vias_by_net=vias_by_net,
            )
        )
    if "narrow_serpentine" in enabled:
        findings.extend(check_narrow_serpentine(segments_by_net, pads_by_net, diff_net_set, cfg))
    if "power_neckdown" in enabled:
        findings.extend(
            check_power_neckdown(
                segments_by_net,
                pads_by_net,
                vias_by_net=vias_by_net,
                config=cfg,
            )
        )
    if "trace_width_uniformity" in enabled:
        findings.extend(
            check_trace_width_uniformity(
                segments_by_net,
                pads_by_net,
                diff_net_set,
                cfg,
                vias_by_net=vias_by_net,
                all_vias=vias,
            )
        )
    if "close_redundant_via" in enabled:
        findings.extend(check_close_redundant_vias(vias_by_net, pads_by_net, diff_net_set, cfg))
    if "diff_pair_via_asymmetry" in enabled:
        findings.extend(check_diff_pair_via_asymmetry(segments_by_net, vias_by_net, diff_pairs, cfg))
    if "signal_via_count_limit" in enabled:
        findings.extend(check_signal_via_count_limit(vias_by_net, cfg))
    if "gnd_stitching_via_distance" in enabled:
        findings.extend(check_gnd_stitching_via_distance(vias, diff_net_set, cfg))
    if "single_layer_via_stub" in enabled:
        findings.extend(check_single_layer_via_stub(segments_by_net, vias_by_net, pads_by_net, diff_net_set, cfg))
    if "power_plane_via_transition" in enabled:
        findings.extend(
            check_power_plane_via_transition(segments_by_net, vias_by_net, pads_by_net, pours, diff_net_set, cfg)
        )
    if "micro_segment_staircase" in enabled:
        findings.extend(check_micro_segment_staircase(segments_by_net, vias_by_net, pads_by_net, diff_net_set, cfg))
    if "staircase_routing" in enabled:
        findings.extend(check_staircase_routing(segments_by_net, vias_by_net, pads_by_net, diff_net_set, cfg))
    if "diff_pair_skew" in enabled:
        findings.extend(check_diff_pair_skew(segments_by_net, diff_pairs, cfg, vias_by_net=vias_by_net))
    if "diff_pair_length_limit" in enabled:
        findings.extend(check_diff_pair_length_limit(segments_by_net, diff_pairs, cfg))
    if "via_pad_clearance" in enabled:
        findings.extend(check_via_pad_clearance(vias, pads, cfg))
    layer_count = _detect_layer_count(raw, segments, pads, pours)
    if "via_dfm_limits" in enabled:
        findings.extend(check_via_dfm_limits(vias, pads_by_net, cfg, all_pads=pads, layer_count=layer_count))
    if "crystal_layout_check" in enabled:
        findings.extend(check_crystal_layout(segments_by_net, vias_by_net, cfg, pads=pads, components=components, pours=pours))
    if "sw_bst_via_check" in enabled:
        findings.extend(check_sw_bst_vias(segments_by_net, vias_by_net, pours=pours, pads=pads, raw=raw, config=cfg))
    if "trace_to_trace_pad_clearance" in enabled:
        findings.extend(check_trace_to_trace_pad_clearance(segments, pads, components, raw, cfg, pours=pours))
    if "solder_mask_bridge_web" in enabled:
        findings.extend(check_solder_mask_bridge_web(pads, components, raw, cfg))
    if "qfn_stencil_window_pane" in enabled:
        findings.extend(check_qfn_stencil_window_pane(pads, components, cfg))
    if "drill_to_copper_and_hole_to_hole" in enabled:
        findings.extend(check_drill_to_copper_and_hole_to_hole(vias, pads, segments, cfg))
    if "bga_vip_without_pofv_and_microvia" in enabled:
        findings.extend(check_bga_vip_without_pofv_and_microvia(vias, pads, segments, components, raw, cfg))
    if "qfn_thermal_via_pitch_and_tenting" in enabled:
        findings.extend(check_qfn_thermal_via_pitch_and_tenting(vias, pads, pours, components, cfg))
    if "thermal_via_array_density" in enabled:
        findings.extend(check_thermal_via_array_density(vias, pads, components, cfg))
    if "power_via_ampacity_count" in enabled:
        findings.extend(check_power_via_ampacity_count(vias_by_net, segments_by_net, raw, cfg))
    if "power_trace_ampacity_ipc2152" in enabled:
        findings.extend(check_power_trace_ampacity_ipc2152(segments_by_net, pads_by_net, pours, raw, cfg))
    if "trace_to_board_edge_and_slot_clearance" in enabled:
        findings.extend(check_trace_to_board_edge_and_slot_clearance(segments, vias, pads, pours, board_geom, cfg))
    if "pad_entry_thermal_symmetry" in enabled:
        findings.extend(check_pad_entry_thermal_symmetry(segments_by_net, pads, pours, components, cfg))
    if "agnd_pgnd_single_point_tie" in enabled:
        findings.extend(check_agnd_pgnd_single_point_tie(segments_by_net, vias_by_net, pads, pours, cfg))
    if "same_net_overlap" in enabled:
        findings.extend(check_same_net_overlap(segments_by_net, cfg))
    if "cross_layer_same_net_overlap" in enabled:
        findings.extend(check_cross_layer_same_net_overlap(segments_by_net, cfg))
    if "self_crossing" in enabled:
        findings.extend(check_self_crossing(segments_by_net, cfg))
    mounting_hole_count = 0
    if "mounting_hole_screw_head_clearance" in enabled:
        mh_findings, mounting_hole_count = check_mounting_hole_screw_head_clearance(
            raw, segments, scale, cfg, vias=vias, pours=pours
        )
        findings.extend(mh_findings)
    if "component_body_collision" in enabled:
        findings.extend(check_component_body_collision(components, pads, cfg))
    if "foreign_pad_in_body" in enabled:
        findings.extend(check_foreign_pad_in_body(components, pads, cfg))
    if "board_outline_overhang" in enabled:
        findings.extend(check_board_outline_overhang(components, pads, segments, vias, board_geom, cfg))
    if "connector_mating_access" in enabled:
        findings.extend(check_connector_mating_access(components, board_geom, cfg))
    if "th_opposite_side_clearance" in enabled:
        findings.extend(check_th_opposite_side_clearance(components, pads, cfg))
    if "tall_component_rework_clearance" in enabled:
        findings.extend(check_tall_component_rework_clearance(components, pads, cfg))
    if "dangling_trace_stub" in enabled:
        findings.extend(
            check_dangling_trace_stub(
                segments_by_net, vias_by_net, pads_by_net, pours, diff_net_set, cfg
            )
        )
    if "same_net_trace_in_pour" in enabled:
        findings.extend(
            check_same_net_trace_in_pour(
                segments_by_net, pours, pads_by_net, vias_by_net, cfg
            )
        )
    if "high_speed_short_via_bridge" in enabled:
        findings.extend(
            check_high_speed_short_via_bridge(segments_by_net, vias_by_net, diff_pairs, cfg)
        )
    if "diff_pair_via_inline_orientation" in enabled:
        findings.extend(
            check_diff_pair_via_inline_orientation(segments_by_net, vias_by_net, diff_pairs, cfg)
        )
    if "meander_in_via_crossing_zone" in enabled:
        findings.extend(
            check_meander_in_via_crossing_zone(
                segments_by_net, pads_by_net, vias_by_net, diff_pairs, cfg
            )
        )
    if "micro_jog_kink" in enabled:
        findings.extend(
            check_micro_jog_kink(
                segments_by_net, vias_by_net, pads_by_net, diff_net_set, cfg
            )
        )
    if "highspeed_90deg_bend" in enabled:
        findings.extend(
            check_highspeed_90deg_bend(
                segments_by_net, pads_by_net, diff_net_set, cfg
            )
        )

    findings = _apply_manifest_exemptions(findings, cfg)

    by_check: dict[str, dict[str, int]] = {
        c: {"ERROR": 0, "WARN": 0, "INFO": 0} for c in ALL_CHECKS
    }
    totals = {"ERROR": 0, "WARN": 0, "INFO": 0}
    for f in findings:
        by_check.setdefault(f.check, {"ERROR": 0, "WARN": 0, "INFO": 0})[f.severity] += 1
        totals[f.severity] += 1

    return {
        "units_detected": units,
        "stats": {
            "tracks": len(segments),
            "vias": len(vias),
            "pads": len(pads),
            "diff_pairs": len(diff_pairs),
            "nets": len(segments_by_net),
            "pours": len(pours),
            "mounting_holes": mounting_hole_count,
            "components": len(components),
        },
        "summary": {
            "totals": totals,
            "by_check": by_check,
            "passed": totals["ERROR"] == 0,
        },
        "findings": [asdict(f) for f in findings],
    }


def _parse_min_width_rule(raw_rule: str) -> tuple[str, float]:
    if "=" not in raw_rule:
        raise argparse.ArgumentTypeError(f"Expected PATTERN=WIDTH_MM, got: {raw_rule}")
    pat, val = raw_rule.split("=", 1)
    width = float(val)
    if width <= 0:
        raise argparse.ArgumentTypeError("Min width must be positive")
    return pat.strip(), width


def _parse_via_count_limit_rule(raw_rule: str) -> tuple[str, int]:
    if "=" not in raw_rule:
        raise argparse.ArgumentTypeError(f"Expected PATTERN=MAX_VIAS, got: {raw_rule}")
    pat, val = raw_rule.split("=", 1)
    limit = int(val)
    if limit < 0:
        raise argparse.ArgumentTypeError("Max via count must be non-negative")
    return pat.strip(), limit


def _parse_diff_pair_spec(raw_spec: str) -> tuple[str, str, str]:
    parts = [p.strip() for p in raw_spec.split(":")]
    if len(parts) != 3 or not all(parts):
        raise argparse.ArgumentTypeError(f"Expected NAME:POS_NET:NEG_NET, got: {raw_spec}")
    return parts[0], parts[1], parts[2]


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="EDA-agnostic PCB trace geometry and topology audit tool."
    )
    p.add_argument("input", help="Path to PCB export JSON file (or '-' for stdin)")
    p.add_argument("--units", choices=("auto", "mm", "mil"), default="auto")
    p.add_argument("--json", action="store_true", help="Output full untruncated machine-readable JSON report to stdout")
    p.add_argument("--out-json", default=None, help="Write full untruncated JSON report to this file path")
    p.add_argument("--fail-on-warn", action="store_true", help="Exit non-zero on WARN as well as ERROR")
    p.add_argument("--report-info", action="store_true", help="Include INFO/exempt items in report")
    p.add_argument("--rules-manifest", default=None, help="Path to unified per-board JSON rules manifest")
    p.add_argument("--checks", default=",".join(ALL_CHECKS), help="Comma-separated checks to run")
    p.add_argument("--group", default="", help=f"Comma-separated check groups to run ({', '.join(CHECK_GROUPS.keys())})")
    p.add_argument("--only", default="", help="Comma-separated exact check names to run (overrides --checks)")
    p.add_argument("--angle-tol-deg", type=float, default=2.0)
    p.add_argument("--near-straight-angle-deg", type=float, default=172.0, help="Exempt nearly-straight bends >= this angle from non_45_bend unless --strict-angles (default 172.0 deg)")
    p.add_argument("--angle-fanout-mm", type=float, default=0.6, help="Exempt non-acute pad/via entry jogs within this radius unless --strict-angles (default 0.6 mm)")
    p.add_argument("--strict-angles", action="store_true")
    p.add_argument("--no-fiber-weave-angle-exempt", action="store_true", help="Disable exemption for 7-35 deg fiber-weave zig-zag bends on high-speed/diff-pair nets")
    p.add_argument("--weave-pair-angle-tol-deg", type=float, default=1.0, help="Max |ang_P - ang_N| difference for lockstep fiber-weave diff-pair exemption (default 1.0 deg)")
    p.add_argument("--angle-fanout-long-leg-mm", type=float, default=0.40, help="Do not exempt fanout 90-deg/oblique corners when both legs >= this length (default 0.40 mm)")
    p.add_argument("--foldback-min-mid-mm", type=float, default=0.50, help="Min middle-segment length floor for clean 135-deg U-turn vs short-bevel foldback hook (default 0.50 mm)")
    p.add_argument("--long-seg-angle-check-mm", type=float, default=2.0, help="Min segment length for tighter long-segment non-45 angle check (default 2.0 mm)")
    p.add_argument("--long-seg-angle-tol-deg", type=float, default=1.0, help="Max off-45 angle deviation for segments >= --long-seg-angle-check-mm (default 1.0 deg)")
    p.add_argument("--pad-fanout-mm", type=float, default=1.5)
    p.add_argument("--diff-via-fanout-mm", type=float, default=1.0, help="Exempt diff-pair uncoupled samples within this radius of pair vias (default 1.0 mm)")
    p.add_argument("--diff-sample-step-mm", type=float, default=0.2)
    p.add_argument("--diff-spacing-mm", type=float, default=None)
    p.add_argument("--diff-max-dist-mm", type=float, default=None)
    p.add_argument("--diff-pairs", action="append", default=[], type=_parse_diff_pair_spec)
    p.add_argument("--serpentine-min-gap-w", type=float, default=3.0)
    p.add_argument("--neckdown-max-len-mm", type=float, default=1.5)
    p.add_argument("--power-neckdown-max-len-mm", type=float, default=0.8, help="Max pad neck-down length exempt on power/GND nets (default 0.8 mm / ~31 mil)")
    p.add_argument("--via-neckdown-max-len-mm", type=float, default=1.5, help="Max cumulative fanout-via neck-down length for non-critical signals (0 disables; default 1.5 mm)")
    p.add_argument("--power-via-neckdown-max-len-mm", type=float, default=0.0, help="Max cumulative fanout-via neck-down length for power/GND nets (default 0.0 mm, disabled)")
    p.add_argument("--hs-via-neckdown-max-len-mm", type=float, default=0.0, help="Max cumulative fanout-via neck-down length for HS/RF/diff nets (default 0.0 mm, disabled)")
    p.add_argument("--via-fanout-pad-radius-mm", type=float, default=2.0, help="Cross-layer same-net pad anchor radius for fanout via detection (default 2.0 mm)")
    p.add_argument("--via-fanout-crowd-radius-mm", type=float, default=1.5, help="Radius for dense via field detection (default 1.5 mm)")
    p.add_argument("--via-fanout-min-neighbors", type=int, default=2, help="Min other vias within crowd radius to qualify as dense via field (default 2)")
    p.add_argument("--via-neckdown-min-ratio", type=float, default=0.75, help="Min width/nominal ratio allowed for via_fanout_neckdown exemption (default 0.75)")
    p.add_argument("--teardrop-max-len-mm", type=float, default=0.8, help="Max short pad/via widening teardrop step length to exempt (0 disables; default 0.8 mm)")
    p.add_argument("--teardrop-max-ratio", type=float, default=2.0, help="Max width/nominal ratio allowed for teardrop_step exemption (0 disables; default 2.0)")
    p.add_argument("--overlap-angle-deg", type=float, default=5.0, help="Max angle difference for same_net_overlap near-parallel detection (default 5.0 deg)")
    p.add_argument("--width-tol-mm", type=float, default=0.02)
    p.add_argument("--strict-width", action="store_true")
    p.add_argument("--no-layer-width-change", action="store_true", help="Disallow width changes across layers on signal nets")
    p.add_argument("--allow-power-layer-width-change", action="store_true")
    p.add_argument("--no-power-tree-branch-exempt", action="store_true", help="Disallow monotonic power tree-branch step-downs off a continuing wider trunk")
    p.add_argument("--power-nets", default="", help="Comma-separated extra power net glob patterns")
    p.add_argument("--min-width-mm", action="append", default=[], type=_parse_min_width_rule)
    p.add_argument("--via-dup-dist-mm", type=float, default=1.5)
    p.add_argument("--allow-multi-via-nets", default="", help="Comma-separated net glob patterns allowed close multi-vias")
    p.add_argument("--diff-via-pair-max-dist-mm", type=float, default=2.0, help="Max center-to-center distance between paired P/N diff-pair vias (SuperSpeed/default)")
    p.add_argument("--diff-via-pair-usb2-max-dist-mm", type=float, default=3.5, help="Max center-to-center distance between paired P/N USB 2.0 diff-pair vias (default 3.5 mm)")
    p.add_argument("--via-count-limit", action="append", default=[], type=_parse_via_count_limit_rule, help="Override max via count as PATTERN=MAX_VIAS")
    p.add_argument("--gnd-stitch-error-mm", type=float, default=5.08, help="Max distance from signal via to nearest GND via before ERROR (default 5.08 mm / 200 mil)")
    p.add_argument("--gnd-stitch-hs-warn-mm", type=float, default=2.54, help="Max distance from HS/diff-pair via to nearest GND via before WARN (default 2.54 mm / 100 mil)")
    p.add_argument("--gnd-stitch-exempt-nets", default="", help="Comma-separated net glob patterns exempt from GND stitching via distance check")
    p.add_argument("--micro-seg-min-mm", type=float, default=0.35, help="Min segment length floor for micro-segment staircase check (default 0.35 mm)")
    p.add_argument("--micro-seg-w-mult", type=float, default=1.5, help="Width multiplier for micro-segment staircase check (default 1.5x W)")
    p.add_argument("--micro-seg-run-len", type=int, default=2, help="Consecutive micro-segments before flagging (default 2)")
    p.add_argument("--staircase-short-seg-mm", type=float, default=0.762, help="Short segment threshold for staircase_routing check (default 0.762 mm / 30 mil)")
    p.add_argument("--staircase-min-run-len", type=int, default=4, help="Consecutive short segments before flagging staircase_routing (default 4)")
    p.add_argument("--staircase-density-min-short", type=int, default=6, help="Min short segments for fragmented_chain density hit (default 6)")
    p.add_argument("--staircase-density-median-mm", type=float, default=0.635, help="Max median segment length for fragmented_chain density hit (default 0.635 mm / 25 mil)")
    p.add_argument("--diff-skew-max-mm", type=float, default=None, help="Override max diff-pair P/N length skew in mm")
    p.add_argument("--diff-length-max-mm", type=float, default=None, help="Override max diff-pair leg length in mm")
    p.add_argument("--hs-bridge-max-len-mm", type=float, default=8.0, help="Max minor-layer bridge length for high_speed_short_via_bridge check (default 8.0 mm)")
    p.add_argument("--inline-via-angle-deg", type=float, default=35.0, help="Min acute angle between inter-via vector and adjacent trace for diff_pair_via_inline_orientation (default 35.0 deg)")
    p.add_argument("--meander-via-clearance-mm", type=float, default=0.70, help="Min clearance from diff-pair length-tuning meander to foreign non-GND signal via center (default 0.70 mm)")
    p.add_argument("--via-pad-clearance-mm", type=float, default=0.15, help="Min ordinary via copper-to-pad clearance in mm (default 0.15 mm)")
    p.add_argument("--min-via-drill-mm", type=float, default=0.15, help="Min via finished drill in mm (default 0.15 mm)")
    p.add_argument("--min-via-pad-mm", type=float, default=0.25, help="Min via outer pad diameter in mm (default 0.25 mm)")
    p.add_argument(
        "--fab-preset",
        choices=tuple(FAB_PRESETS.keys()),
        default="default",
        help="Declarative fab DFM preset (default: error annular ring < 0.10 mm; jlcpcb-4l-std: warn < 0.10 mm, error < 0.075 mm)",
    )
    p.add_argument("--min-annular-ring-mm", type=float, default=None, help="Override min via annular ring ERROR limit in mm (overrides --fab-preset error limit)")
    p.add_argument("--annular-ring-tol-mm", type=float, default=0.002, help="Rounding tolerance for annular ring check in mm (default 0.002 mm to avoid false ERRORs on imperial-to-metric rounding)")
    p.add_argument("--max-thermal-via-drill-mm", type=float, default=0.30, help="Max thermal-pad via drill before WARN (default 0.30 mm)")
    p.add_argument("--crystal-max-len-mm", type=float, default=8.0, help="Max passive crystal net length before WARN (default 8.0 mm)")
    p.add_argument("--max-sw-area-mm2", type=float, default=25.0, help="Max SW/LX pour area in mm^2 before WARN (default 25.0 mm^2)")
    p.add_argument("--screw-head-pad-clearance-mm", type=float, default=0.50, help="Min clearance from tightened screw head/washer outer edge to exposed pads/bodies in mm (default 0.50 mm)")
    p.add_argument("--screw-head-trace-clearance-mm", type=float, default=0.30, help="Min clearance from tightened screw head/washer outer edge to outer-layer traces in mm (default 0.30 mm)")
    p.add_argument("--screw-include-washer", action="store_true", help="Use ISO 7089 / DIN 125 flat-washer outer diameter instead of bare pan-head diameter")
    p.add_argument("--screw-head-scale", type=float, default=1.9, help="Fallback screw-head-to-drill diameter ratio for non-standard hole sizes (default 1.9)")
    p.add_argument("--mounting-hole-min-drill-mm", type=float, default=1.80, help="Min drill diameter in mm to auto-detect unlabelled mounting holes from pads/holes (default 1.80 mm)")
    p.add_argument("--min-body-gap-mm", type=float, default=0.30, help="Min component body/courtyard gap before WARN (default 0.30 mm)")
    p.add_argument("--edge-clearance-mm", type=float, default=0.50, help="Min SMT component/pad clearance from board edge before WARN (default 0.50 mm)")
    p.add_argument("--conn-edge-max-mm", type=float, default=3.0, help="Max distance from side-entry connector mating face to board edge before WARN (default 3.0 mm)")
    p.add_argument("--rework-gap-mm", type=float, default=1.0, help="Min clearance from tall components (>=5 mm) to fine-pitch/BGA/QFN ICs before WARN (default 1.0 mm)")
    p.add_argument("--dangling-stub-hs-error-mm", type=float, default=0.25, help="Max dangling trace stub length on high-speed/clock/diff/RF nets before ERROR (default 0.25 mm)")
    p.add_argument("--dangling-stub-normal-error-mm", type=float, default=1.5, help="Max dangling trace stub length on normal signal/power nets before ERROR (default 1.5 mm; shorter stubs report WARN)")
    p.add_argument("--dangling-stub-exempt-nets", default="", help="Comma-separated net glob patterns exempt from dangling_trace_stub check (e.g. open RF tuning stubs)")
    p.add_argument("--pour-trace-min-len-mm", type=float, default=0.5, help="Min length inside a same-net pour before flagging same_net_trace_in_pour (default 0.5 mm)")
    p.add_argument("--pour-trace-fanout-mm", type=float, default=1.5, help="Max short pad/via fanout bridge length exempt inside a same-net pour (default 1.5 mm)")
    p.add_argument("--pour-trace-exempt-nets", default="", help="Comma-separated net glob patterns exempt from same_net_trace_in_pour")
    p.add_argument("--strict-pour-traces", action="store_true", help="Promote same_net_trace_in_pour findings from WARN to ERROR")
    p.add_argument("--include-power-loops", action="store_true", help="Also check multi-layer via/pad-bridged loops on power nets")
    p.add_argument("--strict-power-loops", action="store_true", help="Promote GND/power same-layer trace-only loops from WARN to ERROR")
    p.add_argument("--max-per-check", type=_audit_output.non_negative_int, default=0, help="Max findings printed per check in grouped text mode (default 0 = unlimited)")
    p.add_argument("--max-print", type=_audit_output.non_negative_int, default=0, help="Legacy flat global cap in text mode (default 0 = unlimited)")
    _audit_output.add_output_filter_args(p)
    return p


def _finding_sort_key(f: dict[str, Any]) -> tuple[int, int, float, str]:
    sev_rank = {"ERROR": 0, "WARN": 1, "INFO": 2}.get(f.get("severity", ""), 3)
    is_pwr_width = (
        f.get("check") == "trace_width_uniformity"
        and f.get("details", {}).get("net_class") == "power"
    )
    if sev_rank == 0 and is_pwr_width:
        sub_rank = 0
    elif sev_rank == 0 and f.get("check") in ("same_net_overlap", "cross_layer_same_net_overlap"):
        sub_rank = 1
    elif sev_rank == 0:
        sub_rank = 2
    else:
        sub_rank = 3
    details = f.get("details") or {}
    if f.get("check") == "trace_width_uniformity":
        impact = abs(float(details.get("delta_mm", 0.0))) * float(details.get("run_length_mm", 0.0))
    else:
        impact = 0.0
    return (sev_rank, sub_rank, -impact, f.get("check", ""))


def format_text_report(
    report: dict[str, Any],
    max_print: int = 0,
    max_per_check: int = 0,
    *,
    summary_only: bool = False,
    min_severity: str = "",
    net_patterns: tuple[str, ...] = (),
    layer_patterns: tuple[str, ...] = (),
    out_json_path: str | None = None,
) -> str:
    stats = report["stats"]
    totals = report["summary"]["totals"]
    lines = [
        f"PCB Geometry & Topology Audit (units={report['units_detected']})",
        f"Stats: tracks={stats['tracks']}, vias={stats['vias']}, pads={stats['pads']}, "
        f"diff_pairs={stats['diff_pairs']}, nets={stats['nets']}",
        f"Summary: ERROR={totals['ERROR']}, WARN={totals['WARN']}, INFO={totals['INFO']} "
        f"[{'PASS' if report['summary']['passed'] else 'FAIL'}]",
        "",
        "By check:",
    ]
    for cname, counts in report["summary"]["by_check"].items():
        lines.append(
            f"  - {cname:<28} ERROR={counts['ERROR']:<4} WARN={counts['WARN']:<4} INFO={counts['INFO']}"
        )

    all_findings = report["findings"]
    if out_json_path:
        lines.append("")
        lines.append(f"Full untruncated JSON written to: {out_json_path}")

    if all_findings and (summary_only or len(all_findings) >= 10):
        lines.append("")
        lines.extend(_audit_output.format_root_cause_groups(all_findings, top_k=10, primary_key="net"))

    findings, active_filters = _audit_output.filter_findings_for_display(
        all_findings,
        min_severity=min_severity,
        net_patterns=net_patterns,
        layer_patterns=layer_patterns,
    )
    if active_filters:
        lines.append("")
        lines.append(
            _audit_output.format_display_filter_banner(
                len(findings), len(all_findings), active_filters, totals
            )
        )

    if summary_only:
        return "\n".join(lines)

    if findings:
        if max_print > 0:
            ordered = sorted(findings, key=_finding_sort_key)
            lines.append("")
            shown = ordered[:max_print]
            lines.append(f"Findings ({len(shown)}/{len(findings)} shown):")
            for f in shown:
                lines.append(f"  [{f['severity']}] [{f['check']}] {f['message']}")
            if len(findings) > max_print:
                lines.append(
                    f"  ... ({len(findings) - max_print} more findings; pass --max-print 0, --max-per-check 0, or --out-json <path>)"
                )
        else:
            grouped: dict[str, list[dict[str, Any]]] = defaultdict(list)
            for f in findings:
                grouped[f.get("check", "unknown")].append(f)

            def _group_order(item: tuple[str, list[dict[str, Any]]]) -> tuple[int, int, str]:
                cname, flist = item
                has_err = any(f.get("severity") == "ERROR" for f in flist)
                has_warn = any(f.get("severity") == "WARN" for f in flist)
                return (0 if has_err else (1 if has_warn else 2), 0 if cname == "trace_width_uniformity" else 1, cname)

            total_shown = 0
            section_lines: list[str] = []
            for cname, flist in sorted(grouped.items(), key=_group_order):
                ordered_group = sorted(flist, key=_finding_sort_key)
                shown_group = ordered_group if max_per_check <= 0 else ordered_group[:max_per_check]
                total_shown += len(shown_group)
                section_lines.append(f"  [{cname}] ({len(shown_group)}/{len(flist)} shown):")
                for f in shown_group:
                    section_lines.append(f"    [{f['severity']}] [{f['check']}] {f['message']}")
                if max_per_check > 0 and len(flist) > max_per_check:
                    section_lines.append(
                        f"    ... ({len(flist) - max_per_check} more in {cname}; pass --max-per-check 0 or --out-json <path>)"
                    )

            lines.append("")
            lines.append(f"Findings by check ({total_shown}/{len(findings)} shown):")
            lines.extend(section_lines)
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.input == "-":
        raw = json.load(sys.stdin)
    else:
        raw = json.loads(Path(args.input).read_text(encoding="utf-8"))

    selected: list[str] = []
    if args.group.strip() or args.only.strip():
        if args.group.strip():
            for g in (x.strip() for x in args.group.split(",") if x.strip()):
                if g not in CHECK_GROUPS:
                    print(
                        f"Unknown group(s): {g} (valid: {', '.join(CHECK_GROUPS.keys())})",
                        file=sys.stderr,
                    )
                    return 2
                for c in CHECK_GROUPS[g]:
                    if c not in selected:
                        selected.append(c)
        if args.only.strip():
            for c in (x.strip() for x in args.only.split(",") if x.strip()):
                if c not in ALL_CHECKS:
                    print(f"Unknown check(s): {c}", file=sys.stderr)
                    return 2
                if c not in selected:
                    selected.append(c)
        enabled = tuple(selected)
    else:
        enabled = tuple(c.strip() for c in args.checks.split(",") if c.strip())
        unknown = [c for c in enabled if c not in ALL_CHECKS]
        if unknown:
            print(f"Unknown check(s): {', '.join(unknown)}", file=sys.stderr)
            return 2

    manifest_data: dict[str, Any] | None = None
    if args.rules_manifest:
        manifest_data = load_rules_manifest(args.rules_manifest)

    preset = FAB_PRESETS[args.fab_preset]
    warn_ar = preset["warn_annular_ring_mm"]
    err_ar = args.min_annular_ring_mm if args.min_annular_ring_mm is not None else preset["error_annular_ring_mm"]

    cfg = CheckConfig(
        units=args.units,
        angle_tol_deg=args.angle_tol_deg,
        near_straight_angle_deg=args.near_straight_angle_deg,
        angle_fanout_mm=args.angle_fanout_mm,
        strict_angles=args.strict_angles,
        allow_fiber_weave_angles=not args.no_fiber_weave_angle_exempt,
        weave_pair_angle_tol_deg=args.weave_pair_angle_tol_deg,
        angle_fanout_long_leg_mm=args.angle_fanout_long_leg_mm,
        foldback_min_mid_mm=args.foldback_min_mid_mm,
        long_seg_angle_check_mm=args.long_seg_angle_check_mm,
        long_seg_angle_tol_deg=args.long_seg_angle_tol_deg,
        pad_fanout_mm=args.pad_fanout_mm,
        diff_via_fanout_mm=args.diff_via_fanout_mm,
        diff_sample_step_mm=args.diff_sample_step_mm,
        diff_spacing_mm=args.diff_spacing_mm,
        diff_max_dist_mm=args.diff_max_dist_mm,
        extra_diff_pairs=args.diff_pairs,
        serpentine_min_gap_w=args.serpentine_min_gap_w,
        neckdown_max_len_mm=args.neckdown_max_len_mm,
        power_neckdown_max_len_mm=args.power_neckdown_max_len_mm,
        via_neckdown_max_len_mm=args.via_neckdown_max_len_mm,
        power_via_neckdown_max_len_mm=args.power_via_neckdown_max_len_mm,
        hs_via_neckdown_max_len_mm=args.hs_via_neckdown_max_len_mm,
        via_fanout_pad_radius_mm=args.via_fanout_pad_radius_mm,
        via_fanout_crowd_radius_mm=args.via_fanout_crowd_radius_mm,
        via_fanout_min_neighbors=args.via_fanout_min_neighbors,
        via_neckdown_min_ratio=args.via_neckdown_min_ratio,
        teardrop_max_len_mm=args.teardrop_max_len_mm,
        teardrop_max_ratio=args.teardrop_max_ratio,
        overlap_angle_deg=args.overlap_angle_deg,
        width_tol_mm=args.width_tol_mm,
        strict_width=args.strict_width,
        allow_layer_width_change=not args.no_layer_width_change,
        allow_power_layer_width_change=args.allow_power_layer_width_change,
        allow_power_tree_branch_stepdown=not args.no_power_tree_branch_exempt,
        power_net_patterns=[x.strip() for x in args.power_nets.split(",") if x.strip()],
        min_width_rules=args.min_width_mm,
        via_dup_dist_mm=args.via_dup_dist_mm,
        allow_multi_via_patterns=[
            x.strip() for x in args.allow_multi_via_nets.split(",") if x.strip()
        ],
        diff_via_pair_max_dist_mm=args.diff_via_pair_max_dist_mm,
        diff_via_pair_usb2_max_dist_mm=args.diff_via_pair_usb2_max_dist_mm,
        via_count_limits=args.via_count_limit,
        gnd_stitch_error_mm=args.gnd_stitch_error_mm,
        gnd_stitch_hs_warn_mm=args.gnd_stitch_hs_warn_mm,
        gnd_stitch_exempt_patterns=[
            x.strip() for x in args.gnd_stitch_exempt_nets.split(",") if x.strip()
        ],
        micro_seg_min_mm=args.micro_seg_min_mm,
        micro_seg_w_mult=args.micro_seg_w_mult,
        micro_seg_run_len=args.micro_seg_run_len,
        staircase_short_seg_mm=args.staircase_short_seg_mm,
        staircase_min_run_len=args.staircase_min_run_len,
        staircase_density_min_short=args.staircase_density_min_short,
        staircase_density_median_mm=args.staircase_density_median_mm,
        diff_skew_max_mm=args.diff_skew_max_mm,
        diff_length_max_mm=args.diff_length_max_mm,
        hs_bridge_max_len_mm=args.hs_bridge_max_len_mm,
        inline_via_angle_deg=args.inline_via_angle_deg,
        meander_via_clearance_mm=args.meander_via_clearance_mm,
        via_pad_clearance_mm=args.via_pad_clearance_mm,
        min_via_drill_mm=args.min_via_drill_mm,
        min_via_pad_mm=args.min_via_pad_mm,
        fab_preset=args.fab_preset,
        min_annular_ring_mm=err_ar,
        warn_annular_ring_mm=warn_ar,
        error_annular_ring_mm=err_ar,
        annular_ring_tol_mm=args.annular_ring_tol_mm,
        max_thermal_via_drill_mm=args.max_thermal_via_drill_mm,
        crystal_max_len_mm=args.crystal_max_len_mm,
        max_sw_area_mm2=args.max_sw_area_mm2,
        screw_head_pad_clearance_mm=args.screw_head_pad_clearance_mm,
        screw_head_trace_clearance_mm=args.screw_head_trace_clearance_mm,
        screw_include_washer=args.screw_include_washer,
        screw_head_scale=args.screw_head_scale,
        mounting_hole_min_drill_mm=args.mounting_hole_min_drill_mm,
        min_body_gap_mm=args.min_body_gap_mm,
        edge_clearance_mm=args.edge_clearance_mm,
        conn_edge_max_mm=args.conn_edge_max_mm,
        rework_gap_mm=args.rework_gap_mm,
        dangling_stub_hs_error_mm=args.dangling_stub_hs_error_mm,
        dangling_stub_normal_error_mm=args.dangling_stub_normal_error_mm,
        dangling_stub_exempt_patterns=[
            x.strip() for x in args.dangling_stub_exempt_nets.split(",") if x.strip()
        ],
        pour_trace_min_len_mm=args.pour_trace_min_len_mm,
        pour_trace_fanout_mm=args.pour_trace_fanout_mm,
        pour_trace_exempt_patterns=[
            x.strip() for x in args.pour_trace_exempt_nets.split(",") if x.strip()
        ],
        strict_pour_traces=args.strict_pour_traces,
        report_info=args.report_info,
        enabled_checks=enabled,
        include_power_loops=args.include_power_loops,
        strict_power_loops=args.strict_power_loops,
        rules_manifest=manifest_data,
    )

    report = run_audit(raw, cfg)
    triage_rc = _audit_output.handle_triage_output(
        report,
        args,
        script_name="pcb_geom_check",
        format_fn=format_text_report,
        max_print=args.max_print,
        max_per_check=args.max_per_check,
        as_json=args.json,
    )
    if triage_rc is not None:
        return triage_rc
    if args.out_json:
        _audit_output.write_out_json(report, args.out_json)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(
            _audit_output.render_adaptive_text_report(
                report,
                script_name="pcb_geom_check",
                format_fn=format_text_report,
                max_print=args.max_print,
                max_per_check=args.max_per_check,
                summary_only=args.summary_only,
                min_severity=args.min_severity,
                net_patterns=_audit_output.parse_csv_patterns(args.net),
                layer_patterns=_audit_output.parse_csv_patterns(args.layer),
                out_json_path=args.out_json,
                spillover_threshold=args.spillover_threshold,
            )
        )

    if report["summary"]["totals"]["ERROR"] > 0:
        return 1
    if args.fail_on_warn and report["summary"]["totals"]["WARN"] > 0:
        return 1
    return 0
