"""SI audit orchestration, config/finding adapters, CLI parser, and report formatting."""

from __future__ import annotations

import argparse
import json
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

import _audit_output

from .checks_crosstalk_skew import _P2run_checks
from .checks_diff_pair_coupling import _check_diff_pair_coupling_and_vias
from .checks_plane import (
    check_ac_coupling_cap_pad_void_and_placement,
    check_antipad_slot_crossing,
    check_dcdc_hot_loop_l2_gnd_and_cin_vias,
    check_dcdc_inductor_copper_keepout,
    check_ddr4_reference_plane_net,
    check_diff_pair_via_antipad_and_nfp,
    check_plane_edge_clearance,
    check_ref_plane_transition_return,
    check_reference_plane_split_crossing,
    check_via_antipad_grazing,
    run_si_part1_checks,
)
from .checks_safety_weave import (
    _check_esd_tvs_path_via_and_stub,
    _check_fiber_weave_skew_risk,
    _check_isolation_barrier_and_hv_clearance,
    _check_kelvin_sense_noise_crossing,
)
from .models import (
    ALL_CHECKS,
    Finding,
    SIConfig,
    _P1Config,
    _P1Finding,
    _P2Finding,
    _P2SIConfig,
)
from .parsing import _board1_to_p2, parse_board


def _to_p1_config(cfg: SIConfig) -> _P1Config:
    return _P1Config(
        sample_step_mm=cfg.sample_step_mm,
        stitching_cap_radius_mm=cfg.stitching_cap_radius_mm,
        return_via_warn_mm=cfg.return_via_warn_mm,
        return_via_error_mm=cfg.return_via_error_mm,
        diff_via_pair_max_mm=cfg.diff_via_pair_max_mm,
        void_gap_width_mult=cfg.void_gap_width_mult,
        edge_clearance_mm=cfg.edge_clearance_mm,
        edge_h_mult=cfg.edge_h_mult,
        edge_error_mm=cfg.edge_error_mm,
        default_h_mm=cfg.default_h_mm,
        antipad_cluster_gap_mm=cfg.antipad_cluster_gap_mm,
        antipad_trace_proximity_mm=cfg.antipad_trace_proximity_mm,
        antipad_cluster_warn_count=cfg.antipad_cluster_warn_count,
        antipad_cluster_error_count=cfg.antipad_cluster_error_count,
        antipad_graze_mm=cfg.antipad_graze_mm,
        antipad_graze_error_mm=cfg.antipad_graze_error_mm,
        merged_antipad_pair_max_mm=cfg.merged_antipad_pair_max_mm,
        merged_antipad_graze_mm=cfg.merged_antipad_graze_mm,
        report_info=cfg.report_info,
        twenty_h_mult=cfg.twenty_h_mult,
        twenty_h_max_inset_mm=cfg.twenty_h_max_inset_mm,
    )


def _to_p2_config(cfg: SIConfig) -> _P2SIConfig:
    return _P2SIConfig(
        min_parallel_len_mm=cfg.min_parallel_len_mm,
        pad_fanout_excl_mm=cfg.pad_fanout_excl_mm,
        parallel_angle_deg=cfg.parallel_angle_deg,
        grid_cell_mm=cfg.grid_cell_mm,
        diff_vs_clock_min_mm=cfg.diff_vs_clock_min_mm,
        diff_vs_clock_error_mm=cfg.diff_vs_clock_error_mm,
        diff_vs_clock_w_mult=cfg.diff_vs_clock_w_mult,
        diff_vs_other_min_mm=cfg.diff_vs_other_min_mm,
        diff_vs_other_w_mult=cfg.diff_vs_other_w_mult,
        diff_vs_other_error_w_mult=cfg.diff_vs_other_error_w_mult,
        se_hs_3w_mult=cfg.se_hs_3w_mult,
        stub_warn_mm=cfg.stub_warn_mm,
        stub_error_mm=cfg.stub_error_mm,
        default_er_eff=cfg.default_er_eff,
        via_connect_tol_mm=cfg.via_connect_tol_mm,
        local_skew_max_mm=cfg.local_skew_max_mm,
        local_skew_hs_mm=cfg.local_skew_hs_mm,
        local_skew_generic_mm=cfg.local_skew_generic_mm,
        local_skew_sample_step_mm=cfg.local_skew_sample_step_mm,
        endpoint_snap_mm=cfg.endpoint_snap_mm,
        report_info=cfg.report_info,
    )


def _convert_p1_finding(f: _P1Finding) -> Finding:
    coords = (
        [[round(f.location[0], 4), round(f.location[1], 4)]]
        if f.location is not None
        else []
    )
    return Finding(
        check=f.rule,
        severity=f.severity,
        net=f.net or "ALL",
        layer=f.layer or "ALL",
        message=f.message,
        coords_mm=coords,
        details=dict(f.details),
    )


def _convert_p2_finding(f: _P2Finding) -> Finding:
    coords = (
        [[round(f.coord_mm[0], 4), round(f.coord_mm[1], 4)]]
        if f.coord_mm is not None
        else []
    )
    details = dict(f.metrics)
    if f.nets:
        details["nets"] = list(f.nets)
    if f.recommendation:
        details["recommendation"] = f.recommendation
    return Finding(
        check=f.check,
        severity=f.severity,
        net=",".join(f.nets) if f.nets else "ALL",
        layer=f.layer or "ALL",
        message=f.message,
        coords_mm=coords,
        details=details,
    )


def run_audit(raw: Dict[str, Any], config: Optional[SIConfig] = None) -> Dict[str, Any]:
    cfg = config or SIConfig()
    enabled = set(cfg.enabled_checks)
    unknown = enabled - set(ALL_CHECKS)
    if unknown:
        raise ValueError(f"Unknown check(s): {', '.join(sorted(unknown))}")

    board1 = parse_board(raw)
    p1_cfg = _to_p1_config(cfg)
    p2_cfg = _to_p2_config(cfg)

    findings: List[Finding] = []
    for msg in board1.stackup_warnings:
        findings.append(
            Finding(
                check="stackup_validation",
                severity="WARN",
                net="BOARD",
                layer="ALL",
                message=msg,
                details={"subcheck": "stackup_warning"},
            )
        )
    if "reference_plane_split_crossing" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_reference_plane_split_crossing(board1, p1_cfg))
    if "ref_plane_transition_return" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_ref_plane_transition_return(board1, p1_cfg))
    if "plane_edge_clearance" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_plane_edge_clearance(board1, p1_cfg))
    if "antipad_slot_crossing" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_antipad_slot_crossing(board1, p1_cfg))
    if "via_antipad_grazing" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_via_antipad_grazing(board1, p1_cfg))
    if "ac_coupling_cap_pad_void_and_placement" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_ac_coupling_cap_pad_void_and_placement(board1, p1_cfg))
    if "diff_pair_via_antipad_and_nfp" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_diff_pair_via_antipad_and_nfp(board1, p1_cfg))
    if "ddr4_reference_plane_net_check" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_ddr4_reference_plane_net(board1, p1_cfg))
    if "dcdc_inductor_copper_keepout" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_dcdc_inductor_copper_keepout(board1, p1_cfg))
    if "dcdc_hot_loop_l2_gnd_and_cin_vias" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_dcdc_hot_loop_l2_gnd_and_cin_vias(board1, p1_cfg))

    p2_checks = [
        c for c in (
            "inter_net_crosstalk_spacing",
            "inter_layer_broadside_crosstalk",
            "via_stub_length",
            "diff_pair_local_skew",
            "diff_pair_breakout_and_meander_5w",
            "diff_pair_inter_pair_skew",
        )
        if c in enabled
    ]
    if p2_checks:
        board2 = _board1_to_p2(board1)
        p2_report = _P2run_checks(board2, config=p2_cfg, only=p2_checks)
        findings.extend(_convert_p2_finding(f) for f in p2_report.findings)

    if (
        "diff_pair_uncoupled" in enabled
        or "diff_pair_coupling_loose" in enabled
        or "diff_pair_via_asymmetry" in enabled
    ):
        findings.extend(_check_diff_pair_coupling_and_vias(board1, cfg, enabled))

    if "esd_tvs_path_via_and_stub" in enabled:
        findings.extend(_check_esd_tvs_path_via_and_stub(board1, raw, cfg))
    if "isolation_barrier_and_hv_clearance" in enabled:
        findings.extend(_check_isolation_barrier_and_hv_clearance(board1, raw, cfg))
    if "kelvin_sense_noise_crossing" in enabled:
        findings.extend(_check_kelvin_sense_noise_crossing(board1, cfg))
    if "fiber_weave_skew_risk" in enabled:
        findings.extend(_check_fiber_weave_skew_risk(board1, raw, cfg))

    sev_rank = {"ERROR": 0, "WARN": 1, "INFO": 2}
    findings.sort(
        key=lambda f: (
            sev_rank.get(f.severity, 9),
            f.check,
            f.net,
            f.layer,
            f.coords_mm[0] if f.coords_mm else [0.0, 0.0],
            f.message,
        )
    )

    by_check: Dict[str, Dict[str, int]] = {
        c: {"ERROR": 0, "WARN": 0, "INFO": 0} for c in ALL_CHECKS
    }
    totals = {"ERROR": 0, "WARN": 0, "INFO": 0}
    for f in findings:
        by_check.setdefault(f.check, {"ERROR": 0, "WARN": 0, "INFO": 0})[f.severity] += 1
        totals[f.severity] += 1

    return {
        "units_detected": board1.units_input,
        "stats": {
            "tracks": len(board1.tracks),
            "vias": len(board1.vias),
            "pads": len(board1.pads),
            "diff_pairs": len(board1.diff_pairs),
            "pours": len(board1.pours),
            "stackup_layers": len(board1.stackup),
        },
        "summary": {
            "totals": totals,
            "by_check": by_check,
            "passed": totals["ERROR"] == 0,
        },
        "findings": [f.to_dict() for f in findings],
    }


def format_text_report(
    report: Dict[str, Any],
    max_per_check: int = 0,
    max_print: int = 0,
    *,
    summary_only: bool = False,
    min_severity: str = "",
    net_patterns: tuple[str, ...] = (),
    layer_patterns: tuple[str, ...] = (),
    out_json_path: str | None = None,
) -> str:
    totals = report["summary"]["totals"]
    status = "PASS" if report["summary"]["passed"] else "FAIL"
    lines: List[str] = [
        f"PCB SI & Return-Path Audit: {status} "
        f"(ERROR={totals['ERROR']}, WARN={totals['WARN']}, INFO={totals['INFO']})",
        f"Units: {report['units_detected']} | Stats: {json.dumps(report['stats'])}",
        "By check:",
    ]
    for chk, cnt in report["summary"]["by_check"].items():
        if cnt["ERROR"] or cnt["WARN"] or cnt["INFO"]:
            lines.append(f"  - {chk}: ERROR={cnt['ERROR']} WARN={cnt['WARN']} INFO={cnt['INFO']}")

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

    sev_key = lambda f: (_audit_output.SEVERITY_RANK.get(f.get("severity", ""), 3), f.get("check", ""), f.get("net", ""))
    if max_print > 0 and findings:
        ordered = sorted(findings, key=sev_key)
        shown = ordered[:max_print]
        lines.append(f"\nFindings ({len(shown)}/{len(findings)} shown):")
        for f in shown:
            lines.append(f"  [{f['severity']}] [{f['check']}] net={f['net']} layer={f['layer']} - {f['message']}")
        if len(findings) > max_print:
            lines.append(f"  ... ({len(findings) - max_print} more omitted; use --max-print 0, --max-per-check 0, or --out-json)")
        return "\n".join(lines)

    grouped: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    for f in findings:
        grouped[f["check"]].append(f)
    for chk in list(ALL_CHECKS) + [c for c in sorted(grouped.keys()) if c not in ALL_CHECKS]:
        items = sorted(grouped.get(chk, []), key=sev_key)
        if not items:
            continue
        lines.append(f"\n[{chk}] ({len(items)} finding(s))")
        shown = items if max_per_check <= 0 else items[:max_per_check]
        for f in shown:
            lines.append(f"  [{f['severity']}] net={f['net']} layer={f['layer']} - {f['message']}")
        if max_per_check > 0 and len(items) > max_per_check:
            lines.append(f"  ... ({len(items) - max_per_check} more omitted; use --max-per-check 0 or --out-json)")
    return "\n".join(lines)


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Zero-dependency, EDA-agnostic PCB SI & return-path audit gate (20 checks)."
    )
    p.add_argument("input_json", help="Path to exported PCB geometry JSON file (or '-' for stdin).")
    p.add_argument("--json", action="store_true", help="Print full JSON report to stdout.")
    p.add_argument("--out-json", default=None, help="Write full JSON report to file path.")
    p.add_argument("--only", default=None, help="Comma-separated subset of checks to run.")
    p.add_argument("--max-per-check", type=_audit_output.non_negative_int, default=0, help="Max findings printed per check (default 0 = unlimited).")
    p.add_argument("--max-print", type=_audit_output.non_negative_int, default=0, help="Legacy flat global cap in text mode (default 0 = unlimited).")
    p.add_argument("--fail-on-warn", action="store_true", help="Exit non-zero on WARN as well as ERROR.")
    p.add_argument("--report-info", action="store_true", help="Include INFO findings (e.g. 20H, skipped checks).")
    p.add_argument("--local-skew-max-mm", type=float, default=None, help="Override diff_pair_local_skew threshold (mm).")
    p.add_argument("--edge-clearance-mm", type=float, default=0.5, help="Minimum plane/board edge clearance floor (mm).")
    p.add_argument("--min-parallel-len-mm", type=float, default=3.0, help="Minimum parallel overlap length for crosstalk (mm).")
    p.add_argument("--antipad-graze-mm", type=float, default=0.48, help="Single foreign signal via antipad grazing WARN threshold (mm).")
    p.add_argument("--merged-antipad-graze-mm", type=float, default=0.65, help="Merged 2-via peanut antipad grazing WARN threshold (mm).")
    _audit_output.add_output_filter_args(p)
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _build_parser().parse_args(argv)
    if args.input_json == "-":
        raw = json.load(sys.stdin)
    else:
        raw = json.loads(Path(args.input_json).read_text(encoding="utf-8"))
    enabled = (
        tuple(c.strip() for c in args.only.split(",") if c.strip())
        if args.only
        else ALL_CHECKS
    )
    unknown = [c for c in enabled if c not in ALL_CHECKS]
    if unknown:
        print(f"Unknown check(s): {', '.join(unknown)}", file=sys.stderr)
        return 2
    cfg = SIConfig(
        report_info=args.report_info,
        enabled_checks=enabled,
        local_skew_max_mm=args.local_skew_max_mm,
        edge_clearance_mm=args.edge_clearance_mm,
        min_parallel_len_mm=args.min_parallel_len_mm,
        antipad_graze_mm=args.antipad_graze_mm,
        merged_antipad_graze_mm=args.merged_antipad_graze_mm,
    )
    report = run_audit(raw, cfg)
    triage_rc = _audit_output.handle_triage_output(
        report,
        args,
        script_name="pcb_si_check",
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
                script_name="pcb_si_check",
                format_fn=format_text_report,
                max_per_check=args.max_per_check,
                max_print=args.max_print,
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
