#!/usr/bin/env python3
"""Shared zero-dependency output, display-filtering, and root-cause summary helpers
for the EDA-agnostic PCB audit suite.

Iron rule: Display filters (--summary-only, --min-severity, --net, --layer,
--max-per-check, --max-print) NEVER mutate audit truth (summary.totals,
summary.by_check, summary.passed, exit codes, or --out-json / --json payloads).
"""

from __future__ import annotations

import argparse
import fnmatch
import json
import os
import sys
import tempfile
import time
from collections import Counter
from pathlib import Path
from typing import Any, Callable, Sequence

import _audit_triage

SEVERITY_RANK: dict[str, int] = {"ERROR": 0, "WARN": 1, "INFO": 2}
DEFAULT_SPILLOVER_THRESHOLD: int = 50
DEFAULT_SPILLOVER_MAX_BYTES: int = 16 * 1024


def non_negative_int(val: str) -> int:
    try:
        parsed = int(val)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"Expected non-negative integer, got '{val}'") from exc
    if parsed < 0:
        raise argparse.ArgumentTypeError(f"Expected non-negative integer, got {parsed}")
    return parsed


_non_negative_int = non_negative_int


def parse_csv_patterns(raw: str | None) -> tuple[str, ...]:
    if not raw or not raw.strip():
        return ()
    return tuple(p.strip() for p in raw.split(",") if p.strip())


def _norm_min_severity(val: str | None) -> str:
    if not val or not val.strip():
        return ""
    up = val.strip().upper()
    if up not in SEVERITY_RANK:
        raise argparse.ArgumentTypeError(
            f"Invalid --min-severity '{val}' (expected ERROR, WARN, or INFO)"
        )
    return up


def add_triage_args(parser: argparse.ArgumentParser) -> None:
    """Register unified --tier, --waivers, and --worklist arguments across all audit CLIs."""
    parser.add_argument(
        "--tier",
        default="",
        help="Optional severity/priority tier gate (comma-separated: p0, p1, p2; e.g. 'p0' or 'p0,p1').",
    )
    parser.add_argument(
        "--waivers",
        default=None,
        help="Path to audit_waivers.json with fingerprinted user-approved waivers.",
    )
    parser.add_argument(
        "--worklist",
        action="store_true",
        help="Output clustered task cards instead of raw per-finding report.",
    )
    parser.add_argument(
        "--worklist-limit",
        type=_non_negative_int,
        default=15,
        help="Maximum task cards to display in --worklist mode (0 = unlimited; default: 15).",
    )
    parser.add_argument(
        "--cluster-radius-mm",
        type=float,
        default=_audit_triage.DEFAULT_CLUSTER_RADIUS_MM,
        help=f"Euclidean clustering radius in mm for --worklist (default: {_audit_triage.DEFAULT_CLUSTER_RADIUS_MM}).",
    )
    parser.add_argument(
        "--worklist-format",
        choices=("text", "json"),
        default="text",
        help="Output format for --worklist: text or json (default: text).",
    )


def handle_triage_output(
    report: dict[str, Any],
    args: argparse.Namespace,
    *,
    script_name: str,
    format_fn: Callable[..., str],
    max_print: int = 0,
    max_per_check: int = 0,
    as_json: bool = False,
) -> int | None:
    """Handle --tier / --waivers / --worklist when any of them is active.

    Returns an integer exit code when handled, or None when none of the triage
    flags were passed (preserving 100% backward-compatible default behavior).
    """
    raw_tier = str(getattr(args, "tier", "") or "").strip()
    waivers_path = getattr(args, "waivers", None)
    want_worklist = bool(getattr(args, "worklist", False))

    if not raw_tier and not waivers_path and not want_worklist:
        return None

    try:
        tiers = _audit_triage.parse_tiers_arg(raw_tier) if raw_tier else ()
    except ValueError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    waivers: list[dict[str, Any]] | None = None
    if waivers_path:
        try:
            waivers = _audit_triage.load_waivers(waivers_path)
        except (OSError, json.JSONDecodeError, ValueError) as exc:
            print(f"Error loading waivers '{waivers_path}': {exc}", file=sys.stderr)
            return 2

    cluster_radius_mm = float(getattr(args, "cluster_radius_mm", _audit_triage.DEFAULT_CLUSTER_RADIUS_MM))
    worklist_limit = int(getattr(args, "worklist_limit", 15))
    worklist_format = str(getattr(args, "worklist_format", "text"))
    out_json_path = getattr(args, "out_json", None)

    worklist = _audit_triage.build_worklist(
        report,
        script_name=script_name,
        tiers=tiers or None,
        waivers=waivers,
        cluster_radius_mm=cluster_radius_mm,
        limit=worklist_limit,
    )

    if out_json_path:
        write_out_json(report, out_json_path)

    if want_worklist:
        if worklist_format == "json" or as_json:
            print(_audit_triage.render_worklist_json(worklist))
        else:
            print(_audit_triage.render_worklist_text(worklist, out_json_path=out_json_path))
    elif as_json:
        payload = dict(report)
        payload["triage"] = {
            "selected_tiers": worklist["selected_tiers"],
            "active_by_tier": worklist["active_by_tier"],
            "active_in_tier": worklist["active_in_tier"],
            "waived_count": worklist["waived_count"],
            "stale_waivers": worklist["stale_waivers"],
            "rejected_waivers": worklist["rejected_waivers"],
            "passed": worklist["passed"],
        }
        print(json.dumps(payload, ensure_ascii=False, indent=2))
    else:
        waiver_res = _audit_triage.apply_waivers(report.get("findings", []), waivers)
        active_findings = waiver_res["active_findings"]
        if tiers:
            tier_set = set(tiers)
            display_findings = [
                f for f in active_findings if _audit_triage.classify_tier(f, script_name) in tier_set
            ]
        else:
            display_findings = active_findings
        filtered_report = dict(report)
        filtered_report["findings"] = display_findings
        body = render_adaptive_text_report(
            filtered_report,
            script_name=script_name,
            format_fn=format_fn,
            max_print=max_print,
            max_per_check=max_per_check,
            summary_only=bool(getattr(args, "summary_only", False)),
            min_severity=str(getattr(args, "min_severity", "") or ""),
            net_patterns=parse_csv_patterns(getattr(args, "net", "")),
            layer_patterns=parse_csv_patterns(getattr(args, "layer", "")),
            out_json_path=out_json_path,
            spillover_threshold=int(getattr(args, "spillover_threshold", DEFAULT_SPILLOVER_THRESHOLD)),
        )
        footer_lines = ["", _audit_triage.format_tier_summary_line(worklist)]
        if worklist.get("stale_waivers"):
            footer_lines.append(f"Stale waivers (0 matches): {', '.join(worklist['stale_waivers'])}")
        if worklist.get("rejected_waivers"):
            footer_lines.append(
                f"Rejected waivers (approved_by != 'user'): {', '.join(worklist['rejected_waivers'])}"
            )
        if tiers:
            sel_label = ",".join(tiers)
            gate_status = "PASS" if worklist["active_in_tier"] == 0 else "FAIL"
            footer_lines.append(
                f"Exit gate (--tier {sel_label}): {gate_status} ({worklist['active_in_tier']} active in tier)"
            )
        print(body + "\n".join(footer_lines))

    if tiers:
        return 1 if worklist["active_in_tier"] > 0 else 0

    waiver_res = _audit_triage.apply_waivers(report.get("findings", []), waivers)
    active_errors = sum(1 for f in waiver_res["active_findings"] if str(f.get("severity", "")).upper() == "ERROR")
    active_warns = sum(1 for f in waiver_res["active_findings"] if str(f.get("severity", "")).upper() == "WARN")
    if active_errors > 0:
        return 1
    if bool(getattr(args, "fail_on_warn", False)) and active_warns > 0:
        return 1
    return 0


def add_output_filter_args(parser: argparse.ArgumentParser) -> None:
    """Register unified display-only filter, summary & triage flags across all audit CLIs."""
    add_triage_args(parser)
    parser.add_argument(
        "--summary-only",
        action="store_true",
        help="Print only compact summary & top root-cause groups to stdout (never truncates --out-json)",
    )
    parser.add_argument(
        "--min-severity",
        type=_norm_min_severity,
        default="",
        help="Display-only minimum severity filter for text output: ERROR, WARN, or INFO (does not alter totals, exit code, or --out-json)",
    )
    parser.add_argument(
        "--net",
        default="",
        help="Display-only comma-separated net glob filter for text output (e.g. 'USB3*,BAT'; does not alter totals, exit code, or --out-json)",
    )
    parser.add_argument(
        "--layer",
        default="",
        help="Display-only comma-separated layer glob filter for text output (e.g. 'Top,In1*'; does not alter totals, exit code, or --out-json)",
    )
    parser.add_argument(
        "--spillover-threshold",
        type=_non_negative_int,
        default=DEFAULT_SPILLOVER_THRESHOLD,
        help=(
            f"Adaptive text-mode auto-spillover threshold (default: {DEFAULT_SPILLOVER_THRESHOLD} findings or "
            f"{DEFAULT_SPILLOVER_MAX_BYTES // 1024} KB). When exceeded in text mode, writes full untruncated JSON "
            "to a temp file (or reuses --out-json) and prints compact summary + Top-10 root-cause groups to stdout. "
            "Set 0 to disable auto-spillover and always print full text inline."
        ),
    )


def _field_matches_patterns(val: str, patterns: Sequence[str]) -> bool:
    if not patterns:
        return True
    if not val:
        return False
    tokens = [t.strip().lower() for t in str(val).split(",") if t.strip()]
    if not tokens:
        return False
    for pat in patterns:
        pl = pat.lower()
        for tok in tokens:
            if fnmatch.fnmatch(tok, pl):
                return True
    return False


def filter_findings_for_display(
    findings: Sequence[dict[str, Any]],
    *,
    min_severity: str = "",
    net_patterns: Sequence[str] = (),
    layer_patterns: Sequence[str] = (),
) -> tuple[list[dict[str, Any]], list[str]]:
    """Filter findings for text display ONLY; returns (filtered_list, active_filter_labels)."""
    active: list[str] = []
    min_rank = SEVERITY_RANK.get(min_severity.upper(), 99) if min_severity else 99
    if min_severity:
        active.append(f"min-severity={min_severity.upper()}")
    if net_patterns:
        active.append(f"net={','.join(net_patterns)}")
    if layer_patterns:
        active.append(f"layer={','.join(layer_patterns)}")

    if not active:
        return list(findings), active

    out: list[dict[str, Any]] = []
    for f in findings:
        if min_severity:
            sev = str(f.get("severity", "")).upper()
            if SEVERITY_RANK.get(sev, 99) > min_rank:
                continue
        if net_patterns:
            details = f.get("details") if isinstance(f.get("details"), dict) else {}
            net_val = str(f.get("net") or details.get("net") or "")
            if not _field_matches_patterns(net_val, net_patterns):
                continue
        if layer_patterns:
            details = f.get("details") if isinstance(f.get("details"), dict) else {}
            layer_val = str(f.get("layer") or details.get("layer") or "")
            if not _field_matches_patterns(layer_val, layer_patterns):
                continue
        out.append(f)
    return out, active


def format_root_cause_groups(
    findings: Sequence[dict[str, Any]],
    *,
    top_k: int = 10,
    primary_key: str = "net",
) -> list[str]:
    """Build deterministic Top-K root-cause aggregation lines sorted by (-count, check, key)."""
    if not findings:
        return []
    counts: Counter[tuple[str, str]] = Counter()
    err_counts: Counter[tuple[str, str]] = Counter()
    warn_counts: Counter[tuple[str, str]] = Counter()
    for f in findings:
        chk = str(f.get("check") or "unknown")
        details = f.get("details") if isinstance(f.get("details"), dict) else {}
        key_val = str(f.get(primary_key) or details.get(primary_key) or "").strip()
        if not key_val and primary_key != "layer":
            key_val = str(f.get("layer") or details.get("layer") or "(none)").strip()
        if not key_val:
            key_val = "(none)"
        pair = (chk, key_val)
        counts[pair] += 1
        sev = str(f.get("severity", "")).upper()
        if sev == "ERROR":
            err_counts[pair] += 1
        elif sev == "WARN":
            warn_counts[pair] += 1

    ranked = sorted(
        counts.items(),
        key=lambda kv: (
            0 if err_counts.get(kv[0], 0) > 0 else (1 if warn_counts.get(kv[0], 0) > 0 else 2),
            -err_counts.get(kv[0], 0),
            -warn_counts.get(kv[0], 0),
            -kv[1],
            kv[0][0],
            kv[0][1],
        ),
    )[:top_k]
    lines = [f"Top root-cause groups by (check, {primary_key}) [top {len(ranked)} of {len(counts)}]:"]
    for (chk, key_val), cnt in ranked:
        ec = err_counts.get((chk, key_val), 0)
        wc = warn_counts.get((chk, key_val), 0)
        lines.append(f"  - [{chk}] {primary_key}={key_val}: {cnt} (ERROR={ec}, WARN={wc})")
    return lines


def format_display_filter_banner(
    shown_count: int,
    total_count: int,
    active_filters: Sequence[str],
    totals: dict[str, int],
) -> str:
    return (
        f"Display filter ({'; '.join(active_filters)}): showing {shown_count}/{total_count} findings "
        f"(unfiltered totals: ERROR={totals.get('ERROR', 0)}, WARN={totals.get('WARN', 0)}, INFO={totals.get('INFO', 0)})"
    )


def write_out_json(report: dict[str, Any], out_json_path: str) -> Path:
    """Atomically write full untruncated JSON report to disk, creating parent directories if needed."""
    out_path = Path(out_json_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    fd, tmp_path_str = tempfile.mkstemp(
        prefix=f".{out_path.name}.",
        suffix=".tmp",
        dir=str(out_path.parent),
    )
    tmp_path = Path(tmp_path_str)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(payload)
        os.replace(tmp_path, out_path)
    except Exception:
        try:
            tmp_path.unlink(missing_ok=True)
        except OSError:
            pass
        raise
    return out_path


def _prune_stale_spillover_files(tmp_dir: Path, max_age_sec: int = 86400) -> None:
    """Best-effort cleanup of stale pcb_audit_*.json spillover files owned by current user."""
    now = time.time()
    uid = os.getuid() if hasattr(os, "getuid") else None
    try:
        for p in tmp_dir.glob("pcb_audit_*.json"):
            try:
                st = p.stat()
                if uid is not None and st.st_uid != uid:
                    continue
                if now - st.st_mtime > max_age_sec:
                    p.unlink(missing_ok=True)
            except OSError:
                continue
    except OSError:
        pass


def write_spillover_json(report: dict[str, Any], script_name: str) -> Path:
    """Atomically write full untruncated JSON report to tempfile.gettempdir()."""
    ts = time.strftime("%Y%m%d_%H%M%S")
    safe_name = "".join(c if (c.isalnum() or c in "_-") else "_" for c in script_name) or "audit"
    prefix = f"pcb_audit_{safe_name}_{ts}_{os.getpid()}_"
    tmp_dir = Path(tempfile.gettempdir())
    tmp_dir.mkdir(parents=True, exist_ok=True)
    _prune_stale_spillover_files(tmp_dir)
    fd, tmp_path_str = tempfile.mkstemp(prefix=prefix, suffix=".json", dir=str(tmp_dir))
    tmp_path = Path(tmp_path_str)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    except Exception:
        try:
            tmp_path.unlink(missing_ok=True)
        except OSError:
            pass
        raise
    return tmp_path


def render_adaptive_text_report(
    report: dict[str, Any],
    *,
    script_name: str,
    format_fn: Callable[..., str],
    max_print: int = 0,
    max_per_check: int = 0,
    summary_only: bool = False,
    min_severity: str = "",
    net_patterns: tuple[str, ...] = (),
    layer_patterns: tuple[str, ...] = (),
    out_json_path: str | None = None,
    spillover_threshold: int = DEFAULT_SPILLOVER_THRESHOLD,
    spillover_max_bytes: int = DEFAULT_SPILLOVER_MAX_BYTES,
) -> str:
    """Render text report with adaptive auto-spillover for large outputs.

    - Small outputs (display findings <= spillover_threshold AND <= spillover_max_bytes):
      printed full inline to stdout with zero extra files.
    - Large outputs (exceeding either threshold, when spillover_threshold > 0 and no explicit
      --summary-only / --max-print / --max-per-check cap is set):
      short-circuits count overflow before rendering full text, writes 100% untruncated JSON
      to tempfile.gettempdir() (or reuses explicit --out-json without creating a duplicate temp
      file), and switches stdout to compact summary + Top-10 root-cause groups + file path.
    - If temp file write fails (e.g. read-only /tmp), warns on stderr and falls back to full stdout.
    """
    common_kwargs: dict[str, Any] = {
        "max_print": max_print,
        "max_per_check": max_per_check,
        "min_severity": min_severity,
        "net_patterns": net_patterns,
        "layer_patterns": layer_patterns,
    }
    if summary_only:
        return format_fn(report, **common_kwargs, summary_only=True, out_json_path=out_json_path)

    if spillover_threshold <= 0 or max_print > 0 or max_per_check > 0:
        return format_fn(report, **common_kwargs, summary_only=False, out_json_path=out_json_path)

    all_findings = report.get("findings", [])
    display_findings, active_filters = filter_findings_for_display(
        all_findings,
        min_severity=min_severity,
        net_patterns=net_patterns,
        layer_patterns=layer_patterns,
    )
    exceeds_count = len(display_findings) > spillover_threshold
    full_text: str | None = None
    text_bytes = 0
    exceeds_bytes = False

    if not exceeds_count:
        full_text = format_fn(report, **common_kwargs, summary_only=False, out_json_path=out_json_path)
        text_bytes = len(full_text.encode("utf-8"))
        exceeds_bytes = text_bytes > spillover_max_bytes
        if not exceeds_bytes:
            return full_text

    target_json_path = out_json_path
    if not target_json_path:
        try:
            target_json_path = str(write_spillover_json(report, script_name))
        except OSError as exc:
            print(
                f"[WARN] Adaptive spillover failed ({exc}); falling back to full stdout.",
                file=sys.stderr,
            )
            if full_text is not None:
                return full_text
            return format_fn(report, **common_kwargs, summary_only=False, out_json_path=out_json_path)

    reasons: list[str] = []
    if exceeds_count:
        if active_filters:
            reasons.append(
                f"{len(display_findings)} matched/{len(all_findings)} total findings > {spillover_threshold}"
            )
        else:
            reasons.append(f"{len(display_findings)} findings > {spillover_threshold}")
    if exceeds_bytes:
        reasons.append(f"{text_bytes} bytes > {spillover_max_bytes} bytes")

    summary_text = format_fn(
        report,
        **common_kwargs,
        summary_only=True,
        out_json_path=target_json_path,
    )
    footer = [
        "",
        f"Adaptive spillover active ({', '.join(reasons)}): stdout switched to compact summary to prevent buffer truncation.",
        "Tip: inspect the JSON path above, drill down with --only / --min-severity / --net / --layer, or pass --spillover-threshold 0 for full stdout.",
    ]
    return summary_text + "\n".join(footer)
