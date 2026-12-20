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
from collections import Counter
from pathlib import Path
from typing import Any, Sequence

SEVERITY_RANK: dict[str, int] = {"ERROR": 0, "WARN": 1, "INFO": 2}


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


def add_output_filter_args(parser: argparse.ArgumentParser) -> None:
    """Register unified display-only filter & summary flags across all audit CLIs."""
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
        if str(f.get("severity", "")).upper() == "ERROR":
            err_counts[pair] += 1

    ranked = sorted(counts.items(), key=lambda kv: (-kv[1], kv[0][0], kv[0][1]))[:top_k]
    lines = [f"Top root-cause groups by (check, {primary_key}) [top {len(ranked)} of {len(counts)}]:"]
    for (chk, key_val), cnt in ranked:
        ec = err_counts.get((chk, key_val), 0)
        lines.append(f"  - [{chk}] {primary_key}={key_val}: {cnt} (ERROR={ec})")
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
    """Write full untruncated JSON report to disk, creating parent directories if needed."""
    out_path = Path(out_json_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return out_path
