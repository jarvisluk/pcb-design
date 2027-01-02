"""CLI entry point for Phase 2 of the PCB Geometric Optimizer.

Usage:
    python3 -m pcb_optimizer_p2.cli --board audit_board.json --out-patch patch_p2.json \
        [--emit-lceda-js out.js] [--board-height 60.0]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Optional, Sequence

from .adapter_lceda import emit_lceda_js
from .pass_diff_coupled import DeltaPatch, run_diff_coupled_pass
from .pass_via_symmetry import run_via_symmetry_pass


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="pcb_optimizer_p2",
        description="Phase 2 PCB Geometric Optimizer: Coupled Diff-Pair Routing + Mirror-Via Symmetry + EasyEDA Pro Adapter",
    )
    parser.add_argument("--board", required=True, help="Input board JSON path (audit_board.json, units=mm)")
    parser.add_argument("--out-patch", required=True, help="Output DeltaPatch JSON path")
    parser.add_argument("--emit-lceda-js", default=None, help="Optional output EasyEDA Pro JavaScript file path")
    parser.add_argument("--board-height", type=float, default=60.0, help="Board height in mm for Y-down -> Y-up transform")
    parser.add_argument("--nominal-gap", type=float, default=0.2, help="Nominal diff-pair edge-to-edge gap in mm")
    parser.add_argument("--min-clr", type=float, default=0.18, help="Minimum obstacle clearance in mm")
    parser.add_argument("--grid-step", type=float, default=0.25, help="Octilinear A* grid step in mm")
    parser.add_argument("--max-skew", type=float, default=0.08, help="Max allowed |Lp - Ln| before mini-trombone in mm")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    board_path = Path(args.board)
    with board_path.open("r", encoding="utf-8") as f:
        board = json.load(f)

    patch_diff, report_diff = run_diff_coupled_pass(
        board,
        nominal_gap=args.nominal_gap,
        min_clr=args.min_clr,
        grid_step=args.grid_step,
        max_skew_mm=args.max_skew,
    )
    patch_via, report_via = run_via_symmetry_pass(
        board,
        min_clr_mm=args.min_clr,
    )

    merged = DeltaPatch().merge(patch_diff).merge(patch_via)

    out_patch_path = Path(args.out_patch)
    out_patch_path.parent.mkdir(parents=True, exist_ok=True)
    with out_patch_path.open("w", encoding="utf-8") as f:
        json.dump(merged.to_dict(), f, indent=2)

    if args.emit_lceda_js:
        js_code = emit_lceda_js(merged, board_height_mm=args.board_height)
        js_path = Path(args.emit_lceda_js)
        js_path.parent.mkdir(parents=True, exist_ok=True)
        with js_path.open("w", encoding="utf-8") as f:
            f.write(js_code)

    summary = {
        "diff_coupled": report_diff,
        "via_symmetry": report_via,
        "patch_counts": {k: len(v) for k, v in merged.to_dict().items()},
    }
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
