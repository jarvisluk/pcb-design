"""CLI entry point for Phase 1 Transactional PCB Geometric Optimizer.

Usage:
    python3 -m pcb_optimizer.cli --board audit_board.json --out-patch patch.json \
        [--pcb board.kicad_pcb] [--passes all|antipad,via_escape,angle,serpentine]
"""

from __future__ import annotations

import argparse
import json
import os
from typing import Any, Callable, Dict, List, Optional

from .adapters.kicad_adapter import apply_patch_to_kicad
from .passes.pass_angle_staircase import run_angle_staircase
from .passes.pass_antipad_astar import run_antipad_astar
from .passes.pass_serpentine_3w import run_serpentine_3w
from .passes.pass_via_escape import run_via_escape
from .pcb_opt_core import BoardModel, DeltaPatch

PASS_REGISTRY: Dict[str, Callable[[BoardModel], Dict[str, Any]]] = {
    "antipad": run_antipad_astar,
    "via_escape": run_via_escape,
    "angle": run_angle_staircase,
    "serpentine": run_serpentine_3w,
}

DEFAULT_PASS_ORDER: List[str] = ["antipad", "via_escape", "angle", "serpentine"]


def run_pipeline(
    board: BoardModel,
    passes: Optional[List[str]] = None,
) -> tuple[DeltaPatch, Dict[str, Any]]:
    selected = passes if passes else list(DEFAULT_PASS_ORDER)
    combined = DeltaPatch(metadata={"passes": selected})
    summary: Dict[str, Any] = {}

    for name in selected:
        fn = PASS_REGISTRY.get(name)
        if fn is None:
            raise ValueError(f"Unknown pass: {name!r}. Valid: {list(PASS_REGISTRY)}")
        res = fn(board)
        for p in res.get("patches", []):
            combined.remove_tracks.extend(p.remove_tracks)
            combined.add_tracks.extend(p.add_tracks)
            combined.move_vias.extend(p.move_vias)
            combined.remove_vias.extend(p.remove_vias)
            combined.add_vias.extend(p.add_vias)
            combined.modify_widths.extend(p.modify_widths)
        summary[name] = {
            "attempted": res["attempted"],
            "committed": res["committed"],
            "rolled_back": res["rolled_back"],
        }

    return combined, summary


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        prog="pcb_optimizer",
        description="Phase 1 Transactional PCB Geometric Optimizer",
    )
    parser.add_argument("--board", required=True, help="Path to audit_board.json")
    parser.add_argument("--out-patch", required=True, help="Path to write DeltaPatch JSON")
    parser.add_argument("--pcb", default=None, help="Optional .kicad_pcb file to patch via pcbnew")
    parser.add_argument(
        "--passes",
        default="all",
        help="Comma-separated passes: all | antipad,via_escape,angle,serpentine",
    )
    args = parser.parse_args(argv)

    if args.passes.strip().lower() == "all":
        pass_list = list(DEFAULT_PASS_ORDER)
    else:
        pass_list = [p.strip() for p in args.passes.split(",") if p.strip()]

    board = BoardModel.from_json(args.board)
    combined_patch, summary = run_pipeline(board, passes=pass_list)

    out_dir = os.path.dirname(os.path.abspath(args.out_patch))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    with open(args.out_patch, "w", encoding="utf-8") as fh:
        fh.write(combined_patch.to_json(indent=2))

    output: Dict[str, Any] = {
        "board": args.board,
        "out_patch": args.out_patch,
        "passes": summary,
        "patch_counts": {
            "remove_tracks": len(combined_patch.remove_tracks),
            "add_tracks": len(combined_patch.add_tracks),
            "move_vias": len(combined_patch.move_vias),
            "remove_vias": len(combined_patch.remove_vias),
            "add_vias": len(combined_patch.add_vias),
            "modify_widths": len(combined_patch.modify_widths),
        },
    }

    if args.pcb:
        output["kicad_apply"] = apply_patch_to_kicad(args.pcb, combined_patch.to_dict())

    print(json.dumps(output, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
