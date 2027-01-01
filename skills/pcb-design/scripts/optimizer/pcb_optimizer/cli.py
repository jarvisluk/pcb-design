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
from .passes.pass_staircase_straighten import run_staircase_straighten
from .passes.pass_stub_prune import run_stub_prune
from .passes.pass_via_escape import run_via_escape
from .passes.pass_width_normalize import run_width_normalize
from .pcb_opt_core import (
    DEFAULT_MIN_CLEARANCE,
    MIN_CLEARANCE_FLOOR,
    BoardModel,
    DeltaPatch,
    discover_kicad_pro,
)

PASS_REGISTRY: Dict[str, Callable[..., Dict[str, Any]]] = {
    "stub_prune": run_stub_prune,
    "width_normalize": run_width_normalize,
    "antipad": run_antipad_astar,
    "via_escape": run_via_escape,
    "angle": run_angle_staircase,
    "staircase_straighten": run_staircase_straighten,
    "serpentine": run_serpentine_3w,
}

DEFAULT_PASS_ORDER: List[str] = [
    "stub_prune",
    "width_normalize",
    "antipad",
    "via_escape",
    "angle",
    "staircase_straighten",
    "serpentine",
]


def run_pipeline(
    board: BoardModel,
    passes: Optional[List[str]] = None,
    min_clearance: float = DEFAULT_MIN_CLEARANCE,
) -> tuple[DeltaPatch, Dict[str, Any]]:
    effective_clr = max(float(min_clearance), board.default_clearance, MIN_CLEARANCE_FLOOR)
    selected = passes if passes else list(DEFAULT_PASS_ORDER)
    combined = DeltaPatch(metadata={"passes": selected, "min_clearance": effective_clr})
    summary: Dict[str, Any] = {}

    for name in selected:
        fn = PASS_REGISTRY.get(name)
        if fn is None:
            raise ValueError(f"Unknown pass: {name!r}. Valid: {list(PASS_REGISTRY)}")
        res = fn(board, min_clearance=effective_clr)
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
        "--kicad-pro",
        default=None,
        help="Optional .kicad_pro file for netclass clearances (auto-discovered if omitted)",
    )
    parser.add_argument(
        "--min-clearance",
        type=float,
        default=DEFAULT_MIN_CLEARANCE,
        help=f"Minimum clearance floor in mm (default: {DEFAULT_MIN_CLEARANCE}, floor: {MIN_CLEARANCE_FLOOR})",
    )
    parser.add_argument(
        "--passes",
        default="all",
        help="Comma-separated passes: all | stub_prune,width_normalize,antipad,via_escape,angle,staircase_straighten,serpentine",
    )
    args = parser.parse_args(argv)

    if args.passes.strip().lower() == "all":
        pass_list = list(DEFAULT_PASS_ORDER)
    else:
        pass_list = [p.strip() for p in args.passes.split(",") if p.strip()]

    board = BoardModel.from_json(args.board)
    pro_path = args.kicad_pro or discover_kicad_pro(args.board)
    if pro_path is None and args.pcb:
        pro_path = discover_kicad_pro(args.pcb)
    if pro_path and os.path.isfile(pro_path):
        board.load_kicad_pro(pro_path)

    effective_clr = max(float(args.min_clearance), board.default_clearance, MIN_CLEARANCE_FLOOR)
    combined_patch, summary = run_pipeline(
        board, passes=pass_list, min_clearance=effective_clr
    )

    out_dir = os.path.dirname(os.path.abspath(args.out_patch))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    with open(args.out_patch, "w", encoding="utf-8") as fh:
        fh.write(combined_patch.to_json(indent=2))

    output: Dict[str, Any] = {
        "board": args.board,
        "out_patch": args.out_patch,
        "kicad_pro": pro_path,
        "min_clearance": effective_clr,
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
