"""Phase 2 of the PCB Geometric Optimizer.

Modules:
- pass_diff_coupled: Uncoupled diff-pair audit + Coupled Virtual-Corridor Octilinear A* Router
- pass_via_symmetry: Paired mirror-via symmetry & signal via count limit audit + GND stitching
- adapter_lceda: EasyEDA Pro (LCEDA-Pro invoke --code-file) JavaScript adapter
- cli: Command-line entry point
"""

from .adapter_lceda import LAYER_MAP, MM_TO_MIL, emit_lceda_js, map_layer, mm_to_mil, transform_xy
from .pass_diff_coupled import (
    DeltaPatch,
    audit_diff_pair_uncoupled,
    check_polyline_collisions,
    expand_centerline_mitered,
    insert_mini_trombone,
    route_centerline_astar,
    run_diff_coupled_pass,
)
from .pass_via_symmetry import audit_via_symmetry, run_via_symmetry_pass

__all__ = [
    "DeltaPatch",
    "LAYER_MAP",
    "MM_TO_MIL",
    "audit_diff_pair_uncoupled",
    "audit_via_symmetry",
    "check_polyline_collisions",
    "emit_lceda_js",
    "expand_centerline_mitered",
    "insert_mini_trombone",
    "map_layer",
    "mm_to_mil",
    "route_centerline_astar",
    "run_diff_coupled_pass",
    "run_via_symmetry_pass",
    "transform_xy",
]
