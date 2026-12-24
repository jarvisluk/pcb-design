#!/usr/bin/env python3
"""EDA-agnostic PCB trace geometry and topology audit script.

Zero third-party dependencies (Python 3 standard library only). Reads an
EDA-exported PCB JSON snapshot (tracks/lines, vias, pads, diffPairs, optional
pours/planes, mounting_holes/holes, components) and runs twenty-one deterministic
geometry and topology checks.

Implementation lives in the sibling `_geom/` package; this module serves as the
standalone CLI entrypoint and backward-compatible Python API facade.
"""

from __future__ import annotations

from _geom.checks_diff_pair import (
    check_diff_pair_length_limit,
    check_diff_pair_skew,
    check_diff_pairs,
)
from _geom.checks_mechanical import (
    check_mounting_hole_screw_head_clearance,
    parse_mounting_holes,
)
from _geom.checks_topology import (
    check_bad_angles,
    check_closed_loops,
    check_dangling_trace_stub,
    check_micro_segment_staircase,
    check_narrow_serpentine,
    check_same_net_overlap,
    check_staircase_routing,
)
from _geom.checks_via_special import (
    check_close_redundant_vias,
    check_crystal_layout,
    check_diff_pair_via_asymmetry,
    check_gnd_stitching_via_distance,
    check_power_plane_via_transition,
    check_signal_via_count_limit,
    check_single_layer_via_stub,
    check_sw_bst_vias,
    check_via_dfm_limits,
    check_via_pad_clearance,
)
from _geom.checks_width import check_trace_width_uniformity
from _geom.cli import build_parser, format_text_report, main, run_audit
from _geom.models import (
    ALL_CHECKS,
    CHECK_GROUPS,
    CheckConfig,
    DiffPair,
    EPS,
    FAB_PRESETS,
    Finding,
    MIL_TO_MM,
    MountingHole,
    Pad,
    Pour,
    Segment,
    Via,
)
from _geom.nets import (
    is_gnd_net,
    is_high_speed_or_rf,
    is_power_net,
    load_rules_manifest,
)
from _geom.parsing import parse_board, parse_pours

__all__ = [
    "ALL_CHECKS",
    "CHECK_GROUPS",
    "CheckConfig",
    "DiffPair",
    "EPS",
    "FAB_PRESETS",
    "Finding",
    "MIL_TO_MM",
    "MountingHole",
    "Pad",
    "Pour",
    "Segment",
    "Via",
    "build_parser",
    "check_bad_angles",
    "check_close_redundant_vias",
    "check_closed_loops",
    "check_crystal_layout",
    "check_dangling_trace_stub",
    "check_diff_pair_length_limit",
    "check_diff_pair_skew",
    "check_diff_pair_via_asymmetry",
    "check_diff_pairs",
    "check_gnd_stitching_via_distance",
    "check_micro_segment_staircase",
    "check_mounting_hole_screw_head_clearance",
    "check_narrow_serpentine",
    "check_power_plane_via_transition",
    "check_same_net_overlap",
    "check_signal_via_count_limit",
    "check_single_layer_via_stub",
    "check_staircase_routing",
    "check_sw_bst_vias",
    "check_trace_width_uniformity",
    "check_via_dfm_limits",
    "check_via_pad_clearance",
    "format_text_report",
    "is_gnd_net",
    "is_high_speed_or_rf",
    "is_power_net",
    "load_rules_manifest",
    "main",
    "parse_board",
    "parse_mounting_holes",
    "parse_pours",
    "run_audit",
]


if __name__ == "__main__":
    raise SystemExit(main())
