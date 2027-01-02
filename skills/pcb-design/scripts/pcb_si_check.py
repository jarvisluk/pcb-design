#!/usr/bin/env python3
"""EDA-agnostic PCB Signal Integrity (SI) & EMC Layout Audit Script.

Zero third-party dependencies (Python 3 standard library only). Implementation
lives in the sibling `_si/` package; this module serves as the standalone CLI
entrypoint and backward-compatible Python API facade.
"""

from __future__ import annotations

from _si.checks_crosstalk_skew import (
    diff_pair_local_skew,
    inter_net_crosstalk_spacing,
    via_stub_length,
)
from _si.checks_diff_pair_coupling import analyze_diff_pair_coupling_and_vias
from _si.checks_plane import (
    adjacent_reference_layers,
    check_antipad_slot_crossing,
    check_plane_edge_clearance,
    check_ref_plane_transition_return,
    check_reference_plane_split_crossing,
    run_si_part1_checks,
)
from _si.cli import format_text_report, main, run_audit
from _si.models import (
    ALL_CHECKS,
    BoardData,
    Component,
    Cutout,
    DiffPair,
    EPS,
    Finding,
    MIL_TO_MM,
    Pad,
    Pour,
    SIConfig,
    StackupLayer,
    Track,
    Via,
    canonical_layer_name,
    is_capacitor,
    is_ground_net,
    is_high_speed_net,
    is_power_net,
)
from _si.parsing import load_board_json, parse_board

__all__ = [
    "ALL_CHECKS",
    "BoardData",
    "Component",
    "Cutout",
    "DiffPair",
    "EPS",
    "Finding",
    "MIL_TO_MM",
    "Pad",
    "Pour",
    "SIConfig",
    "StackupLayer",
    "Track",
    "Via",
    "adjacent_reference_layers",
    "analyze_diff_pair_coupling_and_vias",
    "canonical_layer_name",
    "check_antipad_slot_crossing",
    "check_plane_edge_clearance",
    "check_ref_plane_transition_return",
    "check_reference_plane_split_crossing",
    "diff_pair_local_skew",
    "format_text_report",
    "inter_net_crosstalk_spacing",
    "is_capacitor",
    "is_ground_net",
    "is_high_speed_net",
    "is_power_net",
    "load_board_json",
    "main",
    "parse_board",
    "run_audit",
    "run_si_part1_checks",
    "via_stub_length",
]


if __name__ == "__main__":
    raise SystemExit(main())
