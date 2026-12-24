#!/usr/bin/env python3
"""Red/Blue-approved severity matrix & dual-threshold tests for pcb_silkscreen_check.py."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_PATH = REPO_ROOT / "skills" / "pcb-design" / "scripts" / "pcb_silkscreen_check.py"
sys.path.insert(0, str(SCRIPT_PATH.parent))

import pcb_silkscreen_check as sc


class SilkRedBlueTests(unittest.TestCase):
    def _pad(self, pad_id: str, comp: str, x: float, y: float, w: float = 1.0, h: float = 1.0) -> dict:
        return {
            "id": pad_id,
            "comp": comp,
            "num": "1",
            "layer": "TOP",
            "x": x,
            "y": y,
            "width": w,
            "height": h,
            "solderMaskExpansion": 0.0,
        }

    def test_silk_to_pad_foreign_three_tier_matrix(self):
        # Pad R2.1 centered at (20, 10), width 1.0 -> right edge at x = 20.5.
        # Lines have width=0 so distance equals (line_x - 20.5).
        board = {
            "units": "mm",
            "pads": [self._pad("p_r2", "R2", 20.0, 10.0)],
            "silk_lines": [
                # Actual overlap (dist <= 0) -> ERROR
                {"id": "l_f_overlap", "comp": "R1", "layer": "TOP", "sx": 20.40, "sy": 9.5, "ex": 20.40, "ey": 10.5, "width": 0.0},
                # Within registration tolerance (0.05 < 0.10 mm) -> ERROR
                {"id": "l_f_near", "comp": "R1", "layer": "TOP", "sx": 20.55, "sy": 9.5, "ex": 20.55, "ey": 10.5, "width": 0.0},
                # Between 0.10 and 0.15 mm (0.12 mm) -> WARN
                {"id": "l_f_warn", "comp": "R1", "layer": "TOP", "sx": 20.62, "sy": 9.5, "ex": 20.62, "ey": 10.5, "width": 0.0},
                # Clean (>= 0.15 mm) -> no finding
                {"id": "l_f_ok", "comp": "R1", "layer": "TOP", "sx": 20.70, "sy": 9.5, "ex": 20.70, "ey": 10.5, "width": 0.0},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_to_pad",)))
        by_id = {f["details"]["line_id"]: f for f in report["findings"]}

        self.assertEqual(by_id["l_f_overlap"]["severity"], "ERROR")
        self.assertEqual(by_id["l_f_near"]["severity"], "ERROR")
        self.assertEqual(by_id["l_f_warn"]["severity"], "WARN")
        self.assertNotIn("l_f_ok", by_id)
        self.assertEqual(report["summary"]["by_check"]["silk_to_pad"]["ERROR"], 2)
        self.assertEqual(report["summary"]["by_check"]["silk_to_pad"]["WARN"], 1)

    def test_silk_to_pad_own_line_info_and_own_text_overlap_error(self):
        # Pad R1.1 centered at (10, 10), width 1.0, height 1.0 -> right edge at x = 10.5.
        board = {
            "units": "mm",
            "pads": [self._pad("p_r1", "R1", 10.0, 10.0)],
            "silk_lines": [
                # Own-pad silkscreen line overlapping own pad -> INFO
                {"id": "l_own_ov", "comp": "R1", "layer": "TOP", "sx": 9.5, "sy": 10.0, "ex": 10.5, "ey": 10.0, "width": 0.15},
                # Own-pad silkscreen line within clearance -> INFO
                {"id": "l_own_clr", "comp": "R1", "layer": "TOP", "sx": 10.62, "sy": 9.5, "ex": 10.62, "ey": 10.5, "width": 0.0},
            ],
            "silk_texts": [
                # Own-pad text overlapping own pad -> ERROR
                {"id": "t_own_ov", "text": "R1", "comp": "R1", "kind": "designator", "layer": "TOP", "x": 10.0, "y": 10.0, "height": 1.0, "strokeWidth": 0.15},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_to_pad",)))
        by_id = {(f["details"].get("line_id") or f["details"].get("text_id")): f for f in report["findings"]}

        self.assertEqual(by_id["l_own_ov"]["severity"], "INFO")
        self.assertEqual(by_id["l_own_clr"]["severity"], "INFO")
        self.assertEqual(by_id["t_own_ov"]["severity"], "ERROR")
        self.assertEqual(report["summary"]["by_check"]["silk_to_pad"]["ERROR"], 1)
        self.assertEqual(report["summary"]["by_check"]["silk_to_pad"]["INFO"], 2)

        # Verify own-pad lines alone do not fail the gate
        board_lines_only = {k: v for k, v in board.items() if k != "silk_texts"}
        report_lines = sc.run_audit(board_lines_only, sc.CheckConfig(enabled_checks=("silk_to_pad",)))
        self.assertTrue(report_lines["summary"]["passed"])
        self.assertEqual(report_lines["summary"]["by_check"]["silk_to_pad"]["ERROR"], 0)
        self.assertEqual(report_lines["summary"]["by_check"]["silk_to_pad"]["INFO"], 2)

    def test_silk_to_pad_own_text_clearance_warn(self):
        # Pad R1.1 centered at (10, 10), height 1.0 -> top edge at y = 10.5.
        # Text height 1.0 -> bottom edge at (y - 0.5). Place center at y = 11.12 -> gap = 0.12 mm.
        board = {
            "units": "mm",
            "pads": [self._pad("p_r1", "R1", 10.0, 10.0)],
            "silk_texts": [
                {"id": "t_own_gap", "text": "R1", "comp": "R1", "kind": "designator", "layer": "TOP", "x": 10.0, "y": 11.12, "height": 1.0, "strokeWidth": 0.15},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_to_pad",)))
        self.assertTrue(report["summary"]["passed"])
        self.assertEqual(report["summary"]["by_check"]["silk_to_pad"]["WARN"], 1)

    def test_silk_to_pad_unknown_pad_ownership_matrix(self):
        # Pad without comp -> ownership == "unknown"
        board = {
            "units": "mm",
            "pads": [self._pad("p_unk", "", 30.0, 10.0)],
            "silk_lines": [
                {"id": "l_unk_ov", "comp": "R1", "layer": "TOP", "sx": 29.8, "sy": 10.0, "ex": 30.2, "ey": 10.0, "width": 0.0},
                {"id": "l_unk_near", "comp": "R1", "layer": "TOP", "sx": 30.55, "sy": 9.5, "ex": 30.55, "ey": 10.5, "width": 0.0},
                {"id": "l_unk_warn", "comp": "R1", "layer": "TOP", "sx": 30.62, "sy": 9.5, "ex": 30.62, "ey": 10.5, "width": 0.0},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_to_pad",)))
        by_id = {f["details"]["line_id"]: f for f in report["findings"]}

        self.assertEqual(by_id["l_unk_ov"]["details"]["pad_ownership"], "unknown")
        self.assertEqual(by_id["l_unk_ov"]["severity"], "ERROR")
        self.assertEqual(by_id["l_unk_near"]["severity"], "ERROR")
        self.assertEqual(by_id["l_unk_warn"]["severity"], "WARN")

    def test_silk_dfm_dual_thresholds(self):
        board = {
            "units": "mm",
            "silk_lines": [
                {"id": "ln_err", "layer": "TOP", "sx": 0, "sy": 0, "ex": 5, "ey": 0, "width": 0.08},
                {"id": "ln_warn", "layer": "TOP", "sx": 0, "sy": 2, "ex": 5, "ey": 2, "width": 0.13},
                {"id": "ln_ok", "layer": "TOP", "sx": 0, "sy": 4, "ex": 5, "ey": 4, "width": 0.15},
            ],
            "silk_texts": [
                {"id": "t_h_err", "text": "A", "layer": "TOP", "x": 10, "y": 10, "height": 0.50, "strokeWidth": 0.15},
                {"id": "t_h_warn", "text": "B", "layer": "TOP", "x": 15, "y": 10, "height": 0.70, "strokeWidth": 0.15},
                {"id": "t_h_ok", "text": "C", "layer": "TOP", "x": 20, "y": 10, "height": 0.80, "strokeWidth": 0.15},
                {"id": "t_sw_err", "text": "D", "layer": "TOP", "x": 10, "y": 15, "height": 1.0, "strokeWidth": 0.08},
                {"id": "t_sw_warn", "text": "E", "layer": "TOP", "x": 15, "y": 15, "height": 1.0, "strokeWidth": 0.13},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_dfm",)))
        findings = report["findings"]
        by_key = {
            (f["details"].get("line_id") or f["details"].get("text_id"), f["details"]["metric"]): f
            for f in findings
        }

        self.assertEqual(by_key[("ln_err", "line_width")]["severity"], "ERROR")
        self.assertEqual(by_key[("ln_warn", "line_width")]["severity"], "WARN")
        self.assertNotIn(("ln_ok", "line_width"), by_key)

        self.assertEqual(by_key[("t_h_err", "text_height")]["severity"], "ERROR")
        self.assertEqual(by_key[("t_h_warn", "text_height")]["severity"], "WARN")
        self.assertNotIn(("t_h_ok", "text_height"), by_key)

        self.assertEqual(by_key[("t_sw_err", "text_stroke_width")]["severity"], "ERROR")
        self.assertEqual(by_key[("t_sw_warn", "text_stroke_width")]["severity"], "WARN")

    def test_cli_dual_threshold_flags(self):
        args_default = sc.build_parser().parse_args(["board.json"])
        self.assertAlmostEqual(args_default.pad_error_clearance_mm, 0.10)
        self.assertAlmostEqual(args_default.hard_min_text_height_mm, 0.60)
        self.assertAlmostEqual(args_default.hard_min_stroke_width_mm, 0.10)

        args_custom = sc.build_parser().parse_args([
            "board.json",
            "--pad-error-clearance-mm", "0.08",
            "--hard-min-text-height-mm", "0.55",
            "--hard-min-stroke-width-mm", "0.09",
        ])
        self.assertAlmostEqual(args_custom.pad_error_clearance_mm, 0.08)
        self.assertAlmostEqual(args_custom.hard_min_text_height_mm, 0.55)
        self.assertAlmostEqual(args_custom.hard_min_stroke_width_mm, 0.09)


if __name__ == "__main__":
    unittest.main()
