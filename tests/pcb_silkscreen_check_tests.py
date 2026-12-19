#!/usr/bin/env python3
"""Unit tests for skills/pcb-design/scripts/pcb_silkscreen_check.py."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_PATH = REPO_ROOT / "skills" / "pcb-design" / "scripts" / "pcb_silkscreen_check.py"
sys.path.insert(0, str(SCRIPT_PATH.parent))

import pcb_silkscreen_check as sc


class PcbSilkscreenCheckTests(unittest.TestCase):
    def test_clean_board_passes(self):
        board = {
            "units": "mm",
            "board_outline": {"minX": 0, "minY": 0, "maxX": 40, "maxY": 30},
            "silk_texts": [
                {"id": "t1", "text": "R1", "layer": "TOP", "x": 10, "y": 10, "height": 1.0, "strokeWidth": 0.15},
                {"id": "t2", "text": "R2", "layer": "TOP", "x": 15, "y": 10, "height": 1.0, "strokeWidth": 0.15},
                {"id": "t3", "text": "R1", "layer": "BOTTOM", "x": 10, "y": 10, "height": 1.0, "strokeWidth": 0.15},
            ],
            "pads": [
                {"id": "p1", "layer": "TOP", "x": 20, "y": 20, "width": 1.0, "height": 1.0},
            ],
            "holes": [
                {"id": "h1", "x": 35, "y": 25, "diameter": 3.2},
            ],
        }
        report = sc.run_audit(board)
        self.assertTrue(report["summary"]["passed"])
        self.assertEqual(report["summary"]["totals"]["ERROR"], 0)
        self.assertEqual(report["summary"]["totals"]["WARN"], 0)

    def test_detects_all_five_defect_classes(self):
        board = {
            "units": "mm",
            "board_outline": {"minX": 0, "minY": 0, "maxX": 20, "maxY": 20},
            "silk_texts": [
                # Overlap on TOP
                {"id": "o1", "text": "U1", "layer": "TOP", "x": 5, "y": 5, "height": 1.2, "strokeWidth": 0.15},
                {"id": "o2", "text": "U2", "layer": "TOP", "x": 5.3, "y": 5, "height": 1.2, "strokeWidth": 0.15},
                # Too close to pad
                {"id": "p_txt", "text": "C1", "layer": "TOP", "x": 12, "y": 12, "height": 1.0, "strokeWidth": 0.15},
                # Overlaps mounting hole
                {"id": "h_txt", "text": "H1", "layer": "TOP", "x": 15, "y": 5, "height": 1.0, "strokeWidth": 0.15},
                # Outside board edge
                {"id": "e_txt", "text": "EDGE", "layer": "TOP", "x": 0.1, "y": 15, "height": 1.0, "strokeWidth": 0.15},
                # Too small height & stroke
                {"id": "d_txt", "text": "TINY", "layer": "TOP", "x": 10, "y": 18, "height": 0.5, "strokeWidth": 0.08},
            ],
            "pads": [
                {"id": "pad1", "layer": "TOP", "x": 12, "y": 12, "width": 1.2, "height": 1.2},
            ],
            "holes": [
                {"id": "mh1", "x": 15, "y": 5, "diameter": 3.0},
            ],
        }
        report = sc.run_audit(board)
        self.assertFalse(report["summary"]["passed"])
        bc = report["summary"]["by_check"]
        self.assertGreaterEqual(bc["silk_overlap"]["ERROR"], 1)
        self.assertGreaterEqual(bc["silk_to_pad"]["ERROR"], 1)
        self.assertGreaterEqual(bc["silk_to_hole"]["ERROR"], 1)
        self.assertGreaterEqual(bc["silk_to_edge"]["ERROR"], 1)
        self.assertGreaterEqual(bc["silk_dfm"]["ERROR"], 2)

    def test_mil_unit_autodetection(self):
        board = {
            "board_outline": {"minX": 0, "minY": 0, "maxX": 1000, "maxY": 1000},
            "silk_texts": [
                {"id": "m1", "text": "R1", "layer": "TOP", "x": 200, "y": 200, "height": 40, "strokeWidth": 6},
            ],
        }
        report = sc.run_audit(board)
        self.assertEqual(report["units_detected"], "mil")
        self.assertTrue(report["summary"]["passed"])


if __name__ == "__main__":
    unittest.main()
