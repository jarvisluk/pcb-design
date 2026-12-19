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

    def test_owner_distance_and_ambiguity(self):
        board = {
            "units": "mm",
            "board_outline": {"minX": 0, "minY": 0, "maxX": 40, "maxY": 30},
            "components": [
                {"ref": "R1", "layer": "TOP", "x": 10, "y": 10, "width": 2.0, "height": 1.2},
                {"ref": "R2", "layer": "TOP", "x": 15, "y": 10, "width": 2.0, "height": 1.2},
                {"ref": "R3", "layer": "BOTTOM", "x": 14.5, "y": 10, "width": 2.0, "height": 1.2},
            ],
            "silk_texts": [
                # Good: close to owner R1, unambiguous
                {"id": "t_ok", "text": "R1", "comp": "R1", "kind": "designator", "layer": "TOP", "x": 10, "y": 11.8, "height": 1.0, "strokeWidth": 0.15, "rotation": 0},
                # Bad: too far from R1 (> 2.0 mm) AND closer to R2 on same side (TOP)
                {"id": "t_bad", "text": "R1", "comp": "R1", "kind": "designator", "layer": "TOP", "x": 14.8, "y": 11.5, "height": 1.0, "strokeWidth": 0.15, "rotation": 0},
            ],
        }
        report = sc.run_audit(board)
        # WARN only: still passes error gate
        self.assertTrue(report["summary"]["passed"])
        self.assertEqual(report["summary"]["totals"]["ERROR"], 0)
        bc = report["summary"]["by_check"]
        self.assertEqual(bc["silkscreen_owner_distance"]["WARN"], 1)
        self.assertEqual(bc["silkscreen_owner_ambiguity"]["WARN"], 1)
        ambig = [f for f in report["findings"] if f["check"] == "silkscreen_owner_ambiguity"]
        self.assertEqual(ambig[0]["details"]["owner"], "R1")
        self.assertEqual(ambig[0]["details"]["closer_component"], "R2")

        # Raising max_owner_dist_mm silences distance WARN while keeping ambiguity WARN
        cfg = sc.CheckConfig(max_owner_dist_mm=10.0)
        report2 = sc.run_audit(board, cfg)
        self.assertEqual(report2["summary"]["by_check"]["silkscreen_owner_distance"]["WARN"], 0)
        self.assertEqual(report2["summary"]["by_check"]["silkscreen_owner_ambiguity"]["WARN"], 1)

    def test_owner_resolution_via_pads_and_text_match(self):
        board = {
            "units": "mm",
            "board_outline": {"minX": 0, "minY": 0, "maxX": 40, "maxY": 30},
            "pads": [
                {"id": "p1", "comp": "C1", "layer": "TOP", "x": 8, "y": 8, "width": 0.8, "height": 0.8},
                {"id": "p2", "comp": "C1", "layer": "TOP", "x": 10, "y": 8, "width": 0.8, "height": 0.8},
            ],
            "silk_texts": [
                # No explicit comp field; matched via kind="designator" + text == "C1"
                {"id": "c_ok", "text": "C1", "kind": "designator", "layer": "TOP", "x": 9, "y": 9.8, "height": 1.0, "strokeWidth": 0.15},
                # Too far from C1 pad bbox
                {"id": "c_far", "text": "C1", "kind": "designator", "layer": "TOP", "x": 20, "y": 20, "height": 1.0, "strokeWidth": 0.15},
            ],
        }
        report = sc.run_audit(board)
        self.assertEqual(report["summary"]["by_check"]["silkscreen_owner_distance"]["WARN"], 1)

    def test_orientation_consistency(self):
        board = {
            "units": "mm",
            "board_outline": {"minX": 0, "minY": 0, "maxX": 50, "maxY": 40},
            "silk_texts": [
                {"id": "a0", "text": "R1", "kind": "designator", "layer": "TOP", "x": 5, "y": 5, "height": 1.0, "strokeWidth": 0.15, "rotation": 0},
                {"id": "a90", "text": "R2", "kind": "designator", "layer": "TOP", "x": 10, "y": 5, "height": 1.0, "strokeWidth": 0.15, "rotation": 90},
                {"id": "a180", "text": "R3", "kind": "designator", "layer": "TOP", "x": 15, "y": 5, "height": 1.0, "strokeWidth": 0.15, "rotation": 180},
                {"id": "a270", "text": "R4", "kind": "designator", "layer": "TOP", "x": 20, "y": 5, "height": 1.0, "strokeWidth": 0.15, "rotation": 270},
                {"id": "a45", "text": "R5", "kind": "designator", "layer": "TOP", "x": 25, "y": 5, "height": 1.0, "strokeWidth": 0.15, "rotation": 45},
                # Non-designator logo/note text should not trigger orientation WARN
                {"id": "note", "text": "REV 1", "kind": "text", "layer": "TOP", "x": 35, "y": 20, "height": 1.0, "strokeWidth": 0.15, "rotation": 180},
            ],
        }
        report = sc.run_audit(board)
        self.assertTrue(report["summary"]["passed"])
        warns = [f for f in report["findings"] if f["check"] == "silkscreen_orientation_consistency"]
        self.assertEqual([w["element"] for w in warns], ["R3", "R4", "R5"])


if __name__ == "__main__":
    unittest.main()
