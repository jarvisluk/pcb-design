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

    def test_silk_outline_intrusion_body_outline_text_and_exemptions(self):
        board = {
            "units": "mm",
            "board_outline": {"minX": 0, "minY": 0, "maxX": 60, "maxY": 40},
            "components": [
                {"ref": "U1", "layer": "TOP", "x": 10, "y": 10, "width": 4.0, "height": 4.0},
                {"ref": "R1", "layer": "TOP", "x": 15, "y": 10, "width": 2.0, "height": 1.2},
                # Opposite side component overlapping U1 in XY must NOT trigger
                {"ref": "C_BOT", "layer": "BOTTOM", "x": 10, "y": 10, "width": 4.0, "height": 4.0},
                # Enclosing RF shield SH1 surrounding R_IN must NOT trigger
                {"ref": "SH1", "layer": "TOP", "x": 40, "y": 20, "width": 20.0, "height": 20.0},
                {"ref": "R_IN", "layer": "TOP", "x": 40, "y": 20, "width": 2.0, "height": 1.2},
            ],
            "silk_lines": [
                # U1's own clean top edge (exempt from U1 itself)
                {"id": "u1_ok", "comp": "U1", "layer": "TOP", "sx": 8.0, "sy": 12.2, "ex": 12.0, "ey": 12.2, "width": 0.15},
                # U1's right outline extends into R1's body (x=14..16, y=9.4..10.6) -> outline_into_component
                {"id": "u1_bad", "comp": "U1", "layer": "TOP", "sx": 12.2, "sy": 10.0, "ex": 15.2, "ey": 10.0, "width": 0.15},
                # R1's left outline crosses u1_bad -> outline_to_outline
                {"id": "r1_edge", "comp": "R1", "layer": "TOP", "sx": 13.8, "sy": 9.0, "ex": 13.8, "ey": 11.0, "width": 0.15},
                # SH1 outline inside SH1/R_IN region: enclosing shield exempt for R_IN
                {"id": "sh_top", "comp": "SH1", "layer": "TOP", "sx": 30.0, "sy": 30.0, "ex": 50.0, "ey": 30.0, "width": 0.15},
                # R_IN outline inside SH1: nested inside enclosing shield -> exempt
                {"id": "rin_edge", "comp": "R_IN", "layer": "TOP", "sx": 39.0, "sy": 20.8, "ex": 41.0, "ey": 20.8, "width": 0.15},
                # Silk line overlapping text T_HIT -> outline_to_text
                {"id": "l_txt", "comp": "U1", "layer": "TOP", "sx": 20.0, "sy": 25.0, "ex": 25.0, "ey": 25.0, "width": 0.15},
            ],
            "silk_texts": [
                {"id": "t_hit", "text": "R9", "comp": "R9", "kind": "designator", "layer": "TOP", "x": 22.5, "y": 25.0, "height": 1.0, "strokeWidth": 0.15, "rotation": 0},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_outline_intrusion",)))
        self.assertTrue(report["summary"]["passed"])
        findings = report["findings"]
        subtypes = {f["details"]["subtype"] for f in findings}
        self.assertIn("outline_into_component", subtypes)
        self.assertIn("outline_to_outline", subtypes)
        self.assertIn("outline_to_text", subtypes)

        # Verify U1 -> R1 body intrusion quantified and C_BOT / SH1 / R_IN exempt
        body_hits = [f for f in findings if f["details"]["subtype"] == "outline_into_component"]
        self.assertEqual(len(body_hits), 1)
        self.assertEqual(body_hits[0]["details"]["owner"], "U1")
        self.assertEqual(body_hits[0]["details"]["target_component"], "R1")
        self.assertGreater(body_hits[0]["details"]["intrusion_len_mm"], 1.0)

    def test_silk_inside_inner_cutout_errors(self):
        board = {
            "units": "mm",
            "board_outline": [[0, 0], [80, 0], [80, 50], [0, 50]],
            "cutouts": [
                {"id": "battery_cutout", "polygon": [[15.6, 15.6], [47.6, 15.6], [47.6, 37.6], [15.6, 37.6]]},
            ],
            "silk_texts": [
                {"id": "d_in", "text": "VD2", "layer": "TOP", "x": 30.0, "y": 25.0, "height": 1.0, "strokeWidth": 0.15},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_to_edge",)))
        self.assertFalse(report["summary"]["passed"])
        self.assertEqual(report["stats"]["cutouts"], 1)
        self.assertEqual(report["summary"]["by_check"]["silk_to_edge"]["ERROR"], 1)
        f = report["findings"][0]
        self.assertEqual(f["element"], "VD2")
        self.assertTrue(f["details"]["cutout"])
        self.assertTrue(f["details"]["inside_cutout"])
        self.assertTrue(f["details"]["clipped_or_outside"])

    def test_silk_near_inner_cutout_edge_errors(self):
        # Text height=1.0 -> half_h=0.5. Cutout top edge at y=30.0.
        # Placing center at y=30.60 leaves bottom edge at 30.10 (gap 0.10 mm < 0.20 mm).
        board = {
            "units": "mm",
            "board_outline": [[0, 0], [80, 0], [80, 50], [0, 50]],
            "cutouts": [
                {"x": 20.0, "y": 10.0, "width": 20.0, "height": 20.0},
            ],
            "silk_texts": [
                {"id": "d_near", "text": "R1", "layer": "TOP", "x": 30.0, "y": 30.60, "height": 1.0, "strokeWidth": 0.15},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_to_edge",)))
        self.assertFalse(report["summary"]["passed"])
        self.assertEqual(report["summary"]["by_check"]["silk_to_edge"]["ERROR"], 1)
        f = report["findings"][0]
        self.assertEqual(f["element"], "R1")
        self.assertTrue(f["details"]["cutout"])
        self.assertFalse(f["details"]["inside_cutout"])
        self.assertFalse(f["details"]["clipped_or_outside"])
        self.assertLess(f["details"]["edge_dist_mm"], 0.20)

    def test_silk_cleanly_outside_inner_cutout_passes(self):
        # Text height=1.0 -> half_h=0.5. Cutout top edge at y=30.0.
        # Placing center at y=31.0 leaves bottom edge at 30.50 (gap 0.50 mm >= 0.20 mm).
        board = {
            "units": "mm",
            "board_outline": [[0, 0], [80, 0], [80, 50], [0, 50]],
            "cutouts": [
                [[20.0, 10.0], [40.0, 10.0], [40.0, 30.0], [20.0, 30.0]],
            ],
            "silk_texts": [
                {"id": "d_ok", "text": "C1", "layer": "TOP", "x": 30.0, "y": 31.0, "height": 1.0, "strokeWidth": 0.15},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_to_edge",)))
        self.assertTrue(report["summary"]["passed"])
        self.assertEqual(report["summary"]["totals"]["ERROR"], 0)
        self.assertEqual(len(report["findings"]), 0)


if __name__ == "__main__":
    unittest.main()
