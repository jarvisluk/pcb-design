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

    def test_parse_board_graphic_primitives_and_footprint_nested(self):
        board = {
            "units": "mm",
            "board_outline": {"minX": 0, "minY": 0, "maxX": 60, "maxY": 60},
            "components": [
                {
                    "ref": "U1",
                    "layer": "TOP",
                    "x": 20,
                    "y": 20,
                    "width": 6,
                    "height": 6,
                    "silkscreen": [
                        # Circle centered on U1 extending toward pad p_hit at (23, 20)
                        {"id": "u1_circ", "type": "circle", "cx": 20, "cy": 20, "r": 3.0, "strokeWidth": 0.15},
                    ],
                },
                {
                    "ref": "R1",
                    "layer": "TOP",
                    "x": 40,
                    "y": 40,
                    "width": 4,
                    "height": 2,
                },
            ],
            "silk_lines": [
                # Arc around (10, 10)
                {"id": "arc1", "comp": "U2", "layer": "TOP", "type": "arc", "cx": 10, "cy": 10, "r": 2.0, "startAngle": 0, "endAngle": 90, "strokeWidth": 0.15},
                # Rect via x/y/w/h overlapping R1 body
                {"id": "rect1", "comp": "U3", "layer": "TOP", "x": 39, "y": 39, "w": 2.0, "h": 2.0, "strokeWidth": 0.15},
                # Rect via bbox
                {"id": "rect_bbox", "comp": "U4", "layer": "TOP", "bbox": [5, 30, 8, 33], "strokeWidth": 0.15},
                # Polygon via vertices
                {"id": "poly1", "comp": "U5", "layer": "TOP", "vertices": [[10, 30], [14, 30], [12, 34]], "strokeWidth": 0.15},
                # Nested segments list
                {
                    "id": "segs1",
                    "comp": "U6",
                    "layer": "TOP",
                    "segments": [
                        {"sx": 25, "sy": 30, "ex": 28, "ey": 30, "strokeWidth": 0.15},
                        {"sx": 28, "sy": 30, "ex": 28, "ey": 33, "strokeWidth": 0.15},
                    ],
                },
            ],
            "pads": [
                {"id": "p_hit", "comp": "R2", "num": "1", "layer": "TOP", "x": 23.0, "y": 20.0, "width": 0.8, "height": 0.8},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_to_pad", "silk_outline_intrusion")))
        # Circle + arc + 2 rects + triangle polygon + 2 segments -> well over 20 discretized segments
        self.assertGreater(report["stats"]["silk_lines"], 20)
        # Discretized footprint-nested circle from U1 hits foreign pad R2.1 -> ERROR
        pad_hits = [f for f in report["findings"] if f["check"] == "silk_to_pad"]
        self.assertGreaterEqual(len(pad_hits), 1)
        self.assertTrue(all(f["severity"] == "ERROR" for f in pad_hits))
        self.assertTrue(any(f["details"]["silk_owner"] == "U1" and f["details"]["is_foreign_pad"] for f in pad_hits))
        # Rect U3 intruding into R1 body -> WARN (not ERROR)
        outline_hits = [f for f in report["findings"] if f["check"] == "silk_outline_intrusion"]
        self.assertGreaterEqual(len(outline_hits), 1)
        self.assertTrue(all(f["severity"] == "WARN" for f in outline_hits))
        self.assertTrue(any(f["details"]["owner"] == "U3" and f["details"]["target_component"] == "R1" for f in outline_hits))

    def test_silk_to_pad_own_vs_foreign_pad_distinction(self):
        board = {
            "units": "mm",
            "board_outline": {"minX": 0, "minY": 0, "maxX": 50, "maxY": 30},
            "pads": [
                {"id": "p_r1", "comp": "R1", "num": "1", "layer": "TOP", "x": 10, "y": 10, "width": 1.0, "height": 1.0},
                {"id": "p_r2", "comp": "R2", "num": "1", "layer": "TOP", "x": 20, "y": 10, "width": 1.0, "height": 1.0},
                {"id": "p_r3", "comp": "R3", "num": "1", "layer": "TOP", "x": 30, "y": 10, "width": 1.0, "height": 1.0},
            ],
            "silk_texts": [
                # Own-pad overlap: R1 text on R1 pad
                {"id": "t_own", "text": "R1", "comp": "R1", "kind": "designator", "layer": "TOP", "x": 10, "y": 10, "height": 1.0, "strokeWidth": 0.15},
                # Foreign-pad overlap: R1 text on R2 pad
                {"id": "t_foreign", "text": "R1", "comp": "R1", "kind": "designator", "layer": "TOP", "x": 20, "y": 10, "height": 1.0, "strokeWidth": 0.15},
                # Board-level text on R3 pad -> foreign
                {"id": "t_board", "text": "LOGO", "kind": "text", "layer": "TOP", "x": 30, "y": 10, "height": 1.0, "strokeWidth": 0.15},
            ],
            "silk_lines": [
                # Foreign-pad line from U1 crossing R2.1
                {"id": "l_foreign", "comp": "U1", "layer": "TOP", "sx": 19.0, "sy": 10.0, "ex": 21.0, "ey": 10.0, "width": 0.15},
                # Own-pad line from R1 crossing R1.1
                {"id": "l_own", "comp": "R1", "layer": "TOP", "sx": 9.0, "sy": 10.0, "ex": 11.0, "ey": 10.0, "width": 0.15},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_to_pad",)))
        self.assertFalse(report["summary"]["passed"])
        findings = report["findings"]
        by_key = {(f["details"].get("text_id") or f["details"].get("line_id")): f for f in findings}
        self.assertEqual(by_key["t_own"]["severity"], "ERROR")
        self.assertEqual(by_key["t_foreign"]["severity"], "ERROR")
        self.assertEqual(by_key["t_board"]["severity"], "ERROR")
        self.assertEqual(by_key["l_foreign"]["severity"], "ERROR")
        self.assertEqual(by_key["l_own"]["severity"], "INFO")

        self.assertFalse(by_key["t_own"]["details"]["is_foreign_pad"])
        self.assertEqual(by_key["t_own"]["details"]["pad_ownership"], "own")

        self.assertTrue(by_key["t_foreign"]["details"]["is_foreign_pad"])
        self.assertEqual(by_key["t_foreign"]["details"]["pad_ownership"], "foreign")
        self.assertIn("Foreign-pad encroachment", by_key["t_foreign"]["message"])

        self.assertTrue(by_key["t_board"]["details"]["is_foreign_pad"])
        self.assertIn("Foreign-pad encroachment", by_key["t_board"]["message"])

        self.assertTrue(by_key["l_foreign"]["details"]["is_foreign_pad"])
        self.assertFalse(by_key["l_own"]["details"]["is_foreign_pad"])

    def test_default_mask_expansion_005_and_explicit_override(self):
        cfg = sc.CheckConfig(pad_clearance_mm=0.0, enabled_checks=("silk_to_pad",))
        self.assertAlmostEqual(cfg.default_mask_expansion_mm, 0.05)

        # CLI alias --mask-expansion-mm supported and defaults to 0.05
        args_default = sc.build_parser().parse_args(["board.json"])
        self.assertAlmostEqual(args_default.default_mask_expansion_mm, 0.05)
        args_alias = sc.build_parser().parse_args(["board.json", "--mask-expansion-mm", "0.08"])
        self.assertAlmostEqual(args_alias.default_mask_expansion_mm, 0.08)

        # Pad copper edge at x = 10.5. Line (width=0) at x = 10.52 (0.02 mm outside copper).
        # With default +0.05 mm solder mask expansion, opening reaches x = 10.55 -> overlap ERROR.
        board_default = {
            "units": "mm",
            "pads": [{"id": "p1", "comp": "R1", "num": "1", "layer": "TOP", "x": 10.0, "y": 10.0, "width": 1.0, "height": 1.0}],
            "silk_lines": [{"id": "l1", "comp": "R2", "layer": "TOP", "sx": 10.52, "sy": 9.5, "ex": 10.52, "ey": 10.5, "width": 0.0}],
        }
        report_default = sc.run_audit(board_default, cfg)
        self.assertFalse(report_default["summary"]["passed"])
        self.assertEqual(report_default["summary"]["by_check"]["silk_to_pad"]["ERROR"], 1)

        # Explicit per-pad solderMaskExpansion: 0.0 overrides default -> passes at clearance=0.0
        board_explicit = {
            "units": "mm",
            "pads": [{"id": "p1", "comp": "R1", "num": "1", "layer": "TOP", "x": 10.0, "y": 10.0, "width": 1.0, "height": 1.0, "solderMaskExpansion": 0.0}],
            "silk_lines": [{"id": "l1", "comp": "R2", "layer": "TOP", "sx": 10.52, "sy": 9.5, "ex": 10.52, "ey": 10.5, "width": 0.0}],
        }
        report_explicit = sc.run_audit(board_explicit, cfg)
        self.assertTrue(report_explicit["summary"]["passed"])
        self.assertEqual(report_explicit["summary"]["totals"]["ERROR"], 0)

    def test_norm_pad_layer_bottom_aliases_and_layer_count(self):
        for alias in ("b_cu", "b_mask", "b_paste", "b.cu", "bot", "bottom", "B_Cu", "l2", "L2", "2"):
            self.assertEqual(sc._norm_pad_layer(alias, is_th=False), "BOTTOM", f"alias={alias}")
            self.assertEqual(sc._norm_pad_layer(alias, is_th=False, layer_count=2), "BOTTOM", f"2L alias={alias}")
        # On a 4-layer board, l2/2 is an inner layer, not bottom
        self.assertNotEqual(sc._norm_pad_layer("l2", is_th=False, layer_count=4), "BOTTOM")
        self.assertNotEqual(sc._norm_pad_layer("2", is_th=False, layer_count=4), "BOTTOM")
        # Through-hole always BOTH
        self.assertEqual(sc._norm_pad_layer("b_cu", is_th=True), "BOTH")

    def test_rotated_component_box_and_oval_pad_capsule_distance(self):
        # 1) Oval pad: width=4.0, height=2.0 (radius=1.0, medial axis from x=-1 to x=+1, centered at (10,10)).
        # The true capsule corner at (12.0, 11.0) is distance sqrt(2) - 1 = 0.414 mm outside the stadium,
        # whereas a rectangular OBB would say it touches (distance 0.0).
        oval_pad = sc.Pad(
            pad_id="op1",
            layer="TOP",
            x=10.0,
            y=10.0,
            width=4.0,
            height=2.0,
            rotation_deg=0.0,
            shape="oval",
            mask_expansion=0.0,
            is_through_hole=False,
            comp="J1",
            num="1",
        )
        corner_line = sc.SilkLine("ln_corner", "TOP", 11.95, 10.95, 12.10, 10.95, 0.0, comp="R1")
        dist = sc._pad_distance_to_line(oval_pad, corner_line)
        self.assertGreater(dist, 0.3)

        # Rotated oval pad (90 deg): medial axis runs along y from 9 to 11
        rot_oval = sc.Pad(
            pad_id="op2",
            layer="TOP",
            x=10.0,
            y=10.0,
            width=4.0,
            height=2.0,
            rotation_deg=90.0,
            shape="oval",
            mask_expansion=0.0,
            is_through_hole=False,
            comp="J1",
            num="2",
        )
        top_hit = sc.SilkLine("ln_top", "TOP", 9.8, 12.0, 10.2, 12.0, 0.0, comp="R1")
        self.assertAlmostEqual(sc._pad_distance_to_line(rot_oval, top_hit), 0.0, places=4)

        # 2) Rotated ComponentBox (45 deg, width=4, height=2 at (20, 20)):
        # A point along the rotated major axis at (20 + 1.3, 20 + 1.3) is inside the rotated box (dist == 0).
        # At (20 + 1.8, 20 - 1.8), it is outside the minor axis despite being inside the unrotated AABB.
        box = sc.ComponentBox("U1", "TOP", 18.0, 19.0, 22.0, 21.0, rotation_deg=45.0)
        self.assertAlmostEqual(sc._pt_to_box_dist(21.3, 21.3, box), 0.0, places=4)
        self.assertGreater(sc._pt_to_box_dist(21.8, 18.2, box), 1.0)

        # Verify silk_outline_intrusion respects rotation via run_audit
        board = {
            "units": "mm",
            "components": [
                {"ref": "U1", "layer": "TOP", "x": 20, "y": 20, "width": 4.0, "height": 2.0, "rotation": 45},
            ],
            "silk_lines": [
                # Outside rotated wing (inside unrotated AABB corner region): should NOT intrude
                {"id": "l_miss", "comp": "R1", "layer": "TOP", "sx": 21.5, "sy": 18.0, "ex": 22.0, "ey": 18.5, "width": 0.1},
                # Crossing rotated major axis: SHOULD intrude
                {"id": "l_hit", "comp": "R1", "layer": "TOP", "sx": 21.0, "sy": 21.5, "ex": 21.6, "ey": 20.9, "width": 0.1},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_outline_intrusion",)))
        body_hits = [f for f in report["findings"] if f["details"]["subtype"] == "outline_into_component"]
        self.assertEqual([h["details"]["line_id"] for h in body_hits], ["l_hit"])

    def test_silk_under_component_body_own_foreign_and_exemptions(self):
        board = {
            "units": "mm",
            "board_outline": {"minX": 0, "minY": 0, "maxX": 80, "maxY": 60},
            "components": [
                # Opaque assembly body_bbox
                {"ref": "U1", "layer": "TOP", "body_bbox": [8, 8, 12, 12]},
                # Opaque courtyard (fallback when body_bbox absent)
                {"ref": "U2", "layer": "TOP", "courtyard": [20, 8, 24, 12]},
                # Explicitly pad_bounds -> exempted
                {"ref": "R1", "layer": "TOP", "bbox": [30, 8, 34, 12], "bbox_source": "pad_bounds"},
                # Explicit enclosure -> exempted
                {"ref": "MOD1", "layer": "TOP", "body_bbox": [40, 8, 50, 18], "enclosure": True},
                # RF shield by SHIELD* ref -> exempted
                {"ref": "SHIELD1", "layer": "TOP", "body_bbox": [55, 8, 65, 18]},
                # Geometrically enclosing shield (area >= 2.5x nested R_IN) -> exempted
                {"ref": "SH1", "layer": "TOP", "body_bbox": [8, 25, 28, 45]},
                {"ref": "R_IN", "layer": "TOP", "bbox": [17, 34, 19, 36], "bbox_source": "pad_bounds"},
                # Bottom-side body at same XY as U1 -> must NOT trigger for TOP text
                {"ref": "U_BOT", "layer": "BOTTOM", "body_bbox": [8, 8, 12, 12]},
            ],
            "pads": [
                # Pad-only component R_PAD -> derived with bbox_source="pad_bounds" -> exempted
                {"id": "p1", "comp": "R_PAD", "layer": "TOP", "x": 38, "y": 30, "width": 1.0, "height": 1.0},
                {"id": "p2", "comp": "R_PAD", "layer": "TOP", "x": 40, "y": 30, "width": 1.0, "height": 1.0},
            ],
            "silk_texts": [
                # Own body overlap on U1 -> WARN
                {"id": "t_own", "text": "U1", "comp": "U1", "kind": "designator", "layer": "TOP", "x": 10, "y": 10, "height": 1.0, "strokeWidth": 0.15},
                # Foreign body overlap on U2 (owner is R9) -> WARN
                {"id": "t_foreign", "text": "R9", "comp": "R9", "kind": "designator", "layer": "TOP", "x": 22, "y": 10, "height": 1.0, "strokeWidth": 0.15},
                # Cleanly outside U1 -> OK
                {"id": "t_clear", "text": "U1", "comp": "U1", "kind": "designator", "layer": "TOP", "x": 10, "y": 14, "height": 1.0, "strokeWidth": 0.15},
                # Explicit allow_on_body on U1 -> exempted
                {"id": "t_allow", "text": "PIN1", "comp": "U1", "kind": "text", "layer": "TOP", "x": 9, "y": 9, "height": 0.8, "strokeWidth": 0.15, "allow_on_body": True},
                # Overlaps pad_bounds R1 -> exempted
                {"id": "t_padb", "text": "R1", "comp": "R1", "kind": "designator", "layer": "TOP", "x": 32, "y": 10, "height": 1.0, "strokeWidth": 0.15},
                # Overlaps pad-derived R_PAD -> exempted
                {"id": "t_rpad", "text": "R_PAD", "comp": "R_PAD", "kind": "designator", "layer": "TOP", "x": 39, "y": 30, "height": 1.0, "strokeWidth": 0.15},
                # Overlaps explicit enclosure MOD1 -> exempted
                {"id": "t_enc", "text": "MOD1", "comp": "MOD1", "kind": "designator", "layer": "TOP", "x": 45, "y": 13, "height": 1.0, "strokeWidth": 0.15},
                # Overlaps SHIELD1 -> exempted
                {"id": "t_sh", "text": "SHIELD1", "comp": "SHIELD1", "kind": "designator", "layer": "TOP", "x": 60, "y": 13, "height": 1.0, "strokeWidth": 0.15},
                # Inside enclosing shield SH1 -> exempted
                {"id": "t_in_sh1", "text": "R_IN", "comp": "R_IN", "kind": "designator", "layer": "TOP", "x": 15, "y": 35, "height": 1.0, "strokeWidth": 0.15},
            ],
        }
        report = sc.run_audit(board, sc.CheckConfig(enabled_checks=("silk_under_component_body",)))
        self.assertTrue(report["summary"]["passed"])
        self.assertEqual(report["summary"]["totals"]["ERROR"], 0)
        self.assertEqual(report["summary"]["by_check"]["silk_under_component_body"]["WARN"], 2)

        by_tid = {f["details"]["text_id"]: f for f in report["findings"]}
        self.assertEqual(set(by_tid.keys()), {"t_own", "t_foreign"})

        own_f = by_tid["t_own"]
        self.assertEqual(own_f["severity"], "WARN")
        self.assertEqual(own_f["details"]["target_component"], "U1")
        self.assertEqual(own_f["details"]["ownership"], "own")
        self.assertTrue(own_f["details"]["is_own_body"])
        self.assertEqual(own_f["details"]["bbox_source"], "assembly")

        for_f = by_tid["t_foreign"]
        self.assertEqual(for_f["severity"], "WARN")
        self.assertEqual(for_f["details"]["target_component"], "U2")
        self.assertEqual(for_f["details"]["ownership"], "foreign")
        self.assertFalse(for_f["details"]["is_own_body"])
        self.assertEqual(for_f["details"]["bbox_source"], "courtyard")


    def test_world_space_body_bbox_not_double_rotated(self):
        """World-space [x0, y0, x1, y1] body_bbox with rotation=270 must not rotate a second time."""
        # 0.8mm wide in X (9.6..10.4), 1.6mm tall in Y (9.2..10.8); text at x=10.95 is outside the real box,
        # but would falsely collide if body_bbox were rotated 270 deg into 1.6mm wide (9.2..10.8).
        board = {
            "units": "mm",
            "components": [
                {"ref": "C13", "layer": "TOP", "rotation": 270.0, "body_bbox": [9.6, 9.2, 10.4, 10.8], "bbox_source": "assembly"},
            ],
            "silk_texts": [
                {"id": "t1", "text": "X", "comp": "C13", "kind": "designator", "layer": "TOP",
                 "x": 10.65, "y": 10.0, "height": 0.25, "strokeWidth": 0.10, "rotation": 0},
            ],
            "pads": [],
        }
        report = sc.run_audit(board)
        under = [f for f in report["findings"] if f["check"] == "silk_under_component_body"]
        self.assertEqual(under, [])


if __name__ == "__main__":
    unittest.main()
