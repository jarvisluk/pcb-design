#!/usr/bin/env python3
"""Unit tests for skills/pcb-design/scripts/pcb_antenna_check.py.

Zero third-party dependencies (Python 3 standard library unittest only).
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT_PATH = (
    Path(__file__).resolve().parent.parent
    / "skills"
    / "pcb-design"
    / "scripts"
    / "pcb_antenna_check.py"
)
sys.path.insert(0, str(SCRIPT_PATH.parent))

import pcb_antenna_check as pac  # noqa: E402


def _base_board() -> dict:
    """Return a clean baseline PCB with a properly placed edge antenna."""
    return {
        "units": "mm",
        "board_outline": [[0, 0], [50, 0], [50, 40], [0, 40]],
        "antenna_zones": [
            {
                "id": "ANT1_ZONE",
                "name": "PCB Meander Antenna",
                "owner_ref": "U1",
                "polygon": [[20, 34], [30, 34], [30, 40], [20, 40]],
                "layers": "ALL",
                "requires_cutout": False,
                "rf_feed_nets": ["RF_ANT"],
                "exempt_nets": ["ANT_EXEMPT"],
                "direction_vector": [0, 1],
            }
        ],
        "pours": [
            {
                "id": "GND_TOP",
                "layer": "F.Cu",
                "net": "GND",
                "polygon": [[0, 0], [50, 0], [50, 40], [0, 40]],
                "holes": [[[19, 33], [31, 33], [31, 41], [19, 41]]],
            }
        ],
        "tracks": [
            {
                "layer": "Top",
                "net": "RF_ANT",
                "width": 0.30,
                "start": [25, 25],
                "end": [25, 36],
            }
        ],
        "vias": [
            {"x": 24.0, "y": 27.0, "od": 0.5, "net": "GND"},
            {"x": 26.0, "y": 27.0, "od": 0.5, "net": "GND"},
            {"x": 24.0, "y": 30.0, "od": 0.5, "net": "GND"},
            {"x": 26.0, "y": 30.0, "od": 0.5, "net": "GND"},
        ],
        "pads": [
            {"x": 25, "y": 35, "w": 1.0, "h": 1.0, "net": "RF_ANT", "layer": "Top", "ref": "U1"},
        ],
        "holes": [],
        "components": [
            {"ref": "U1", "name": "MCU_RF_MOD", "layer": "Top", "x": 20, "y": 20, "w": 10, "h": 14},
            {"ref": "Y1", "name": "XTAL_40MHZ", "layer": "Top", "x": 5, "y": 10, "w": 3, "h": 2},
        ],
        "cutouts": [],
    }


class TestAntennaCheck(unittest.TestCase):
    def test_clean_board_passes(self) -> None:
        report = pac.run_checks(_base_board())
        self.assertEqual(report["summary"]["ERROR"], 0)
        self.assertEqual(report["summary"]["WARN"], 0)
        self.assertEqual(report["summary"]["total_findings"], 0)
        self.assertEqual(report["summary"]["antenna_zones_checked"], 1)
        self.assertEqual(report["summary"]["units"], "mm")

    def test_layer_alias_normalization(self) -> None:
        self.assertEqual(pac.normalize_layer("F.Cu"), "Top")
        self.assertEqual(pac.normalize_layer("1"), "Top")
        self.assertEqual(pac.normalize_layer("Top"), "Top")
        self.assertEqual(pac.normalize_layer("B.Cu"), "Bottom")
        self.assertEqual(pac.normalize_layer("2"), "Bottom")
        self.assertEqual(pac.normalize_layer("Inner1"), "In1.Cu")
        self.assertEqual(pac.normalize_layer("In1.Cu"), "In1.Cu")
        self.assertEqual(pac.normalize_layer("BoardOutline"), "Edge.Cuts")
        self.assertEqual(pac.normalize_layer("Edge.Cuts"), "Edge.Cuts")
        self.assertTrue(pac.is_outer_layer("F.Cu"))
        self.assertTrue(pac.is_outer_layer("B.Cu"))
        self.assertFalse(pac.is_outer_layer("Inner1"))

    def test_copper_pour_intrusion_and_hole_deduction(self) -> None:
        board = _base_board()
        board["planes"] = [
            {
                "id": "GND_IN1",
                "layer": "Inner1",
                "net": "GND",
                "bbox": [18, 30, 32, 36],
            }
        ]
        report = pac.run_checks(board, only=["antenna_copper_pour_intrusion"])
        self.assertEqual(report["summary"]["ERROR"], 1)
        self.assertEqual(report["findings"][0]["layer"], "In1.Cu")
        self.assertEqual(report["findings"][0]["net"], "GND")

    def test_trace_intrusion_and_rf_exemption(self) -> None:
        board = _base_board()
        board["tracks"].append({
            "layer": "B.Cu",
            "net": "SPI_CLK",
            "width": 0.4,
            "start": [15, 33.85],
            "end": [35, 33.85],
        })
        board["tracks"].append({
            "layer": "Top",
            "net": "ANT_EXEMPT",
            "width": 0.2,
            "start": [22, 36],
            "end": [28, 36],
        })
        report = pac.run_checks(board, only=["antenna_trace_intrusion"])
        self.assertEqual(report["summary"]["ERROR"], 1)
        self.assertEqual(report["findings"][0]["net"], "SPI_CLK")
        self.assertEqual(report["summary"]["stats"]["exempted_rf_tracks"], 2)

    def test_via_pad_hole_intrusion(self) -> None:
        board = _base_board()
        board["vias"].append({"x": 25.0, "y": 37.0, "od": 0.6, "net": "GND"})
        board["pads"].append({"x": 28.0, "y": 37.0, "w": 1.2, "h": 1.2, "net": "TP1", "layer": "Top", "ref": "TP1"})
        board["holes"].append({"x": 21.0, "y": 38.0, "diameter": 2.0, "type": "NPTH", "ref": "H1"})
        report = pac.run_checks(board, only=["antenna_via_pad_intrusion"])
        self.assertEqual(report["summary"]["ERROR"], 3)
        kinds = {f["details"]["kind"] for f in report["findings"]}
        self.assertEqual(kinds, {"via", "pad", "hole"})

    def test_component_intrusion_and_aggressor_moat(self) -> None:
        board = _base_board()
        board["components"].append({
            "ref": "SH1",
            "name": "METAL_SHIELD",
            "layer": "Top",
            "x": 22,
            "y": 35,
            "w": 4,
            "h": 3,
        })
        board["components"].append({
            "ref": "L1",
            "name": "POWER_INDUCTOR",
            "category": "inductor",
            "layer": "Top",
            "x": 16.5,
            "y": 35,
            "w": 2,
            "h": 2,
        })
        report = pac.run_checks(board, only=["antenna_component_intrusion"])
        self.assertEqual(report["summary"]["ERROR"], 1)
        self.assertEqual(report["summary"]["WARN"], 1)
        strict_report = pac.run_checks(board, only=["antenna_component_intrusion"], strict=True)
        self.assertEqual(strict_report["summary"]["ERROR"], 2)

    def test_edge_placement_buried_and_inset(self) -> None:
        buried = _base_board()
        buried["antenna_zones"][0]["polygon"] = [[20, 15], [30, 15], [30, 21], [20, 21]]
        r_buried = pac.run_checks(buried, only=["antenna_edge_placement"])
        self.assertEqual(r_buried["summary"]["ERROR"], 1)

        inset = _base_board()
        inset["antenna_zones"][0]["polygon"] = [[20, 31], [30, 31], [30, 37], [20, 37]]
        r_inset = pac.run_checks(inset, only=["antenna_edge_placement"])
        self.assertEqual(r_inset["summary"]["WARN"], 1)
        r_inset_strict = pac.run_checks(inset, only=["antenna_edge_placement"], strict=True)
        self.assertEqual(r_inset_strict["summary"]["ERROR"], 1)

    def test_cutout_vs_keepout(self) -> None:
        board = _base_board()
        board["antenna_zones"][0]["requires_cutout"] = True
        r_missing = pac.run_checks(board, only=["antenna_cutout_vs_keepout"])
        self.assertEqual(r_missing["summary"]["ERROR"], 1)

        board["cutouts"] = [{"x": 20, "y": 34, "w": 10, "h": 6}]
        r_ok = pac.run_checks(board, only=["antenna_cutout_vs_keepout"])
        self.assertEqual(r_ok["summary"]["ERROR"], 0)

    def test_cutout_satisfied_by_overhang(self) -> None:
        board = _base_board()
        board["antenna_zones"][0]["requires_cutout"] = True
        board["antenna_zones"][0]["polygon"] = [[20, 39.5], [30, 39.5], [30, 46], [20, 46]]
        r = pac.run_checks(board, only=["antenna_cutout_vs_keepout"])
        self.assertEqual(r["summary"]["ERROR"], 0)

    def test_orientation_check(self) -> None:
        board = _base_board()
        board["antenna_zones"][0]["direction_vector"] = [0, -1]
        r_err = pac.run_checks(board, only=["antenna_orientation_check"])
        self.assertEqual(r_err["summary"]["ERROR"], 1)
        self.assertIn("ORIENTATION_VIOLATION", r_err["findings"][0]["message"])

        board["antenna_zones"][0]["direction_vector"] = [0.866, 0.5]
        r_warn = pac.run_checks(board, only=["antenna_orientation_check"])
        self.assertEqual(r_warn["summary"]["WARN"], 1)

        board["antenna_zones"][0].pop("direction_vector")
        board["antenna_zones"][0]["antenna_side_pads"] = [[22, 38], [28, 38]]
        board["antenna_zones"][0]["control_side_pads"] = [[22, 32], [28, 32]]
        r_ok = pac.run_checks(board, only=["antenna_orientation_check"])
        self.assertEqual(r_ok["summary"]["total_findings"], 0)

    def test_rf_feed_via_layer_width_and_gnd_shielding(self) -> None:
        board = _base_board()
        board["vias"].append({"x": 25.0, "y": 29.0, "od": 0.45, "net": "RF_ANT"})
        board["tracks"].append({
            "layer": "In1.Cu",
            "net": "RF_ANT",
            "width": 0.38,
            "start": [25, 20],
            "end": [25, 25],
        })
        board["vias"] = [
            {"x": 25.0, "y": 29.0, "od": 0.45, "net": "RF_ANT"},
            {"x": 5.0, "y": 5.0, "od": 0.5, "net": "GND"},
        ]
        report = pac.run_checks(board, only=["rf_feed_via_and_trace_check"])
        reasons = {f["details"]["reason"] for f in report["findings"]}
        self.assertIn("rf_feed_via", reasons)
        self.assertIn("rf_feed_inner_layer", reasons)
        self.assertIn("rf_width_discontinuity", reasons)
        self.assertIn("rf_gnd_via_shielding", reasons)
        self.assertEqual(report["summary"]["ERROR"], 3)

    def test_mil_units_conversion(self) -> None:
        board = {
            "units": "mil",
            "board_outline": [[0, 0], [2000, 0], [2000, 1500], [0, 1500]],
            "antenna_zones": [
                {
                    "id": "Z_MIL",
                    "x": 800,
                    "y": 1300,
                    "w": 400,
                    "h": 200,
                    "direction_vector": [0, 1],
                }
            ],
            "pours": [],
            "tracks": [],
            "vias": [],
            "pads": [],
            "holes": [],
            "components": [],
            "cutouts": [],
        }
        report = pac.run_checks(board, units="auto")
        self.assertEqual(report["summary"]["units"], "mil")
        self.assertEqual(report["summary"]["ERROR"], 0)

    def test_max_per_check_capping(self) -> None:
        board = _base_board()
        for i in range(8):
            board["vias"].append({"x": 21.0 + i * 0.8, "y": 37.0, "od": 0.4, "net": "SIG"})
        r_default = pac.run_checks(board, only=["antenna_via_pad_intrusion"])
        self.assertEqual(len(r_default["findings"]), 8)
        r_cap = pac.run_checks(board, only=["antenna_via_pad_intrusion"], max_per_check=3)
        self.assertEqual(r_cap["summary"]["total_findings"], 8)
        self.assertEqual(len(r_cap["findings"]), 3)
        r_unlim = pac.run_checks(board, only=["antenna_via_pad_intrusion"], max_per_check=0)
        self.assertEqual(len(r_unlim["findings"]), 8)

    def test_cli_json_out_and_exit_codes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            ok_in = tmp_path / "ok.json"
            ok_out = tmp_path / "ok_report.json"
            ok_in.write_text(json.dumps(_base_board()), encoding="utf-8")

            proc_ok = subprocess.run(
                [sys.executable, str(SCRIPT_PATH), str(ok_in), "--json", "--out-json", str(ok_out)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc_ok.returncode, 0, proc_ok.stderr)
            parsed = json.loads(proc_ok.stdout)
            self.assertEqual(parsed["summary"]["ERROR"], 0)
            self.assertTrue(ok_out.exists())

            bad = _base_board()
            bad["vias"].append({"x": 25.0, "y": 37.0, "od": 0.5, "net": "GND"})
            bad_in = tmp_path / "bad.json"
            bad_in.write_text(json.dumps(bad), encoding="utf-8")
            proc_bad = subprocess.run(
                [sys.executable, str(SCRIPT_PATH), str(bad_in), "--json"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc_bad.returncode, 1)

    def test_two_layer_l2_maps_to_bottom(self) -> None:
        self.assertEqual(pac.normalize_layer("l2", layer_count=2), "Bottom")
        self.assertEqual(pac.normalize_layer("L2", layer_count=2), "Bottom")
        self.assertTrue(pac.is_outer_layer("l2", layer_count=2))
        self.assertEqual(pac.normalize_layer("l2", layer_count=4), "In1.Cu")
        self.assertFalse(pac.is_outer_layer("l2", layer_count=4))
        self.assertEqual(pac.normalize_layer("l4", layer_count=4), "Bottom")

        board = _base_board()
        board["layer_count"] = 2
        board["tracks"] = [
            {"layer": "l2", "net": "RF_ANT", "width": 0.30, "start": [25, 25], "end": [25, 36]},
        ]
        report = pac.run_checks(board, only=["rf_feed_via_and_trace_check"])
        inner_findings = [
            f for f in report["findings"]
            if f["details"].get("reason") == "rf_feed_inner_layer"
        ]
        self.assertEqual(len(inner_findings), 0)

    def test_auto_unit_detection_mil_heuristics(self) -> None:
        board_tracks = {
            "board_outline": [[0, 0], [2000, 0], [2000, 1500], [0, 1500]],
            "antenna_zones": [
                {"id": "Z_AUTO", "x": 800, "y": 1300, "w": 400, "h": 200, "direction_vector": [0, 1]},
            ],
            "tracks": [
                {"layer": "Top", "net": "SIG", "width": 10.0, "start": [100, 100], "end": [500, 100]},
            ],
        }
        r_tracks = pac.run_checks(board_tracks, units="auto")
        self.assertEqual(r_tracks["summary"]["units"], "mil")

        board_coords = {
            "board_outline": [[0, 0], [2000, 0], [2000, 1500], [0, 1500]],
            "antenna_zones": [
                {"id": "Z_COORD", "x": 800, "y": 1300, "w": 400, "h": 200, "direction_vector": [0, 1]},
            ],
        }
        r_coords = pac.run_checks(board_coords, units="auto")
        self.assertEqual(r_coords["summary"]["units"], "mil")

    def test_inner_layer_rf_feed_is_error(self) -> None:
        board = _base_board()
        board["tracks"] = [
            {"layer": "In1.Cu", "net": "RF_ANT", "width": 0.30, "start": [25, 25], "end": [25, 36]},
        ]
        report = pac.run_checks(board, only=["rf_feed_via_and_trace_check"], strict=False)
        inner = [
            f for f in report["findings"]
            if f["details"].get("reason") == "rf_feed_inner_layer"
        ]
        self.assertEqual(len(inner), 1)
        self.assertEqual(inner[0]["severity"], "ERROR")

    def test_stitch_segments_unclosed_emits_warning(self) -> None:
        board = _base_board()
        # Open / gapped board outline segments (missing closing edge)
        board["board_outline"] = [
            {"x1": 0, "y1": 0, "x2": 50, "y2": 0},
            {"x1": 50, "y1": 0, "x2": 50, "y2": 40},
            {"x1": 50, "y1": 40, "x2": 0, "y2": 40},
        ]
        # Disconnected / unclosed antenna zone segments
        board["antenna_zones"] = [
            {
                "id": "Z_OPEN",
                "segments": [
                    {"x1": 20, "y1": 34, "x2": 30, "y2": 34},
                    {"x1": 30, "y1": 34, "x2": 30, "y2": 40},
                    {"x1": 30, "y1": 40, "x2": 20, "y2": 40},
                ],
                "layers": "ALL",
            }
        ]
        report = pac.run_checks(board)
        stitch_warns = [
            f for f in report["findings"]
            if f["details"].get("reason") == "polygon_stitch_aabb_fallback"
        ]
        self.assertEqual(len(stitch_warns), 2)
        self.assertTrue(all(f["severity"] == "WARN" for f in stitch_warns))
        targets = {f["details"]["target"] for f in stitch_warns}
        self.assertEqual(targets, {"board_outline", "Z_OPEN"})

    def test_rf_matching_stub_ipex_void_and_cpwg_symmetry(self) -> None:
        board = {
            "units": "mm",
            "layer_count": 4,
            "board_outline": [0, 0, 50, 40],
            "antenna_zones": [
                {
                    "id": "Z1",
                    "bbox": [20, 34, 30, 40],
                    "layers": "ALL",
                    "rf_feed_nets": ["RF_ANT"],
                    "rf_feed_mode": "cpwg",
                }
            ],
            "tracks": [
                {"net": "RF_ANT", "layer": "Top", "x1": 25, "y1": 20, "x2": 25, "y2": 34, "width": 0.3},
                # Non-GND trace directly under IPEX RF pad on inner layer
                {"net": "CLK_100M", "layer": "In1.Cu", "x1": 20, "y1": 15, "x2": 30, "y2": 15, "width": 0.15},
            ],
            "pours": [
                {"id": "gnd_l2", "net": "GND", "layer": "In1.Cu", "bbox": [0, 0, 50, 30]},
                {"id": "pwr_bot", "net": "VCC_3V3", "layer": "Bottom", "bbox": [0, 0, 50, 30]},
            ],
            "vias": [
                # Only one side (left) has GND stitching vias -> one-sided CPWG WARN
                {"net": "GND", "x": 24.0, "y": 25.0, "diameter": 0.45},
                {"net": "GND", "x": 24.0, "y": 30.0, "diameter": 0.45},
            ],
            "components": [
                {"ref": "C_M1", "type": "cap", "package": "0201", "x": 25.0, "y": 22.0, "layer": "Top", "nets": ["RF_ANT", "GND"]},
                {"ref": "C_M2", "type": "cap", "package": "0402", "x": 25.0, "y": 26.0, "layer": "Top", "nets": ["RF_ANT", "GND"]},
                {"ref": "J_RF1", "package": "U.FL-R-SMT", "x": 25.0, "y": 15.0, "layer": "Top"},
            ],
            "pads": [
                {"ref": "J_RF1", "net": "RF_ANT", "layer": "Top", "x": 25.0, "y": 15.0, "w": 0.8, "h": 0.8},
            ],
        }
        report = pac.run_checks(board)
        reasons = {f["details"].get("reason") for f in report["findings"]}
        self.assertIn("cpwg_one_sided_gnd_fence", reasons)
        self.assertIn("rf_0201_shunt_l2_clearance", reasons)
        self.assertIn("ipex_pad_underneath_pour", reasons)
        self.assertIn("ipex_pad_underneath_trace", reasons)
        # 0402 cap must be exempt
        cap_refs = {f["details"].get("comp_ref") for f in report["findings"] if f["check"] == "rf_matching_stub_and_ipex_void"}
        self.assertIn("C_M1", cap_refs)
        self.assertNotIn("C_M2", cap_refs)

    def test_no_eda_specific_terms(self) -> None:
        src = SCRIPT_PATH.read_text(encoding="utf-8").lower()
        for forbidden in ("easyeda", "lceda", "bridge-server", "49620"):
            self.assertNotIn(forbidden, src, f"Forbidden EDA-specific term found: {forbidden}")


if __name__ == "__main__":
    unittest.main()
