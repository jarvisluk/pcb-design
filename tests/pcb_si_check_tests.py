#!/usr/bin/env python3
"""Unit tests for skills/pcb-design/scripts/pcb_si_check.py (11 SI & return-path checks)."""

from __future__ import annotations

import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_PATH = REPO_ROOT / "skills" / "pcb-design" / "scripts" / "pcb_si_check.py"
if not SCRIPT_PATH.exists():
    # Fallback when running inside standalone staging sandbox
    SCRIPT_PATH = Path(__file__).resolve().parent / "pcb_si_check.py"
sys.path.insert(0, str(SCRIPT_PATH.parent))

import pcb_si_check as si


def _std_4l_stackup() -> list[dict]:
    return [
        {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18, "er": 4.2},
        {"name": "In1.Cu", "type": "plane", "net": "GND", "z_mm": 0.18, "dielectric_below_mm": 1.20, "er": 4.2},
        {"name": "In2.Cu", "type": "plane", "net": "+3V3", "z_mm": 1.38, "dielectric_below_mm": 0.18, "er": 4.2},
        {"name": "Bottom", "type": "signal", "z_mm": 1.56, "dielectric_below_mm": 0.0, "er": 4.2},
    ]


def _std_4l_gnd_gnd_stackup() -> list[dict]:
    return [
        {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18, "er": 4.2},
        {"name": "In1.Cu", "type": "plane", "net": "GND", "z_mm": 0.18, "dielectric_below_mm": 1.20, "er": 4.2},
        {"name": "In2.Cu", "type": "plane", "net": "GND", "z_mm": 1.38, "dielectric_below_mm": 0.18, "er": 4.2},
        {"name": "Bottom", "type": "signal", "z_mm": 1.56, "dielectric_below_mm": 0.0, "er": 4.2},
    ]


class PcbSiCheckTests(unittest.TestCase):
    # ------------------------------------------------------------------
    # 1. reference_plane_split_crossing
    # ------------------------------------------------------------------
    def test_split_plane_crossing_error_and_stitching_cap_downgrade(self):
        board = {
            "units": "mm",
            "stackup": _std_4l_stackup(),
            "pours": [
                {"id": "p_gnd", "net": "GND", "layer": "In1.Cu", "bbox": [0.0, 0.0, 10.0, 20.0]},
                {"id": "p_3v3", "net": "+3V3", "layer": "In1.Cu", "bbox": [10.4, 0.0, 20.0, 20.0]},
            ],
            "tracks": [
                {"id": "t1", "net": "USB_DP", "layer": "Top", "sx": 5.0, "sy": 10.0, "ex": 15.0, "ey": 10.0, "w": 0.2},
            ],
            "diffPairs": [{"name": "USB", "pos": "USB_DP", "neg": "USB_DM"}],
            "components": [],
        }
        r_err = si.run_audit(board, si.SIConfig(enabled_checks=("reference_plane_split_crossing",)))
        self.assertGreaterEqual(r_err["summary"]["by_check"]["reference_plane_split_crossing"]["ERROR"], 1)

        # Add stitching capacitor within 2.54 mm of crossing -> downgraded from ERROR to WARN
        board["components"] = [
            {"ref": "C10", "type": "capacitor", "x": 10.2, "y": 11.0, "layer": "Top", "nets": ["GND", "+3V3"]}
        ]
        r_warn = si.run_audit(board, si.SIConfig(enabled_checks=("reference_plane_split_crossing",)))
        self.assertEqual(r_warn["summary"]["by_check"]["reference_plane_split_crossing"]["ERROR"], 0)
        self.assertGreaterEqual(r_warn["summary"]["by_check"]["reference_plane_split_crossing"]["WARN"], 1)

    def test_void_and_cutout_crossing_and_clean_skip(self):
        # Clean skip when no pours/cutouts
        r_empty = si.run_audit(
            {
                "units": "mm",
                "tracks": [{"id": "t1", "net": "USB_DP", "layer": "Top", "sx": 0, "sy": 0, "ex": 10, "ey": 0, "w": 0.2}],
            },
            si.SIConfig(enabled_checks=("reference_plane_split_crossing",)),
        )
        self.assertEqual(r_empty["summary"]["totals"]["ERROR"], 0)
        self.assertEqual(r_empty["summary"]["totals"]["WARN"], 0)

        # Crossing a board cutout/slot -> ERROR
        board = {
            "units": "mm",
            "stackup": _std_4l_stackup(),
            "pours": [{"id": "p_gnd", "net": "GND", "layer": "In1.Cu", "bbox": [0.0, 0.0, 20.0, 20.0]}],
            "cutouts": [{"bbox": [8.0, 5.0, 12.0, 15.0]}],
            "tracks": [{"id": "t1", "net": "USB_DP", "layer": "Top", "sx": 2.0, "sy": 10.0, "ex": 18.0, "ey": 10.0, "w": 0.2}],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("reference_plane_split_crossing",)))
        self.assertGreaterEqual(r["summary"]["by_check"]["reference_plane_split_crossing"]["ERROR"], 1)

    # ------------------------------------------------------------------
    # 2. ref_plane_transition_return
    # ------------------------------------------------------------------
    def test_ref_plane_transition_symmetric_gnd_vias_and_gnd_to_pwr_cap(self):
        # Case A: GND -> GND with symmetric dual GND vias -> PASS
        board_sym = {
            "units": "mm",
            "stackup": _std_4l_gnd_gnd_stackup(),
            "pours": [
                {"id": "p1", "net": "GND", "layer": "In1.Cu", "bbox": [0, 0, 30, 30]},
                {"id": "p2", "net": "GND", "layer": "In2.Cu", "bbox": [0, 0, 30, 30]},
            ],
            "diffPairs": [{"name": "USB", "pos": "USB_DP", "neg": "USB_DM"}],
            "tracks": [
                {"id": "t1", "net": "USB_DP", "layer": "Top", "sx": 2, "sy": 10, "ex": 10, "ey": 10, "w": 0.2},
                {"id": "t2", "net": "USB_DP", "layer": "Bottom", "sx": 10, "sy": 10, "ex": 20, "ey": 10, "w": 0.2},
                {"id": "t3", "net": "USB_DM", "layer": "Top", "sx": 2, "sy": 11, "ex": 10, "ey": 11, "w": 0.2},
                {"id": "t4", "net": "USB_DM", "layer": "Bottom", "sx": 10, "sy": 11, "ex": 20, "ey": 11, "w": 0.2},
            ],
            "vias": [
                {"id": "vp", "net": "USB_DP", "x": 10.0, "y": 10.0, "d": 0.45, "hole": 0.25},
                {"id": "vn", "net": "USB_DM", "x": 10.0, "y": 11.0, "d": 0.45, "hole": 0.25},
                {"id": "vg1", "net": "GND", "x": 10.0, "y": 9.0, "d": 0.45, "hole": 0.25},
                {"id": "vg2", "net": "GND", "x": 10.0, "y": 12.0, "d": 0.45, "hole": 0.25},
            ],
        }
        r_sym = si.run_audit(board_sym, si.SIConfig(enabled_checks=("ref_plane_transition_return",)))
        self.assertEqual(r_sym["summary"]["totals"]["ERROR"], 0)
        self.assertEqual(r_sym["summary"]["totals"]["WARN"], 0)

        # Remove one GND via -> asymmetric WARN
        board_sym["vias"] = board_sym["vias"][:3]
        r_asym = si.run_audit(board_sym, si.SIConfig(enabled_checks=("ref_plane_transition_return",)))
        self.assertEqual(r_asym["summary"]["by_check"]["ref_plane_transition_return"]["WARN"], 1)

        # Case B: GND -> +3V3 without stitching cap -> ERROR
        board_pwr = dict(board_sym)
        board_pwr["stackup"] = _std_4l_stackup()
        board_pwr["pours"] = [
            {"id": "p1", "net": "GND", "layer": "In1.Cu", "bbox": [0, 0, 30, 30]},
            {"id": "p2", "net": "+3V3", "layer": "In2.Cu", "bbox": [0, 0, 30, 30]},
        ]
        board_pwr["components"] = []
        r_pwr = si.run_audit(board_pwr, si.SIConfig(enabled_checks=("ref_plane_transition_return",)))
        self.assertGreaterEqual(r_pwr["summary"]["by_check"]["ref_plane_transition_return"]["ERROR"], 1)

        # Add stitching cap within 2.54 mm -> PASS
        board_pwr["components"] = [
            {"ref": "C20", "type": "capacitor", "x": 11.0, "y": 10.5, "layer": "Top", "nets": ["GND", "+3V3"]}
        ]
        r_pwr_ok = si.run_audit(board_pwr, si.SIConfig(enabled_checks=("ref_plane_transition_return",)))
        self.assertEqual(r_pwr_ok["summary"]["by_check"]["ref_plane_transition_return"]["ERROR"], 0)

    # ------------------------------------------------------------------
    # 3. plane_edge_clearance
    # ------------------------------------------------------------------
    def test_plane_edge_clearance_warn_error_and_20h_info(self):
        board = {
            "units": "mm",
            "stackup": _std_4l_stackup(),
            "board_outline": [[0, 0], [30, 0], [30, 30], [0, 30]],
            "pours": [
                {"id": "p_gnd", "net": "GND", "layer": "In1.Cu", "bbox": [0, 0, 30, 30]},
                {"id": "p_3v3", "net": "+3V3", "layer": "In2.Cu", "bbox": [0, 0, 30, 30]},
            ],
            "tracks": [
                # Safe interior trace (5 mm from edges)
                {"id": "t_ok", "net": "CLK_SAFE", "layer": "Top", "sx": 5, "sy": 5, "ex": 25, "ey": 5, "w": 0.2},
                # Too close to edge (0.15 mm < 0.25 mm ERROR)
                {"id": "t_err", "net": "CLK_EDGE", "layer": "Top", "sx": 5, "sy": 0.15, "ex": 25, "ey": 0.15, "w": 0.2},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("plane_edge_clearance",), report_info=True))
        self.assertGreaterEqual(r["summary"]["by_check"]["plane_edge_clearance"]["ERROR"], 1)
        # 20H INFO reported when PWR is not inset from GND
        self.assertGreaterEqual(r["summary"]["by_check"]["plane_edge_clearance"]["INFO"], 1)

    # ------------------------------------------------------------------
    # 4. antipad_slot_crossing
    # ------------------------------------------------------------------
    def test_antipad_slot_crossing(self):
        board = {
            "units": "mm",
            "stackup": _std_4l_stackup(),
            "pours": [{"id": "p_gnd", "net": "GND", "layer": "In1.Cu", "bbox": [0, 0, 30, 30]}],
            "vias": [
                {"id": "v1", "net": "SIG_A", "x": 10.0, "y": 8.0, "d": 0.5, "hole": 0.3, "antipad_mm": 1.0},
                {"id": "v2", "net": "SIG_B", "x": 10.0, "y": 8.9, "d": 0.5, "hole": 0.3, "antipad_mm": 1.0},
                {"id": "v3", "net": "SIG_C", "x": 10.0, "y": 9.8, "d": 0.5, "hole": 0.3, "antipad_mm": 1.0},
                {"id": "v4", "net": "SIG_D", "x": 10.0, "y": 10.7, "d": 0.5, "hole": 0.3, "antipad_mm": 1.0},
            ],
            "tracks": [
                # Crosses straight through the 4-via merged anti-pad slot -> ERROR
                {"id": "t1", "net": "USB_DP", "layer": "Top", "sx": 5.0, "sy": 9.35, "ex": 15.0, "ey": 9.35, "w": 0.2},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("antipad_slot_crossing",)))
        self.assertGreaterEqual(r["summary"]["by_check"]["antipad_slot_crossing"]["ERROR"], 1)

    # ------------------------------------------------------------------
    # 5. inter_net_crosstalk_spacing
    # ------------------------------------------------------------------
    def test_inter_net_crosstalk_diff_clock_and_same_pair_exempt(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB", "pos": "USB_DP", "neg": "USB_DM"}],
            "tracks": [
                # Same diff pair tightly coupled (0.2 mm gap) -> MUST NOT flag
                {"id": "p", "net": "USB_DP", "layer": "Top", "sx": 0, "sy": 0.0, "ex": 10, "ey": 0.0, "w": 0.15},
                {"id": "n", "net": "USB_DM", "layer": "Top", "sx": 0, "sy": 0.35, "ex": 10, "ey": 0.35, "w": 0.15},
                # Clock running 0.5 mm away from USB_DM (< 0.762 mm ERROR)
                {"id": "clk", "net": "SYS_CLK", "layer": "Top", "sx": 0, "sy": 1.0, "ex": 10, "ey": 1.0, "w": 0.15},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("inter_net_crosstalk_spacing",)))
        self.assertGreaterEqual(r["summary"]["by_check"]["inter_net_crosstalk_spacing"]["ERROR"], 1)
        # Ensure USB_DP vs USB_DM was not flagged
        for f in r["findings"]:
            nets = set(f["details"].get("nets", []))
            self.assertNotEqual(nets, {"USB_DP", "USB_DM"})

    # ------------------------------------------------------------------
    # 6. via_stub_length
    # ------------------------------------------------------------------
    def test_via_stub_length_warn_error_and_pass(self):
        board = {
            "units": "mm",
            "stackup": _std_4l_stackup(),  # Top=0.0, In1=0.18, In2=1.38, Bottom=1.56
            "tracks": [
                # Long stub: Top (0.0) -> In1 (0.18), unused bottom stub = 1.38 mm > 0.762 -> ERROR
                {"id": "t1", "net": "USB_DP", "layer": "Top", "sx": 0, "sy": 0, "ex": 5, "ey": 0, "w": 0.15},
                {"id": "t2", "net": "USB_DP", "layer": "In1.Cu", "sx": 5, "sy": 0, "ex": 10, "ey": 0, "w": 0.15},
                # Full-span via: Top (0.0) -> Bottom (1.56), stub = 0.0 mm -> PASS
                {"id": "t3", "net": "USB_DM", "layer": "Top", "sx": 0, "sy": 5, "ex": 5, "ey": 5, "w": 0.15},
                {"id": "t4", "net": "USB_DM", "layer": "Bottom", "sx": 5, "sy": 5, "ex": 10, "ey": 5, "w": 0.15},
            ],
            "vias": [
                {"id": "v_bad", "net": "USB_DP", "x": 5.0, "y": 0.0, "d": 0.45, "hole": 0.25, "layer_span": "through"},
                {"id": "v_ok", "net": "USB_DM", "x": 5.0, "y": 5.0, "d": 0.45, "hole": 0.25, "layer_span": "through"},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("via_stub_length",)))
        self.assertEqual(r["summary"]["by_check"]["via_stub_length"]["ERROR"], 1)
        self.assertAlmostEqual(r["findings"][0]["details"]["stub_len_mm"], 1.38, places=2)
        self.assertGreater(r["findings"][0]["details"]["f_res_ghz"], 10.0)

    # ------------------------------------------------------------------
    # 7. diff_pair_local_skew
    # ------------------------------------------------------------------
    def test_diff_pair_local_skew_catches_late_compensation(self):
        # P detours early (+3 mm longer), N detours at the very end (+3 mm longer):
        # Total end-to-end skew = 0 mm, but mid-route local skew = 3.0 mm > 0.50 mm (USB3)!
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB3_TX", "pos": "USB3_TX_P", "neg": "USB3_TX_N"}],
            "tracks": [
                # P path: early bump at x=2..4 (y goes 0 -> 1.5 -> 0, extra = 3.0 mm)
                {"id": "p1", "net": "USB3_TX_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 2, "ey": 0, "w": 0.12},
                {"id": "p2", "net": "USB3_TX_P", "layer": "Top", "sx": 2, "sy": 0, "ex": 2, "ey": 1.5, "w": 0.12},
                {"id": "p3", "net": "USB3_TX_P", "layer": "Top", "sx": 2, "sy": 1.5, "ex": 4, "ey": 1.5, "w": 0.12},
                {"id": "p4", "net": "USB3_TX_P", "layer": "Top", "sx": 4, "sy": 1.5, "ex": 4, "ey": 0, "w": 0.12},
                {"id": "p5", "net": "USB3_TX_P", "layer": "Top", "sx": 4, "sy": 0, "ex": 30, "ey": 0, "w": 0.12},
                # N path: straight until x=26..28, then late bump (y goes -0.3 -> -1.8 -> -0.3, extra = 3.0 mm)
                {"id": "n1", "net": "USB3_TX_N", "layer": "Top", "sx": 0, "sy": -0.3, "ex": 26, "ey": -0.3, "w": 0.12},
                {"id": "n2", "net": "USB3_TX_N", "layer": "Top", "sx": 26, "sy": -0.3, "ex": 26, "ey": -1.8, "w": 0.12},
                {"id": "n3", "net": "USB3_TX_N", "layer": "Top", "sx": 26, "sy": -1.8, "ex": 28, "ey": -1.8, "w": 0.12},
                {"id": "n4", "net": "USB3_TX_N", "layer": "Top", "sx": 28, "sy": -1.8, "ex": 28, "ey": -0.3, "w": 0.12},
                {"id": "n5", "net": "USB3_TX_N", "layer": "Top", "sx": 28, "sy": -0.3, "ex": 30, "ey": -0.3, "w": 0.12},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("diff_pair_local_skew",)))
        self.assertEqual(r["summary"]["by_check"]["diff_pair_local_skew"]["ERROR"], 1)
        det = r["findings"][0]["details"]
        self.assertTrue(det["late_compensation"])
        self.assertLess(det["total_end_skew_mm"], 0.1)
        self.assertGreater(det["max_local_skew_mm"], 2.5)

    # ------------------------------------------------------------------
    # 8. CLI, JSON output, exit codes, and EDA-agnostic guardrail
    # ------------------------------------------------------------------
    def test_cli_json_out_json_and_exit_codes(self):
        with tempfile.TemporaryDirectory() as td:
            clean_path = Path(td) / "clean.json"
            bad_path = Path(td) / "bad.json"
            out_path = Path(td) / "report.json"

            clean_path.write_text(json.dumps({"units": "mm", "tracks": []}), encoding="utf-8")
            bad_path.write_text(
                json.dumps(
                    {
                        "units": "mm",
                        "stackup": _std_4l_stackup(),
                        "pours": [
                            {"id": "p1", "net": "GND", "layer": "In1.Cu", "bbox": [0, 0, 10, 20]},
                            {"id": "p2", "net": "+3V3", "layer": "In1.Cu", "bbox": [10.5, 0, 20, 20]},
                        ],
                        "tracks": [
                            {"id": "t1", "net": "USB_DP", "layer": "Top", "sx": 5, "sy": 10, "ex": 15, "ey": 10, "w": 0.2}
                        ],
                    }
                ),
                encoding="utf-8",
            )

            p_ok = subprocess.run(
                [sys.executable, str(SCRIPT_PATH), str(clean_path), "--json"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(p_ok.returncode, 0, p_ok.stderr)
            self.assertTrue(json.loads(p_ok.stdout)["summary"]["passed"])

            p_bad = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT_PATH),
                    str(bad_path),
                    "--only",
                    "reference_plane_split_crossing",
                    "--out-json",
                    str(out_path),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(p_bad.returncode, 1)
            self.assertTrue(out_path.exists())
            saved = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertFalse(saved["summary"]["passed"])

    def test_script_is_eda_agnostic(self):
        src = SCRIPT_PATH.read_text(encoding="utf-8")
        self.assertIsNone(re.search(r"easyeda|lceda|bridge-server|49620", src, re.IGNORECASE))

    # ------------------------------------------------------------------
    # 9. ESD / TVS path via & stub (TI SLVA680A / SLVAEX9B)
    # ------------------------------------------------------------------
    def test_esd_tvs_path_via_and_stub(self):
        board = {
            "units": "mm",
            "components": [
                {"ref": "J1", "type": "connector"},
                {"ref": "D1", "type": "tvs"},
            ],
            "pads": [
                {"id": "p_conn", "net": "USB_DP", "layer": "Top", "x": 0, "y": 0, "w": 0.5, "h": 0.5, "comp": "J1"},
                {"id": "p_tvs", "net": "USB_DP", "layer": "Top", "x": 6, "y": 0, "w": 0.5, "h": 0.5, "comp": "D1"},
                {"id": "p_conn2", "net": "USB_DM", "layer": "Top", "x": 0, "y": 4, "w": 0.5, "h": 0.5, "comp": "J1"},
                {"id": "p_tvs2", "net": "USB_DM", "layer": "Top", "x": 6, "y": 7, "w": 0.5, "h": 0.5, "comp": "D1"},
            ],
            "vias": [
                {"id": "v_bad", "net": "USB_DP", "x": 3.0, "y": 0.0, "d": 0.5, "hole": 0.25},
            ],
            "tracks": [
                # Long 3 mm dead-end T-stub to TVS pad on USB_DM
                {"id": "t_main", "net": "USB_DM", "layer": "Top", "sx": 0, "sy": 4, "ex": 12, "ey": 4, "w": 0.2},
                {"id": "t_stub", "net": "USB_DM", "layer": "Top", "sx": 6, "sy": 4, "ex": 6, "ey": 7, "w": 0.2},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("esd_tvs_path_via_and_stub",)))
        subchecks = {f["details"]["subcheck"] for f in r["findings"]}
        self.assertIn("via_between_connector_and_tvs", subchecks)
        self.assertIn("tvs_stub_too_long", subchecks)
        self.assertGreaterEqual(r["summary"]["by_check"]["esd_tvs_path_via_and_stub"]["ERROR"], 1)

    # ------------------------------------------------------------------
    # 10. Isolation barrier keepout & HV clearance (TI SLLA284G / ADI AN-1109)
    # ------------------------------------------------------------------
    def test_isolation_barrier_and_hv_clearance(self):
        board = {
            "units": "mm",
            "isolation_barriers": [
                {"id": "ISO_U1", "bbox": [10, 0, 18, 20], "owner_refs": ["U_ISO1"]},
            ],
            "pours": [
                {"id": "pour_pri", "net": "GND_PRI", "layer": "In1.Cu", "bbox": [0, 0, 12, 20]},
            ],
            "tracks": [
                {"id": "t_hv1", "net": "AC_LINE", "layer": "Top", "sx": 0, "sy": 5, "ex": 8, "ey": 5, "w": 0.5},
                {"id": "t_hv2", "net": "AC_NEUT", "layer": "Top", "sx": 0, "sy": 6.0, "ex": 8, "ey": 6.0, "w": 0.5},
            ],
            "hv_rules": [
                {"net_a": "AC_LINE", "net_b": "AC_NEUT", "min_clearance_mm": 2.5},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("isolation_barrier_and_hv_clearance",)))
        subchecks = {f["details"]["subcheck"] for f in r["findings"]}
        self.assertIn("isolation_barrier_pour", subchecks)
        self.assertIn("hv_clearance", subchecks)
        self.assertGreaterEqual(r["summary"]["by_check"]["isolation_barrier_and_hv_clearance"]["ERROR"], 2)

    # ------------------------------------------------------------------
    # 11. Kelvin current-sense / FB crossing noisy SW node (TI SLVAFJ3)
    # ------------------------------------------------------------------
    def test_kelvin_sense_noise_crossing(self):
        board = {
            "units": "mm",
            "stackup": _std_4l_stackup(),
            "tracks": [
                {"id": "t_cs", "net": "ISENSE_P", "layer": "Top", "sx": 0, "sy": 5, "ex": 10, "ey": 5, "w": 0.15},
                {"id": "t_sw", "net": "SW1", "layer": "Top", "sx": 5, "sy": 0, "ex": 5, "ey": 10, "w": 1.0},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("kelvin_sense_noise_crossing",)))
        self.assertEqual(r["summary"]["by_check"]["kelvin_sense_noise_crossing"]["ERROR"], 1)
        self.assertTrue(r["findings"][0]["details"]["crosses"])

    # ------------------------------------------------------------------
    # 12. Fiber-weave skew risk on long 0/90 deg UHS diff pairs (TI SPRAAR7J)
    # ------------------------------------------------------------------
    def test_fiber_weave_skew_risk(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "PCIE_TX0", "pos": "PCIE_TX0_P", "neg": "PCIE_TX0_N"}],
            "tracks": [
                {"id": "p1", "net": "PCIE_TX0_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 60, "ey": 0, "w": 0.12},
                {"id": "n1", "net": "PCIE_TX0_N", "layer": "Top", "sx": 0, "sy": -0.3, "ex": 60, "ey": -0.3, "w": 0.12},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("fiber_weave_skew_risk",)))
        self.assertEqual(r["summary"]["by_check"]["fiber_weave_skew_risk"]["WARN"], 1)
        self.assertGreaterEqual(r["findings"][0]["details"]["per_leg_ortho_mm"], 50.0)

    # ------------------------------------------------------------------
    # 13. Diff-pair coupling & via symmetry
    # ------------------------------------------------------------------
    def test_diff_pair_coupling_pass_tightly_coupled(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB3_TX", "pos": "USB3_TX_P", "neg": "USB3_TX_N"}],
            "pads": [
                {"id": "pp1", "net": "USB3_TX_P", "layer": "Top", "x": 0, "y": 0, "w": 0.3, "h": 0.3},
                {"id": "pn1", "net": "USB3_TX_N", "layer": "Top", "x": 0, "y": 0.35, "w": 0.3, "h": 0.3},
                {"id": "pp2", "net": "USB3_TX_P", "layer": "Top", "x": 15, "y": 0, "w": 0.3, "h": 0.3},
                {"id": "pn2", "net": "USB3_TX_N", "layer": "Top", "x": 15, "y": 0.35, "w": 0.3, "h": 0.3},
            ],
            "tracks": [
                {"id": "p1", "net": "USB3_TX_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 15, "ey": 0, "w": 0.15},
                {"id": "n1", "net": "USB3_TX_N", "layer": "Top", "sx": 0, "sy": 0.35, "ex": 15, "ey": 0.35, "w": 0.15},
            ],
            "vias": [
                {"id": "vp", "net": "USB3_TX_P", "x": 7.0, "y": 0.0, "d": 0.45, "hole": 0.25},
                {"id": "vn", "net": "USB3_TX_N", "x": 7.0, "y": 0.35, "d": 0.45, "hole": 0.25},
            ],
        }
        r = si.run_audit(
            board,
            si.SIConfig(enabled_checks=("diff_pair_uncoupled", "diff_pair_coupling_loose", "diff_pair_via_asymmetry")),
        )
        self.assertEqual(r["summary"]["totals"]["ERROR"], 0)
        self.assertEqual(r["summary"]["totals"]["WARN"], 0)

    def test_diff_pair_coupling_error_diverged_and_layer_mismatch(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB3_RX", "pos": "USB3_RX_P", "neg": "USB3_RX_N"}],
            "tracks": [
                {"id": "p1", "net": "USB3_RX_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 10, "ey": 0, "w": 0.15},
                {"id": "n1", "net": "USB3_RX_N", "layer": "Top", "sx": 0, "sy": 3.0, "ex": 10, "ey": 3.0, "w": 0.15},
            ],
        }
        r = si.run_audit(
            board,
            si.SIConfig(enabled_checks=("diff_pair_uncoupled", "diff_pair_coupling_loose")),
        )
        self.assertEqual(r["summary"]["by_check"]["diff_pair_uncoupled"]["ERROR"], 1)
        det = r["findings"][0]["details"]
        self.assertEqual(det["coupled_ratio"], 0.0)
        self.assertAlmostEqual(det["body_max_sep_mm"], 3.0, places=2)
        self.assertGreater(det["uncoupled_len_mm"], 9.0)

        # Same XY but different layer -> layer_mismatch_len_mm > 0 and ERROR
        board_lm = {
            "units": "mm",
            "diffPairs": [{"name": "USB3_LM", "pos": "USB3_LM_P", "neg": "USB3_LM_N"}],
            "tracks": [
                {"id": "p1", "net": "USB3_LM_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 10, "ey": 0, "w": 0.15},
                {"id": "n1", "net": "USB3_LM_N", "layer": "Bottom", "sx": 0, "sy": 0.35, "ex": 10, "ey": 0.35, "w": 0.15},
            ],
        }
        r_lm = si.run_audit(
            board_lm,
            si.SIConfig(enabled_checks=("diff_pair_uncoupled", "diff_pair_coupling_loose")),
        )
        self.assertEqual(r_lm["summary"]["by_check"]["diff_pair_uncoupled"]["ERROR"], 1)
        self.assertGreater(r_lm["findings"][0]["details"]["layer_mismatch_len_mm"], 9.0)

    def test_diff_pair_coupling_warn_loose(self):
        # Center-to-center sep = 0.95 mm (> 0.85 WARN, <= 1.50 ERROR), length 10 mm
        # Wait: coupled_ratio with default sep 0.75 would be 0.0 -> ERROR!
        # To test WARN specifically: coupled for 8.0 mm at 0.35 mm, slight bump to 1.0 mm for 2.0 mm.
        # coupled_ratio = 8/10 = 0.80 (< 0.85 WARN, >= 0.70), body_max_sep = 1.0 (> 0.85, <= 1.50), uncoupled_len = 2.0 (<= 4.0)
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB2_A", "pos": "USB2_A_P", "neg": "USB2_A_N"}],
            "tracks": [
                {"id": "p1", "net": "USB2_A_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 10, "ey": 0, "w": 0.15},
                {"id": "n1", "net": "USB2_A_N", "layer": "Top", "sx": 0, "sy": 0.35, "ex": 4, "ey": 0.35, "w": 0.15},
                {"id": "n2", "net": "USB2_A_N", "layer": "Top", "sx": 4, "sy": 1.0, "ex": 6, "ey": 1.0, "w": 0.15},
                {"id": "n3", "net": "USB2_A_N", "layer": "Top", "sx": 6, "sy": 0.35, "ex": 10, "ey": 0.35, "w": 0.15},
            ],
        }
        r = si.run_audit(
            board,
            si.SIConfig(enabled_checks=("diff_pair_uncoupled", "diff_pair_coupling_loose")),
        )
        self.assertEqual(r["summary"]["by_check"]["diff_pair_uncoupled"]["ERROR"], 0)
        self.assertEqual(r["summary"]["by_check"]["diff_pair_coupling_loose"]["WARN"], 1)

    def test_diff_pair_via_asymmetry_count_and_distance(self):
        # Unequal via count -> ERROR
        board_cnt = {
            "units": "mm",
            "diffPairs": [{"name": "DP_V1", "pos": "DP_V1_P", "neg": "DP_V1_N"}],
            "tracks": [
                {"id": "p1", "net": "DP_V1_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 10, "ey": 0, "w": 0.15},
                {"id": "n1", "net": "DP_V1_N", "layer": "Top", "sx": 0, "sy": 0.35, "ex": 10, "ey": 0.35, "w": 0.15},
            ],
            "vias": [
                {"id": "vp1", "net": "DP_V1_P", "x": 5.0, "y": 0.0, "d": 0.45, "hole": 0.25},
                {"id": "vp2", "net": "DP_V1_P", "x": 8.0, "y": 0.0, "d": 0.45, "hole": 0.25},
                {"id": "vn1", "net": "DP_V1_N", "x": 5.0, "y": 0.35, "d": 0.45, "hole": 0.25},
            ],
        }
        r_cnt = si.run_audit(board_cnt, si.SIConfig(enabled_checks=("diff_pair_via_asymmetry",)))
        self.assertEqual(r_cnt["summary"]["by_check"]["diff_pair_via_asymmetry"]["ERROR"], 1)

        # Equal via count, distance 1.5 mm (1.0..2.0) -> WARN
        board_warn = dict(board_cnt)
        board_warn["vias"] = [
            {"id": "vp1", "net": "DP_V1_P", "x": 5.0, "y": 0.0, "d": 0.45, "hole": 0.25},
            {"id": "vn1", "net": "DP_V1_N", "x": 6.5, "y": 0.0, "d": 0.45, "hole": 0.25},
        ]
        r_warn = si.run_audit(board_warn, si.SIConfig(enabled_checks=("diff_pair_via_asymmetry",)))
        self.assertEqual(r_warn["summary"]["by_check"]["diff_pair_via_asymmetry"]["WARN"], 1)
        self.assertEqual(r_warn["summary"]["by_check"]["diff_pair_via_asymmetry"]["ERROR"], 0)

        # Equal via count, distance 2.5 mm (> 2.0) -> ERROR
        board_err = dict(board_cnt)
        board_err["vias"] = [
            {"id": "vp1", "net": "DP_V1_P", "x": 5.0, "y": 0.0, "d": 0.45, "hole": 0.25},
            {"id": "vn1", "net": "DP_V1_N", "x": 7.5, "y": 0.0, "d": 0.45, "hole": 0.25},
        ]
        r_err = si.run_audit(board_err, si.SIConfig(enabled_checks=("diff_pair_via_asymmetry",)))
        self.assertEqual(r_err["summary"]["by_check"]["diff_pair_via_asymmetry"]["ERROR"], 1)

    def test_diff_pair_short_direct_connect_no_false_positive(self):
        # Length = 2.0 mm (< 3.0 mm threshold) even if separated -> PASS
        board = {
            "units": "mm",
            "diffPairs": [{"name": "SHORT_DP", "pos": "SHORT_P", "neg": "SHORT_N"}],
            "tracks": [
                {"id": "p1", "net": "SHORT_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 2.0, "ey": 0, "w": 0.15},
                {"id": "n1", "net": "SHORT_N", "layer": "Top", "sx": 0, "sy": 2.0, "ex": 2.0, "ey": 2.0, "w": 0.15},
            ],
        }
        r = si.run_audit(
            board,
            si.SIConfig(enabled_checks=("diff_pair_uncoupled", "diff_pair_coupling_loose", "diff_pair_via_asymmetry")),
        )
        self.assertEqual(r["summary"]["totals"]["ERROR"], 0)
        self.assertEqual(r["summary"]["totals"]["WARN"], 0)

    def test_diff_pair_accepts_short_p_n_keys(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB_SHORTKEY", "p": "USB_P", "n": "USB_N"}],
            "tracks": [
                {"id": "p1", "net": "USB_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 10, "ey": 0, "w": 0.15},
                {"id": "n1", "net": "USB_N", "layer": "Top", "sx": 0, "sy": 3.0, "ex": 10, "ey": 3.0, "w": 0.15},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("diff_pair_uncoupled",)))
        self.assertEqual(r["summary"]["by_check"]["diff_pair_uncoupled"]["ERROR"], 1)


if __name__ == "__main__":
    unittest.main()
