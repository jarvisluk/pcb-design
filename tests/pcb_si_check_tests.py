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

    def test_fiber_weave_skew_speed_tiers_and_exemptions(self):
        # 1) <5 Gbps skipped; 5-10 Gbps >=50mm WARN; >=10 Gbps >=25mm ERROR
        board = {
            "units": "mm",
            "diffPairs": [
                {"name": "USB2_D", "pos": "USB2_D_P", "neg": "USB2_D_N", "data_rate_gbps": 0.48},
                {"name": "CAN0", "pos": "CAN0_H", "neg": "CAN0_L"},
                {"name": "USB3_TX", "pos": "USB3_TX_P", "neg": "USB3_TX_N", "data_rate_gbps": 5.0},
                {"name": "USB3_SHORT", "pos": "USB3_SHORT_P", "neg": "USB3_SHORT_N", "data_rate_gbps": 5.0},
                {"name": "PCIE_GEN4_TX0", "pos": "PCIE_GEN4_TX0_P", "neg": "PCIE_GEN4_TX0_N"},
                {"name": "SERDES_16G", "pos": "SERDES_16G_P", "neg": "SERDES_16G_N", "data_rate_gbps": 16.0},
            ],
            "tracks": [
                # Low-speed USB2 (80mm) -> skipped
                {"id": "u2p", "net": "USB2_D_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 80, "ey": 0, "w": 0.2},
                {"id": "u2n", "net": "USB2_D_N", "layer": "Top", "sx": 0, "sy": -0.3, "ex": 80, "ey": -0.3, "w": 0.2},
                # Low-speed CAN by protocol name (80mm) -> skipped
                {"id": "c0p", "net": "CAN0_H", "layer": "Top", "sx": 0, "sy": 2, "ex": 80, "ey": 2, "w": 0.2},
                {"id": "c0n", "net": "CAN0_L", "layer": "Top", "sx": 0, "sy": 1.7, "ex": 80, "ey": 1.7, "w": 0.2},
                # Mid-speed 5 Gbps >= 50mm (60mm) -> WARN
                {"id": "u3p", "net": "USB3_TX_P", "layer": "Top", "sx": 0, "sy": 4, "ex": 60, "ey": 4, "w": 0.12},
                {"id": "u3n", "net": "USB3_TX_N", "layer": "Top", "sx": 0, "sy": 3.7, "ex": 60, "ey": 3.7, "w": 0.12},
                # Mid-speed 5 Gbps < 50mm (30mm) -> skipped
                {"id": "u3sp", "net": "USB3_SHORT_P", "layer": "Top", "sx": 0, "sy": 6, "ex": 30, "ey": 6, "w": 0.12},
                {"id": "u3sn", "net": "USB3_SHORT_N", "layer": "Top", "sx": 0, "sy": 5.7, "ex": 30, "ey": 5.7, "w": 0.12},
                # UHS >=10 Gbps by protocol name (PCIe Gen4, 30mm >= 25mm) -> ERROR
                {"id": "g4p", "net": "PCIE_GEN4_TX0_P", "layer": "Top", "sx": 0, "sy": 8, "ex": 30, "ey": 8, "w": 0.12},
                {"id": "g4n", "net": "PCIE_GEN4_TX0_N", "layer": "Top", "sx": 0, "sy": 7.7, "ex": 30, "ey": 7.7, "w": 0.12},
                # UHS 16 Gbps explicit data_rate_gbps (30mm >= 25mm) -> ERROR
                {"id": "s16p", "net": "SERDES_16G_P", "layer": "Top", "sx": 0, "sy": 10, "ex": 30, "ey": 10, "w": 0.12},
                {"id": "s16n", "net": "SERDES_16G_N", "layer": "Top", "sx": 0, "sy": 9.7, "ex": 30, "ey": 9.7, "w": 0.12},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("fiber_weave_skew_risk",)))
        by_net = {f["net"]: f for f in r["findings"]}
        self.assertEqual(
            set(by_net.keys()),
            {"USB3_TX_P,USB3_TX_N", "PCIE_GEN4_TX0_P,PCIE_GEN4_TX0_N", "SERDES_16G_P,SERDES_16G_N"},
        )
        self.assertEqual(by_net["USB3_TX_P,USB3_TX_N"]["severity"], "WARN")
        self.assertEqual(by_net["PCIE_GEN4_TX0_P,PCIE_GEN4_TX0_N"]["severity"], "ERROR")
        self.assertEqual(by_net["SERDES_16G_P,SERDES_16G_N"]["severity"], "ERROR")

        # 2) Spread glass style (1078) exempts WARN/ERROR and emits INFO when report_info=True
        board_spread = {
            **board,
            "stackup": [
                {"name": "Top", "type": "signal", "order": 1, "glass_style": "1078"},
                {"name": "In1.Cu", "type": "plane", "net": "GND", "order": 2},
            ],
        }
        r_sp = si.run_audit(board_spread, si.SIConfig(enabled_checks=("fiber_weave_skew_risk",)))
        self.assertEqual(r_sp["summary"]["by_check"]["fiber_weave_skew_risk"]["ERROR"], 0)
        self.assertEqual(r_sp["summary"]["by_check"]["fiber_weave_skew_risk"]["WARN"], 0)
        r_sp_info = si.run_audit(
            board_spread, si.SIConfig(enabled_checks=("fiber_weave_skew_risk",), report_info=True)
        )
        self.assertGreaterEqual(r_sp_info["summary"]["by_check"]["fiber_weave_skew_risk"]["INFO"], 1)

        # 3) Panel rotation >= 7 deg exempts WARN/ERROR and emits INFO when report_info=True
        board_rot = {
            **board,
            "panel_rotation_deg": 10.0,
        }
        r_rot = si.run_audit(board_rot, si.SIConfig(enabled_checks=("fiber_weave_skew_risk",)))
        self.assertEqual(r_rot["summary"]["by_check"]["fiber_weave_skew_risk"]["ERROR"], 0)
        self.assertEqual(r_rot["summary"]["by_check"]["fiber_weave_skew_risk"]["WARN"], 0)
        r_rot_info = si.run_audit(
            board_rot, si.SIConfig(enabled_checks=("fiber_weave_skew_risk",), report_info=True)
        )
        self.assertEqual(r_rot_info["summary"]["by_check"]["fiber_weave_skew_risk"]["INFO"], 1)

    # ------------------------------------------------------------------
    # 13. Regression tests for swarm-si fixes
    # ------------------------------------------------------------------
    def test_isolation_barrier_wide_pad_boundary_intrusion(self):
        board = {
            "units": "mm",
            "isolation_barriers": [
                {"id": "ISO_U1", "bbox": [10.0, 0.0, 18.0, 20.0], "owner_refs": ["U_ISO1"]},
            ],
            "pads": [
                # Center at x=8.5 is outside [10, 18], but width=4.0 extends to x=10.5 (intrudes!)
                {"id": "P_WIDE", "net": "PRI_HV", "layer": "Top", "x": 8.5, "y": 10.0, "w": 4.0, "h": 1.0, "comp": "R1"},
                # Center at x=7.0, width=2.0 ends at x=8.0 (safe!)
                {"id": "P_SAFE", "net": "PRI_OK", "layer": "Top", "x": 7.0, "y": 5.0, "w": 2.0, "h": 1.0, "comp": "R2"},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("isolation_barrier_and_hv_clearance",)))
        pad_findings = [f for f in r["findings"] if f["details"].get("subcheck") == "isolation_barrier_pad"]
        self.assertEqual(len(pad_findings), 1)
        self.assertEqual(pad_findings[0]["details"]["pad_id"], "P_WIDE")

    def test_hv_clearance_all_primitives(self):
        cases = [
            # pad-to-track
            {
                "pads": [{"id": "p1", "net": "HV_A", "layer": "Top", "x": 0.0, "y": 0.0, "w": 1.0, "h": 1.0}],
                "tracks": [{"id": "t1", "net": "HV_B", "layer": "Top", "sx": 0.0, "sy": 1.5, "ex": 5.0, "ey": 1.5, "w": 0.2}],
            },
            # pad-to-pad
            {
                "pads": [
                    {"id": "p1", "net": "HV_A", "layer": "Top", "x": 0.0, "y": 0.0, "w": 1.0, "h": 1.0},
                    {"id": "p2", "net": "HV_B", "layer": "Top", "x": 2.0, "y": 0.0, "w": 1.0, "h": 1.0},
                ],
            },
            # via-to-track
            {
                "vias": [{"id": "v1", "net": "HV_A", "x": 2.0, "y": 0.0, "d": 0.6, "hole": 0.3}],
                "tracks": [{"id": "t1", "net": "HV_B", "layer": "Top", "sx": 0.0, "sy": 1.2, "ex": 5.0, "ey": 1.2, "w": 0.2}],
            },
            # via-to-pad
            {
                "vias": [{"id": "v1", "net": "HV_A", "x": 1.5, "y": 0.0, "d": 0.6, "hole": 0.3}],
                "pads": [{"id": "p1", "net": "HV_B", "layer": "Top", "x": 0.0, "y": 0.0, "w": 1.0, "h": 1.0}],
            },
            # via-to-via
            {
                "vias": [
                    {"id": "v1", "net": "HV_A", "x": 0.0, "y": 0.0, "d": 0.6, "hole": 0.3},
                    {"id": "v2", "net": "HV_B", "x": 1.5, "y": 0.0, "d": 0.6, "hole": 0.3},
                ],
            },
            # pour-to-track
            {
                "pours": [{"id": "pr1", "net": "HV_A", "layer": "Top", "bbox": [0.0, 0.0, 10.0, 10.0]}],
                "tracks": [{"id": "t1", "net": "HV_B", "layer": "Top", "sx": 10.8, "sy": 2.0, "ex": 10.8, "ey": 8.0, "w": 0.2}],
            },
        ]
        for idx, extra in enumerate(cases):
            board = {
                "units": "mm",
                "hv_rules": [{"net_a": "HV_A", "net_b": "HV_B", "min_clearance_mm": 2.5}],
                **extra,
            }
            r = si.run_audit(board, si.SIConfig(enabled_checks=("isolation_barrier_and_hv_clearance",)))
            hv_findings = [f for f in r["findings"] if f["details"].get("subcheck") == "hv_clearance"]
            self.assertGreaterEqual(len(hv_findings), 1, f"HV case {idx} failed to detect violation")

    def test_two_layer_l2_maps_to_b_cu(self):
        from _si.models import canonical_layer_name
        from _si.parsing import parse_board

        self.assertEqual(canonical_layer_name("L2", total_layers=2), "B.Cu")
        self.assertEqual(canonical_layer_name("layer2", total_layers=2), "B.Cu")
        self.assertEqual(canonical_layer_name("L2", total_layers=4), "In1.Cu")
        self.assertEqual(canonical_layer_name("L2"), "In1.Cu")

        b2 = parse_board(
            {
                "units": "mm",
                "stackup": [
                    {"name": "L1", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 1.5},
                    {"name": "L2", "type": "plane", "net": "GND", "z_mm": 1.5, "dielectric_below_mm": 0.0},
                ],
                "tracks": [{"id": "t1", "net": "SIG", "layer": "L2", "sx": 0, "sy": 0, "ex": 5, "ey": 0, "w": 0.2}],
            }
        )
        self.assertEqual(b2.stackup[1].name, "B.Cu")
        self.assertEqual(b2.tracks[0].layer, "B.Cu")

        b4 = parse_board(
            {
                "units": "mm",
                "stackup": [
                    {"name": "L1", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18},
                    {"name": "L2", "type": "plane", "net": "GND", "z_mm": 0.18, "dielectric_below_mm": 1.2},
                    {"name": "L3", "type": "plane", "net": "+3V3", "z_mm": 1.38, "dielectric_below_mm": 0.18},
                    {"name": "L4", "type": "signal", "z_mm": 1.56, "dielectric_below_mm": 0.0},
                ],
                "tracks": [{"id": "t1", "net": "SIG", "layer": "L2", "sx": 0, "sy": 0, "ex": 5, "ey": 0, "w": 0.2}],
            }
        )
        self.assertEqual(b4.stackup[1].name, "In1.Cu")
        self.assertEqual(b4.tracks[0].layer, "In1.Cu")

    def test_diff_pairs_aliases_and_unit_detection(self):
        from _si.parsing import parse_board

        b = parse_board(
            {
                "units": "mils",
                "components": [{"ref": "U1", "x": 1000, "y": 500, "layer": "Top"}],
                "diffPairs": [
                    {"name": "DP1", "positiveNet": "P1", "negativeNet": "N1"},
                    {"name": "DP2", "posNet": "P2", "negNet": "N2"},
                    {"name": "DP3", "p": "P3", "n": "N3"},
                ],
            }
        )
        self.assertEqual(b.units_input, "mil")
        self.assertAlmostEqual(b.components[0].x, 25.4, places=3)
        pairs = {(dp.name, dp.pos_net, dp.neg_net) for dp in b.diff_pairs}
        self.assertEqual(pairs, {("DP1", "P1", "N1"), ("DP2", "P2", "N2"), ("DP3", "P3", "N3")})

        # Auto-detect mil from component coordinates > 1000
        b_auto = parse_board({"components": [{"ref": "U1", "x": 2000, "y": 0, "layer": "Top"}]})
        self.assertEqual(b_auto.units_input, "auto->mil")

    def test_antipad_slot_crossing_picks_closest_pour_layer(self):
        board = {
            "units": "mm",
            "stackup": [
                {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18},
                {"name": "In1.Cu", "type": "plane", "net": "GND", "z_mm": 0.18, "dielectric_below_mm": 0.20},
                {"name": "Mid", "type": "signal", "z_mm": 0.38, "dielectric_below_mm": 0.20},
                {"name": "In2.Cu", "type": "plane", "net": "GND", "z_mm": 0.58, "dielectric_below_mm": 0.18},
                {"name": "Bottom", "type": "signal", "z_mm": 0.76, "dielectric_below_mm": 0.0},
            ],
            # Only In2.Cu has a pour (In1.Cu has no pour)
            "pours": [{"id": "p_in2", "net": "GND", "layer": "In2.Cu", "bbox": [0, 0, 30, 30]}],
            "vias": [
                {"id": "v1", "net": "SIG_A", "x": 10.0, "y": 8.0, "d": 0.5, "hole": 0.3, "antipad_mm": 1.0, "start_layer": "Mid", "end_layer": "Bottom"},
                {"id": "v2", "net": "SIG_B", "x": 10.0, "y": 8.9, "d": 0.5, "hole": 0.3, "antipad_mm": 1.0, "start_layer": "Mid", "end_layer": "Bottom"},
                {"id": "v3", "net": "SIG_C", "x": 10.0, "y": 9.8, "d": 0.5, "hole": 0.3, "antipad_mm": 1.0, "start_layer": "Mid", "end_layer": "Bottom"},
                {"id": "v4", "net": "SIG_D", "x": 10.0, "y": 10.7, "d": 0.5, "hole": 0.3, "antipad_mm": 1.0, "start_layer": "Mid", "end_layer": "Bottom"},
            ],
            "tracks": [
                {"id": "t_mid", "net": "USB_DP", "layer": "Mid", "sx": 5.0, "sy": 9.35, "ex": 15.0, "ey": 9.35, "w": 0.2},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("antipad_slot_crossing",)))
        self.assertEqual(r["summary"]["by_check"]["antipad_slot_crossing"]["ERROR"], 1)
        self.assertEqual(r["findings"][0]["details"]["ref_layer"], "In2.Cu")

    def test_via_stub_length_single_layer_via(self):
        board = {
            "units": "mm",
            "stackup": _std_4l_stackup(),  # Top=0.0, Bottom=1.56
            "tracks": [
                {"id": "t1", "net": "USB_DP", "layer": "Top", "sx": 0, "sy": 0, "ex": 5, "ey": 0, "w": 0.15},
            ],
            "vias": [
                # Connected ONLY on Top -> entire 1.56 mm barrel is a stub
                {"id": "v_single", "net": "USB_DP", "x": 5.0, "y": 0.0, "d": 0.45, "hole": 0.25, "layer_span": "through"},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("via_stub_length",)))
        self.assertEqual(r["summary"]["by_check"]["via_stub_length"]["ERROR"], 1)
        det = r["findings"][0]["details"]
        self.assertTrue(det["single_layer_via"])
        self.assertAlmostEqual(det["stub_len_mm"], 1.56, places=2)

    def test_inter_net_crosstalk_merges_chained_short_segments(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB", "pos": "USB_DP", "neg": "USB_DM"}],
            "tracks": [
                # Two chained 2.5 mm segments (= 5.0 mm total >= 3.0 mm threshold)
                {"id": "p1", "net": "USB_DP", "layer": "Top", "sx": 0.0, "sy": 0.0, "ex": 2.5, "ey": 0.0, "w": 0.15},
                {"id": "p2", "net": "USB_DP", "layer": "Top", "sx": 2.5, "sy": 0.0, "ex": 5.0, "ey": 0.0, "w": 0.15},
                {"id": "c1", "net": "SYS_CLK", "layer": "Top", "sx": 0.0, "sy": 0.6, "ex": 2.5, "ey": 0.6, "w": 0.15},
                {"id": "c2", "net": "SYS_CLK", "layer": "Top", "sx": 2.5, "sy": 0.6, "ex": 5.0, "ey": 0.6, "w": 0.15},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("inter_net_crosstalk_spacing",)))
        self.assertEqual(r["summary"]["by_check"]["inter_net_crosstalk_spacing"]["ERROR"], 1)
        self.assertGreaterEqual(r["findings"][0]["details"]["parallel_len_mm"], 4.9)

    def test_diff_pair_local_skew_monotonic_ordering(self):
        from _si.checks_crosstalk_skew import _project_point_to_polyline_cumlen

        # U-turn polyline: goes right (0->10), up (0->0.2), back left (10->0)
        verts = [(0.0, 0.0), (10.0, 0.0), (10.0, 0.2), (0.0, 0.2)]
        cum = [0.0, 10.0, 10.2, 20.2]
        # Global projection near (5, 0.05) picks s=5.0, but with min_s=12.0 it must stay >= 12.0
        s_global = _project_point_to_polyline_cumlen(5.0, 0.05, verts, cum)
        s_mono = _project_point_to_polyline_cumlen(5.0, 0.05, verts, cum, min_s=12.0)
        self.assertLess(s_global, 10.0)
        self.assertGreaterEqual(s_mono, 12.0)

    def test_esd_tvs_multi_segment_stub_and_detour(self):
        board = {
            "units": "mm",
            "components": [
                {"ref": "J1", "type": "connector"},
                {"ref": "D1", "type": "tvs"},
            ],
            "pads": [
                # Net USB_DP: multi-segment L-shaped T-stub (1.5 + 1.5 = 3.0 mm > 2.0 mm WARN)
                {"id": "pc1", "net": "USB_DP", "layer": "Top", "x": 0.0, "y": 0.0, "w": 0.5, "h": 0.5, "comp": "J1"},
                {"id": "pt1", "net": "USB_DP", "layer": "Top", "x": 7.5, "y": 1.5, "w": 0.5, "h": 0.5, "comp": "D1"},
                # Net USB_DM: large routed detour between connector and TVS (direct=4 mm, routed=12 mm)
                {"id": "pc2", "net": "USB_DM", "layer": "Top", "x": 0.0, "y": 5.0, "w": 0.5, "h": 0.5, "comp": "J1"},
                {"id": "pt2", "net": "USB_DM", "layer": "Top", "x": 4.0, "y": 5.0, "w": 0.5, "h": 0.5, "comp": "D1"},
            ],
            "tracks": [
                # USB_DP main line passes at y=0, tee at x=6, two-segment stub: (6,0)->(6,1.5)->(7.5,1.5)
                {"id": "m1", "net": "USB_DP", "layer": "Top", "sx": 0.0, "sy": 0.0, "ex": 12.0, "ey": 0.0, "w": 0.2},
                {"id": "s1", "net": "USB_DP", "layer": "Top", "sx": 6.0, "sy": 0.0, "ex": 6.0, "ey": 1.5, "w": 0.2},
                {"id": "s2", "net": "USB_DP", "layer": "Top", "sx": 6.0, "sy": 1.5, "ex": 7.5, "ey": 1.5, "w": 0.2},
                # USB_DM detour: (0,5)->(0,9)->(4,9)->(4,5) = 12 mm vs 4 mm direct
                {"id": "d1", "net": "USB_DM", "layer": "Top", "sx": 0.0, "sy": 5.0, "ex": 0.0, "ey": 9.0, "w": 0.2},
                {"id": "d2", "net": "USB_DM", "layer": "Top", "sx": 0.0, "sy": 9.0, "ex": 4.0, "ey": 9.0, "w": 0.2},
                {"id": "d3", "net": "USB_DM", "layer": "Top", "sx": 4.0, "sy": 9.0, "ex": 4.0, "ey": 5.0, "w": 0.2},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("esd_tvs_path_via_and_stub",)))
        subchecks = {f["details"]["subcheck"] for f in r["findings"]}
        self.assertIn("tvs_stub_too_long", subchecks)
        self.assertIn("tvs_path_detour", subchecks)
        stub_f = next(
            f for f in r["findings"]
            if f["details"]["subcheck"] == "tvs_stub_too_long" and f["net"] == "USB_DP"
        )
        self.assertAlmostEqual(stub_f["details"]["stub_length_mm"], 3.0, places=2)
        self.assertEqual(stub_f["details"]["stub_segments"], 2)

    def test_fiber_weave_per_layer_override_beats_board_glass_style(self):
        board = {
            "units": "mm",
            "glass_style": "1078",  # board-level spread glass
            "stackup": [
                {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18, "glass_style": "1080"},  # explicit non-spread override
                {"name": "In1.Cu", "type": "plane", "net": "GND", "z_mm": 0.18, "dielectric_below_mm": 1.2},
            ],
            "diffPairs": [{"name": "PCIE_TX0", "pos": "PCIE_TX0_P", "neg": "PCIE_TX0_N"}],
            "tracks": [
                {"id": "p1", "net": "PCIE_TX0_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 60, "ey": 0, "w": 0.12},
                {"id": "n1", "net": "PCIE_TX0_N", "layer": "Top", "sx": 0, "sy": -0.3, "ex": 60, "ey": -0.3, "w": 0.12},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("fiber_weave_skew_risk",)))
        self.assertEqual(r["summary"]["by_check"]["fiber_weave_skew_risk"]["WARN"], 1)

    def test_board1_to_p2_preserves_stackup_thickness_and_diffpair_meta(self):
        raw = {
            "units": "mm",
            "stackup": [
                {"name": "Top", "type": "signal", "thickness_mm": 0.035, "dielectric_below_mm": 0.18},
                {"name": "In1.Cu", "type": "plane", "net": "GND", "thickness_mm": 0.017, "dielectric_below_mm": 1.2},
            ],
            "diffPairs": [
                {
                    "name": "PCIE0",
                    "pos": "PCIE0_P",
                    "neg": "PCIE0_N",
                    "width_mm": 0.12,
                    "spacing_mm": 0.15,
                    "interface": "PCIe",
                    "data_rate_gbps": 8.0,
                    "bus_group": "PCIE_X4",
                }
            ],
            "vias": [
                {"id": "v1", "net": "PCIE0_P", "x": 1, "y": 1, "d": 0.45, "hole": 0.2, "has_nfp": True, "via_fill": "conductive_epoxy", "backdrill_depth_mm": 0.8},
                {"id": "v2", "net": "PCIE0_N", "x": 2, "y": 1, "d": 0.45, "hole": 0.2, "antipad_mm": 0.65},
            ],
            "components": [
                {"ref": "L1", "x": 10, "y": 10, "layer": "Top", "package": "0402", "shielded": False, "keepout_layers": ["In1.Cu"]},
            ],
        }
        b1 = si.parse_board(raw)
        self.assertFalse(b1.vias[0].antipad_explicit)
        self.assertTrue(b1.vias[0].has_nfp)
        self.assertEqual(b1.vias[0].via_fill, "conductive_epoxy")
        self.assertAlmostEqual(b1.vias[0].backdrill_depth_mm, 0.8)
        self.assertTrue(b1.vias[1].antipad_explicit)
        self.assertAlmostEqual(b1.vias[1].antipad_mm, 0.65)
        self.assertEqual(b1.components[0].package, "0402")
        self.assertIs(b1.components[0].shielded, False)
        self.assertEqual(b1.components[0].keepout_layers, ("In1.Cu",))

        from _si.parsing import _board1_to_p2
        b2 = _board1_to_p2(b1)
        self.assertAlmostEqual(b2.stackup[0].thickness_mm, 0.035)
        self.assertAlmostEqual(b2.stackup[1].thickness_mm, 0.017)
        self.assertAlmostEqual(b2.diff_pairs[0].width_mm, 0.12)
        self.assertAlmostEqual(b2.diff_pairs[0].spacing_mm, 0.15)
        self.assertEqual(b2.diff_pairs[0].interface, "PCIe")
        self.assertAlmostEqual(b2.diff_pairs[0].data_rate_gbps, 8.0)
        self.assertEqual(b2.diff_pairs[0].bus_group, "PCIE_X4")

    def test_ac_coupling_cap_pad_void_and_placement(self):
        board = {
            "units": "mm",
            "stackup": [
                {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18},
                {"name": "In1.Cu", "type": "plane", "net": "GND", "z_mm": 0.18, "dielectric_below_mm": 1.0},
                {"name": "In2.Cu", "type": "plane", "net": "VCC", "z_mm": 1.18, "dielectric_below_mm": 0.18},
                {"name": "Bottom", "type": "signal", "z_mm": 1.36},
            ],
            "pours": [
                {
                    "id": "gnd1",
                    "net": "GND",
                    "layer": "In1.Cu",
                    "bbox": [0, 0, 50, 50],
                    "voids": [{"bbox": [40, 40, 42, 42]}],
                }
            ],
            "diffPairs": [
                {"name": "USB3_TX", "pos": "USB3_TX_P", "neg": "USB3_TX_N", "data_rate_gbps": 5.0},
                {"name": "USB2_D", "pos": "USB2_DP", "neg": "USB2_DN", "data_rate_gbps": 0.48},
            ],
            "components": [
                {"ref": "C1", "type": "cap", "package": "0805", "x": 10.0, "y": 10.0, "layer": "Top", "nets": ["USB3_TX_P", "USB3_TX_P_C"]},
                {"ref": "C2", "type": "cap", "package": "0603", "x": 13.0, "y": 11.0, "layer": "Top", "nets": ["USB3_TX_N", "USB3_TX_N_C"]},
                # Exempt shunt cap to GND
                {"ref": "C3", "type": "cap", "package": "0805", "x": 20.0, "y": 10.0, "layer": "Top", "nets": ["USB3_TX_P", "GND"]},
                # Exempt < 5 Gbps cap
                {"ref": "C4", "type": "cap", "package": "0805", "x": 25.0, "y": 10.0, "layer": "Top", "nets": ["USB2_DP", "USB2_DP_C"]},
            ],
            "tracks": [
                {"id": "t1", "net": "USB3_TX_P", "layer": "Top", "sx": 0, "sy": 10, "ex": 20, "ey": 10, "w": 0.12},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("ac_coupling_cap_pad_void_and_placement",)))
        findings = r["findings"]
        kinds = {f["details"]["kind"] for f in findings}
        self.assertIn("oversized_package", kinds)
        self.assertIn("suboptimal_package", kinds)
        self.assertIn("asymmetric_ac_cap_placement", kinds)
        self.assertIn("unvoided_ac_cap_pad", kinds)
        # Shunt C3 and < 5G C4 must be exempt
        refs = {f["details"].get("comp_ref") for f in findings}
        self.assertNotIn("C3", refs)
        self.assertNotIn("C4", refs)

    def test_diff_pair_via_antipad_and_nfp(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "PCIE0", "pos": "PCIE0_P", "neg": "PCIE0_N", "data_rate_gbps": 8.0}],
            "vias": [
                # Explicit undersized antipad -> WARN
                {"id": "v1", "net": "PCIE0_P", "x": 5, "y": 5, "d": 0.4, "hole": 0.2, "antipad_mm": 0.65},
                # Synthetic default (no antipad_mm) -> MUST NOT fail
                {"id": "v2", "net": "PCIE0_N", "x": 6, "y": 5, "d": 0.4, "hole": 0.2},
                # Explicit NFP -> WARN
                {"id": "v3", "net": "PCIE0_P", "x": 7, "y": 5, "d": 0.4, "hole": 0.2, "antipad_mm": 0.9, "has_nfp": True},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("diff_pair_via_antipad_and_nfp",)))
        self.assertEqual(len(r["findings"]), 2)
        kinds = {f["details"]["kind"] for f in r["findings"]}
        self.assertEqual(kinds, {"undersized_antipad", "non_functional_pad"})

    def test_plane_edge_90mil_and_twenty_h_layer_guard(self):
        board_4l = {
            "units": "mm",
            "stackup": [
                {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18},
                {"name": "In1.Cu", "type": "plane", "net": "GND", "z_mm": 0.18, "dielectric_below_mm": 1.0},
                {"name": "In2.Cu", "type": "plane", "net": "VCC", "z_mm": 1.18, "dielectric_below_mm": 0.18},
                {"name": "Bottom", "type": "signal", "z_mm": 1.36},
            ],
            "pours": [
                {"id": "gnd1", "net": "GND", "layer": "In1.Cu", "bbox": [0, 0, 50, 50]},
                {"id": "pwr1", "net": "VCC", "layer": "In2.Cu", "bbox": [0, 0, 50, 50]},
            ],
            "diffPairs": [{"name": "PCIE_TX", "pos": "PCIE_TX_P", "neg": "PCIE_TX_N", "data_rate_gbps": 8.0}],
            "tracks": [
                # 1.5 mm from plane edge: passes 3H (0.54 mm) but violates 90 mil (2.286 mm)
                {"id": "t1", "net": "PCIE_TX_P", "layer": "Top", "sx": 10.0, "sy": 1.5, "ex": 20.0, "ey": 1.5, "w": 0.12},
            ],
        }
        r = si.run_audit(board_4l, si.SIConfig(enabled_checks=("plane_edge_clearance",), report_info=True))
        kinds = {f["details"]["kind"] for f in r["findings"]}
        self.assertIn("reference_plane_edge_90mil", kinds)
        self.assertIn("twenty_h_rule_skipped_low_layer_count", kinds)
        self.assertNotIn("twenty_h_rule", kinds)

    def test_ddr4_reference_plane_net_check(self):
        board = {
            "units": "mm",
            "stackup": [
                {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18},
                {"name": "In1.Cu", "type": "plane", "net": "VPP", "z_mm": 0.18, "dielectric_below_mm": 1.0},
            ],
            "pours": [
                {"id": "p1", "net": "VPP", "layer": "In1.Cu", "bbox": [0, 0, 50, 50]},
            ],
            "tracks": [
                {"id": "dq1", "net": "DDR4_DQ0", "layer": "Top", "sx": 5, "sy": 5, "ex": 20, "ey": 5, "w": 0.1},
                {"id": "ca1", "net": "DDR4_CA0", "layer": "Top", "sx": 5, "sy": 10, "ex": 20, "ey": 10, "w": 0.1},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("ddr4_reference_plane_net_check",)))
        self.assertEqual(len(r["findings"]), 2)
        self.assertTrue(all(f["severity"] == "ERROR" for f in r["findings"]))

    def test_dcdc_inductor_copper_keepout_and_hot_loop(self):
        board = {
            "units": "mm",
            "stackup": [
                {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18},
                {"name": "In1.Cu", "type": "plane", "net": "GND", "z_mm": 0.18, "dielectric_below_mm": 1.0},
                {"name": "In2.Cu", "type": "plane", "net": "VCC", "z_mm": 1.18, "dielectric_below_mm": 0.18},
                {"name": "Bottom", "type": "signal", "z_mm": 1.36},
            ],
            "pours": [
                # Voided under C1 so CIN misses L2 GND plane, solid under L1
                {"id": "gnd1", "net": "GND", "layer": "In1.Cu", "bbox": [0, 0, 50, 50], "voids": [{"bbox": [24, 24, 28, 28]}]},
            ],
            "components": [
                {"ref": "L1", "type": "inductor", "x": 10, "y": 10, "layer": "Top", "shielded": False, "keepout_layers": ["In1.Cu"], "nets": ["SW1", "VOUT"]},
                {"ref": "L2", "type": "inductor", "x": 40, "y": 40, "layer": "Top", "shielded": True, "nets": ["SW2", "VOUT2"]},
                {"ref": "U1", "type": "ic", "x": 24, "y": 24, "layer": "Top", "nets": ["SW1", "VIN", "GND"]},
                {"ref": "C1", "type": "cap", "x": 26, "y": 26, "layer": "Top", "nets": ["VIN", "GND"]},
            ],
            "pads": [
                {"id": "c1g", "comp": "C1", "net": "GND", "layer": "Top", "x": 26, "y": 26, "w": 0.6, "h": 0.6},
            ],
            "vias": [
                {"id": "vg1", "net": "GND", "x": 26.5, "y": 26, "d": 0.4, "hole": 0.2},  # only 1 GND via (< 2)
            ],
            "tracks": [
                {"id": "fb1", "net": "VFB", "layer": "In1.Cu", "sx": 8, "sy": 10, "ex": 12, "ey": 10, "w": 0.15},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("dcdc_inductor_copper_keepout", "dcdc_hot_loop_l2_gnd_and_cin_vias")))
        ind_f = [f for f in r["findings"] if f["check"] == "dcdc_inductor_copper_keepout"]
        hot_f = [f for f in r["findings"] if f["check"] == "dcdc_hot_loop_l2_gnd_and_cin_vias"]
        self.assertTrue(len(ind_f) >= 2)
        self.assertTrue(all(f["details"]["inductor_ref"] == "L1" for f in ind_f))  # L2 shielded exempt
        self.assertEqual(len(hot_f), 2)

    def test_inter_layer_broadside_crosstalk(self):
        board = {
            "units": "mm",
            "stackup": [
                {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18},
                {"name": "In1.Cu", "type": "signal", "z_mm": 0.18, "dielectric_below_mm": 1.0},
                {"name": "In2.Cu", "type": "plane", "net": "GND", "z_mm": 1.18, "dielectric_below_mm": 0.18},
                {"name": "Bottom", "type": "signal", "z_mm": 1.36},
            ],
            "tracks": [
                {"id": "a1", "net": "CLK_100M", "layer": "Top", "sx": 0, "sy": 10, "ex": 20, "ey": 10, "w": 0.15},
                {"id": "b1", "net": "USB_DP", "layer": "In1.Cu", "sx": 0, "sy": 10.1, "ex": 20, "ey": 10.1, "w": 0.15},
                # Orthogonal crossing -> exempt
                {"id": "c1", "net": "ETH_TX0", "layer": "In1.Cu", "sx": 10, "sy": 0, "ex": 10, "ey": 20, "w": 0.15},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("inter_layer_broadside_crosstalk",)))
        self.assertEqual(len(r["findings"]), 1)
        self.assertEqual(r["findings"][0]["severity"], "WARN")

    def test_diff_pair_breakout_meander_and_inter_pair_skew(self):
        board = {
            "units": "mm",
            "diffPairs": [
                {"name": "PCIE_L0", "pos": "P0_P", "neg": "P0_N", "width_mm": 0.12, "spacing_mm": 0.15, "interface": "PCIe", "data_rate_gbps": 8.0, "bus_group": "PCIE_BUS"},
                {"name": "PCIE_L1", "pos": "P1_P", "neg": "P1_N", "width_mm": 0.12, "spacing_mm": 0.15, "interface": "PCIe", "data_rate_gbps": 8.0, "bus_group": "PCIE_BUS"},
            ],
            "tracks": [
                # P0: long uncoupled breakout (10 mm) at start, then coupled
                {"id": "p0a", "net": "P0_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 10, "ey": 0, "w": 0.12},
                {"id": "p0b", "net": "P0_P", "layer": "Top", "sx": 10, "sy": 0, "ex": 30, "ey": 0, "w": 0.12},
                {"id": "n0a", "net": "P0_N", "layer": "Top", "sx": 0, "sy": 2, "ex": 10, "ey": 2, "w": 0.12},
                {"id": "n0b", "net": "P0_N", "layer": "Top", "sx": 10, "sy": 0.27, "ex": 30, "ey": 0.27, "w": 0.12},
                # Tight meander on P1_P (3 non-adjacent parallel segments with gap 0.28 mm < 5W=0.6 mm)
                {"id": "m1", "net": "P1_P", "layer": "Top", "sx": 0, "sy": 10, "ex": 2, "ey": 10, "w": 0.12},
                {"id": "m2", "net": "P1_P", "layer": "Top", "sx": 2, "sy": 10, "ex": 2, "ey": 10.4, "w": 0.12},
                {"id": "m3", "net": "P1_P", "layer": "Top", "sx": 0, "sy": 10.4, "ex": 2, "ey": 10.4, "w": 0.12},
                {"id": "n1", "net": "P1_N", "layer": "Top", "sx": 0, "sy": 11, "ex": 5, "ey": 11, "w": 0.12},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("diff_pair_breakout_and_meander_5w", "diff_pair_inter_pair_skew")))
        bm_f = [f for f in r["findings"] if f["check"] == "diff_pair_breakout_and_meander_5w"]
        sk_f = [f for f in r["findings"] if f["check"] == "diff_pair_inter_pair_skew"]
        subchecks = {f["details"]["subcheck"] for f in bm_f}
        self.assertIn("uncoupled_breakout", subchecks)
        self.assertIn("meander_self_spacing", subchecks)
        self.assertEqual(len(sk_f), 1)
        self.assertEqual(sk_f[0]["details"]["bus_group"], "PCIE_BUS")

    def test_via_stub_backdrill_and_nyquist(self):
        board = {
            "units": "mm",
            "stackup": [
                {"name": "Top", "type": "signal", "z_mm": 0.0, "er": 4.0},
                {"name": "In1.Cu", "type": "signal", "z_mm": 0.2, "er": 4.0},
                {"name": "In2.Cu", "type": "plane", "net": "GND", "z_mm": 1.4, "er": 4.0},
                {"name": "Bottom", "type": "signal", "z_mm": 1.6, "er": 4.0},
            ],
            "diffPairs": [{"name": "PCIE_G4", "pos": "PCIE4_P", "neg": "PCIE4_N", "data_rate_gbps": 16.0}],
            "tracks": [
                {"id": "t1", "net": "PCIE4_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 5, "ey": 0, "w": 0.12},
                {"id": "t2", "net": "PCIE4_P", "layer": "In1.Cu", "sx": 5, "sy": 0, "ex": 10, "ey": 0, "w": 0.12},
                {"id": "t3", "net": "PCIE4_N", "layer": "Top", "sx": 0, "sy": 1, "ex": 5, "ey": 1, "w": 0.12},
                {"id": "t4", "net": "PCIE4_N", "layer": "In1.Cu", "sx": 5, "sy": 1, "ex": 10, "ey": 1, "w": 0.12},
            ],
            "vias": [
                # 1.4 mm stub backdrilled by 1.2 mm -> 0.2 mm remaining (PASS)
                {"id": "v1", "net": "PCIE4_P", "x": 5, "y": 0, "d": 0.45, "hole": 0.2, "backdrill_depth_mm": 1.2},
                # 1.4 mm stub without backdrill -> ERROR with Nyquist comparison
                {"id": "v2", "net": "PCIE4_N", "x": 5, "y": 1, "d": 0.45, "hole": 0.2},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("via_stub_length",)))
        self.assertEqual(len(r["findings"]), 1)
        f = r["findings"][0]
        self.assertEqual(f["net"], "PCIE4_N")
        self.assertEqual(f["severity"], "ERROR")
        self.assertIn("nyquist_ghz", f["details"])

    def test_esd_tvs_gnd_vias_epoxy_parallel_and_kelvin_inductor(self):
        board = {
            "units": "mm",
            "stackup": [
                {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18},
                {"name": "In1.Cu", "type": "plane", "net": "GND", "z_mm": 0.18},
            ],
            "components": [
                {"ref": "J1", "type": "connector", "x": 0, "y": 0, "layer": "Top"},
                {"ref": "TVS1", "type": "tvs", "x": 4, "y": 0, "layer": "Top"},
                {"ref": "L1", "type": "inductor", "x": 20, "y": 20, "layer": "Top"},
            ],
            "pads": [
                {"id": "j1p", "comp": "J1", "net": "USB_DP", "layer": "Top", "x": 0, "y": 0, "w": 0.5, "h": 0.5},
                {"id": "t1p", "comp": "TVS1", "net": "USB_DP", "layer": "Top", "x": 4, "y": 0, "w": 0.5, "h": 0.5},
                {"id": "t1g", "comp": "TVS1", "net": "GND", "layer": "Top", "x": 4, "y": 1, "w": 0.5, "h": 0.5},
            ],
            "vias": [
                # Only 1 GND via near TVS1 GND pad and it uses conductive_epoxy
                {"id": "vg1", "net": "GND", "x": 4.5, "y": 1, "d": 0.4, "hole": 0.2, "via_fill": "conductive_epoxy"},
            ],
            "tracks": [
                {"id": "u1", "net": "USB_DP", "layer": "Top", "sx": 0, "sy": 0, "ex": 4, "ey": 0, "w": 0.2},
                {"id": "s1", "net": "GPIO_SENS", "layer": "Top", "sx": 0, "sy": 0.4, "ex": 4, "ey": 0.4, "w": 0.2},
                {"id": "fb1", "net": "VFB", "layer": "Top", "sx": 18, "sy": 20, "ex": 22, "ey": 20, "w": 0.15},
            ],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("esd_tvs_path_via_and_stub", "kelvin_sense_noise_crossing")))
        esd_subs = {f["details"]["subcheck"] for f in r["findings"] if f["check"] == "esd_tvs_path_via_and_stub"}
        self.assertIn("tvs_gnd_via_insufficient", esd_subs)
        self.assertIn("tvs_gnd_via_conductive_epoxy", esd_subs)
        self.assertIn("unprotected_tvs_parallel_coupling", esd_subs)
        kelv_f = [f for f in r["findings"] if f["check"] == "kelvin_sense_noise_crossing"]
        self.assertEqual(len(kelv_f), 1)
        self.assertEqual(kelv_f[0]["details"]["subcheck"], "kelvin_near_inductor")


    def test_esd_tvs_dedup_multipin_connector_and_tvs_gnd(self):
        board = {
            "units": "mm",
            "stackup": [
                {"name": "Top", "type": "signal", "thickness_mm": 0.035},
                {"name": "In1.Cu", "type": "plane", "net": "GND", "thickness_mm": 0.0175, "dielectric_mm": 0.2},
            ],
            "components": [
                {"ref": "J1", "x": 0, "y": 0, "layer": "Top"},
                {"ref": "ESD1", "x": 6, "y": 0, "layer": "Top"},
            ],
            "pads": [
                # Dual USB-C DP pins A6 & B6 on same net
                {"id": "j1_a6", "comp": "J1", "num": "A6", "net": "DN1_DP", "layer": "Top", "x": 0, "y": -0.25, "w": 0.4, "h": 0.8},
                {"id": "j1_b6", "comp": "J1", "num": "B6", "net": "DN1_DP", "layer": "Top", "x": 0, "y": 0.25, "w": 0.4, "h": 0.8},
                {"id": "esd1_1", "comp": "ESD1", "num": "1", "net": "DN1_DP", "layer": "Top", "x": 6, "y": 0, "w": 0.4, "h": 0.4},
                # Dual GND pins on TVS array with 0 nearby GND vias
                {"id": "esd1_3", "comp": "ESD1", "num": "3", "net": "GND", "layer": "Top", "x": 6, "y": -1.0, "w": 0.4, "h": 0.4},
                {"id": "esd1_8", "comp": "ESD1", "num": "8", "net": "GND", "layer": "Top", "x": 6, "y": 1.0, "w": 0.4, "h": 0.4},
            ],
            "vias": [
                {"id": "v_mid", "net": "DN1_DP", "x": 3.0, "y": 0.0, "d": 0.45, "hole": 0.2},
            ],
            "tracks": [],
        }
        r = si.run_audit(board, si.SIConfig(enabled_checks=("esd_tvs_path_via_and_stub",)))
        vbt = [f for f in r["findings"] if f["details"].get("subcheck") == "via_between_connector_and_tvs"]
        gnd_m = [f for f in r["findings"] if f["details"].get("subcheck") == "tvs_gnd_via_missing"]
        self.assertEqual(len(vbt), 1)
        self.assertEqual(len(gnd_m), 1)

    # ------------------------------------------------------------------
    # Diff-pair coupling & via symmetry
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
