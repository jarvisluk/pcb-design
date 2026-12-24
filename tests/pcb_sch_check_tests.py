#!/usr/bin/env python3
"""Unit tests for skills/pcb-design/scripts/pcb_sch_check.py."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_PATH = REPO_ROOT / "skills" / "pcb-design" / "scripts" / "pcb_sch_check.py"
sys.path.insert(0, str(SCRIPT_PATH.parent))

import pcb_sch_check as sc


class PcbSchCheckTests(unittest.TestCase):
    # ------------------------------------------------------------------
    # 1. decoupling_proximity
    # ------------------------------------------------------------------
    def test_decoupling_missing_and_schematic_scattered(self):
        design = {
            "sch_components": [
                {"ref": "U1", "value": "MCU", "x": 100, "y": 100},
                {"ref": "C1", "value": "100nF", "x": 260, "y": 100},  # far, no direct wire
            ],
            "sch_pins": [
                {"comp": "U1", "num": "1", "name": "VDD", "net": "+3V3", "x": 100, "y": 100},
                {"comp": "U1", "num": "2", "name": "AVDD", "net": "AVDD_3V3", "x": 100, "y": 110},
                {"comp": "C1", "num": "1", "name": "1", "net": "+3V3", "x": 260, "y": 100},
                {"comp": "C1", "num": "2", "name": "2", "net": "GND", "x": 260, "y": 110},
            ],
            "netlist": {
                "+3V3": ["U1.1", "C1.1"],
                "AVDD_3V3": ["U1.2"],
                "GND": ["C1.2"],
            },
        }
        r = sc.run_audit(design, sc.CheckConfig(enabled_checks=("decoupling_proximity",)))
        self.assertFalse(r["has_pcb_coords"])
        by_net = {f["net"]: f for f in r["findings"]}
        self.assertEqual(by_net["AVDD_3V3"]["severity"], "ERROR")
        self.assertEqual(by_net["AVDD_3V3"]["details"]["kind"], "missing_decap")
        self.assertEqual(by_net["+3V3"]["severity"], "WARN")
        self.assertEqual(by_net["+3V3"]["details"]["kind"], "sch_decap_scattered")

    def test_decoupling_pcb_distances(self):
        design = {
            "sch_components": [
                {"ref": "U1", "value": "SOC"},
                {"ref": "C_OK", "value": "100nF"},
                {"ref": "C_WARN", "value": "100nF"},
                {"ref": "C_ERR", "value": "100nF"},
            ],
            "sch_pins": [
                {"comp": "U1", "num": "1", "name": "DEC1", "net": "DEC1"},
                {"comp": "U1", "num": "2", "name": "VDD", "net": "+3V3"},
                {"comp": "U1", "num": "3", "name": "VBUS", "net": "VBUS"},
            ],
            "netlist": {
                "DEC1": ["U1.1", "C_OK.1"],
                "+3V3": ["U1.2", "C_WARN.1"],
                "VBUS": ["U1.3", "C_ERR.1"],
                "GND": ["C_OK.2", "C_WARN.2", "C_ERR.2"],
            },
            "pcb_pads": [
                {"comp": "U1", "num": "1", "net": "DEC1", "x": 0.0, "y": 0.0},
                {"comp": "C_OK", "num": "1", "net": "DEC1", "x": 1.2, "y": 0.0},     # <= 2.0 mm -> PASS
                {"comp": "U1", "num": "2", "net": "+3V3", "x": 0.0, "y": 5.0},
                {"comp": "C_WARN", "num": "1", "net": "+3V3", "x": 2.6, "y": 5.0},   # 2.6 mm -> WARN
                {"comp": "U1", "num": "3", "net": "VBUS", "x": 0.0, "y": 10.0},
                {"comp": "C_ERR", "num": "1", "net": "VBUS", "x": 4.5, "y": 10.0},   # 4.5 mm -> ERROR
            ],
        }
        r = sc.run_audit(design, sc.CheckConfig(enabled_checks=("decoupling_proximity",)))
        self.assertTrue(r["has_pcb_coords"])
        by_net = {f["net"]: f["severity"] for f in r["findings"]}
        self.assertEqual(by_net, {"+3V3": "WARN", "VBUS": "ERROR"})

    # ------------------------------------------------------------------
    # 2. crystal_load_caps
    # ------------------------------------------------------------------
    def test_crystal_load_caps_missing_asymmetric_and_distant(self):
        design = {
            "sch_components": [
                {"ref": "Y1", "value": "32MHz"},
                {"ref": "C10", "value": "12pF"},
                {"ref": "C11", "value": "22pF"},
                {"ref": "X2", "value": "32.768kHz"},
                {"ref": "C20", "value": "12pF"},
            ],
            "sch_pins": [],
            "netlist": {
                "XTAL_IN": ["Y1.1", "C10.1"],
                "XTAL_OUT": ["Y1.2", "C11.1"],
                "LSE_IN": ["X2.1", "C20.1"],
                "LSE_OUT": ["X2.2"],
                "GND": ["C10.2", "C11.2", "C20.2"],
            },
            "pcb_components": [
                {"ref": "Y1", "x": 0.0, "y": 0.0},
                {"ref": "C10", "x": 2.0, "y": 0.0},  # OK
                {"ref": "C11", "x": 6.5, "y": 0.0},  # > 5.0 mm -> WARN
            ],
        }
        r = sc.run_audit(design, sc.CheckConfig(enabled_checks=("crystal_load_caps",)))
        kinds = {(f["details"]["crystal"], f["details"]["kind"]) for f in r["findings"]}
        self.assertIn(("Y1", "asymmetric_load_caps"), kinds)
        self.assertIn(("Y1", "pcb_load_cap_distant"), kinds)
        self.assertIn(("X2", "missing_load_cap"), kinds)

    # ------------------------------------------------------------------
    # 3. rf_matching_network
    # ------------------------------------------------------------------
    def test_rf_matching_network_hop_distance_and_missing(self):
        design = {
            "sch_components": [
                {"ref": "U1", "value": "BLE_SOC"},
                {"ref": "L1", "value": "3.9nH"},
                {"ref": "ANT1", "value": "2.4G_ANT", "kind": "antenna"},
            ],
            "sch_pins": [
                {"comp": "U1", "num": "10", "name": "ANT", "net": "RF_OUT"},
            ],
            "netlist": {
                "RF_OUT": ["U1.10", "L1.1"],
                "RF_ANT": ["L1.2", "ANT1.1"],
            },
            "pcb_components": [
                {"ref": "U1", "x": 0.0, "y": 0.0},
                {"ref": "L1", "x": 1.8, "y": 0.0},   # OK <= 3.0 mm
                {"ref": "ANT1", "x": 7.0, "y": 0.0}, # 5.2 mm > 3.0 mm -> WARN
            ],
        }
        r = sc.run_audit(design, sc.CheckConfig(enabled_checks=("rf_matching_network",)))
        self.assertEqual(len(r["findings"]), 1)
        self.assertEqual(r["findings"][0]["details"]["kind"], "rf_hop_distant")
        self.assertEqual(r["findings"][0]["details"]["to"], "ANT1")

        # Direct IC -> antenna with no matching network
        bare = {
            "sch_components": [
                {"ref": "U1", "value": "BLE_SOC"},
                {"ref": "ANT1", "value": "2.4G_ANT", "kind": "antenna"},
            ],
            "sch_pins": [{"comp": "U1", "num": "10", "name": "RFIO", "net": "RF_DIRECT"}],
            "netlist": {"RF_DIRECT": ["U1.10", "ANT1.1"]},
        }
        r2 = sc.run_audit(bare, sc.CheckConfig(enabled_checks=("rf_matching_network",)))
        self.assertEqual(len(r2["findings"]), 1)
        self.assertEqual(r2["findings"][0]["details"]["kind"], "missing_rf_matching")

    # ------------------------------------------------------------------
    # 4. usb_cc_and_esd_order
    # ------------------------------------------------------------------
    def test_usb_cc_and_esd_order(self):
        design = {
            "sch_components": [
                {"ref": "J1", "value": "USB-C"},
                {"ref": "R1", "value": "5.1k"},
                {"ref": "R2", "value": "10k"},
                {"ref": "D1", "value": "USBLC6-2SC6"},
                {"ref": "U1", "value": "USB_IC"},
            ],
            "sch_pins": [],
            "netlist": {
                "USB_CC1": ["J1.A5", "R1.1"],
                "USB_CC2": ["J1.B5", "R2.1"],
                "USB_DP": ["J1.A6", "D1.1", "U1.3"],
                "GND": ["R1.2", "R2.2", "D1.2"],
            },
            "pcb_components": [
                {"ref": "J1", "x": 0.0, "y": 0.0},
                {"ref": "U1", "x": 4.0, "y": 0.0},
                {"ref": "D1", "x": 7.0, "y": 0.0},  # behind IC and > 5.0 mm from J1
            ],
        }
        r = sc.run_audit(design, sc.CheckConfig(enabled_checks=("usb_cc_and_esd_order",)))
        kinds = {(f["net"], f["details"]["kind"]) for f in r["findings"]}
        self.assertIn(("USB_CC2", "wrong_cc_rd_value"), kinds)
        self.assertNotIn(("USB_CC1", "wrong_cc_rd_value"), kinds)
        self.assertNotIn(("USB_CC1", "missing_cc_rd"), kinds)
        self.assertIn(("USB_DP", "esd_order_violation"), kinds)
        self.assertIn(("USB_DP", "esd_far_from_connector"), kinds)

    # ------------------------------------------------------------------
    # 5. dcdc_local_loop
    # ------------------------------------------------------------------
    def test_dcdc_local_loop_bst_and_fb(self):
        design = {
            "sch_components": [
                {"ref": "U1", "value": "BUCK_IC"},
                {"ref": "C_BST", "value": "100nF"},
                {"ref": "R_FB1", "value": "100k"},
            ],
            "sch_pins": [
                {"comp": "U1", "num": "1", "name": "SW", "net": "SW_1"},
                {"comp": "U1", "num": "2", "name": "BST", "net": "BST_1"},
                {"comp": "U1", "num": "3", "name": "FB", "net": "FB_1"},
            ],
            "netlist": {
                "SW_1": ["U1.1", "C_BST.1"],
                "BST_1": ["U1.2", "C_BST.2"],
                "FB_1": ["U1.3", "R_FB1.1"],
            },
            "pcb_pads": [
                {"comp": "U1", "num": "2", "net": "BST_1", "x": 0.0, "y": 0.0},
                {"comp": "C_BST", "num": "2", "net": "BST_1", "x": 4.2, "y": 0.0},  # > 3.0 mm -> WARN
                {"comp": "U1", "num": "3", "net": "FB_1", "x": 0.0, "y": 2.0},
                {"comp": "R_FB1", "num": "1", "net": "FB_1", "x": 5.5, "y": 2.0},   # > 4.0 mm -> WARN
            ],
        }
        r = sc.run_audit(design, sc.CheckConfig(enabled_checks=("dcdc_local_loop",)))
        kinds = {f["details"]["kind"] for f in r["findings"]}
        self.assertEqual(kinds, {"bst_cap_distant", "fb_divider_distant"})

    # ------------------------------------------------------------------
    # CLI contract (--json, --out-json, --max-per-check, --only)
    # ------------------------------------------------------------------
    def test_cli_json_out_json_and_only(self):
        design = {
            "sch_components": [{"ref": "U1", "value": "MCU"}],
            "sch_pins": [{"comp": "U1", "num": "1", "name": "VDD", "net": "+3V3"}],
            "netlist": {"+3V3": ["U1.1"]},
        }
        with tempfile.TemporaryDirectory() as tmp:
            in_path = Path(tmp) / "sch.json"
            out_path = Path(tmp) / "sch_out.json"
            in_path.write_text(json.dumps(design), encoding="utf-8")
            proc = subprocess.run(
                [sys.executable, str(SCRIPT_PATH), str(in_path), "--only", "decoupling_proximity", "--out-json", str(out_path)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 1)
            self.assertIn("[decoupling_proximity] (1/1 shown):", proc.stdout)
            saved = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertEqual(saved["summary"]["by_check"]["decoupling_proximity"]["ERROR"], 1)

    def test_usb_cc_dfp_drp_inference_and_rules_manifest(self):
        design = {
            "sch_components": [
                {"ref": "J1", "value": "USB-C_DN1"},
                {"ref": "J2", "value": "USB-C_RP"},
                {"ref": "J3", "value": "USB-C_CUSTOM"},
                {"ref": "J4", "value": "USB-C_DRP"},
                {"ref": "J5", "value": "USB-C_SINK"},
                {"ref": "R_RP", "value": "56k"},
            ],
            "sch_pins": [],
            "netlist": {
                "DN1_CC1": ["J1.A5"],              # Inferred DFP from DN1 net name
                "PORT_CC1": ["J2.A5", "R_RP.1"],   # Inferred DFP from Rp pull-up to +5V
                "+5V": ["R_RP.2"],
                "CUSTOM_CC1": ["J3.A5"],           # Explicit DFP in rules manifest
                "DRP_CC1": ["J4.A5"],              # Inferred DRP from net name
                "SINK_CC1": ["J5.A5"],             # Explicit UFP in rules manifest -> MUST flag missing Rd
            },
        }
        manifest = {
            "version": 1,
            "usb_ports": {
                "J3": {"role": "DFP", "nets": ["CUSTOM_CC1"]},
                "J5": "UFP",
            },
        }
        with tempfile.TemporaryDirectory() as tmp:
            in_path = Path(tmp) / "sch.json"
            mf_path = Path(tmp) / "rules_manifest.json"
            in_path.write_text(json.dumps(design), encoding="utf-8")
            mf_path.write_text(json.dumps(manifest), encoding="utf-8")
            proc = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT_PATH),
                    str(in_path),
                    "--rules-manifest",
                    str(mf_path),
                    "--only",
                    "usb_cc_and_esd_order",
                    "--json",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 1)
            report = json.loads(proc.stdout)
            flagged = {(f["net"], f["details"]["kind"]) for f in report["findings"]}
            self.assertEqual(flagged, {("SINK_CC1", "missing_cc_rd")})

    # ------------------------------------------------------------------
    # Regression tests for new fixes
    # ------------------------------------------------------------------
    def test_decoupling_multi_power_pins_same_rail(self):
        design = {
            "sch_components": [
                {"ref": "U1", "value": "MCU_QFN48"},
                {"ref": "C1", "value": "100nF"},
            ],
            "sch_pins": [
                {"comp": "U1", "num": "1", "name": "VDD", "net": "+3V3"},
                {"comp": "U1", "num": "24", "name": "VDD", "net": "+3V3"},
            ],
            "netlist": {
                "+3V3": ["U1.1", "U1.24", "C1.1"],
                "GND": ["C1.2"],
            },
            "pcb_pads": [
                {"comp": "U1", "num": "1", "net": "+3V3", "x": 0.0, "y": 0.0},
                {"comp": "C1", "num": "1", "net": "+3V3", "x": 1.0, "y": 0.0},   # OK for pin 1
                {"comp": "U1", "num": "24", "net": "+3V3", "x": 10.0, "y": 0.0}, # 9.0 mm from C1 -> ERROR!
            ],
        }
        r = sc.run_audit(design, sc.CheckConfig(enabled_checks=("decoupling_proximity",)))
        self.assertEqual(len(r["findings"]), 1)
        f = r["findings"][0]
        self.assertEqual(f["severity"], "ERROR")
        self.assertEqual(f["details"]["pin"], "24")
        self.assertEqual(f["details"]["kind"], "pcb_decap_distant")

    def test_usb_esd_trace_through_series_res_cmc_ac_cap(self):
        design = {
            "sch_components": [
                {"ref": "J1", "value": "USB-C"},
                {"ref": "R10", "value": "22R"},
                {"ref": "FL1", "value": "CMC_USB", "kind": "cmc"},
                {"ref": "C20", "value": "100nF"},
                {"ref": "D1", "value": "USBLC6-2SC6"},
                {"ref": "U1", "value": "USB_PHY"},
            ],
            "sch_pins": [],
            "netlist": {
                "USB_TX1P": ["J1.A2", "R10.1"],
                "USB_TX1P_R": ["R10.2", "FL1.1"],
                "USB_TX1P_C": ["FL1.2", "C20.1", "D1.1"],
                "USB_TX1P_IC": ["C20.2", "U1.3"],
                "GND": ["D1.2"],
            },
            "pcb_components": [
                {"ref": "J1", "x": 0.0, "y": 0.0},
                {"ref": "U1", "x": 4.0, "y": 0.0},
                {"ref": "D1", "x": 7.0, "y": 0.0},  # behind IC & > 5.0 mm from J1
            ],
        }
        r = sc.run_audit(design, sc.CheckConfig(enabled_checks=("usb_cc_and_esd_order",)))
        kinds = {(f["net"], f["details"]["kind"]) for f in r["findings"]}
        self.assertIn(("USB_TX1P", "esd_order_violation"), kinds)
        self.assertIn(("USB_TX1P", "esd_far_from_connector"), kinds)
        order_f = next(f for f in r["findings"] if f["details"]["kind"] == "esd_order_violation")
        self.assertIn("R10", order_f["details"]["traced_via"])
        self.assertIn("FL1", order_f["details"]["traced_via"])
        self.assertIn("C20", order_f["details"]["traced_via"])

    def test_dcdc_local_loop_cin_proximity_and_missing(self):
        design_dist = {
            "sch_components": [
                {"ref": "U1", "value": "BUCK_IC"},
                {"ref": "C_BST", "value": "100nF"},
                {"ref": "R_FB1", "value": "100k"},
                {"ref": "C_IN", "value": "10uF"},
            ],
            "sch_pins": [
                {"comp": "U1", "num": "1", "name": "SW", "net": "SW_1"},
                {"comp": "U1", "num": "2", "name": "BST", "net": "BST_1"},
                {"comp": "U1", "num": "3", "name": "FB", "net": "FB_1"},
                {"comp": "U1", "num": "4", "name": "VIN", "net": "VIN_12V"},
            ],
            "netlist": {
                "SW_1": ["U1.1", "C_BST.1"],
                "BST_1": ["U1.2", "C_BST.2"],
                "FB_1": ["U1.3", "R_FB1.1"],
                "VIN_12V": ["U1.4", "C_IN.1"],
                "GND": ["C_IN.2"],
            },
            "pcb_pads": [
                {"comp": "U1", "num": "2", "net": "BST_1", "x": 0.0, "y": 0.0},
                {"comp": "C_BST", "num": "2", "net": "BST_1", "x": 1.0, "y": 0.0},
                {"comp": "U1", "num": "3", "net": "FB_1", "x": 0.0, "y": 2.0},
                {"comp": "R_FB1", "num": "1", "net": "FB_1", "x": 1.0, "y": 2.0},
                {"comp": "U1", "num": "4", "net": "VIN_12V", "x": 0.0, "y": 4.0},
                {"comp": "C_IN", "num": "1", "net": "VIN_12V", "x": 4.5, "y": 4.0},  # > 3.0 mm -> WARN
            ],
        }
        r = sc.run_audit(design_dist, sc.CheckConfig(enabled_checks=("dcdc_local_loop",)))
        self.assertEqual(len(r["findings"]), 1)
        self.assertEqual(r["findings"][0]["details"]["kind"], "cin_cap_distant")

        design_missing = {
            "sch_components": [{"ref": "U1", "value": "BUCK_IC"}],
            "sch_pins": [
                {"comp": "U1", "num": "1", "name": "SW", "net": "SW_1"},
                {"comp": "U1", "num": "4", "name": "PVIN", "net": "VIN_5V"},
            ],
            "netlist": {"SW_1": ["U1.1"], "VIN_5V": ["U1.4"]},
        }
        r2 = sc.run_audit(design_missing, sc.CheckConfig(enabled_checks=("dcdc_local_loop",)))
        self.assertEqual(len(r2["findings"]), 1)
        self.assertEqual(r2["findings"][0]["details"]["kind"], "missing_cin_cap")
        self.assertEqual(r2["findings"][0]["severity"], "ERROR")

    def test_parse_european_capacitor_notation(self):
        self.assertAlmostEqual(sc.parse_capacitance_pf("4p7"), 4.7)
        self.assertAlmostEqual(sc.parse_capacitance_pf("2n2"), 2200.0)
        self.assertAlmostEqual(sc.parse_capacitance_pf("1u0"), 1_000_000.0)
        self.assertAlmostEqual(sc.parse_capacitance_pf("100n"), 100_000.0)
        self.assertAlmostEqual(sc.parse_capacitance_pf("4u7"), 4_700_000.0)
        self.assertAlmostEqual(sc.parse_capacitance_pf("10pF"), 10.0)
        self.assertAlmostEqual(sc.parse_capacitance_pf("4.7pF"), 4.7)
        self.assertAlmostEqual(sc.parse_capacitance_pf("0.1uF"), 100_000.0)
        self.assertAlmostEqual(sc.parse_capacitance_pf("2.2 µF"), 2_200_000.0)
        self.assertIsNone(sc.parse_capacitance_pf("10mm"))
        self.assertIsNone(sc.parse_capacitance_pf("47"))

    def test_pcb_unit_detection_and_mil_conversion(self):
        design = {
            "units": "mil",
            "sch_components": [
                {"ref": "U1", "value": "MCU"},
                {"ref": "C1", "value": "100nF"},
            ],
            "sch_pins": [
                {"comp": "U1", "num": "1", "name": "VDD", "net": "+3V3"},
            ],
            "netlist": {
                "+3V3": ["U1.1", "C1.1"],
                "GND": ["C1.2"],
            },
            "pcb_pads": [
                {"comp": "U1", "num": "1", "net": "+3V3", "x": 0.0, "y": 0.0},
                # 50 mil = 1.27 mm -> PASS (<= 2.0 mm)! Would fail if misread as 50 mm.
                {"comp": "C1", "num": "1", "net": "+3V3", "x": 50.0, "y": 0.0},
            ],
        }
        r = sc.run_audit(design, sc.CheckConfig(enabled_checks=("decoupling_proximity",)))
        self.assertEqual(r["pcb_units"], "mil")
        self.assertEqual(r["summary"]["totals"]["ERROR"], 0)
        self.assertEqual(r["summary"]["totals"]["WARN"], 0)

        # Implicit mil detection via coordinate magnitude (>= 500)
        design_auto = dict(design)
        design_auto.pop("units")
        design_auto["pcb_pads"] = [
            {"comp": "U1", "num": "1", "net": "+3V3", "x": 1000.0, "y": 0.0},
            {"comp": "C1", "num": "1", "net": "+3V3", "x": 1050.0, "y": 0.0},
        ]
        r_auto = sc.run_audit(design_auto, sc.CheckConfig(enabled_checks=("decoupling_proximity",)))
        self.assertEqual(r_auto["pcb_units"], "mil")
        self.assertEqual(r_auto["summary"]["totals"]["ERROR"], 0)


if __name__ == "__main__":
    unittest.main()
