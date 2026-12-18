#!/usr/bin/env python3
"""Unit tests for skills/pcb-design/scripts/pcb_geom_check.py."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_PATH = REPO_ROOT / "skills" / "pcb-design" / "scripts" / "pcb_geom_check.py"
sys.path.insert(0, str(SCRIPT_PATH.parent))

import pcb_geom_check as gc


def _seg(
    seg_id: str,
    net: str,
    layer: str | int,
    sx: float,
    sy: float,
    ex: float,
    ey: float,
    w: float = 0.15,
) -> dict:
    return {
        "id": seg_id,
        "net": net,
        "layer": layer,
        "sx": sx,
        "sy": sy,
        "ex": ex,
        "ey": ey,
        "w": w,
    }


def _via(via_id: str, net: str, x: float, y: float, d: float = 0.5, hole: float = 0.3, **extra) -> dict:
    obj = {"id": via_id, "net": net, "x": x, "y": y, "d": d, "hole": hole}
    obj.update(extra)
    return obj


def _pad(
    pad_id: str,
    net: str,
    layer: str | int,
    x: float,
    y: float,
    w: float = 0.6,
    h: float = 0.6,
    th: bool = False,
) -> dict:
    obj = {
        "id": pad_id,
        "net": net,
        "layer": layer,
        "x": x,
        "y": y,
        "width": w,
        "height": h,
    }
    if th:
        obj["holeDiameter"] = 0.3
    return obj


class PcbGeomCheckTests(unittest.TestCase):
    # ------------------------------------------------------------------
    # 1. Closed loops (ALL nets for same-layer trace-only; signal/diff for multi-layer)
    # ------------------------------------------------------------------
    def test_detects_same_layer_trace_loops_on_signal_gnd_and_power(self):
        board = {
            "units": "mm",
            "tracks": [
                # OVERCUR3Z trapezoid closed loop -> ERROR
                _seg("l1", "OVERCUR3Z", 1, 0, 0, 4, 0, 0.15),
                _seg("l2", "OVERCUR3Z", 1, 4, 0, 5, 1, 0.15),
                _seg("l3", "OVERCUR3Z", 1, 5, 1, 1, 1, 0.15),
                _seg("l4", "OVERCUR3Z", 1, 1, 1, 0, 0, 0.15),
                # Pure same-layer GND trace-only ring -> MUST be flagged (WARN by default)
                _seg("g1", "GND", 1, 10, 0, 14, 0, 0.3),
                _seg("g2", "GND", 1, 14, 0, 14, 4, 0.3),
                _seg("g3", "GND", 1, 14, 4, 10, 4, 0.3),
                _seg("g4", "GND", 1, 10, 4, 10, 0, 0.3),
                # Pure same-layer +3V3 power trace-only ring -> MUST be flagged (WARN by default)
                _seg("p1", "+3V3", 1, 20, 0, 24, 0, 0.5),
                _seg("p2", "+3V3", 1, 24, 0, 24, 4, 0.5),
                _seg("p3", "+3V3", 1, 24, 4, 20, 4, 0.5),
                _seg("p4", "+3V3", 1, 20, 4, 20, 0, 0.5),
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("closed_loop",)))
        by_net = {f["net"]: f for f in report["findings"]}
        self.assertEqual(set(by_net.keys()), {"OVERCUR3Z", "GND", "+3V3"})
        self.assertEqual(by_net["OVERCUR3Z"]["severity"], "ERROR")
        self.assertEqual(by_net["OVERCUR3Z"]["details"]["loop_type"], "same_layer_trace_loop")
        self.assertEqual(by_net["GND"]["severity"], "WARN")
        self.assertEqual(by_net["GND"]["details"]["loop_type"], "same_layer_trace_loop")
        self.assertEqual(by_net["+3V3"]["severity"], "WARN")
        self.assertEqual(by_net["+3V3"]["details"]["loop_type"], "same_layer_trace_loop")
        self.assertFalse(report["summary"]["passed"])

        # With strict_power_loops=True, GND & power trace-only loops promote to ERROR
        strict_report = gc.run_audit(
            board, gc.CheckConfig(enabled_checks=("closed_loop",), strict_power_loops=True)
        )
        self.assertEqual(strict_report["summary"]["by_check"]["closed_loop"]["ERROR"], 3)

    def test_gnd_stitching_vias_across_layers_no_false_positive(self):
        # GND traces on L1 and L2 linked by two stitching vias across planes (no same-layer cycle)
        board = {
            "units": "mm",
            "tracks": [
                _seg("gt1", "GND", 1, 0, 0, 5, 0, 0.3),
                _seg("gb1", "GND", 2, 0, 0, 5, 0, 0.3),
            ],
            "vias": [
                _via("gv1", "GND", 0, 0),
                _via("gv2", "GND", 5, 0),
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("closed_loop",)))
        self.assertEqual(report["findings"], [])
        self.assertTrue(report["summary"]["passed"])

    def test_detects_multi_layer_via_bridged_loop(self):
        board = {
            "units": "mm",
            "tracks": [
                _seg("t1", "SIG_A", 1, 0, 0, 5, 0, 0.15),
                _seg("b1", "SIG_A", 2, 0, 0, 5, 0, 0.15),
            ],
            "vias": [
                _via("v1", "SIG_A", 0, 0),
                _via("v2", "SIG_A", 5, 0),
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("closed_loop",)))
        self.assertEqual(report["summary"]["by_check"]["closed_loop"]["ERROR"], 1)
        self.assertEqual(report["findings"][0]["net"], "SIG_A")
        self.assertEqual(report["findings"][0]["details"]["loop_type"], "multilayer_or_pad_loop")

    # ------------------------------------------------------------------
    # 2. Bad angles (90 deg, acute, non-45 deg)
    # ------------------------------------------------------------------
    def test_detects_bad_angles_with_severity_distinction(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB2", "positiveNet": "USB_DP", "negativeNet": "USB_DM"}],
            "tracks": [
                # 90-degree bend on diff pair -> ERROR
                _seg("dp1", "USB_DP", 1, 0, 0, 5, 0, 0.15),
                _seg("dp2", "USB_DP", 1, 5, 0, 5, 5, 0.15),
                # 90-degree bend on ordinary signal -> WARN
                _seg("s1", "LED_CTRL", 1, 10, 0, 15, 0, 0.15),
                _seg("s2", "LED_CTRL", 1, 15, 0, 15, 5, 0.15),
                # Acute 45-deg interior bend (hairpin) on ordinary signal -> ERROR
                _seg("a1", "GPIO_1", 1, 20, 0, 25, 0, 0.15),
                _seg("a2", "GPIO_1", 1, 25, 0, 22, 3, 0.15),
                # Arbitrary non-45 bend (~116.6 deg) on ordinary signal -> WARN
                _seg("n1", "GPIO_2", 1, 30, 0, 35, 0, 0.15),
                _seg("n2", "GPIO_2", 1, 35, 0, 37, 4, 0.15),
                # Clean 90-deg T-junction on signal -> 0 findings
                _seg("tj1", "I2C_SDA", 1, 40, 0, 45, 0, 0.15),
                _seg("tj2", "I2C_SDA", 1, 45, 0, 50, 0, 0.15),
                _seg("tj3", "I2C_SDA", 1, 45, 0, 45, 4, 0.15),
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle",)))
        by_net = {f["net"]: f for f in report["findings"]}
        self.assertEqual(by_net["USB_DP"]["severity"], "ERROR")
        self.assertEqual(by_net["USB_DP"]["details"]["kind"], "right_angle_90")
        self.assertEqual(by_net["LED_CTRL"]["severity"], "WARN")
        self.assertEqual(by_net["GPIO_1"]["severity"], "ERROR")
        self.assertEqual(by_net["GPIO_1"]["details"]["kind"], "acute_angle")
        self.assertEqual(by_net["GPIO_2"]["severity"], "WARN")
        self.assertEqual(by_net["GPIO_2"]["details"]["kind"], "non_45_bend")
        self.assertNotIn("I2C_SDA", by_net)

    # ------------------------------------------------------------------
    # 3. Differential pair uncoupled & layer mismatch
    # ------------------------------------------------------------------
    def test_detects_diff_pair_uncoupled_and_layer_mismatch(self):
        board = {
            "units": "mm",
            "diffPairs": [
                {"name": "PAIR_SPLIT", "positiveNet": "TX_P", "negativeNet": "TX_M", "spacing_mm": 0.15},
                {"name": "PAIR_LAYER", "positiveNet": "RX_P", "negativeNet": "RX_M", "spacing_mm": 0.15},
            ],
            "pads": [
                _pad("p1", "TX_P", 1, 0, 0),
                _pad("p2", "TX_M", 1, 0, -1.0),
            ],
            "tracks": [
                # Coupled first (y=0 vs y=-0.30, pitch=0.30 <= 2*(0.15+0.15)=0.60), then splits far away (y=0 vs y=-2.5)
                _seg("tp1", "TX_P", 1, 0, 0, 12, 0, 0.15),
                _seg("tm1", "TX_M", 1, 0, -0.30, 5, -0.30, 0.15),
                _seg("tm2", "TX_M", 1, 5, -0.30, 6, -2.5, 0.15),
                _seg("tm3", "TX_M", 1, 6, -2.5, 12, -2.5, 0.15),
                # Layer mismatch: RX_P on layer 1, RX_M on layer 2
                _seg("rp1", "RX_P", 1, 0, 10, 10, 10, 0.15),
                _seg("rm1", "RX_M", 2, 0, 10.30, 10, 10.30, 0.15),
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("diff_pair_uncoupled",)))
        kinds = {f["details"]["pair_name"]: f["details"]["kind"] for f in report["findings"]}
        self.assertEqual(kinds.get("PAIR_SPLIT"), "uncoupled_spacing")
        self.assertEqual(kinds.get("PAIR_LAYER"), "layer_mismatch")
        self.assertEqual(report["summary"]["by_check"]["diff_pair_uncoupled"]["ERROR"], 2)

    # ------------------------------------------------------------------
    # 4. Narrow serpentine / same-net self-coupling
    # ------------------------------------------------------------------
    def test_detects_narrow_serpentine_and_allows_wide_3w_meander(self):
        # W = 0.20 mm -> 3W edge gap = 0.60 mm (center-to-center >= 0.80 mm is clean)
        board = {
            "units": "mm",
            "diffPairs": [{"name": "HS", "positiveNet": "HS_P", "negativeNet": "HS_M"}],
            "tracks": [
                # Tight U-bump on HS_P: center dist = 0.40 mm -> edge gap = 0.20 mm (< 0.60 mm) -> ERROR
                _seg("u1", "HS_P", 1, 0, 0, 0, 4, 0.20),
                _seg("u2", "HS_P", 1, 0, 4, 0.40, 4, 0.20),
                _seg("u3", "HS_P", 1, 0.40, 4, 0.40, 0, 0.20),
                # Wide clean meander on SIG_OK: center dist = 1.00 mm -> edge gap = 0.80 mm (>= 0.60 mm) -> OK
                _seg("w1", "SIG_OK", 1, 10, 0, 10, 4, 0.20),
                _seg("w2", "SIG_OK", 1, 10, 4, 11.0, 4, 0.20),
                _seg("w3", "SIG_OK", 1, 11.0, 4, 11.0, 0, 0.20),
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("narrow_serpentine",)))
        self.assertEqual(report["summary"]["by_check"]["narrow_serpentine"]["ERROR"], 1)
        self.assertEqual(report["findings"][0]["net"], "HS_P")
        self.assertAlmostEqual(report["findings"][0]["details"]["edge_gap_mm"], 0.20, places=3)

    # ------------------------------------------------------------------
    # 5. All-net trace width uniformity (power, HS, signal, neckdown, layer)
    # ------------------------------------------------------------------
    def test_detects_width_uniformity_all_nets_and_exempts_pad_neckdown_and_layer_change(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB", "positiveNet": "USB_DP", "negativeNet": "USB_DM"}],
            "pads": [
                _pad("pad_pwr", "+3V3", 1, 0, 0, 0.4, 0.4),
            ],
            "tracks": [
                # +3V3: short pad neckdown (0.8 mm at pad, 0.25 mm) -> EXEMPT
                _seg("p_neck", "+3V3", 1, 0, 0, 0.8, 0, 0.25),
                # +3V3: main trunk 0.50 mm (10 mm long)
                _seg("p_main", "+3V3", 1, 0.8, 0, 10.8, 0, 0.50),
                # +3V3: unexpected mid-run width drop to 0.25 mm (4 mm long, away from pad) -> ERROR
                _seg("p_drop", "+3V3", 1, 10.8, 0, 14.8, 0, 0.25),
                # USB_DP: mid-run width jump 0.15 -> 0.25 -> ERROR
                _seg("u_main", "USB_DP", 1, 0, 5, 10, 5, 0.15),
                _seg("u_step", "USB_DP", 1, 10, 5, 14, 5, 0.25),
                # SIG_GEN: general single-ended net mid-run width jump 0.15 -> 0.30 -> WARN
                _seg("g_main", "SIG_GEN", 1, 0, 10, 10, 10, 0.15),
                _seg("g_step", "SIG_GEN", 1, 10, 10, 14, 10, 0.30),
                # SIG_IMP: clean layer-transition controlled impedance width change (L1=0.18, L2=0.13) -> EXEMPT
                _seg("i_l1", "SIG_IMP", 1, 0, 15, 8, 15, 0.18),
                _seg("i_l2", "SIG_IMP", 2, 8, 15, 16, 15, 0.13),
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_width_uniformity",)))
        by_net = {f["net"]: f for f in report["findings"]}
        self.assertIn("+3V3", by_net)
        self.assertEqual(by_net["+3V3"]["severity"], "ERROR")
        self.assertEqual(by_net["+3V3"]["details"]["segment_ids"], ["p_drop"])
        self.assertIn("USB_DP", by_net)
        self.assertEqual(by_net["USB_DP"]["severity"], "ERROR")
        self.assertIn("SIG_GEN", by_net)
        self.assertEqual(by_net["SIG_GEN"]["severity"], "WARN")
        self.assertNotIn("SIG_IMP", by_net)

    def test_explicit_min_width_rule_overrides_uniform_narrow_power_net(self):
        board = {
            "units": "mm",
            "tracks": [
                _seg("v1", "+5V_SYS", 1, 0, 0, 12, 0, 0.30),
            ],
        }
        cfg = gc.CheckConfig(
            enabled_checks=("trace_width_uniformity",),
            min_width_rules=[("+5V*", 0.50)],
        )
        report = gc.run_audit(board, cfg)
        self.assertEqual(report["summary"]["by_check"]["trace_width_uniformity"]["ERROR"], 1)
        self.assertEqual(report["findings"][0]["net"], "+5V_SYS")

    # ------------------------------------------------------------------
    # 6. Same-net close / redundant vias
    # ------------------------------------------------------------------
    def test_detects_close_redundant_vias_and_exempts_gnd_power_thermal(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "DP1", "positiveNet": "DP_P", "negativeNet": "DP_M"}],
            "pads": [
                # Large thermal pad (3x3 mm) on SW_NODE
                _pad("th1", "SW_NODE", 1, 30, 30, 3.0, 3.0),
            ],
            "vias": [
                # Signal net duplicate vias 0.6 mm apart -> ERROR (< 0.8 mm)
                _via("vs1", "SIG_DUP", 0, 0),
                _via("vs2", "SIG_DUP", 0.6, 0),
                # Signal net moderately close vias 1.1 mm apart -> WARN
                _via("vw1", "SIG_CLOSE", 10, 0),
                _via("vw2", "SIG_CLOSE", 11.1, 0),
                # Diff-pair net close vias 1.2 mm apart -> ERROR (critical net)
                _via("vd1", "DP_P", 20, 0),
                _via("vd2", "DP_P", 21.2, 0),
                # GND stitching vias 0.8 mm apart -> EXEMPT
                _via("vg1", "GND", 0, 10),
                _via("vg2", "GND", 0.8, 10),
                # Power net via array 0.8 mm apart -> EXEMPT
                _via("vp1", "+3V3", 10, 10),
                _via("vp2", "+3V3", 10.8, 10),
                # Thermal pad via array on SW_NODE -> EXEMPT
                _via("vt1", "SW_NODE", 29.5, 30.0),
                _via("vt2", "SW_NODE", 30.5, 30.0),
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("close_redundant_via",)))
        by_net = {f["net"]: f for f in report["findings"]}
        self.assertEqual(by_net["SIG_DUP"]["severity"], "ERROR")
        self.assertEqual(by_net["SIG_CLOSE"]["severity"], "WARN")
        self.assertEqual(by_net["DP_P"]["severity"], "ERROR")
        self.assertNotIn("GND", by_net)
        self.assertNotIn("+3V3", by_net)
        self.assertNotIn("SW_NODE", by_net)

    # ------------------------------------------------------------------
    # 7. Clean golden 45-deg coupled diff pair -> ZERO false positives
    # ------------------------------------------------------------------
    def test_clean_45_degree_coupled_diff_pair_zero_false_positives(self):
        # Clean 45-degree chamfered coupled pair with W=0.15 mm, S=0.15 mm (pitch=0.30 mm)
        d = 0.30
        s = d * (math.sqrt(2.0) - 1.0)
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB_HS", "positiveNet": "USB_DP", "negativeNet": "USB_DM", "spacing_mm": 0.15}],
            "pads": [
                _pad("p_dp1", "USB_DP", 1, 0, 0),
                _pad("p_dm1", "USB_DM", 1, 0, -d),
                _pad("p_dp2", "USB_DP", 1, 10, 5),
                _pad("p_dm2", "USB_DM", 1, 10 + d, 5),
                _pad("p_pwr", "+5V", 1, 0, 10, 0.5, 0.5),
            ],
            "tracks": [
                # USB_DP: horizontal -> 45 deg diagonal -> vertical (all 135 deg bends!)
                _seg("dp1", "USB_DP", 1, 0, 0, 5, 0, 0.15),
                _seg("dp2", "USB_DP", 1, 5, 0, 10, 5, 0.15),
                # USB_DM: parallel at exact constant offset d=0.30 mm with 135 deg bend
                _seg("dm1", "USB_DM", 1, 0, -d, 5 + s, -d, 0.15),
                _seg("dm2", "USB_DM", 1, 5 + s, -d, 10 + d, 5 - d + s, 0.15),
                # Uniform +5V trunk with short pad neckdown
                _seg("pw0", "+5V", 1, 0, 10, 0.6, 10, 0.25),
                _seg("pw1", "+5V", 1, 0.6, 10, 12, 10, 0.50),
            ],
            "vias": [
                _via("g1", "GND", 2, -2),
                _via("g2", "GND", 3, -2),
                _via("p1", "+5V", 12, 10),
                _via("p2", "+5V", 12.8, 10),
            ],
        }
        report = gc.run_audit(board)
        self.assertTrue(report["summary"]["passed"], msg=json.dumps(report["findings"], indent=2))
        self.assertEqual(report["summary"]["totals"]["ERROR"], 0)
        self.assertEqual(report["summary"]["totals"]["WARN"], 0)

    # ------------------------------------------------------------------
    # 8. Mil auto-detection & CLI integration
    # ------------------------------------------------------------------
    def test_mil_unit_autodetection_and_cli_exit_codes(self):
        # 5 mil width, 90-degree bend on diff pair in mil coordinates
        board = {
            "lines": [
                _seg("l1", "UP_DP", 1, 0, 0, 400, 0, 5),
                _seg("l2", "UP_DP", 1, 400, 0, 400, 400, 5),
                _seg("l3", "UP_DM", 1, 0, 10, 400, 10, 5),
                _seg("l4", "UP_DM", 1, 400, 10, 400, 410, 5),
            ],
            "vias": [_via("v1", "GND", 100, 100, d=19.6, hole=11.8)],
            "pads": [],
            "diffPairs": {
                "success": True,
                "result": [{"name": "UP_USB2", "positiveNet": "UP_DP", "negativeNet": "UP_DM"}],
            },
        }
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "board_mil.json"
            path.write_text(json.dumps(board), encoding="utf-8")
            proc = subprocess.run(
                [sys.executable, str(SCRIPT_PATH), str(path), "--json"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 1)
            out = json.loads(proc.stdout)
            self.assertEqual(out["units_detected"], "mil")
            self.assertGreaterEqual(out["summary"]["by_check"]["bad_angle"]["ERROR"], 2)


import math  # noqa: E402

if __name__ == "__main__":
    unittest.main()
