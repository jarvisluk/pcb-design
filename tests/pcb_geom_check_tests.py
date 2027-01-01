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
        # Bidirectional P->M and M->P flags layer_mismatch on both Top and Bottom legs
        self.assertEqual(report["summary"]["by_check"]["diff_pair_uncoupled"]["ERROR"], 3)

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
                _pad("p_dp1", "USB_DP", 1, 0, 0, 0.15, 0.15),
                _pad("p_dm1", "USB_DM", 1, 0, -d, 0.15, 0.15),
                _pad("p_dp2", "USB_DP", 1, 10, 5.5, 0.15, 0.15),
                _pad("p_dm2", "USB_DM", 1, 10 + d, 5.5, 0.15, 0.15),
                _pad("p_pwr", "+5V", 1, 0, 10, 0.5, 0.5),
            ],
            "tracks": [
                # USB_DP: horizontal -> 45 deg diagonal -> vertical (all 135 deg bends!)
                _seg("dp1", "USB_DP", 1, 0, 0, 5, 0, 0.15),
                _seg("dp2", "USB_DP", 1, 5, 0, 10, 5, 0.15),
                _seg("dp3", "USB_DP", 1, 10, 5, 10, 5.5, 0.15),
                # USB_DM: parallel at exact constant offset d=0.30 mm with 135 deg bend
                _seg("dm1", "USB_DM", 1, 0, -d, 5 + s, -d, 0.15),
                _seg("dm2", "USB_DM", 1, 5 + s, -d, 10 + d, 5 - d + s, 0.15),
                _seg("dm3", "USB_DM", 1, 10 + d, 5 - d + s, 10 + d, 5.5, 0.15),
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

    # ------------------------------------------------------------------
    # 9. Diff-pair via asymmetry (count, distance, layer transition)
    # ------------------------------------------------------------------
    def test_diff_pair_via_asymmetry_count_distance_layer_and_clean(self):
        board = {
            "units": "mm",
            "diffPairs": [
                {"name": "UP_RX2", "positiveNet": "UP_RX2P", "negativeNet": "UP_RX2M"},
                {"name": "DP_FAR", "positiveNet": "FAR_P", "negativeNet": "FAR_N"},
                {"name": "DP_LAYER", "positiveNet": "LAY_P", "negativeNet": "LAY_N"},
                {"name": "DP_OK", "positiveNet": "OK_P", "negativeNet": "OK_N"},
            ],
            "tracks": [
                _seg("lp1", "LAY_P", 1, 0, 20, 5, 20),
                _seg("lp2", "LAY_P", 2, 5, 20, 10, 20),
                _seg("ln1", "LAY_N", 1, 0, 20.5, 5, 20.5),
                _seg("ln2", "LAY_N", 3, 5, 20.5, 10, 20.5),
                _seg("op1", "OK_P", 1, 0, 30, 5, 30),
                _seg("op2", "OK_P", 2, 5, 30, 10, 30),
                _seg("on1", "OK_N", 1, 0, 30.5, 5, 30.5),
                _seg("on2", "OK_N", 2, 5, 30.5, 10, 30.5),
            ],
            "vias": [
                # Count mismatch: 0 vs 2
                _via("rxm1", "UP_RX2M", 0, 0),
                _via("rxm2", "UP_RX2M", 5, 0),
                # Unmatched distance: 4.0 mm (> 2.0 mm default)
                _via("fp1", "FAR_P", 0, 10),
                _via("fn1", "FAR_N", 4.0, 10),
                # Layer transition mismatch: P=1->2, N=1->3
                _via("lvp", "LAY_P", 5, 20),
                _via("lvn", "LAY_N", 5, 20.5),
                # Clean symmetric pair: 0.5 mm apart, both L1->L2
                _via("ovp", "OK_P", 5, 30),
                _via("ovn", "OK_N", 5, 30.5),
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("diff_pair_via_asymmetry",)))
        by_pair = {}
        for f in report["findings"]:
            by_pair.setdefault(f["details"]["pair_name"], []).append(f["details"]["kind"])
        self.assertEqual(by_pair.get("UP_RX2"), ["via_count_mismatch"])
        self.assertEqual(by_pair.get("DP_FAR"), ["unmatched_via_distance"])
        self.assertEqual(by_pair.get("DP_LAYER"), ["layer_transition_mismatch"])
        self.assertNotIn("DP_OK", by_pair)
        self.assertEqual(report["summary"]["by_check"]["diff_pair_via_asymmetry"]["ERROR"], 3)

    # ------------------------------------------------------------------
    # 10. Signal via count limit (defaults + CLI/JSON overrides)
    # ------------------------------------------------------------------
    def test_signal_via_count_limit_defaults_and_overrides(self):
        board = {
            "units": "mm",
            "viaCountLimits": {"SPI_CLK": 1},
            "vias": [
                # USB 3.x: 4 vias > 2 -> ERROR
                *[_via(f"r{i}", "DN4_RX1P", i * 3, 0) for i in range(4)],
                # USB 3.x: 2 vias <= 2 -> PASS
                _via("t0", "UP_TX1P", 0, 5),
                _via("t1", "UP_TX1P", 3, 5),
                # USB 2.0: 5 vias > 4 -> ERROR
                *[_via(f"u{i}", "DN1_DP", i * 3, 10) for i in range(5)],
                # USB 2.0: 4 vias <= 4 -> PASS
                *[_via(f"ok{i}", "UP_DM", i * 3, 15) for i in range(4)],
                # JSON override: SPI_CLK has 2 vias > 1 -> ERROR
                _via("s0", "SPI_CLK", 0, 20),
                _via("s1", "SPI_CLK", 3, 20),
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("signal_via_count_limit",)))
        flagged = {f["net"]: (f["details"]["via_count"], f["details"]["max_vias"]) for f in report["findings"]}
        self.assertEqual(flagged, {"DN4_RX1P": (4, 2), "DN1_DP": (5, 4), "SPI_CLK": (2, 1)})

    # ------------------------------------------------------------------
    # 11. GND stitching via distance (ERROR > 200 mil, WARN > 100 mil HS)
    # ------------------------------------------------------------------
    def test_gnd_stitching_via_distance_thresholds_and_skip_without_gnd(self):
        # Without any GND vias, skip cleanly
        no_gnd_board = {"units": "mm", "vias": [_via("v1", "SIG_A", 0, 0)]}
        r_skip = gc.run_audit(no_gnd_board, gc.CheckConfig(enabled_checks=("gnd_stitching_via_distance",)))
        self.assertEqual(r_skip["findings"], [])

        # In mil: baseline ERROR > 200 mil, HS/diff WARN > 100 mil
        board = {
            "units": "mil",
            "diffPairs": [{"name": "HS", "positiveNet": "HS_P", "negativeNet": "HS_N"}],
            "vias": [
                _via("g0", "GND", 0, 0, d=20, hole=12),
                _via("far_sig", "SPI_NSS", 210, 0, d=20, hole=12),   # > 200 mil -> ERROR
                _via("mid_hs", "HS_P", 140, 0, d=20, hole=12),       # 100-200 mil HS -> WARN
                _via("mid_ls", "LED_CTRL", 140, 50, d=20, hole=12),  # 100-200 mil non-HS -> PASS
                _via("near_hs", "HS_N", 60, 0, d=20, hole=12),       # <= 100 mil -> PASS
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("gnd_stitching_via_distance",)))
        self.assertEqual(report["units_detected"], "mil")
        by_net = {f["net"]: f["severity"] for f in report["findings"]}
        self.assertEqual(by_net, {"SPI_NSS": "ERROR", "HS_P": "WARN"})

    # ------------------------------------------------------------------
    # 12. Single-layer via stub / unrouted transition
    # ------------------------------------------------------------------
    def test_single_layer_via_stub_and_pad_exemptions(self):
        board = {
            "units": "mm",
            "tracks": [
                _seg("s1", "STUB_NET", 1, 0, 0, 5, 0),
                _seg("p1", "OPP_PAD_NET", 1, 0, 5, 5, 5),
                _seg("th1", "TH_PAD_NET", 1, 0, 10, 5, 10),
                _seg("ok1", "TWO_LAYER", 1, 0, 15, 5, 15),
                _seg("ok2", "TWO_LAYER", 2, 5, 15, 10, 15),
            ],
            "pads": [
                # Opposite-side SMD pad at (5,5) on layer 2 -> exempt
                _pad("opp", "OPP_PAD_NET", 2, 5, 5),
                # Through-hole pad at (5,10) -> exempt
                _pad("thp", "TH_PAD_NET", 12, 5, 10, th=True),
            ],
            "vias": [
                _via("v_stub", "STUB_NET", 5, 0),
                _via("v_opp", "OPP_PAD_NET", 5, 5),
                _via("v_th", "TH_PAD_NET", 5, 10),
                _via("v_ok", "TWO_LAYER", 5, 15),
            ],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("single_layer_via_stub",)))
        self.assertEqual(len(report["findings"]), 1)
        self.assertEqual(report["findings"][0]["net"], "STUB_NET")
        self.assertEqual(report["findings"][0]["severity"], "WARN")

    # ------------------------------------------------------------------
    # 13. Optional power-plane / mixed-layer via transition
    # ------------------------------------------------------------------
    def test_power_plane_via_transition_optional_pours(self):
        base_board = {
            "units": "mm",
            "diffPairs": [{"name": "USB", "positiveNet": "USB_DP", "negativeNet": "USB_DM"}],
            "tracks": [
                _seg("t1", "USB_DP", 1, 0, 0, 5, 0),
                _seg("t2", "USB_DP", 16, 5, 0, 10, 0),
                _seg("g1", "GPIO_1", 1, 0, 5, 5, 5),
                _seg("g2", "GPIO_1", 16, 5, 5, 10, 5),
            ],
            "vias": [
                _via("v_usb", "USB_DP", 5, 0),
                _via("v_gpio", "GPIO_1", 5, 5),
            ],
        }
        # No pours present -> no warnings
        r_no_pour = gc.run_audit(base_board, gc.CheckConfig(enabled_checks=("power_plane_via_transition",)))
        self.assertEqual(r_no_pour["findings"], [])

        # Mixed power layer on 16 -> warns only on HS/diff-pair net
        board_with_pours = dict(base_board)
        board_with_pours["pours"] = [
            {"id": "p1", "net": "GND", "layer": 2},
            {"id": "p2", "net": "+5V_SYS", "layer": 16},
        ]
        r_pour = gc.run_audit(board_with_pours, gc.CheckConfig(enabled_checks=("power_plane_via_transition",)))
        self.assertEqual(len(r_pour["findings"]), 1)
        self.assertEqual(r_pour["findings"][0]["net"], "USB_DP")
        self.assertEqual(r_pour["findings"][0]["severity"], "WARN")
        self.assertIn("+5V_SYS", r_pour["findings"][0]["details"]["power_pour_nets"])

    # ------------------------------------------------------------------
    # 12. Micro-segment staircase
    # ------------------------------------------------------------------
    def test_micro_segment_staircase_detection_and_fanout_exempt(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB", "positiveNet": "USB_DP", "negativeNet": "USB_DM"}],
            "pads": [
                _pad("p1", "GPIO_OK", 1, 0, 0),
                _pad("pw1", "VBUS_TEST", 1, 20.0, 0.0),
                _pad("pw2", "VBUS_TEST", 1, 23.0, 0.0),
            ],
            "tracks": [
                # Consecutive micro-segments far from pad on ordinary net -> WARN
                _seg("m1", "GPIO_1", 1, 10.0, 0.0, 10.2, 0.0, 0.15),
                _seg("m2", "GPIO_1", 1, 10.2, 0.0, 10.2, 0.2, 0.15),
                _seg("m3", "GPIO_1", 1, 10.2, 0.2, 10.4, 0.2, 0.15),
                # Consecutive micro-segments on diff-pair net -> ERROR
                _seg("d1", "USB_DP", 1, 10.0, 5.0, 10.2, 5.0, 0.15),
                _seg("d2", "USB_DP", 1, 10.2, 5.0, 10.4, 5.2, 0.15),
                # Inside pad fanout zone (2 short escape segments) -> EXEMPT
                _seg("f1", "GPIO_OK", 1, 0.0, 0.0, 0.2, 0.0, 0.15),
                _seg("f2", "GPIO_OK", 1, 0.2, 0.0, 0.2, 0.2, 0.15),
                # 0.4 mm power trace between two pads 3 mm apart with 5 non-collinear segments (0.30-0.42 mm) -> ERROR
                _seg("v1", "VBUS_TEST", 1, 20.0, 0.0, 20.4, 0.0, 0.4),
                _seg("v2", "VBUS_TEST", 1, 20.4, 0.0, 20.4, 0.3, 0.4),
                _seg("v3", "VBUS_TEST", 1, 20.4, 0.3, 20.8, 0.3, 0.4),
                _seg("v4", "VBUS_TEST", 1, 20.8, 0.3, 21.1, 0.0, 0.4),
                _seg("v5", "VBUS_TEST", 1, 21.1, 0.0, 21.5, 0.0, 0.4),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("micro_segment_staircase",)))
        by_net = {f["net"]: f for f in r["findings"]}
        self.assertEqual(by_net["GPIO_1"]["severity"], "WARN")
        self.assertEqual(by_net["USB_DP"]["severity"], "ERROR")
        self.assertEqual(by_net["VBUS_TEST"]["severity"], "ERROR")
        self.assertEqual(by_net["VBUS_TEST"]["details"]["segment_count"], 5)
        self.assertNotIn("GPIO_OK", by_net)

    # ------------------------------------------------------------------
    # 13-14. Diff-pair skew & max length
    # ------------------------------------------------------------------
    def test_diff_pair_skew_and_length_limit(self):
        board = {
            "units": "mm",
            "diffPairs": [
                {"name": "USB3_TX", "positiveNet": "SSTX_P", "negativeNet": "SSTX_N"},
                {"name": "USB2_OK", "positiveNet": "USB2_DP", "negativeNet": "USB2_DM"},
                {"name": "HDMI_LONG", "positiveNet": "HDMI_TX0_P", "negativeNet": "HDMI_TX0_N"},
            ],
            "tracks": [
                # USB3 skew = 0.5 mm (> 0.127 mm / 5 mil) -> ERROR
                _seg("s1", "SSTX_P", 1, 0, 0, 10.0, 0, 0.15),
                _seg("s2", "SSTX_N", 1, 0, 0.3, 10.5, 0.3, 0.15),
                # USB2 skew = 0.5 mm (<= 1.27 mm / 50 mil) -> PASS
                _seg("u1", "USB2_DP", 1, 0, 5, 10.0, 5, 0.15),
                _seg("u2", "USB2_DM", 1, 0, 5.3, 10.5, 5.3, 0.15),
                # HDMI leg = 120 mm (> 101.6 mm / 4000 mil) -> WARN length limit
                _seg("h1", "HDMI_TX0_P", 1, 0, 10, 120.0, 10, 0.15),
                _seg("h2", "HDMI_TX0_N", 1, 0, 10.3, 120.0, 10.3, 0.15),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("diff_pair_skew", "diff_pair_length_limit")))
        skew_findings = [f for f in r["findings"] if f["check"] == "diff_pair_skew"]
        len_findings = [f for f in r["findings"] if f["check"] == "diff_pair_length_limit"]
        self.assertEqual(len(skew_findings), 1)
        self.assertIn("USB3_TX", skew_findings[0]["net"])
        self.assertEqual(len(len_findings), 1)
        self.assertIn("HDMI_LONG", len_findings[0]["net"])

    # ------------------------------------------------------------------
    # 15-16. Via-to-pad clearance & via DFM limits
    # ------------------------------------------------------------------
    def test_via_pad_clearance_and_dfm_limits(self):
        board = {
            "units": "mm",
            "pads": [
                _pad("p_sig", "SIG_B", 1, 0, 0, 0.6, 0.6),
                _pad("p_th", "SW_TH", 1, 20, 20, 3.0, 3.0),
            ],
            "vias": [
                # Drill intrudes foreign pad -> ERROR
                _via("v_bad", "SIG_A", 0.2, 0.0, d=0.5, hole=0.3),
                # Too small drill + outer pad + annular ring -> ERROR
                _via("v_small", "SIG_C", 10, 10, d=0.20, hole=0.10),
                # Thermal-pad via drill > 0.30 mm -> WARN
                _via("v_th", "SW_TH", 20, 20, d=0.60, hole=0.35),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("via_pad_clearance", "via_dfm_limits")))
        vp = [f for f in r["findings"] if f["check"] == "via_pad_clearance"]
        dfm = [f for f in r["findings"] if f["check"] == "via_dfm_limits"]
        self.assertEqual(len(vp), 1)
        self.assertEqual(vp[0]["severity"], "ERROR")
        self.assertTrue(any(f["details"]["metric"] == "drill" for f in dfm))
        self.assertTrue(any(f["details"]["metric"] == "outer_diameter" for f in dfm))
        self.assertTrue(any(f["details"]["metric"] == "annular_ring" for f in dfm))
        self.assertTrue(any(f["details"]["metric"] == "thermal_via_drill" and f["severity"] == "WARN" for f in dfm))

    # ------------------------------------------------------------------
    # 17-18. Crystal layout & SW/BST via/layer checks
    # ------------------------------------------------------------------
    def test_crystal_and_sw_bst_checks(self):
        board = {
            "units": "mm",
            "tracks": [
                _seg("x1", "XTAL_IN", 1, 0, 0, 12.0, 0, 0.15),
                _seg("sw1", "SW_BUCK1", 1, 0, 5, 5, 5, 0.5),
                _seg("sw2", "SW_BUCK1", 2, 5, 5, 8, 5, 0.5),
            ],
            "vias": [
                _via("vx", "XTAL_IN", 6, 0),
                _via("vsw", "SW_BUCK1", 5, 5),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("crystal_layout_check", "sw_bst_via_check")))
        xtal = [f for f in r["findings"] if f["check"] == "crystal_layout_check"]
        sw = [f for f in r["findings"] if f["check"] == "sw_bst_via_check"]
        self.assertEqual({f["severity"] for f in xtal}, {"ERROR", "WARN"})
        self.assertEqual({f["details"]["kind"] for f in sw}, {"sw_bst_via", "sw_bst_multilayer"})


    # ------------------------------------------------------------------
    # 19. Same-net same-layer overlap (ALL nets incl. power & GND)
    # ------------------------------------------------------------------
    def test_same_net_overlap_subsumed_duplicate_partial_and_clean(self):
        board = {
            "units": "mm",
            "tracks": [
                # +5V_SYS: narrow trace (0.20 mm) subsumed inside wide trace (0.80 mm) -> ERROR
                _seg("p_wide", "+5V_SYS", 1, 0, 0, 10, 0, 0.80),
                _seg("p_narrow", "+5V_SYS", 1, 2, 0.15, 6, 0.15, 0.20),
                # GND: collinear duplicate equal-width trace -> ERROR (not exempted!)
                _seg("g_a", "GND", 1, 0, 5, 8, 5, 0.40),
                _seg("g_b", "GND", 1, 1, 5.01, 7, 5.01, 0.40),
                # SIG_PART: partial parallel edge overlap on signal net (edge_gap=-0.10 < -0.005) -> ERROR
                _seg("s_a", "SIG_PART", 1, 0, 10, 8, 10, 0.40),
                _seg("s_b", "SIG_PART", 1, 2, 10.30, 8, 10.30, 0.40),
                # +3V3: partial parallel edge overlap on power net -> WARN
                _seg("p3_a", "+3V3", 1, 0, 12, 8, 12, 0.40),
                _seg("p3_b", "+3V3", 1, 2, 12.30, 8, 12.30, 0.40),
                # SIG_CLEAN: non-overlapping parallel traces (w=0.40, center_dist=0.80 > 0.40) -> clean
                _seg("c_a", "SIG_CLEAN", 1, 0, 15, 8, 15, 0.40),
                _seg("c_b", "SIG_CLEAN", 1, 0, 15.80, 8, 15.80, 0.40),
                # SIG_SPLICE: collinear endpoint-to-endpoint (overlap=0) -> clean
                _seg("sp_a", "SIG_SPLICE", 1, 0, 20, 5, 20, 0.30),
                _seg("sp_b", "SIG_SPLICE", 1, 5, 20, 10, 20, 0.30),
                # SIG_DUP_ID: identical segment ID -> skipped
                _seg("dup_id", "SIG_DUP_ID", 1, 0, 25, 6, 25, 0.30),
                _seg("dup_id", "SIG_DUP_ID", 1, 0, 25, 6, 25, 0.30),
                # SIG_DIFF_LAYER: same XY but different layers -> clean
                _seg("dl_a", "SIG_DIFF_LAYER", 1, 0, 30, 8, 30, 0.50),
                _seg("dl_b", "SIG_DIFF_LAYER", 2, 0, 30, 8, 30, 0.50),
                # SIG_ANGLED: angle diff ~10 deg (> 5 deg) -> clean
                _seg("ang_a", "SIG_ANGLED", 1, 0, 35, 8, 35, 0.40),
                _seg("ang_b", "SIG_ANGLED", 1, 0, 35, 8, 36.4, 0.40),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("same_net_overlap",)))
        by_net = {f["net"]: f for f in r["findings"]}
        self.assertEqual(set(by_net.keys()), {"+5V_SYS", "+3V3", "GND", "SIG_PART"})
        self.assertEqual(by_net["+5V_SYS"]["severity"], "ERROR")
        self.assertEqual(by_net["+5V_SYS"]["details"]["kind"], "subsumed_narrow_under_wide")
        self.assertEqual(by_net["GND"]["severity"], "ERROR")
        self.assertEqual(by_net["GND"]["details"]["kind"], "collinear_duplicate")
        self.assertEqual(by_net["SIG_PART"]["severity"], "ERROR")
        self.assertEqual(by_net["SIG_PART"]["details"]["kind"], "partial_parallel_overlap")
        self.assertAlmostEqual(by_net["SIG_PART"]["details"]["edge_gap_mm"], -0.10, places=3)
        self.assertIn("edge_gap=-0.100 mm", by_net["SIG_PART"]["message"])
        self.assertEqual(by_net["+3V3"]["severity"], "WARN")
        self.assertEqual(by_net["+3V3"]["details"]["kind"], "partial_parallel_overlap")

    def test_power_neckdown_tightened_vs_signal_unchanged(self):
        board = {
            "units": "mm",
            "pads": [
                _pad("p_5v_bad", "+5V_SYS", 1, 0, 0, 0.4, 0.4),
                _pad("p_3v_ok", "+3V3", 1, 0, 5, 0.4, 0.4),
                _pad("p_sig", "SPI_MOSI", 1, 0, 10, 0.4, 0.4),
            ],
            "tracks": [
                # Power rail: 50 mil (1.27 mm) narrowed exit (> 0.8 mm default) -> ERROR
                _seg("p5_neck", "+5V_SYS", 1, 0, 0, 1.27, 0, 0.25),
                _seg("p5_main", "+5V_SYS", 1, 1.27, 0, 12.0, 0, 0.80),
                # Power rail: 20 mil (0.508 mm) narrowed exit (<= 0.8 mm default) -> EXEMPT
                _seg("p3_neck", "+3V3", 1, 0, 5, 0.508, 5, 0.25),
                _seg("p3_main", "+3V3", 1, 0.508, 5, 12.0, 5, 0.80),
                # Signal net: 50 mil (1.27 mm) neckdown (<= 1.5 mm signal default) -> EXEMPT
                _seg("sig_neck", "SPI_MOSI", 1, 0, 10, 1.27, 10, 0.15),
                _seg("sig_main", "SPI_MOSI", 1, 1.27, 10, 12.0, 10, 0.30),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_width_uniformity",)))
        by_net = {f["net"]: f for f in r["findings"]}
        self.assertEqual(set(by_net.keys()), {"+5V_SYS"})
        self.assertEqual(by_net["+5V_SYS"]["severity"], "ERROR")
        self.assertEqual(by_net["+5V_SYS"]["details"]["segment_ids"], ["p5_neck"])

    def test_text_report_prioritizes_power_width_errors_when_truncated(self):
        findings = [
            {
                "check": "bad_angle",
                "severity": "WARN",
                "net": f"SIG_{i}",
                "layer": "1",
                "message": f"warn {i}",
                "coords_mm": [],
                "details": {},
            }
            for i in range(60)
        ]
        findings.append(
            {
                "check": "trace_width_uniformity",
                "severity": "ERROR",
                "net": "+5V_SYS",
                "layer": "1",
                "message": "critical power neckdown",
                "coords_mm": [],
                "details": {"net_class": "power"},
            }
        )
        report = {
            "units_detected": "mm",
            "stats": {"tracks": 61, "vias": 0, "pads": 0, "diff_pairs": 0, "nets": 61},
            "summary": {"totals": {"ERROR": 1, "WARN": 60, "INFO": 0}, "by_check": {}, "passed": False},
            "findings": findings,
        }
        txt = gc.format_text_report(report, max_print=10)
        self.assertIn("[ERROR] [trace_width_uniformity] critical power neckdown", txt)
        self.assertIn("Findings (10/61 shown):", txt)
        first_finding_line = [ln for ln in txt.splitlines() if ln.strip().startswith("[")][0]
        self.assertIn("critical power neckdown", first_finding_line)

    # ------------------------------------------------------------------
    # 20. Grouped output never hides a category + --out-json + --only/--group
    # ------------------------------------------------------------------
    def test_grouped_output_never_hides_category_and_out_json(self):
        findings = [
            {
                "check": "bad_angle",
                "severity": "WARN",
                "net": f"SIG_{i}",
                "layer": "1",
                "message": f"angle warn {i}",
                "coords_mm": [],
                "details": {},
            }
            for i in range(60)
        ]
        findings.append(
            {
                "check": "same_net_overlap",
                "severity": "ERROR",
                "net": "+5V_SYS",
                "layer": "1",
                "message": "subsumed narrow trace",
                "coords_mm": [],
                "details": {"kind": "subsumed_narrow_under_wide"},
            }
        )
        report = {
            "units_detected": "mm",
            "stats": {"tracks": 61, "vias": 0, "pads": 0, "diff_pairs": 0, "nets": 61},
            "summary": {
                "totals": {"ERROR": 1, "WARN": 60, "INFO": 0},
                "by_check": {
                    "bad_angle": {"ERROR": 0, "WARN": 60, "INFO": 0},
                    "same_net_overlap": {"ERROR": 1, "WARN": 0, "INFO": 0},
                },
                "passed": False,
            },
            "findings": findings,
        }
        txt_full = gc.format_text_report(report)
        self.assertIn("[bad_angle] (60/60 shown):", txt_full)
        self.assertNotIn("more in bad_angle", txt_full)
        txt = gc.format_text_report(report, max_print=0, max_per_check=3)
        self.assertIn("[same_net_overlap] (1/1 shown):", txt)
        self.assertIn("[bad_angle] (3/60 shown):", txt)
        self.assertIn("... (57 more in bad_angle;", txt)

        # CLI --out-json writes full untruncated JSON and --only/--group filter properly
        board = {
            "units": "mm",
            "tracks": [
                _seg("p_wide", "+5V_SYS", 1, 0, 0, 10, 0, 0.80),
                _seg("p_narrow", "+5V_SYS", 1, 2, 0.1, 6, 0.1, 0.20),
                _seg("a1", "LED_CTRL", 1, 0, 5, 5, 5, 0.15),
                _seg("a2", "LED_CTRL", 1, 5, 5, 5, 10, 0.15),
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            in_path = Path(tmp) / "board.json"
            out_path = Path(tmp) / "out.json"
            in_path.write_text(json.dumps(board), encoding="utf-8")
            proc = subprocess.run(
                [sys.executable, str(SCRIPT_PATH), str(in_path), "--group", "overlap", "--out-json", str(out_path)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 1)
            saved = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertEqual(saved["summary"]["by_check"]["same_net_overlap"]["ERROR"], 1)
            self.assertEqual(saved["summary"]["by_check"]["bad_angle"]["WARN"], 0)

            proc_only = subprocess.run(
                [sys.executable, str(SCRIPT_PATH), str(in_path), "--only", "bad_angle"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc_only.returncode, 0)
            self.assertIn("[bad_angle] (1/1 shown):", proc_only.stdout)
            self.assertNotIn("[same_net_overlap] (", proc_only.stdout)

            proc_bad = subprocess.run(
                [sys.executable, str(SCRIPT_PATH), str(in_path), "--group", "nonexistent"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc_bad.returncode, 2)

    # ------------------------------------------------------------------
    # 21. trace_width_uniformity severity ranking (|delta_mm| * run_length_mm)
    # ------------------------------------------------------------------
    def test_trace_width_uniformity_ranks_by_delta_times_length(self):
        board = {
            "units": "mm",
            "tracks": [
                # +5V_SYS: nominal 0.381 mm, long severe neck-down 0.269 mm x 5.10 mm (score ~ 0.5712)
                _seg("p5_main", "+5V_SYS", 1, 0, 0, 20, 0, 0.381),
                _seg("p5_neck", "+5V_SYS", 1, 20, 0, 25.10, 0, 0.269),
                # +3V3: nominal 0.381 mm, short neck-down 0.269 mm x 1.00 mm (score ~ 0.112)
                _seg("p3_main", "+3V3", 1, 0, 5, 20, 5, 0.381),
                _seg("p3_neck", "+3V3", 1, 20, 5, 21.00, 5, 0.269),
                # SIG_SHORT: nominal 0.20 mm, wide jump 0.50 mm x 0.50 mm (score ~ 0.15)
                _seg("s_main", "SIG_SHORT", 1, 0, 10, 20, 10, 0.20),
                _seg("s_jump", "SIG_SHORT", 1, 20, 10, 20.50, 10, 0.50),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_width_uniformity",)))
        self.assertEqual(r["findings"][0]["net"], "+5V_SYS")
        self.assertGreater(
            r["findings"][0]["details"]["severity_score"],
            r["findings"][1]["details"]["severity_score"],
        )

    # ------------------------------------------------------------------
    # 22. Multi-layer narrow/wide parallel power bridge (closed_loop Pass B)
    # ------------------------------------------------------------------
    def test_parallel_power_width_mismatch_loop_and_exemptions(self):
        board = {
            "units": "mm",
            "tracks": [
                # +5V_SYS: 2-node via-bridged loop with wide L1 (0.50 mm) and narrow L2 (0.25 mm) -> WARN
                _seg("w1", "+5V_SYS", 1, 0, 0, 10, 0, 0.50),
                _seg("n1", "+5V_SYS", 2, 0, 0, 10, 0, 0.25),
                # +3V3: 2-node via-bridged loop with balanced widths (0.50 mm vs 0.48 mm, ratio 0.96 >= 0.85) -> EXEMPT
                _seg("b1", "+3V3", 1, 0, 10, 10, 10, 0.50),
                _seg("b2", "+3V3", 2, 0, 10, 10, 10, 0.48),
                # +1V8: 3-via stitching mesh across layers -> EXEMPT
                _seg("m1", "+1V8", 1, 0, 20, 5, 20, 0.50),
                _seg("m2", "+1V8", 1, 5, 20, 10, 20, 0.50),
                _seg("m3", "+1V8", 2, 0, 20, 5, 20, 0.25),
                _seg("m4", "+1V8", 2, 5, 20, 10, 20, 0.50),
            ],
            "vias": [
                _via("v5_a", "+5V_SYS", 0, 0),
                _via("v5_b", "+5V_SYS", 10, 0),
                _via("v3_a", "+3V3", 0, 10),
                _via("v3_b", "+3V3", 10, 10),
                _via("v1_a", "+1V8", 0, 20),
                _via("v1_b", "+1V8", 5, 20),
                _via("v1_c", "+1V8", 10, 20),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("closed_loop",), include_power_loops=False))
        by_net = {f["net"]: f for f in r["findings"]}
        self.assertEqual(set(by_net.keys()), {"+5V_SYS"})
        self.assertEqual(by_net["+5V_SYS"]["severity"], "WARN")
        self.assertEqual(by_net["+5V_SYS"]["details"]["loop_type"], "parallel_power_width_mismatch_loop")

    # ------------------------------------------------------------------
    # 23. via_dfm_limits annular ring rounding tolerance (0.0991 vs 0.08)
    # ------------------------------------------------------------------
    def test_via_dfm_limits_annular_ring_rounding_tolerance(self):
        board = {
            "units": "mm",
            "vias": [
                # Imperial-to-metric rounding: annular = 0.5 * (0.4982 - 0.3000) = 0.0991 mm -> PASS
                _via("v_round", "SIG_A", 0, 0, d=0.4982, hole=0.3000),
                # Real DFM violation: annular = 0.5 * (0.460 - 0.300) = 0.080 mm -> ERROR
                _via("v_bad", "SIG_B", 5, 0, d=0.460, hole=0.300),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("via_dfm_limits",)))
        self.assertEqual(len(r["findings"]), 1)
        self.assertEqual(r["findings"][0]["net"], "SIG_B")
        self.assertEqual(r["findings"][0]["severity"], "ERROR")
        self.assertEqual(r["findings"][0]["details"]["metric"], "annular_ring")

    # ------------------------------------------------------------------
    # 24. Tightened usb3 regex: NFC CI522_TX does not false-match usb3
    # ------------------------------------------------------------------
    def test_nfc_tx_not_flagged_as_usb3_skew_or_via_limit(self):
        board = {
            "units": "mm",
            "diffPairs": [
                {"name": "CI522_TX", "positiveNet": "CI522_TX1", "negativeNet": "CI522_TX2"},
                {"name": "USB3_TX", "positiveNet": "SSTX1_P", "negativeNet": "SSTX1_N"},
            ],
            "tracks": [
                # NFC 13.56 MHz pair: skew 0.5 mm (> 0.127 mm USB3, <= 1.27 mm default) -> PASS
                _seg("n1", "CI522_TX1", 1, 0, 0, 10.0, 0, 0.25),
                _seg("n2", "CI522_TX2", 1, 0, 0.5, 10.5, 0.5, 0.25),
                # Real USB3 pair: skew 0.5 mm (> 0.127 mm) -> ERROR
                _seg("u1", "SSTX1_P", 1, 0, 5, 10.0, 5, 0.15),
                _seg("u2", "SSTX1_N", 1, 0, 5.3, 10.5, 5.3, 0.15),
            ],
            "vias": [
                *[_via(f"nv{i}", "CI522_TX1", i * 3, 2) for i in range(3)],
                *[_via(f"nv2_{i}", "CI522_TX2", i * 3, 2.5) for i in range(3)],
                *[_via(f"uv{i}", "SSTX1_P", i * 3, 7) for i in range(3)],
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("diff_pair_skew", "signal_via_count_limit")))
        skew_nets = [f["net"] for f in r["findings"] if f["check"] == "diff_pair_skew"]
        via_nets = [f["net"] for f in r["findings"] if f["check"] == "signal_via_count_limit"]
        self.assertEqual(len(skew_nets), 1)
        self.assertIn("USB3_TX", skew_nets[0])
        self.assertEqual(via_nets, ["SSTX1_P"])

    # ------------------------------------------------------------------
    # 25. --rules-manifest overrides diff_pair_skew, net_classes & RF/keepout exemptions
    # ------------------------------------------------------------------
    def test_rules_manifest_overrides_and_exemptions(self):
        board = {
            "units": "mm",
            "diffPairs": [
                {"name": "CI522_TX", "positiveNet": "CI522_TX1", "negativeNet": "CI522_TX2"},
            ],
            "tracks": [
                # CI522_TX skew = 2.0 mm (<= 5.0 mm nfc_13m56 manifest override -> PASS)
                _seg("n1", "CI522_TX1", 1, 0, 0, 20.0, 0, 0.25),
                _seg("n2", "CI522_TX2", 1, 0, 0.5, 22.0, 0.5, 0.25),
                # BLE_ANT intentional meander with 90-deg corner -> exempt via rf_nets
                _seg("rf1", "BLE_ANT", 1, 0, 10, 5, 10, 0.30),
                _seg("rf2", "BLE_ANT", 1, 5, 10, 5, 15, 0.30),
                # HF coil trace inside keepout bbox with 90-deg corner -> exempt via keepout_zones
                _seg("hf1", "HF_COIL_A", 1, 15, 15, 20, 15, 0.30),
                _seg("hf2", "HF_COIL_A", 1, 20, 15, 20, 20, 0.30),
                # V_SENSE_ADC declared signal (overrides POWER_NET_RE? No, checks non-power class)
                _seg("vs1", "VIN_SENSE", 1, 0, 30, 10, 30, 0.15),
                _seg("vs2", "VIN_SENSE", 1, 10, 30, 12, 30, 0.30),
            ],
        }
        manifest = {
            "version": 1,
            "net_classes": {
                "signal": ["VIN_SENSE"],
                "power": ["CUSTOM_RAIL"],
            },
            "diff_pairs": {
                "CI522_TX": {"class": "nfc_13m56", "skew_max_mm": 5.0, "max_vias": None},
            },
            "exemptions": {
                "rf_nets": ["BLE_ANT*"],
                "keepout_zones": [
                    {
                        "name": "HF_NFC_NO_POUR",
                        "kind": "hf_coil_no_pour",
                        "nets": ["HF_COIL_*"],
                        "layers": ["ALL"],
                        "bbox_mm": [10.0, 10.0, 30.0, 30.0],
                        "exempt_checks": ["bad_angle", "narrow_serpentine"],
                    }
                ],
            },
        }
        self.assertFalse(gc.is_power_net("VIN_SENSE", [], ["VIN_SENSE"]))
        self.assertTrue(gc.is_power_net("CUSTOM_RAIL", ["CUSTOM_RAIL"], ["VIN_SENSE"]))

        with tempfile.TemporaryDirectory() as tmp:
            board_path = Path(tmp) / "board.json"
            manifest_path = Path(tmp) / "rules_manifest.json"
            board_path.write_text(json.dumps(board), encoding="utf-8")
            manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
            proc = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT_PATH),
                    str(board_path),
                    "--rules-manifest",
                    str(manifest_path),
                    "--only",
                    "diff_pair_skew,bad_angle,trace_width_uniformity",
                    "--json",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr + proc.stdout)
            report = json.loads(proc.stdout)
            self.assertEqual(report["summary"]["by_check"]["diff_pair_skew"]["ERROR"], 0)
            self.assertEqual(report["summary"]["by_check"]["bad_angle"]["WARN"], 0)
            self.assertEqual(report["summary"]["by_check"]["bad_angle"]["ERROR"], 0)
            # VIN_SENSE declared signal -> trace_width_uniformity classifies it as signal (not power)
            tw_findings = [f for f in report["findings"] if f["check"] == "trace_width_uniformity" and f["net"] == "VIN_SENSE"]
            self.assertTrue(all(f["details"]["net_class"] == "signal" for f in tw_findings))

        # With report_info=True, exempted findings are downgraded to INFO with exempted_by metadata
        r_info = gc.run_audit(
            board,
            gc.CheckConfig(
                enabled_checks=("bad_angle",),
                rules_manifest=manifest,
                report_info=True,
            ),
        )
        self.assertTrue(any(f["severity"] == "INFO" and f["details"].get("exempted_by") == "manifest:exemptions.rf_nets" for f in r_info["findings"]))
        self.assertTrue(any(f["severity"] == "INFO" and f["details"].get("exempted_by") == "manifest:keepout:HF_NFC_NO_POUR" for f in r_info["findings"]))

    def test_via_fanout_neckdown_guardrails_and_teardrop(self):
        # 1. BGA inner-layer fanout via in dense via field (ordinary signal) -> EXEMPT as via_fanout_neckdown
        board_bga = {
            "units": "mm",
            "tracks": [
                _seg("s1", "SIG_GPIO1", "In1.Cu", 0.0, 0.0, 0.8, 0.0, w=0.16),
                _seg("s2", "SIG_GPIO1", "In1.Cu", 0.8, 0.0, 10.8, 0.0, w=0.20),
            ],
            "vias": [
                _via("v0", "SIG_GPIO1", 0.0, 0.0, d=0.45, hole=0.25),
                _via("v1", "OTHER1", 0.8, 0.0, d=0.45, hole=0.25),
                _via("v2", "OTHER2", 0.0, 0.8, d=0.45, hole=0.25),
            ],
            "pads": [
                _pad("p_bga", "SIG_GPIO1", "Top", 0.0, 0.0, w=0.35, h=0.35),
            ],
        }
        r_bga = gc.run_audit(board_bga, gc.CheckConfig(enabled_checks=("trace_width_uniformity",), report_info=True))
        self.assertEqual(r_bga["summary"]["by_check"]["trace_width_uniformity"]["WARN"], 0)
        self.assertEqual(r_bga["summary"]["by_check"]["trace_width_uniformity"]["ERROR"], 0)
        self.assertTrue(any(f["severity"] == "INFO" and f["details"].get("exempt_reason") == "via_fanout_neckdown" for f in r_bga["findings"]))

        # 2. Isolated mid-trunk via (no nearby pad, no dense via field) -> NOT exempted (WARN)
        board_iso = {
            "units": "mm",
            "tracks": [
                _seg("s1", "SIG_MID", "Top", 0.0, 0.0, 5.0, 0.0, w=0.20),
                _seg("s2", "SIG_MID", "Top", 5.0, 0.0, 5.8, 0.0, w=0.16),
                _seg("s3", "SIG_MID", "Bottom", 5.0, 0.0, 15.0, 0.0, w=0.20),
            ],
            "vias": [
                _via("v0", "SIG_MID", 5.0, 0.0, d=0.45, hole=0.25),
            ],
            "pads": [],
        }
        r_iso = gc.run_audit(board_iso, gc.CheckConfig(enabled_checks=("trace_width_uniformity",)))
        self.assertEqual(r_iso["summary"]["by_check"]["trace_width_uniformity"]["WARN"], 1)

        # 3. Double-sided narrow neck across via (1.2 + 1.2 = 2.4 mm > 1.5 mm) -> NOT exempted
        board_dbl = {
            "units": "mm",
            "tracks": [
                _seg("t1", "SIG_DBL", "Top", 0.0, 0.0, 1.2, 0.0, w=0.16),
                _seg("t2", "SIG_DBL", "Top", 1.2, 0.0, 11.2, 0.0, w=0.20),
                _seg("b1", "SIG_DBL", "Bottom", 0.0, 0.0, -1.2, 0.0, w=0.16),
                _seg("b2", "SIG_DBL", "Bottom", -1.2, 0.0, -11.2, 0.0, w=0.20),
            ],
            "vias": [
                _via("v0", "SIG_DBL", 0.0, 0.0, d=0.45, hole=0.25),
            ],
            "pads": [
                _pad("p0", "SIG_DBL", "Top", 0.5, 0.0, w=0.4, h=0.4),
            ],
        }
        r_dbl = gc.run_audit(board_dbl, gc.CheckConfig(enabled_checks=("trace_width_uniformity",)))
        # Bottom side has no pad on Bottom and cross-via cumulative length is 2.4 mm > 1.5 mm -> WARN
        self.assertGreaterEqual(r_dbl["summary"]["by_check"]["trace_width_uniformity"]["WARN"], 1)

        # 4. Power & HS nets NEVER get via_fanout_neckdown by default (both report ERROR)
        board_crit = {
            "units": "mm",
            "tracks": [
                _seg("p1", "+3V3", "In1.Cu", 0.0, 0.0, 0.6, 0.0, w=0.40),
                _seg("p2", "+3V3", "In1.Cu", 0.6, 0.0, 10.6, 0.0, w=0.50),
                _seg("h1", "USB_DP", "In1.Cu", 0.0, 5.0, 0.6, 5.0, w=0.16),
                _seg("h2", "USB_DP", "In1.Cu", 0.6, 5.0, 10.6, 5.0, w=0.20),
            ],
            "vias": [
                _via("vp", "+3V3", 0.0, 0.0, d=0.45, hole=0.25),
                _via("vh", "USB_DP", 0.0, 5.0, d=0.45, hole=0.25),
            ],
            "pads": [
                _pad("pp", "+3V3", "Top", 0.5, 0.0, w=0.6, h=0.6),
                _pad("ph", "USB_DP", "Top", 0.5, 5.0, w=0.4, h=0.4),
            ],
        }
        r_crit = gc.run_audit(board_crit, gc.CheckConfig(enabled_checks=("trace_width_uniformity",)))
        self.assertEqual(r_crit["summary"]["by_check"]["trace_width_uniformity"]["ERROR"], 2)

        # 5. Extreme thinning (< 0.75 * nominal) on fanout via -> NOT exempted
        board_thin = {
            "units": "mm",
            "tracks": [
                _seg("s1", "SIG_THIN", "In1.Cu", 0.0, 0.0, 0.6, 0.0, w=0.10),
                _seg("s2", "SIG_THIN", "In1.Cu", 0.6, 0.0, 10.6, 0.0, w=0.20),
            ],
            "vias": [
                _via("v0", "SIG_THIN", 0.0, 0.0, d=0.45, hole=0.25),
            ],
            "pads": [
                _pad("p0", "SIG_THIN", "Top", 0.5, 0.0, w=0.4, h=0.4),
            ],
        }
        r_thin = gc.run_audit(board_thin, gc.CheckConfig(enabled_checks=("trace_width_uniformity",)))
        self.assertEqual(r_thin["summary"]["by_check"]["trace_width_uniformity"]["WARN"], 1)

        # 6. Short teardrop widening step (<= 0.8 mm touching pad) -> EXEMPT as teardrop_step
        board_td = {
            "units": "mm",
            "tracks": [
                _seg("s1", "SIG_TD", "Top", 0.0, 0.0, 0.5, 0.0, w=0.30),
                _seg("s2", "SIG_TD", "Top", 0.5, 0.0, 10.5, 0.0, w=0.20),
            ],
            "vias": [],
            "pads": [
                _pad("p0", "SIG_TD", "Top", 0.0, 0.0, w=0.6, h=0.6),
            ],
        }
        r_td = gc.run_audit(board_td, gc.CheckConfig(enabled_checks=("trace_width_uniformity",), report_info=True))
        self.assertEqual(r_td["summary"]["by_check"]["trace_width_uniformity"]["WARN"], 0)
        self.assertTrue(any(f["severity"] == "INFO" and f["details"].get("exempt_reason") == "teardrop_step" for f in r_td["findings"]))

        # 7. Below explicit min width (beyond width_tol_mm=0.02) -> ALWAYS ERROR even on fanout via
        r_min = gc.run_audit(
            board_bga,
            gc.CheckConfig(enabled_checks=("trace_width_uniformity",), min_width_rules=[("SIG_*", 0.19)]),
        )
        self.assertEqual(r_min["summary"]["by_check"]["trace_width_uniformity"]["ERROR"], 1)

    def test_mounting_hole_screw_head_pad_trace_and_washer(self):
        # M3 mounting hole (drill=3.2 mm -> ISO pan-head Ø6.0 mm, R=3.0 mm; flat washer Ø7.0 mm, R=3.5 mm)
        board = {
            "units": "mm",
            "mounting_holes": [
                {"id": "MH1", "x": 10.0, "y": 10.0, "drill_mm": 3.2, "net": "GND", "plated": True},
            ],
            "pads": [
                # Collides with pan head (edge at 12.7 vs head edge 13.0 -> clearance -0.3 mm) -> ERROR
                {**_pad("p_hit", "3V3", "Top", 13.2, 10.0, w=1.0, h=1.0), "comp": "R1", "num": "1"},
                # Foreign net too close (edge at 13.3 vs head edge 13.0 -> clearance 0.3 mm < 0.5) -> ERROR
                {**_pad("p_tight", "SIG_A", "Top", 13.8, 10.0, w=1.0, h=1.0), "comp": "R2", "num": "1"},
                # Same-net GND pad from another comp within 0.5 mm (torque crack risk) -> WARN
                {**_pad("p_gnd", "GND", "Top", 10.0, 13.8, w=1.0, h=1.0), "comp": "C1", "num": "1"},
                # Safe for bare pan head (edge at 13.7 -> clearance 0.7 mm), but too close for Ø7.0 mm washer (0.2 mm)!
                {**_pad("p_washer_edge", "SIG_B", "Top", 14.2, 10.0, w=1.0, h=1.0), "comp": "R3", "num": "1"},
            ],
            "tracks": [
                # Outer-layer foreign trace running under screw head -> ERROR
                _seg("t_top", "SPI_CLK", "Top", 5.0, 12.5, 15.0, 12.5, w=0.2),
                # Inner-layer trace under screw head -> NOT flagged for mechanical head crush
                _seg("t_in", "SPI_MOSI", "In1.Cu", 5.0, 12.5, 15.0, 12.5, w=0.2),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("mounting_hole_screw_head_clearance",)))
        self.assertEqual(r["stats"]["mounting_holes"], 1)
        by_kind = {f["details"]["kind"]: f for f in r["findings"]}
        self.assertEqual(by_kind["screw_head_pad_collision"]["severity"], "ERROR")
        self.assertEqual(by_kind["screw_head_pad_clearance"]["severity"], "ERROR")
        self.assertEqual(by_kind["screw_head_same_net_pad_tight"]["severity"], "WARN")
        self.assertEqual(by_kind["screw_head_trace_under_head"]["severity"], "ERROR")
        # p_washer_edge and inner-layer trace must NOT be flagged in default pan-head mode
        flagged_pads = {f["details"].get("pad_id") for f in r["findings"]}
        flagged_segs = {f["details"].get("segment_id") for f in r["findings"]}
        self.assertNotIn("p_washer_edge", flagged_pads)
        self.assertNotIn("t_in", flagged_segs)

        # With --screw-include-washer (M3 washer Ø7.0 mm, R=3.5 mm), p_washer_edge is now caught as ERROR!
        r_w = gc.run_audit(
            board,
            gc.CheckConfig(
                enabled_checks=("mounting_hole_screw_head_clearance",),
                screw_include_washer=True,
            ),
        )
        flagged_pads_w = {f["details"].get("pad_id") for f in r_w["findings"]}
        self.assertIn("p_washer_edge", flagged_pads_w)

    def test_mounting_hole_auto_detect_npth_and_connector_tab_exempt(self):
        board = {
            "units": "mm",
            "pads": [
                # NPTH mounting hole with empty net in pads[] -> MUST be auto-detected
                {"id": "h1_pad", "net": "", "layer": "Multi", "x": 20.0, "y": 20.0, "w": 3.2, "h": 3.2, "hole": 3.2, "comp": "H1", "num": "1"},
                # Signal pad colliding with H1's M3 screw head (R=3.0 mm)
                {**_pad("p_u1", "UART_TX", "Top", 22.5, 20.0, w=0.8, h=0.8), "comp": "U1", "num": "1"},
                # Multi-pin connector J1 shield leg (drill=2.0 mm, 3 pads on J1) -> MUST NOT trigger false mounting hole
                {"id": "j1_sh1", "net": "GND", "layer": "Multi", "x": 50.0, "y": 20.0, "w": 2.6, "h": 2.6, "hole": 2.0, "comp": "J1", "num": "S1"},
                {**_pad("j1_p1", "VBUS", "Top", 52.0, 20.0, w=0.6, h=0.6), "comp": "J1", "num": "1"},
                {**_pad("j1_p2", "USB_DP", "Top", 52.8, 20.0, w=0.6, h=0.6), "comp": "J1", "num": "2"},
            ],
            "tracks": [],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("mounting_hole_screw_head_clearance",)))
        self.assertEqual(r["stats"]["mounting_holes"], 1)
        self.assertEqual(r["summary"]["by_check"]["mounting_hole_screw_head_clearance"]["ERROR"], 1)
        self.assertEqual(r["findings"][0]["details"]["pad_id"], "p_u1")

    def test_mounting_hole_single_side_and_component_body(self):
        board = {
            "units": "mm",
            "mounting_holes": [
                {"id": "MH_TOP", "x": 10.0, "y": 10.0, "drill_mm": 2.2, "screw_size": "M2", "sides": "top"},
            ],
            "pads": [
                # Bottom-side SMD pad under top-only screw head -> NOT flagged
                {**_pad("p_bot", "SIG_BOT", "Bottom", 11.5, 10.0, w=0.8, h=0.8), "comp": "R9", "num": "1"},
            ],
            "components": [
                # Top-side tall cap body overlapping M2 head (Ø4.0 mm, R=2.0 mm) -> ERROR
                {"ref": "C_BULK", "layer": "Top", "x": 13.0, "y": 10.0, "width": 3.0, "height": 3.0},
            ],
            "tracks": [],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("mounting_hole_screw_head_clearance",)))
        self.assertEqual(r["summary"]["by_check"]["mounting_hole_screw_head_clearance"]["ERROR"], 1)
        self.assertEqual(r["findings"][0]["details"]["kind"], "screw_head_component_collision")
        self.assertEqual(r["findings"][0]["details"]["component"], "C_BULK")

    # ------------------------------------------------------------------
    # 27. bad_angle fiber-weave mitigation zig-zag exemption (7°-35° HS diff pairs)
    # ------------------------------------------------------------------
    def test_bad_angle_fiber_weave_zigzag_exemption(self):
        # 10 deg zig-zag: (0,0)->(5,0)->(15, 1.763)->(25, 0)->(30, 0)
        # Bends: 170 deg, 160 deg, 170 deg (all obtuse >= 110 deg, oblique segs at 10 deg)
        dy = 10.0 * math.tan(math.radians(10.0))
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB3_TX", "pos": "USB3_TX_P", "neg": "USB3_TX_N"}],
            "tracks": [
                # High-speed diff pair zig-zag -> EXEMPT (0 WARN/ERROR, INFO when report_info=True)
                _seg("hs1", "USB3_TX_P", "Top", 0.0, 0.0, 5.0, 0.0, 0.12),
                _seg("hs2", "USB3_TX_P", "Top", 5.0, 0.0, 15.0, dy, 0.12),
                _seg("hs3", "USB3_TX_P", "Top", 15.0, dy, 25.0, 0.0, 0.12),
                _seg("hs4", "USB3_TX_P", "Top", 25.0, 0.0, 30.0, 0.0, 0.12),
                # Ordinary non-HS net with same zig-zag -> STILL flagged as WARN (non_45_bend)
                _seg("g1", "GPIO_1", "Top", 0.0, 10.0, 5.0, 10.0, 0.20),
                _seg("g2", "GPIO_1", "Top", 5.0, 10.0, 15.0, 10.0 + dy, 0.20),
                _seg("g3", "GPIO_1", "Top", 15.0, 10.0 + dy, 25.0, 10.0, 0.20),
                # High-speed diff pair with 90-deg bend -> STILL flagged as ERROR
                _seg("hs90a", "USB3_TX_N", "Top", 0.0, -5.0, 10.0, -5.0, 0.12),
                _seg("hs90b", "USB3_TX_N", "Top", 10.0, -5.0, 10.0, -15.0, 0.12),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle",)))
        hs_p_findings = [f for f in r["findings"] if f["net"] == "USB3_TX_P"]
        gpio_findings = [f for f in r["findings"] if f["net"] == "GPIO_1"]
        hs_n_findings = [f for f in r["findings"] if f["net"] == "USB3_TX_N"]
        self.assertEqual(len(hs_p_findings), 0)
        self.assertGreaterEqual(len(gpio_findings), 1)
        self.assertTrue(all(f["severity"] == "WARN" for f in gpio_findings))
        self.assertEqual(len(hs_n_findings), 1)
        self.assertEqual(hs_n_findings[0]["severity"], "ERROR")

        # report_info=True logs the exempt zig-zag bends as INFO
        r_info = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle",), report_info=True))
        hs_p_info = [f for f in r_info["findings"] if f["net"] == "USB3_TX_P"]
        self.assertEqual(len(hs_p_info), 3)
        self.assertTrue(all(f["severity"] == "INFO" for f in hs_p_info))
        self.assertTrue(all(f["details"]["kind"] == "fiber_weave_mitigation_angle" for f in hs_p_info))

        # Disabling exemption (--no-fiber-weave-angle-exempt) flags USB3_TX_P zig-zag as ERROR
        r_no_ex = gc.run_audit(
            board,
            gc.CheckConfig(enabled_checks=("bad_angle",), allow_fiber_weave_angles=False),
        )
        hs_p_no_ex = [f for f in r_no_ex["findings"] if f["net"] == "USB3_TX_P"]
        self.assertEqual(len(hs_p_no_ex), 3)
        self.assertTrue(all(f["severity"] == "ERROR" for f in hs_p_no_ex))

    # ------------------------------------------------------------------
    # 28. Check 21: dangling_trace_stub (T/X-junction overshoots, walkback, anchors & exemptions)
    # ------------------------------------------------------------------
    def test_dangling_trace_stub_xcrossing_walkback_tiers_and_exemptions(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB3_TX", "pos": "USB3_TX_P", "neg": "USB3_TX_N"}],
            "pours": [
                # Foreign GND pour on Bottom surrounding BAT -> MUST NOT exempt BAT stub
                {"id": "pour_gnd", "net": "GND", "layer": "Bottom", "bbox": [-15, -5, 15, 15]},
                # Same-net +3V3 polygon pour on Top -> MUST exempt +3V3 trace terminating inside it
                {
                    "id": "pour_3v3",
                    "net": "+3V3",
                    "layer": "Top",
                    "polygon": [[20, 0], [30, 0], [30, 10], [20, 10]],
                },
            ],
            "vias": [
                _via("v_bat1", "BAT", 0.0, 10.0),
                _via("v_bat2", "BAT", 10.0, 0.0),
                _via("v_led1", "LED_CTRL", 0.0, 20.0),
                _via("v_led2", "LED_CTRL", 10.0, 20.0),
                _via("v_aux1", "PWR_AUX", 0.0, 30.0),
                _via("v_aux2", "PWR_AUX", 10.0, 30.0),
                _via("v_u3_1", "USB3_TX_P", 0.0, 40.0),
                _via("v_u3_2", "USB3_TX_P", 10.0, 40.0),
                _via("v_rf1", "RF_FEED", 0.0, 50.0),
                _via("v_rf2", "RF_FEED", 10.0, 50.0),
                _via("v_ant", "BLE_ANT", 0.0, 60.0),
                _via("v_tp", "TP_STUB_1", 0.0, 70.0),
            ],
            "pads": [
                _pad("p_bat_in", "BAT", "Bottom", -10.0, 5.0),
                _pad("p_3v3_in", "+3V3", "Top", 15.0, 5.0),
            ],
            "tracks": [
                # 1) BAT X-crossing overshoot (2.5 mm >= 1.5 mm) surrounded by foreign GND pour -> ERROR
                _seg("bat_diag", "BAT", "Bottom", 0.0, 10.0, 10.0, 0.0, 0.40),
                _seg("bat_horiz", "BAT", "Bottom", -10.0, 5.0, 7.5, 5.0, 0.40),
                # 2) LED_CTRL short T-stub (0.8 mm < 1.5 mm) -> WARN
                _seg("led_main", "LED_CTRL", "Top", 0.0, 20.0, 10.0, 20.0, 0.20),
                _seg("led_stub", "LED_CTRL", "Top", 5.0, 20.0, 5.0, 20.8, 0.20),
                # 3) PWR_AUX 2-segment bent stub (1.0 + 1.0 = 2.0 mm >= 1.5 mm) -> ERROR with both seg IDs
                _seg("aux_main", "PWR_AUX", "Top", 0.0, 30.0, 10.0, 30.0, 0.30),
                _seg("aux_s1", "PWR_AUX", "Top", 5.0, 30.0, 5.0, 31.0, 0.30),
                _seg("aux_s2", "PWR_AUX", "Top", 5.0, 31.0, 6.0, 31.0, 0.30),
                # 4) USB3_TX_P high-speed T-stub (0.5 mm > 0.25 mm) -> ERROR
                _seg("u3_main", "USB3_TX_P", "Top", 0.0, 40.0, 10.0, 40.0, 0.12),
                _seg("u3_stub", "USB3_TX_P", "Top", 5.0, 40.0, 5.0, 40.5, 0.12),
                # 5) RF_FEED stub (0.4 mm > 0.25 mm) -> ERROR (feedline is NOT an open antenna)
                _seg("rf_main", "RF_FEED", "Top", 0.0, 50.0, 10.0, 50.0, 0.25),
                _seg("rf_stub", "RF_FEED", "Top", 5.0, 50.0, 5.0, 50.4, 0.25),
                # 6) +3V3 trace terminating inside same-net +3V3 pour -> EXEMPT (0 findings)
                _seg("v3_ok", "+3V3", "Top", 15.0, 5.0, 25.0, 5.0, 0.40),
                # 7) BLE_ANT open-ended PCB antenna -> EXEMPT by RF_ANTENNA_STUB_EXEMPT_RE
                _seg("ant_arm", "BLE_ANT", "Top", 0.0, 60.0, 15.0, 60.0, 0.50),
                # 8) TP_STUB_1 open trace -> EXEMPT via dangling_stub_exempt_patterns
                _seg("tp_arm", "TP_STUB_1", "Top", 0.0, 70.0, 4.0, 70.0, 0.20),
            ],
        }
        r = gc.run_audit(
            board,
            gc.CheckConfig(
                enabled_checks=("dangling_trace_stub",),
                dangling_stub_exempt_patterns=["TP_STUB_*"],
            ),
        )
        by_net = {f["net"]: f for f in r["findings"]}
        self.assertEqual(set(by_net.keys()), {"BAT", "LED_CTRL", "PWR_AUX", "USB3_TX_P", "RF_FEED"})

        # BAT X-crossing overshoot
        self.assertEqual(by_net["BAT"]["severity"], "ERROR")
        self.assertEqual(by_net["BAT"]["details"]["kind"], "dangling_branch_stub")
        self.assertAlmostEqual(by_net["BAT"]["details"]["stub_length_mm"], 2.5, places=2)
        self.assertEqual(by_net["BAT"]["details"]["tip_mm"], [7.5, 5.0])
        self.assertEqual(by_net["BAT"]["details"]["root_mm"], [5.0, 5.0])
        self.assertEqual(by_net["BAT"]["details"]["segment_ids"], ["bat_horiz"])

        # LED_CTRL short normal stub -> WARN
        self.assertEqual(by_net["LED_CTRL"]["severity"], "WARN")
        self.assertAlmostEqual(by_net["LED_CTRL"]["details"]["stub_length_mm"], 0.8, places=2)

        # PWR_AUX bent 2-segment stub -> ERROR with full walkback length and both segment IDs
        self.assertEqual(by_net["PWR_AUX"]["severity"], "ERROR")
        self.assertAlmostEqual(by_net["PWR_AUX"]["details"]["stub_length_mm"], 2.0, places=2)
        self.assertEqual(set(by_net["PWR_AUX"]["details"]["segment_ids"]), {"aux_s1", "aux_s2"})

        # USB3_TX_P and RF_FEED -> ERROR (> 0.25 mm)
        self.assertEqual(by_net["USB3_TX_P"]["severity"], "ERROR")
        self.assertTrue(by_net["USB3_TX_P"]["details"]["is_critical_net"])
        self.assertEqual(by_net["RF_FEED"]["severity"], "ERROR")

    def test_power_net_re_matches_bat_vcc_suffixes(self) -> None:
        for net in (
            "BAT",
            "BAT+",
            "BAT-",
            "BATT",
            "VBAT",
            "VCC5V",
            "VCC3.3V",
            "3.3V",
            "+5V",
            "LF_AMP_PWR",
            "SYS_VDD",
            "MIXVIN",
            "LDOVIN",
            "DCVIN",
            "MAINVCC",
            "USBVBUS",
            "REGVOUT",
            "AUXVSYS",
        ):
            self.assertTrue(gc.is_power_net(net, []), f"expected power net: {net}")
        for net in ("KEY_A", "LED1", "SPI_MOSI", "USB_DP", "COIL_A", "BLE_ANT", "DEC4_6", "PROVING"):
            self.assertFalse(gc.is_power_net(net, []), f"expected non-power net: {net}")

        # BAT width drop must now be classified as power ERROR (not signal WARN)
        board = {
            "units": "mm",
            "tracks": [
                _seg("b1", "BAT", 1, 0.0, 0.0, 10.0, 0.0, 0.305),
                _seg("b2", "BAT", 1, 10.0, 0.0, 13.0, 0.0, 0.152),
            ],
            "vias": [],
            "pads": [],
        }
        report = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_width_uniformity",)))
        self.assertEqual(report["summary"]["totals"]["ERROR"], 1)
        self.assertEqual(report["findings"][0]["details"]["net_class"], "power")

        # MIXVIN abrupt width jump (0.152 mm -> 0.500 mm) must be power ERROR with width_ratio
        mixvin_board = {
            "units": "mm",
            "tracks": [
                _seg("m1", "MIXVIN", 1, 0.0, 0.0, 9.0, 0.0, 0.152),
                _seg("m2", "MIXVIN", 1, 9.0, 0.0, 10.8, 0.0, 0.500),
            ],
            "vias": [],
            "pads": [_pad("p_u3", "MIXVIN", 1, 10.8, 0.0, 0.6, 0.6)],
        }
        r_mix = gc.run_audit(mixvin_board, gc.CheckConfig(enabled_checks=("trace_width_uniformity",)))
        self.assertEqual(r_mix["summary"]["totals"]["ERROR"], 1)
        self.assertEqual(r_mix["findings"][0]["details"]["net_class"], "power")
        self.assertGreater(r_mix["findings"][0]["details"]["width_ratio"], 3.2)

        # Short pad-adjacent widening (> 2x ratio) on ordinary signal must NOT be exempted as teardrop_step
        abrupt_sig_board = {
            "units": "mm",
            "tracks": [
                _seg("s1", "SIG_ABRUPT", 1, 0.0, 0.0, 8.0, 0.0, 0.152),
                _seg("s2", "SIG_ABRUPT", 1, 8.0, 0.0, 8.5, 0.0, 0.500),
            ],
            "vias": [],
            "pads": [_pad("p_sig", "SIG_ABRUPT", 1, 8.5, 0.0, 0.6, 0.6)],
        }
        r_sig = gc.run_audit(
            abrupt_sig_board,
            gc.CheckConfig(enabled_checks=("trace_width_uniformity",), report_info=True),
        )
        self.assertEqual(r_sig["summary"]["by_check"]["trace_width_uniformity"]["WARN"], 1)
        self.assertEqual(r_sig["summary"]["by_check"]["trace_width_uniformity"]["INFO"], 0)


    def test_false_positive_fixes_spatial_pours_angles_collinear_and_diff_aggregation(self) -> None:
        # 1. power_plane_via_transition spatial containment: outside pour -> 0, inside pour -> 1
        pour_board = {
            "units": "mm",
            "diffPairs": [{"name": "USB", "positiveNet": "USB_DP", "negativeNet": "USB_DM"}],
            "pours": [
                {"id": "p_5v", "net": "+5V_SYS", "layer": 16, "bbox": [20.0, 20.0, 30.0, 30.0]},
            ],
            "tracks": [
                _seg("t_out1", "USB_DP", 1, 0, 0, 5, 0),
                _seg("t_out2", "USB_DP", 16, 5, 0, 10, 0),
                _seg("t_in1", "USB_DM", 1, 20, 25, 25, 25),
                _seg("t_in2", "USB_DM", 16, 25, 25, 30, 25),
            ],
            "vias": [
                _via("v_out", "USB_DP", 5, 0),
                _via("v_in", "USB_DM", 25, 25),
            ],
        }
        r_pour = gc.run_audit(pour_board, gc.CheckConfig(enabled_checks=("power_plane_via_transition",)))
        self.assertEqual(len(r_pour["findings"]), 1)
        self.assertEqual(r_pour["findings"][0]["net"], "USB_DM")
        self.assertTrue(r_pour["findings"][0]["details"]["pour_geometry_present"])

        # 2. dangling_trace_stub: geometryless pour export downgrades power branch to WARN, keeps HS ERROR
        stub_board = {
            "units": "mm",
            "diffPairs": [{"name": "U3", "positiveNet": "U3_TXP", "negativeNet": "U3_TXM"}],
            "pours": [{"id": "gnd_l1", "net": "GND", "layer": 1}],
            "vias": [
                _via("vp1", "+5V_AUX", 0, 0),
                _via("vp2", "+5V_AUX", 10, 0),
                _via("vu1", "U3_TXP", 0, 10),
                _via("vu2", "U3_TXP", 10, 10),
            ],
            "tracks": [
                _seg("pmain", "+5V_AUX", 1, 0, 0, 10, 0, 0.3),
                _seg("pbranch", "+5V_AUX", 1, 5, 0, 5, 3.0, 0.3),
                _seg("umain", "U3_TXP", 1, 0, 10, 10, 10, 0.15),
                _seg("ustub", "U3_TXP", 1, 5, 10, 5, 10.6, 0.15),
            ],
        }
        r_stub = gc.run_audit(stub_board, gc.CheckConfig(enabled_checks=("dangling_trace_stub",)))
        by_net = {f["net"]: f for f in r_stub["findings"]}
        self.assertEqual(by_net["+5V_AUX"]["severity"], "WARN")
        self.assertTrue(by_net["+5V_AUX"]["details"].get("possible_unexported_pour_anchor"))
        self.assertEqual(by_net["U3_TXP"]["severity"], "ERROR")

        # 3. micro_segment_staircase: collinear split straight trace & clean 135-deg chamfer exempt
        micro_board = {
            "units": "mm",
            "diffPairs": [{"name": "HS", "positiveNet": "HS_P", "negativeNet": "HS_N"}],
            "tracks": [
                # Collinear split into 4 x 0.2 mm segments -> merges to 0.8 mm straight line -> 0 findings
                _seg("c1", "HS_P", 1, 0.0, 0.0, 0.2, 0.0, 0.15),
                _seg("c2", "HS_P", 1, 0.2, 0.0, 0.4, 0.0, 0.15),
                _seg("c3", "HS_P", 1, 0.4, 0.0, 0.6, 0.0, 0.15),
                _seg("c4", "HS_P", 1, 0.6, 0.0, 0.8, 0.0, 0.15),
                # Clean 2-seg 135-deg chamfer flanked by long trunks -> exempt
                _seg("b_pre", "HS_N", 1, 0.0, 5.0, 5.0, 5.0, 0.15),
                _seg("b1", "HS_N", 1, 5.0, 5.0, 5.2, 5.2, 0.15),
                _seg("b2", "HS_N", 1, 5.2, 5.2, 5.2, 5.4, 0.15),
                _seg("b_post", "HS_N", 1, 5.2, 5.4, 5.2, 10.0, 0.15),
            ],
        }
        r_micro = gc.run_audit(micro_board, gc.CheckConfig(enabled_checks=("micro_segment_staircase",)))
        self.assertEqual(r_micro["findings"], [])

        # 4. bad_angle: 176.5 deg near-straight exempt, GND 90 deg exempt, pad fanout 90 deg exempt, acute stays ERROR
        angle_board = {
            "units": "mm",
            "diffPairs": [{"name": "U3", "positiveNet": "U3_RXP", "negativeNet": "U3_RXM"}],
            "pads": [_pad("p_rx", "U3_RXM", 1, 20.0, 0.0, 0.6, 0.6)],
            "tracks": [
                # 176.5 deg nearly straight on HS -> exempt
                _seg("ns1", "U3_RXP", 1, 0.0, 0.0, 5.0, 0.0, 0.15),
                _seg("ns2", "U3_RXP", 1, 5.0, 0.0, 10.0, 0.305, 0.15),
                # 90 deg on GND -> exempt unless strict_angles
                _seg("g1", "GND", 1, 0.0, 10.0, 5.0, 10.0, 0.3),
                _seg("g2", "GND", 1, 5.0, 10.0, 5.0, 15.0, 0.3),
                # 90 deg inside pad fanout -> exempt
                _seg("f1", "U3_RXM", 1, 20.0, 0.0, 20.3, 0.0, 0.15),
                _seg("f2", "U3_RXM", 1, 20.3, 0.0, 20.3, 5.0, 0.15),
                # Acute bend inside pad fanout -> STILL ERROR (even without strict_angles)
                _seg("ac1", "U3_RXM", 1, 19.7, -0.3, 20.0, -0.3, 0.15),
                _seg("ac2", "U3_RXM", 1, 20.0, -0.3, 19.8, -0.1, 0.15),
            ],
        }
        r_ang = gc.run_audit(angle_board, gc.CheckConfig(enabled_checks=("bad_angle",)))
        # Both acute bend AND 90-deg corner on HS net U3_RXM inside pad fanout are ERROR
        self.assertEqual(len(r_ang["findings"]), 2)
        kinds = {f["details"]["kind"] for f in r_ang["findings"]}
        self.assertEqual(kinds, {"acute_angle", "right_angle_90"})
        self.assertTrue(all(f["severity"] == "ERROR" for f in r_ang["findings"]))

        # 5. diff_pair_via_asymmetry: USB2 3.0 mm passes (<=3.5 mm), SuperSpeed 3.0 mm fails (>2.0 mm)
        via_board = {
            "units": "mm",
            "diffPairs": [
                {"name": "DN1_USB2", "positiveNet": "DN1_DP", "negativeNet": "DN1_DM"},
                {"name": "DN1_TX1", "positiveNet": "DN1_TX1P", "negativeNet": "DN1_TX1M"},
            ],
            "vias": [
                _via("u2p", "DN1_DP", 0.0, 0.0),
                _via("u2n", "DN1_DM", 3.0, 0.0),
                _via("u3p", "DN1_TX1P", 0.0, 10.0),
                _via("u3n", "DN1_TX1M", 3.0, 10.0),
            ],
        }
        r_via = gc.run_audit(via_board, gc.CheckConfig(enabled_checks=("diff_pair_via_asymmetry",)))
        self.assertEqual(len(r_via["findings"]), 1)
        self.assertEqual(r_via["findings"][0]["details"]["pair_name"], "DN1_TX1")

        # 6. Explicit tighter --diff-via-pair-max-dist-mm (<2.0) overrides USB2 3.5 mm tier
        r_via_strict = gc.run_audit(
            via_board,
            gc.CheckConfig(enabled_checks=("diff_pair_via_asymmetry",), diff_via_pair_max_dist_mm=1.0),
        )
        self.assertEqual(len(r_via_strict["findings"]), 2)

        # 7. --strict-angles & --report-info on bad_angle exemptions
        r_ang_strict = gc.run_audit(
            angle_board,
            gc.CheckConfig(enabled_checks=("bad_angle",), strict_angles=True),
        )
        self.assertEqual(len(r_ang_strict["findings"]), 4)
        r_ang_info = gc.run_audit(
            angle_board,
            gc.CheckConfig(enabled_checks=("bad_angle",), report_info=True),
        )
        info_reasons = {
            f["details"].get("exempt_reason")
            for f in r_ang_info["findings"]
            if f["severity"] == "INFO"
        }
        self.assertEqual(info_reasons, {"near_straight_angle", "dc_or_gnd_net"})

        # 8. Trunk-to-bevel 90-deg join is NOT exempted by _is_clean_45_bevel_group
        hook_board = {
            "units": "mm",
            "diffPairs": [{"name": "HS", "positiveNet": "HS_P", "negativeNet": "HS_N"}],
            "tracks": [
                _seg("h_pre", "HS_P", 1, 0.0, 0.0, 5.0, 0.0, 0.15),
                # 90-deg drop from trunk into 135-deg micro bevel -> MUST NOT exempt
                _seg("h1", "HS_P", 1, 5.0, 0.0, 5.0, 0.2, 0.15),
                _seg("h2", "HS_P", 1, 5.0, 0.2, 5.2, 0.4, 0.15),
                _seg("h_post", "HS_P", 1, 5.2, 0.4, 10.0, 0.4, 0.15),
            ],
        }
        r_hook = gc.run_audit(hook_board, gc.CheckConfig(enabled_checks=("micro_segment_staircase",)))
        self.assertEqual(len(r_hook["findings"]), 1)
        self.assertEqual(r_hook["findings"][0]["severity"], "ERROR")

        # 9. Geometryless pour on layer 2 does NOT downgrade power stub on layer 1
        cross_layer_stub_board = {
            "units": "mm",
            "pours": [{"id": "gnd_l2", "net": "GND", "layer": 2}],
            "vias": [_via("vp1", "+5V_AUX", 0, 0), _via("vp2", "+5V_AUX", 10, 0)],
            "tracks": [
                _seg("pmain", "+5V_AUX", 1, 0, 0, 10, 0, 0.3),
                _seg("pbranch", "+5V_AUX", 1, 5, 0, 5, 3.0, 0.3),
            ],
        }
        r_cl = gc.run_audit(cross_layer_stub_board, gc.CheckConfig(enabled_checks=("dangling_trace_stub",)))
        self.assertEqual(r_cl["findings"][0]["severity"], "ERROR")

    # ------------------------------------------------------------------
    # 22. Staircase / micro-jog routing chains (staircase_routing)
    # ------------------------------------------------------------------
    def test_staircase_routing_detection_and_exemptions(self):
        board = {
            "units": "mm",
            "diffPairs": [
                {"name": "USB", "positiveNet": "USB_DP", "negativeNet": "USB_DM"},
            ],
            "pads": [
                _pad("p_fan", "BGA_SIG", 1, 0.0, 0.0, 0.3, 0.3),
            ],
            "tracks": [
                # (a) Genuine 135-deg staircase / micro-jog chain -> MUST TRIGGER (WARN)
                _seg("s1", "SPI_SIG", 2, 10.00, 10.00, 10.30, 10.00, 0.12),
                _seg("s2", "SPI_SIG", 2, 10.30, 10.00, 10.45, 9.85, 0.12),
                _seg("s3", "SPI_SIG", 2, 10.45, 9.85, 10.60, 9.85, 0.12),
                _seg("s4", "SPI_SIG", 2, 10.60, 9.85, 10.75, 9.70, 0.12),
                _seg("s5", "SPI_SIG", 2, 10.75, 9.70, 10.90, 9.70, 0.12),
                _seg("s6", "SPI_SIG", 2, 10.90, 9.70, 11.05, 9.55, 0.12),
                # (b) Clean 3-segment 45-deg route -> MUST NOT TRIGGER
                _seg("c1", "CLEAN_45", 1, 0.0, 20.0, 2.0, 20.0, 0.15),
                _seg("c2", "CLEAN_45", 1, 2.0, 20.0, 2.5, 20.5, 0.15),
                _seg("c3", "CLEAN_45", 1, 2.5, 20.5, 6.0, 20.5, 0.15),
                # (c) Short 2-segment BGA fanout stub -> MUST NOT TRIGGER
                _seg("f1", "BGA_SIG", 1, 0.0, 0.0, 0.25, 0.0, 0.12),
                _seg("f2", "BGA_SIG", 1, 0.25, 0.0, 0.45, 0.20, 0.12),
                # (d) Fragmented chain with 1.5 mm bridge -> MUST TRIGGER as fragmented_chain
                _seg("b1", "FRAG_NET", 2, 20.0, 0.0, 20.2, 0.0, 0.12),
                _seg("b2", "FRAG_NET", 2, 20.2, 0.0, 20.35, 0.15, 0.12),
                _seg("b3", "FRAG_NET", 2, 20.35, 0.15, 20.55, 0.15, 0.12),
                _seg("b4", "FRAG_NET", 2, 20.55, 0.15, 21.60, 1.20, 0.12),  # ~1.48 mm bridge
                _seg("b5", "FRAG_NET", 2, 21.60, 1.20, 21.80, 1.20, 0.12),
                _seg("b6", "FRAG_NET", 2, 21.80, 1.20, 21.95, 1.35, 0.12),
                _seg("b7", "FRAG_NET", 2, 21.95, 1.35, 22.15, 1.35, 0.12),
                # (e) Regular periodic diff-pair meander -> MUST NOT TRIGGER
                _seg("m1", "USB_DP", 1, 30.0, 0.0, 30.4, 0.0, 0.15),
                _seg("m2", "USB_DP", 1, 30.4, 0.0, 30.4, 0.5, 0.15),
                _seg("m3", "USB_DP", 1, 30.4, 0.5, 30.8, 0.5, 0.15),
                _seg("m4", "USB_DP", 1, 30.8, 0.5, 30.8, 0.0, 0.15),
                _seg("m5", "USB_DP", 1, 30.8, 0.0, 31.2, 0.0, 0.15),
                _seg("m6", "USB_DP", 1, 31.2, 0.0, 31.2, 0.5, 0.15),
                _seg("m7", "USB_DP", 1, 31.2, 0.5, 31.6, 0.5, 0.15),
                # (f) RF antenna net -> MUST NOT TRIGGER
                _seg("a1", "BLE_ANT", 1, 40.0, 0.0, 40.3, 0.0, 0.25),
                _seg("a2", "BLE_ANT", 1, 40.3, 0.0, 40.3, 0.3, 0.25),
                _seg("a3", "BLE_ANT", 1, 40.3, 0.3, 40.6, 0.3, 0.25),
                _seg("a4", "BLE_ANT", 1, 40.6, 0.3, 40.6, 0.0, 0.25),
                _seg("a5", "BLE_ANT", 1, 40.6, 0.0, 40.9, 0.0, 0.25),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("staircase_routing",)))
        by_net = {f["net"]: f for f in r["findings"]}
        self.assertIn("SPI_SIG", by_net)
        self.assertEqual(by_net["SPI_SIG"]["severity"], "WARN")
        self.assertEqual(by_net["SPI_SIG"]["details"]["segment_count"], 6)
        self.assertEqual(by_net["SPI_SIG"]["details"]["turn_135_count"], 5)
        self.assertGreater(by_net["SPI_SIG"]["details"]["total_length_mil"], 30.0)
        self.assertIn("FRAG_NET", by_net)
        self.assertEqual(by_net["FRAG_NET"]["details"]["kind"], "fragmented_chain")
        self.assertEqual(by_net["FRAG_NET"]["details"]["segment_count"], 7)
        self.assertNotIn("CLEAN_45", by_net)
        self.assertNotIn("BGA_SIG", by_net)
        self.assertNotIn("USB_DP", by_net)
        self.assertNotIn("BLE_ANT", by_net)

    # ------------------------------------------------------------------
    # 29. Diff-pair lockstep oblique symmetry in bad_angle
    # ------------------------------------------------------------------
    def test_bad_angle_diff_pair_asymmetric_vs_symmetric_oblique(self):
        # 15 deg zig-zag: dy = 10 * tan(15 deg) ~= 2.6795 mm
        dy = 10.0 * math.tan(math.radians(15.0))
        board = {
            "units": "mm",
            "diffPairs": [
                {"name": "PAIR_SYM", "pos": "SYM_DP", "neg": "SYM_DN", "width": 0.15, "spacing": 0.15},
                {"name": "PAIR_ASYM", "pos": "ASYM_DP", "neg": "ASYM_DN", "width": 0.15, "spacing": 0.15},
                {"name": "PAIR_MEANDER", "pos": "MND_DP", "neg": "MND_DN", "width": 0.15, "spacing": 0.15},
            ],
            "tracks": [
                # (a) Symmetric 15-deg zig-zag: BOTH P and N angle together -> EXEMPT (0 ERROR/WARN)
                _seg("sp1", "SYM_DP", "Top", 0.0, 0.0, 5.0, 0.0, 0.15),
                _seg("sp2", "SYM_DP", "Top", 5.0, 0.0, 15.0, dy, 0.15),
                _seg("sp3", "SYM_DP", "Top", 15.0, dy, 25.0, 0.0, 0.15),
                _seg("sp4", "SYM_DP", "Top", 25.0, 0.0, 30.0, 0.0, 0.15),
                _seg("sn1", "SYM_DN", "Top", 0.0, -0.3, 5.0, -0.3, 0.15),
                _seg("sn2", "SYM_DN", "Top", 5.0, -0.3, 15.0, dy - 0.3, 0.15),
                _seg("sn3", "SYM_DN", "Top", 15.0, dy - 0.3, 25.0, -0.3, 0.15),
                _seg("sn4", "SYM_DN", "Top", 25.0, -0.3, 30.0, -0.3, 0.15),
                # (b) Asymmetric: P angles 15 deg while coupled N runs completely straight -> ERROR
                _seg("ap1", "ASYM_DP", "Top", 0.0, 20.0, 5.0, 20.0, 0.15),
                _seg("ap2", "ASYM_DP", "Top", 5.0, 20.0, 15.0, 20.0 + dy, 0.15),
                _seg("ap3", "ASYM_DP", "Top", 15.0, 20.0 + dy, 25.0, 20.0, 0.15),
                _seg("ap4", "ASYM_DP", "Top", 25.0, 20.0, 30.0, 20.0, 0.15),
                _seg("an1", "ASYM_DN", "Top", 0.0, 19.7, 30.0, 19.7, 0.15),
                # (c) Legitimate 45/135-deg phase-tuning meander on P with straight N -> PASS (0 findings)
                _seg("mp1", "MND_DP", "Top", 0.0, 40.0, 5.0, 40.0, 0.15),
                _seg("mp2", "MND_DP", "Top", 5.0, 40.0, 6.0, 41.0, 0.15),
                _seg("mp3", "MND_DP", "Top", 6.0, 41.0, 8.0, 41.0, 0.15),
                _seg("mp4", "MND_DP", "Top", 8.0, 41.0, 9.0, 40.0, 0.15),
                _seg("mp5", "MND_DP", "Top", 9.0, 40.0, 15.0, 40.0, 0.15),
                _seg("mn1", "MND_DN", "Top", 0.0, 39.7, 15.0, 39.7, 0.15),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle",)))
        sym_f = [f for f in r["findings"] if f["net"] in ("SYM_DP", "SYM_DN")]
        asym_f = [f for f in r["findings"] if f["net"] == "ASYM_DP"]
        mnd_f = [f for f in r["findings"] if f["net"] in ("MND_DP", "MND_DN")]

        self.assertEqual(sym_f, [])
        self.assertEqual(mnd_f, [])
        self.assertEqual(len(asym_f), 3)
        self.assertTrue(all(f["severity"] == "ERROR" for f in asym_f))
        self.assertTrue(all(f["details"]["kind"] == "asymmetric_diff_oblique_bend" for f in asym_f))
        self.assertTrue(all(f["details"]["partner_net"] == "ASYM_DN" for f in asym_f))
        self.assertTrue(all(f["details"]["diff_pair"] == "PAIR_ASYM" for f in asym_f))

        # Symmetric pair reports INFO fiber_weave_mitigation_angle when report_info=True
        r_info = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle",), report_info=True))
        sym_info = [f for f in r_info["findings"] if f["net"] in ("SYM_DP", "SYM_DN")]
        self.assertEqual(len(sym_info), 6)
        self.assertTrue(all(f["severity"] == "INFO" for f in sym_info))
        self.assertTrue(all(f["details"]["kind"] == "fiber_weave_mitigation_angle" for f in sym_info))


    # ------------------------------------------------------------------
    # 30. Check 23: same_net_trace_in_pour (redundant traces inside same-net pours)
    # ------------------------------------------------------------------
    def test_same_net_trace_in_pour_detection_hazards_and_exemptions(self):
        board = {
            "units": "mm",
            "pours": [
                {
                    "id": "pour_gnd_top",
                    "net": "GND",
                    "layer": "Top",
                    "polygon": [[0, 0], [40, 0], [40, 20], [0, 20]],
                },
                {
                    "id": "pour_3v3_top",
                    "net": "+3V3",
                    "layer": "Top",
                    "bbox": [0, 30, 40, 50],
                },
            ],
            "pads": [
                {"id": "p_gnd_fan", "net": "GND", "layer": "Top", "x": 2.0, "y": 2.0, "width": 0.5, "height": 0.5, "comp": "U1", "num": "1"},
                {"id": "p_3v3_mid", "net": "+3V3", "layer": "Top", "x": 15.0, "y": 40.0, "width": 1.0, "height": 1.0, "comp": "C1", "num": "1"},
            ],
            "vias": [
                _via("v_gnd_fan", "GND", 3.0, 2.0, d=0.5, hole=0.3),
                _via("v_foreign_sig", "SPI_CLK", 20.0, 40.45, d=0.5, hole=0.3),
            ],
            "tracks": [
                _seg("g_red1", "GND", "Top", 10.0, 10.0, 15.0, 10.0, 0.25),
                _seg("g_red2", "GND", "Top", 15.0, 10.0, 20.0, 10.0, 0.25),
                _seg("p3_red1", "+3V3", "Top", 10.0, 40.0, 25.0, 40.0, 0.30),
                _seg("sig_ok", "SPI_MOSI", "Top", 10.0, 15.0, 30.0, 15.0, 0.15),
                _seg("g_bot", "GND", "Bottom", 10.0, 10.0, 30.0, 10.0, 0.25),
                _seg("g_br", "GND", "Top", 2.0, 2.0, 3.0, 2.0, 0.20),
                _seg("g_tap", "GND", "Top", -5.0, 5.0, 0.2, 5.0, 0.25),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("same_net_trace_in_pour",)))
        by_net = {f["net"]: f for f in r["findings"]}
        self.assertEqual(set(by_net.keys()), {"GND", "+3V3"})

        gnd_f = by_net["GND"]
        self.assertEqual(gnd_f["severity"], "WARN")
        self.assertEqual(gnd_f["details"]["kind"], "redundant_same_net_trace_in_pour")
        self.assertEqual(gnd_f["details"]["segment_count"], 2)
        self.assertIn("pour_gnd_top", gnd_f["details"]["pour_ids"])
        self.assertGreaterEqual(gnd_f["details"]["inside_length_mm"], 9.5)

        v3_f = by_net["+3V3"]
        self.assertEqual(v3_f["severity"], "WARN")
        self.assertEqual(v3_f["details"]["kind"], "pour_thermal_or_clearance_override")
        self.assertIn("thermal_relief_bridge", v3_f["details"]["hazards"])
        self.assertIn("foreign_clearance_moat_intrusion", v3_f["details"]["hazards"])
        self.assertIn("C1.1", v3_f["details"]["bridged_same_net_pads"])

        r_strict = gc.run_audit(
            board,
            gc.CheckConfig(enabled_checks=("same_net_trace_in_pour",), strict_pour_traces=True),
        )
        self.assertEqual(r_strict["summary"]["by_check"]["same_net_trace_in_pour"]["ERROR"], 2)

        r_info = gc.run_audit(
            board,
            gc.CheckConfig(enabled_checks=("same_net_trace_in_pour",), report_info=True),
        )
        info_bridges = [
            f for f in r_info["findings"]
            if f["severity"] == "INFO" and f["details"].get("kind") == "pad_via_pour_bridge"
        ]
        self.assertEqual(len(info_bridges), 1)

        r_ex = gc.run_audit(
            board,
            gc.CheckConfig(enabled_checks=("same_net_trace_in_pour",), pour_trace_exempt_patterns=["GND"]),
        )
        self.assertEqual([f["net"] for f in r_ex["findings"]], ["+3V3"])

        with tempfile.TemporaryDirectory() as td:
            in_path = Path(td) / "board.json"
            in_path.write_text(json.dumps(board), encoding="utf-8")
            proc = subprocess.run(
                [sys.executable, str(SCRIPT_PATH), str(in_path), "--only", "same_net_trace_in_pour", "--json"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0)
            out = json.loads(proc.stdout)
            self.assertEqual(out["summary"]["by_check"]["same_net_trace_in_pour"]["WARN"], 2)


    # ------------------------------------------------------------------
    # 31. Power tree-branch monotonic step-down vs mid-trunk bottleneck
    # ------------------------------------------------------------------
    def test_power_tree_branch_stepdown_exempt_vs_mid_trunk_bottleneck(self):
        board = {
            "units": "mm",
            "vias": [
                _via("v_tap", "+5V_TREE", 20.0, 0.0, d=0.5, hole=0.3),
            ],
            "tracks": [
                _seg("t_m1", "+5V_TREE", "Top", 0.0, 0.0, 10.0, 0.0, 1.00),
                _seg("t_m2", "+5V_TREE", "Top", 10.0, 0.0, 30.0, 0.0, 1.00),
                _seg("t_b1", "+5V_TREE", "Top", 10.0, 0.0, 10.0, 6.0, 0.40),
                _seg("t_b2", "+5V_TREE", "Top", 10.0, 6.0, 14.0, 6.0, 0.40),
                _seg("t_sb", "+5V_TREE", "Top", 10.0, 3.0, 13.0, 3.0, 0.25),
                _seg("t_vb", "+5V_TREE", "Bottom", 20.0, 0.0, 20.0, -8.0, 0.35),
                _seg("b_w1", "+3V3_BOTTLE", "Top", 0.0, 20.0, 10.0, 20.0, 1.00),
                _seg("b_n1", "+3V3_BOTTLE", "Top", 10.0, 20.0, 15.0, 20.0, 0.35),
                _seg("b_w2", "+3V3_BOTTLE", "Top", 15.0, 20.0, 25.0, 20.0, 1.00),
                _seg("l_m1", "+5V_LOOP", "Top", 0.0, 40.0, 20.0, 40.0, 1.00),
                _seg("l_b1", "+5V_LOOP", "Top", 5.0, 40.0, 5.0, 44.0, 0.35),
                _seg("l_b2", "+5V_LOOP", "Top", 5.0, 44.0, 15.0, 44.0, 0.35),
                _seg("l_b3", "+5V_LOOP", "Top", 15.0, 44.0, 15.0, 40.0, 0.35),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_width_uniformity",)))
        err_nets = {f["net"] for f in r["findings"] if f["severity"] == "ERROR"}
        self.assertNotIn("+5V_TREE", err_nets)
        self.assertIn("+3V3_BOTTLE", err_nets)
        self.assertIn("+5V_LOOP", err_nets)

        r_info = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_width_uniformity",), report_info=True))
        tree_infos = [
            f for f in r_info["findings"]
            if f["net"] == "+5V_TREE"
            and f["severity"] == "INFO"
            and f["details"].get("exempt_reason") == "power_tree_branch_stepdown"
        ]
        self.assertEqual(len(tree_infos), 3)

        r_min = gc.run_audit(
            board,
            gc.CheckConfig(
                enabled_checks=("trace_width_uniformity",),
                min_width_rules=[("+5V_TREE", 0.30)],
            ),
        )
        tree_errs = [f for f in r_min["findings"] if f["net"] == "+5V_TREE" and f["severity"] == "ERROR"]
        self.assertEqual(len(tree_errs), 1)
        self.assertEqual(tree_errs[0]["details"]["segment_ids"], ["t_sb"])

        r_no_ex = gc.run_audit(
            board,
            gc.CheckConfig(
                enabled_checks=("trace_width_uniformity",),
                allow_power_tree_branch_stepdown=False,
            ),
        )
        tree_no_ex = [f for f in r_no_ex["findings"] if f["net"] == "+5V_TREE" and f["severity"] == "ERROR"]
        self.assertEqual(len(tree_no_ex), 3)

    # ------------------------------------------------------------------
    # Swarm geom fixes: screenshot blind spots + P0 + P1 + P2 regressions
    # ------------------------------------------------------------------
    def test_dangling_stub_in_pour_clearance_void_flagged_error(self):
        board = {
            "units": "mm",
            "pours": [
                {"id": "p_gnd", "net": "GND", "layer": "Top", "polygon": [[0, 0], [30, 0], [30, 30], [0, 30]]}
            ],
            "pads": [
                _pad("pad_g1", "GND", "Top", 10.0, 10.0, w=1.0, h=0.8),
            ],
            "tracks": [
                # One-ended stub exiting pad_g1 into its clearance void (0.45 mm past pad edge)
                _seg("stub_void", "GND", "Top", 10.0, 10.0, 10.95, 10.0, 0.25),
                # Normal trace terminating well inside pour away from pad halo -> stays exempt
                _seg("pour_ok", "GND", "Top", 20.0, 20.0, 25.0, 20.0, 0.25),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("dangling_trace_stub",)))
        void_errs = [
            f for f in r["findings"]
            if f["check"] == "dangling_trace_stub"
            and f["severity"] == "ERROR"
            and f["details"].get("kind") == "dangling_stub_in_pour_void"
        ]
        self.assertEqual(len(void_errs), 1)
        self.assertEqual(void_errs[0]["details"]["segment_ids"], ["stub_void"])

    def test_same_net_trace_in_pour_requires_both_ends_and_hazards_first(self):
        board = {
            "units": "mm",
            "pours": [
                {"id": "p_gnd", "net": "GND", "layer": "Top", "polygon": [[0, 0], [30, 0], [30, 30], [0, 30]]}
            ],
            "pads": [
                _pad("p1", "GND", "Top", 5.0, 5.0, w=0.6, h=0.6),
                _pad("p_for", "SIG_X", "Top", 15.0, 5.4, w=0.5, h=0.5),
                _pad("p2", "GND", "Top", 14.5, 5.0, w=0.6, h=0.6),
            ],
            "vias": [
                _via("v2", "GND", 15.5, 5.0, d=0.45, hole=0.25),
            ],
            "tracks": [
                # Short one-ended stub inside pour (only one end anchored to pad p1) -> NOT exempt!
                _seg("one_end_stub", "GND", "Top", 5.0, 5.0, 6.0, 5.0, 0.25),
                # Short bridge anchored at BOTH ends (p2 -> v2) BUT intrudes foreign moat of p_for -> NOT exempt!
                _seg("hazard_bridge", "GND", "Top", 14.5, 5.0, 15.5, 5.0, 0.25),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("same_net_trace_in_pour",)))
        seg_ids = {sid for f in r["findings"] for sid in f["details"].get("segment_ids", [])}
        self.assertIn("one_end_stub", seg_ids)
        self.assertIn("hazard_bridge", seg_ids)
        haz_f = next(f for f in r["findings"] if "hazard_bridge" in f["details"].get("segment_ids", []))
        self.assertIn("foreign_clearance_moat_intrusion", haz_f["details"]["hazards"])

    def test_rect_smd_pad_45_oblique_exit_detection(self):
        board = {
            "units": "mm",
            "pads": [
                _pad("r1", "SPI_CLK", "Top", 10.0, 10.0, w=1.0, h=0.6),
                _pad("r2", "SIG_NORM", "Top", 20.0, 10.0, w=1.0, h=0.6),
            ],
            "tracks": [
                # 45-degree diagonal exit off standalone non-fine-pitch rectangular SMD pad on HS net -> WARN (M5)
                _seg("ob_hs", "SPI_CLK", "Top", 10.0, 10.0, 12.0, 12.0, 0.15),
                # Clean orthogonal exit off r2 -> no pad_oblique_exit
                _seg("orth_ok", "SIG_NORM", "Top", 20.0, 10.0, 22.0, 10.0, 0.15),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle",)))
        ob = [f for f in r["findings"] if f["details"].get("kind") == "pad_oblique_exit"]
        self.assertEqual(len(ob), 1)
        self.assertEqual(ob[0]["net"], "SPI_CLK")
        self.assertEqual(ob[0]["severity"], "WARN")

    def test_rect_smd_pad_ref_pin_and_arbitrary_oblique_exit(self):
        import math

        dx13 = 1.0 * math.cos(math.radians(13.0))
        dy13 = 1.0 * math.sin(math.radians(13.0))
        board = {
            "units": "mm",
            "pads": [
                {
                    "id": "u1_1",
                    "ref": "U1",
                    "pin": "1",
                    "net": "SIG_45",
                    "layer": "Top",
                    "x": 10.0,
                    "y": 10.0,
                    "w": 0.3,
                    "h": 0.8,
                    "shape": "rect",
                },
                {
                    "id": "u1_2",
                    "ref": "U1",
                    "pin": "2",
                    "net": "SIG_13",
                    "layer": "Top",
                    "x": 10.5,
                    "y": 10.0,
                    "w": 0.3,
                    "h": 0.8,
                    "shape": "rect",
                },
            ],
            "tracks": [
                _seg("ob_45", "SIG_45", "Top", 10.0, 10.0, 11.0, 11.0, 0.15),
                _seg("ob_13", "SIG_13", "Top", 10.5, 10.0, 10.5 + dx13, 10.0 + dy13, 0.15),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle",)))
        ob = [f for f in r["findings"] if f["details"].get("kind") == "pad_oblique_exit"]
        self.assertEqual(len(ob), 2)
        by_net = {f["net"]: f for f in ob}
        self.assertEqual(by_net["SIG_45"]["severity"], "ERROR")
        self.assertTrue(by_net["SIG_45"]["details"].get("is_fine_pitch"))
        self.assertEqual(by_net["SIG_45"]["details"].get("pad_label"), "U1.1")
        self.assertEqual(by_net["SIG_13"]["severity"], "ERROR")
        self.assertTrue(by_net["SIG_13"]["details"].get("is_fine_pitch"))
        self.assertEqual(by_net["SIG_13"]["details"].get("pad_label"), "U1.2")
        self.assertAlmostEqual(by_net["SIG_13"]["details"].get("angle_deg"), 13.0, delta=0.5)

    def test_fanout_angle_jog_does_not_exempt_90_or_hs_rf(self):
        board = {
            "units": "mm",
            "pads": [
                _pad("p_sig", "CTRL_A", "Top", 5.0, 5.0, w=0.5, h=0.5),
                _pad("p_rf", "RF_LO", "Top", 15.0, 5.0, w=0.5, h=0.5),
            ],
            "tracks": [
                # Exact 90 deg on normal signal inside 0.6 mm of pad -> NOT exempted (WARN)
                _seg("s1", "CTRL_A", "Top", 5.0, 5.0, 5.3, 5.0, 0.15),
                _seg("s2", "CTRL_A", "Top", 5.3, 5.0, 5.3, 8.0, 0.15),
                # Non-90 obtuse bend (~105 deg) on RF net inside 0.6 mm of pad -> NOT exempted (ERROR)
                _seg("r1", "RF_LO", "Top", 15.0, 5.0, 15.3, 5.0, 0.15),
                _seg("r2", "RF_LO", "Top", 15.3, 5.0, 15.559, 5.966, 0.15),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle",)))
        by_net = {f["net"]: f for f in r["findings"]}
        self.assertIn("CTRL_A", by_net)
        self.assertEqual(by_net["CTRL_A"]["details"]["kind"], "right_angle_90")
        self.assertIn("RF_LO", by_net)
        self.assertEqual(by_net["RF_LO"]["severity"], "ERROR")

    def test_non_45_obtuse_junction_tap_detection(self):
        board = {
            "units": "mm",
            "tracks": [
                # Horizontal trunk with a 120-deg obtuse tap at (5, 0)
                _seg("t1", "SIG_TAP", "Top", 0.0, 0.0, 5.0, 0.0, 0.15),
                _seg("t2", "SIG_TAP", "Top", 5.0, 0.0, 10.0, 0.0, 0.15),
                _seg("t3", "SIG_TAP", "Top", 5.0, 0.0, 6.0, 1.732, 0.15),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle",)))
        taps = [f for f in r["findings"] if f["details"].get("kind") == "non_45_junction_tap"]
        self.assertGreaterEqual(len(taps), 1)
        self.assertEqual(taps[0]["net"], "SIG_TAP")

    def test_via_pad_clearance_gnd_power_foreign_and_copper_short_error(self):
        board = {
            "units": "mm",
            "pads": [
                _pad("p_sig", "SPI_CS", "Top", 5.0, 5.0, w=0.6, h=0.6),
                _pad("p_unassigned", "", "Top", 15.0, 5.0, w=0.6, h=0.6),
            ],
            "vias": [
                # GND via copper overlaps foreign pad p_sig (drill outside, copper inside) -> ERROR
                _via("v_gnd_short", "GND", 5.45, 5.0, d=0.50, hole=0.20),
                # Power via too close to unassigned pad (retained by parsing) -> ERROR/WARN
                _via("v_pwr_un", "+3V3", 15.5, 5.0, d=0.50, hole=0.20),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("via_pad_clearance",)))
        by_via = {f["details"]["via_id"]: f for f in r["findings"]}
        self.assertIn("v_gnd_short", by_via)
        self.assertEqual(by_via["v_gnd_short"]["severity"], "ERROR")
        self.assertEqual(by_via["v_gnd_short"]["details"]["kind"], "via_short_foreign_pad")
        self.assertIn("v_pwr_un", by_via)
        self.assertEqual(by_via["v_pwr_un"]["severity"], "ERROR")

    def test_pad_rotation_unassigned_pads_and_layer_canonicalization(self):
        from _geom.geometry import _circle_to_pad_edge_dist, _pad_aabb_half_extents
        from _geom.models import Pad
        from _geom.parsing import _norm_layer

        self.assertEqual(_norm_layer("F.Cu"), "Top")
        self.assertEqual(_norm_layer("1"), "Top")
        self.assertEqual(_norm_layer("top_layer"), "Top")
        self.assertEqual(_norm_layer("B.Cu"), "Bottom")
        self.assertEqual(_norm_layer("2"), "Bottom")
        self.assertEqual(_norm_layer("L2"), "Bottom")
        self.assertEqual(_norm_layer("b_cu"), "Bottom")

        p_rot = Pad("pr", "NET1", "Top", 0.0, 0.0, 2.0, 0.5, False, rotation=90.0)
        hx, hy = _pad_aabb_half_extents(p_rot)
        self.assertAlmostEqual(hx, 0.25, places=4)
        self.assertAlmostEqual(hy, 1.0, places=4)
        # Circle at (0.5, 0) with r=0.1: distance to rotated 0.5x2.0 pad is 0.5 - 0.25 - 0.1 = 0.15
        self.assertAlmostEqual(_circle_to_pad_edge_dist(0.5, 0.0, 0.1, p_rot), 0.15, places=4)

        board = {"units": "mm", "pads": [{"id": "p_blank", "net": "", "layer": "F.Cu", "x": 1, "y": 2, "width": 0.5, "height": 0.5, "rotation": 45.0}]}
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=()))
        self.assertEqual(r["stats"]["pads"], 1)

    def test_unit_detection_pad_fallback(self):
        from _geom.parsing import _detect_units

        self.assertEqual(_detect_units({"pads": [{"width": 40, "height": 20}]}, "auto"), "mil")
        self.assertEqual(_detect_units({"pads": [{"width": 1.0, "height": 0.5}]}, "auto"), "mm")

    def test_diff_pair_bidirectional_m_leg_empty_leg_dedup_via_z_delay_and_length_error(self):
        # 1) Empty leg emits ERROR instead of silent skip
        board_empty = {
            "units": "mm",
            "diffPairs": [{"name": "DP_MISS", "positiveNet": "DP_P", "negativeNet": "DP_N"}],
            "tracks": [_seg("p1", "DP_P", "Top", 0, 0, 10, 0, 0.15)],
        }
        r_empty = gc.run_audit(board_empty, gc.CheckConfig(enabled_checks=("diff_pair_uncoupled",)))
        self.assertEqual(len(r_empty["findings"]), 1)
        self.assertEqual(r_empty["findings"][0]["severity"], "ERROR")
        self.assertEqual(r_empty["findings"][0]["details"]["kind"], "missing_diff_pair_leg")

        # 2) Duplicate segment dedup + via Z-delay in skew + >1.2x length limit ERROR
        board_skew = {
            "units": "mm",
            "diffPairs": [{"name": "USB3_D", "positiveNet": "SSTX_P", "negativeNet": "SSTX_N"}],
            "tracks": [
                _seg("s1", "SSTX_P", "Top", 0, 0, 180.0, 0, 0.15),
                _seg("s1_dup", "SSTX_P", "Top", 0, 0, 180.0, 0, 0.15),
                _seg("s2", "SSTX_N", "Top", 0, 0.3, 180.0, 0.3, 0.15),
            ],
            "vias": [_via("v_p1", "SSTX_P", 50.0, 0.0)],
        }
        r_sk = gc.run_audit(
            board_skew,
            gc.CheckConfig(enabled_checks=("diff_pair_skew", "diff_pair_length_limit")),
        )
        by_chk = {f["check"]: f for f in r_sk["findings"]}
        # Exact dup removed -> skew comes purely from via Z-delay (0.8 mm > 0.127 mm USB3 limit)
        self.assertAlmostEqual(by_chk["diff_pair_skew"]["details"]["pos_length_mm"], 180.8, places=2)
        self.assertAlmostEqual(by_chk["diff_pair_skew"]["details"]["skew_mm"], 0.8, places=2)
        # 180 mm > 139.7 * 1.2 = 167.64 mm -> ERROR
        self.assertEqual(by_chk["diff_pair_length_limit"]["severity"], "ERROR")

    def test_rf_antenna_stub_regex_tightened(self):
        from _geom.models import RF_ANTENNA_STUB_EXEMPT_RE

        self.assertIsNotNone(RF_ANTENNA_STUB_EXEMPT_RE.search("BLE_ANT"))
        self.assertIsNotNone(RF_ANTENNA_STUB_EXEMPT_RE.search("OPEN_STUB_1"))
        self.assertIsNone(RF_ANTENNA_STUB_EXEMPT_RE.search("RF_ANT_TEST"))
        self.assertIsNone(RF_ANTENNA_STUB_EXEMPT_RE.search("MY_COIL_DRV"))

    def test_width_strict_disables_pad_neckdown_and_fanout_requires_pad(self):
        board = {
            "units": "mm",
            "pads": [_pad("p0", "SIG_A", "Top", 0.0, 0.0, w=0.3, h=0.3)],
            "tracks": [
                _seg("n1", "SIG_A", "Top", 0.0, 0.0, 0.8, 0.0, 0.15),
                _seg("n2", "SIG_A", "Top", 0.8, 0.0, 10.0, 0.0, 0.25),
                # 3 vias clustered far from any pad must NOT be exempted as fanout via
                _seg("f1", "SIG_FAR", "In1.Cu", 20.0, 0.0, 20.8, 0.0, 0.16),
                _seg("f2", "SIG_FAR", "In1.Cu", 20.8, 0.0, 30.0, 0.0, 0.20),
            ],
            "vias": [
                _via("vf0", "SIG_FAR", 20.0, 0.0, d=0.45, hole=0.25),
                _via("vf1", "OTHER1", 20.8, 0.0, d=0.45, hole=0.25),
                _via("vf2", "OTHER2", 20.0, 0.8, d=0.45, hole=0.25),
            ],
        }
        r_norm = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_width_uniformity",)))
        nets_norm = {f["net"] for f in r_norm["findings"]}
        self.assertNotIn("SIG_A", nets_norm)
        self.assertIn("SIG_FAR", nets_norm)

        r_strict = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_width_uniformity",), strict_width=True))
        nets_strict = {f["net"] for f in r_strict["findings"] if f["severity"] == "ERROR"}
        self.assertIn("SIG_A", nets_strict)

    def test_sw_bst_via_error_and_manifest_net_classes_in_via_checks(self):
        board = {
            "units": "mm",
            "tracks": [_seg("sw1", "SW_BUCK1", "Top", 0, 0, 5, 0, 0.5)],
            "vias": [
                _via("vsw", "SW_BUCK1", 2, 0),
                _via("vg1", "MY_RETURN", 10, 0),
                _via("vg2", "MY_RETURN", 10.5, 0),
            ],
        }
        manifest = {"net_classes": {"gnd": ["MY_RETURN"]}}
        r = gc.run_audit(
            board,
            gc.CheckConfig(
                enabled_checks=("sw_bst_via_check", "close_redundant_via"),
                rules_manifest=manifest,
            ),
        )
        sw = [f for f in r["findings"] if f["check"] == "sw_bst_via_check"]
        self.assertEqual(len(sw), 1)
        self.assertEqual(sw[0]["severity"], "ERROR")
        # MY_RETURN is classified as GND via manifest -> exempt from close_redundant_via
        dup = [f for f in r["findings"] if f["check"] == "close_redundant_via"]
        self.assertEqual(dup, [])

    def test_mechanical_outer_layer_aliases_and_oval_pad_geometry(self):
        from _geom.checks_mechanical import _outer_layer_side
        from _geom.geometry import _circle_to_pad_edge_dist
        from _geom.models import Pad

        self.assertEqual(_outer_layer_side("l2"), "bottom")
        self.assertEqual(_outer_layer_side("b_cu"), "bottom")
        self.assertEqual(_outer_layer_side("f_cu"), "top")

        p_oval = Pad("po", "NET1", "Top", 0.0, 0.0, 2.0, 1.0, False, shape="oval")
        # At corner (1.0, 0.5), oval cap center is (0.5, 0) with radius 0.5 -> distance = sqrt(0.5^2+0.5^2)-0.5
        expected = math.hypot(0.5, 0.5) - 0.5
        self.assertAlmostEqual(_circle_to_pad_edge_dist(1.0, 0.5, 0.0, p_oval), expected, places=4)

    # ------------------------------------------------------------------
    # 32. Blind-spot fixes: single-seg oblique, fanout 90/hook, acute micro-hook & 2D self-crossing
    # ------------------------------------------------------------------
    def test_blind_spots_single_seg_oblique_fanout_90_foldback_and_self_crossing(self):
        board = {
            "units": "mm",
            "diffPairs": [
                {"name": "HUB_DN4", "pos": "HUB_SSTXP_DN4", "neg": "HUB_SSTXM_DN4", "width": 0.127, "spacing": 0.14},
            ],
            "pads": [
                _pad("p_led", "DN4_LED_K", "Top", 62.199, -38.771, 0.899, 0.300),
                _pad("p_xtal1", "XTAL_XI", "Top", 25.801, -30.350, 1.399, 1.199),
                _pad("p_snap", "SNAP_SIG", "Top", 10.0, 10.0, 0.80, 0.80),
            ],
            "vias": [
                _via("v_led1", "DN4_LED_K", 63.565, -38.490),
                _via("v_led2", "DN4_LED_K", 70.180, -38.670),
                _via("v_dn4", "HUB_SSTXP_DN4", 66.550, -25.600),
                _via("v_rx1", "DN1_RX1P", 11.650, -41.420),
                _via("v_rx2", "DN1_RX1P", 13.150, -41.070),
            ],
            "tracks": [
                # A: Single-segment 11.6 deg Pad->Via & -1.56 deg long Via->Via
                _seg("led_t1", "DN4_LED_K", "Top", 62.199, -38.771, 63.565, -38.490, 0.1524),
                _seg("led_i1", "DN4_LED_K", "In2.Cu", 63.565, -38.490, 70.180, -38.670, 0.1524),
                # B: XTAL_XI 90 deg corner near pad with legs >= 0.40 mm -> ERROR
                _seg("xt1", "XTAL_XI", "Top", 25.801, -30.350, 24.900, -29.449, 0.1524),
                _seg("xt2", "XTAL_XI", "Top", 24.900, -29.449, 23.999, -30.350, 0.1524),
                # C1: < 0.05 mm acute micro-hook on +3V3 -> ERROR
                _seg("mh1", "+3V3", "Top", 37.073, -15.027, 37.099, -15.001, 0.25),
                _seg("mh2", "+3V3", "Top", 37.099, -15.001, 37.099, -15.622, 0.25),
                # C2 + B: HUB_SSTXP_DN4 short-bevel foldback hook into via -> ERROR
                _seg("hb1", "HUB_SSTXP_DN4", "Top", 62.141, -25.187, 66.803, -25.187, 0.127),
                _seg("hb2", "HUB_SSTXP_DN4", "Top", 66.803, -25.187, 66.867, -25.250, 0.127),
                _seg("hb3", "HUB_SSTXP_DN4", "Top", 66.867, -25.250, 66.550, -25.567, 0.127),
                # D1: Single-hop diverging 11.8/12.8 deg QFP exit -> ERROR
                _seg("dp1", "HUB_SSTXP_DN4", "Top", 39.550, -25.049, 41.750, -25.550, 0.127),
                _seg("dp2", "HUB_SSTXP_DN4", "Top", 41.750, -25.550, 41.917, -25.717, 0.127),
                _seg("dm1", "HUB_SSTXM_DN4", "Top", 39.550, -24.549, 41.950, -25.049, 0.127),
                _seg("dm2", "HUB_SSTXM_DN4", "Top", 41.950, -25.049, 42.351, -25.450, 0.127),
                # D2 + B: DN1_RX1P 90 deg peak near via + multi-layer 2D self-crossing S-hook
                _seg("rx_t1", "DN1_RX1P", "Top", 11.999, -42.295, 12.580, -41.714, 0.127),
                _seg("rx_t2", "DN1_RX1P", "Top", 12.580, -41.714, 12.580, -41.564, 0.127),
                _seg("rx_t3", "DN1_RX1P", "Top", 12.580, -41.564, 12.006, -40.990, 0.127),
                _seg("rx_t4", "DN1_RX1P", "Top", 12.006, -40.990, 11.650, -41.346, 0.127),
                _seg("rx_b1", "DN1_RX1P", "Bottom", 11.650, -41.420, 11.833, -41.603, 0.127),
                _seg("rx_b2", "DN1_RX1P", "Bottom", 11.833, -41.603, 13.150, -41.603, 0.127),
                # False-positive guard 1: < 0.25 mm stub wholly inside pad copper -> EXEMPT
                _seg("sn1", "SNAP_SIG", "Top", 10.0, 10.0, 10.12, 10.03, 0.15),
                _seg("sn2", "SNAP_SIG", "Top", 10.12, 10.03, 15.0, 10.03, 0.15),
                # False-positive guard 2: Clean wide 135-deg U-turn (mid_L = 0.80 mm >= 0.50 mm) -> EXEMPT
                _seg("ut1", "CLEAN_UTURN", "Top", 0.0, 0.0, 4.0, 0.0, 0.15),
                _seg("ut2", "CLEAN_UTURN", "Top", 4.0, 0.0, 4.4, -0.4, 0.15),
                _seg("ut3", "CLEAN_UTURN", "Top", 4.4, -0.4, 4.4, -1.2, 0.15),
                _seg("ut4", "CLEAN_UTURN", "Top", 4.4, -1.2, 4.0, -1.6, 0.15),
                _seg("ut5", "CLEAN_UTURN", "Top", 4.0, -1.6, 0.0, -1.6, 0.15),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle", "closed_loop")))
        by_net_kinds: dict[str, set[str]] = {}
        for f in r["findings"]:
            kind = f["details"].get("kind") or f["details"].get("loop_type") or ""
            by_net_kinds.setdefault(f["net"], set()).add(kind)

        self.assertIn("non_45_segment", by_net_kinds.get("DN4_LED_K", set()))
        self.assertIn("right_angle_90", by_net_kinds.get("XTAL_XI", set()))
        self.assertIn("acute_micro_hook", by_net_kinds.get("+3V3", set()))
        self.assertIn("short_bevel_foldback", by_net_kinds.get("HUB_SSTXP_DN4", set()))
        self.assertIn("asymmetric_diff_oblique_bend", by_net_kinds.get("HUB_SSTXP_DN4", set()))
        self.assertIn("right_angle_90", by_net_kinds.get("DN1_RX1P", set()))
        self.assertIn("multilayer_self_crossing_hook", by_net_kinds.get("DN1_RX1P", set()))
        self.assertNotIn("SNAP_SIG", by_net_kinds)
        self.assertNotIn("CLEAN_UTURN", by_net_kinds)

    def test_local_geom_reviewer_fixes(self):
        from _geom.cli import build_parser
        from _geom.models import HIGH_SPEED_NET_RE

        # UART_TX1 / UART_RX1 should not false-positive as high-speed
        self.assertIsNone(HIGH_SPEED_NET_RE.search("UART_TX1"))
        self.assertIsNone(HIGH_SPEED_NET_RE.search("UART_RX1"))
        self.assertIsNotNone(HIGH_SPEED_NET_RE.search("DN1_RX1P"))
        self.assertIsNotNone(HIGH_SPEED_NET_RE.search("USB_TX1_P"))

        # CLI flags exposed for long-seg angle check
        args = build_parser().parse_args([
            "dummy.json",
            "--long-seg-angle-check-mm", "3.5",
            "--long-seg-angle-tol-deg", "0.75",
        ])
        self.assertAlmostEqual(args.long_seg_angle_check_mm, 3.5)
        self.assertAlmostEqual(args.long_seg_angle_tol_deg, 0.75)


class PlacementAndMechanicalHardGateTests(unittest.TestCase):
    def test_placement_cli_flags_and_groups(self):
        from _geom.cli import build_parser
        from _geom.models import ALL_CHECKS, CHECK_GROUPS

        expected = (
            "component_body_collision",
            "foreign_pad_in_body",
            "board_outline_overhang",
            "connector_mating_access",
            "th_opposite_side_clearance",
            "tall_component_rework_clearance",
        )
        for name in expected:
            self.assertIn(name, ALL_CHECKS)
            self.assertIn(name, CHECK_GROUPS["placement"])
            self.assertIn(name, CHECK_GROUPS["mechanical"])

        args = build_parser().parse_args([
            "dummy.json",
            "--min-body-gap-mm", "0.40",
            "--edge-clearance-mm", "0.60",
            "--conn-edge-max-mm", "2.5",
            "--rework-gap-mm", "1.5",
        ])
        self.assertAlmostEqual(args.min_body_gap_mm, 0.40)
        self.assertAlmostEqual(args.edge_clearance_mm, 0.60)
        self.assertAlmostEqual(args.conn_edge_max_mm, 2.5)
        self.assertAlmostEqual(args.rework_gap_mm, 1.5)

    def test_component_body_collision_overlap_and_gap(self):
        board = {
            "units": "mm",
            "components": [
                {"ref": "U1", "side": "top", "x": 10.0, "y": 10.0, "width": 4.0, "height": 4.0},
                {"ref": "U2", "side": "top", "x": 13.5, "y": 10.0, "width": 4.0, "height": 4.0},  # overlaps 0.5mm
                {"ref": "U3", "side": "top", "x": 10.0, "y": 14.2, "width": 4.0, "height": 4.0},  # gap 0.2mm from U1 & U2 -> 2 WARNs
                {"ref": "U4", "side": "bottom", "x": 10.0, "y": 10.0, "width": 4.0, "height": 4.0},  # opposite side
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("component_body_collision",)))
        by_check = r["summary"]["by_check"]["component_body_collision"]
        self.assertEqual(by_check["ERROR"], 1)
        self.assertEqual(by_check["WARN"], 2)

    def test_component_body_collision_rotated_obb_and_exemptions(self):
        board = {
            "units": "mm",
            "components": [
                # Two 4x1 bars rotated 45 deg: AABBs overlap at distance 2.2mm, but actual OBBs do not overlap
                {"ref": "R1", "side": "top", "x": 10.0, "y": 10.0, "width": 4.0, "height": 1.0, "rotation": 45.0},
                {"ref": "R2", "side": "top", "x": 12.2, "y": 10.0, "width": 4.0, "height": 1.0, "rotation": 45.0},
                # Enclosing RF shield around U10 -> exempt
                {"ref": "SHIELD1", "side": "top", "x": 30.0, "y": 30.0, "width": 12.0, "height": 12.0, "package": "RF_SHIELD"},
                {"ref": "U10", "side": "top", "x": 30.0, "y": 30.0, "width": 4.0, "height": 4.0},
                # Dummy mounting hole & fiducial with 0 pads -> exempt
                {"ref": "MH1", "side": "top", "x": 30.0, "y": 30.0, "width": 6.0, "height": 6.0},
                {"ref": "FID1", "side": "top", "x": 30.0, "y": 30.0, "width": 2.0, "height": 2.0},
                # Explicit allow_overlap_with -> exempt
                {"ref": "C1", "side": "top", "x": 50.0, "y": 50.0, "width": 3.0, "height": 3.0, "allow_overlap_with": ["C2"]},
                {"ref": "C2", "side": "top", "x": 50.0, "y": 50.0, "width": 3.0, "height": 3.0},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("component_body_collision",)))
        by_check = r["summary"]["by_check"]["component_body_collision"]
        self.assertEqual(by_check["ERROR"], 0)
        self.assertEqual(by_check["WARN"], 0)

    def test_component_body_collision_pad_bounds_downgrade_to_info(self):
        board = {
            "units": "mm",
            "components": [
                {"ref": "R1", "side": "top", "x": 10.0, "y": 10.0, "width": 2.0, "height": 2.0, "bbox_source": "pad_bounds"},
                {"ref": "R2", "side": "top", "x": 12.15, "y": 10.0, "width": 2.0, "height": 2.0, "bbox_source": "pad_bounds"},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("component_body_collision",)))
        by_check = r["summary"]["by_check"]["component_body_collision"]
        self.assertEqual(by_check["ERROR"], 0)
        self.assertEqual(by_check["WARN"], 0)
        self.assertEqual(by_check["INFO"], 1)

    def test_foreign_pad_in_body_smt_and_th_and_exemptions(self):
        board = {
            "units": "mm",
            "components": [
                {"ref": "U1", "comp_id": "id_u1", "side": "top", "x": 10.0, "y": 10.0, "width": 4.0, "height": 4.0},
                {"ref": "U2", "comp_id": "id_u2", "side": "bottom", "x": 20.0, "y": 10.0, "width": 4.0, "height": 4.0},
                {"ref": "SB1", "side": "top", "x": 40.0, "y": 10.0, "width": 2.0, "height": 2.0, "package": "SOLDER_BRIDGE"},
                {"ref": "SHLD1", "side": "top", "x": 60.0, "y": 10.0, "width": 10.0, "height": 10.0, "enclosure": True},
                {"ref": "R9", "side": "top", "x": 60.0, "y": 10.0, "width": 2.0, "height": 1.0},
            ],
            "pads": [
                # Own pad inside U1 (matched by comp_id) -> exempt
                {"id": "p_own", "net": "SIG1", "layer": "Top", "x": 10.0, "y": 10.0, "width": 0.5, "height": 0.5, "comp": "U1", "comp_id": "id_u1"},
                # Foreign SMT pad inside U1 -> ERROR
                {"id": "p_bad_smt", "net": "SIG2", "layer": "Top", "x": 11.0, "y": 10.0, "width": 0.6, "height": 0.6, "comp": "R1"},
                # Foreign SMT pad 0.15mm from U1 -> WARN
                {"id": "p_near_smt", "net": "SIG3", "layer": "Top", "x": 12.45, "y": 10.0, "width": 0.6, "height": 0.6, "comp": "R2"},
                # Foreign TH pad hitting bottom-side U2 -> ERROR
                {"id": "p_bad_th", "net": "PWR", "layer": "Multi", "x": 20.0, "y": 10.0, "width": 1.2, "height": 1.2, "drill": 0.7, "comp": "J1"},
                # Solder-bridge pad -> exempt
                {"id": "p_sb", "net": "GND", "layer": "Top", "x": 40.0, "y": 10.0, "width": 0.8, "height": 0.8, "comp": "SB1"},
                # Pad of R9 inside enclosing shield SHLD1 -> exempt
                {"id": "p_in_shld", "net": "RF", "layer": "Top", "x": 60.0, "y": 10.0, "width": 0.5, "height": 0.5, "comp": "R9"},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("foreign_pad_in_body",)))
        by_check = r["summary"]["by_check"]["foreign_pad_in_body"]
        self.assertEqual(by_check["ERROR"], 2)
        self.assertEqual(by_check["WARN"], 1)

    def test_board_outline_overhang_components_pads_vias_tracks_cutouts(self):
        board = {
            "units": "mm",
            "board_outline": [[0, 0], [50, 0], [50, 40], [0, 40]],
            "cutouts": [[[20, 20], [26, 20], [26, 26], [20, 26]]],
            "components": [
                {"ref": "U1", "side": "top", "x": 49.5, "y": 10.0, "width": 4.0, "height": 4.0},  # overhang -> ERROR
                {"ref": "U2", "side": "top", "x": 10.0, "y": 2.2, "width": 4.0, "height": 4.0},  # edge clr 0.2mm -> WARN
                {"ref": "U3", "side": "top", "x": 23.0, "y": 23.0, "width": 2.0, "height": 2.0},  # in cutout -> ERROR
            ],
            "pads": [
                {"id": "p_out", "net": "N1", "layer": "Top", "x": 50.5, "y": 5.0, "width": 1.0, "height": 1.0},
                {"id": "p_cut", "net": "N2", "layer": "Top", "x": 23.0, "y": 23.0, "width": 1.0, "height": 1.0},
                {"id": "p_edge", "net": "N3", "layer": "Top", "x": 5.0, "y": 0.6, "width": 0.6, "height": 0.6},  # 0.3mm -> WARN
            ],
            "vias": [
                {"id": "v_out", "net": "N1", "x": -1.0, "y": 10.0, "diameter": 0.6, "hole": 0.3},
                {"id": "v_cut", "net": "N2", "x": 23.0, "y": 23.0, "diameter": 0.6, "hole": 0.3},
            ],
            "tracks": [
                {"id": "t_out", "net": "N1", "layer": "Top", "sx": 45.0, "sy": 10.0, "ex": 52.0, "ey": 10.0, "w": 0.2},
                {"id": "t_cut", "net": "N2", "layer": "Top", "sx": 18.0, "sy": 23.0, "ex": 28.0, "ey": 23.0, "w": 0.2},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("board_outline_overhang",)))
        by_check = r["summary"]["by_check"]["board_outline_overhang"]
        self.assertEqual(by_check["ERROR"], 8)
        self.assertEqual(by_check["WARN"], 2)

    def test_board_outline_overhang_exemptions_castellated_and_edge_connector(self):
        board = {
            "units": "mm",
            "board_outline": [0, 0, 50, 40],
            "components": [
                {"ref": "J1", "side": "top", "x": 50.0, "y": 20.0, "width": 6.0, "height": 8.0, "package": "USB_C"},
            ],
            "pads": [
                {"id": "p_cast", "net": "SIG", "layer": "Top", "x": 0.0, "y": 10.0, "width": 1.2, "height": 1.6, "castellated": True},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("board_outline_overhang",)))
        by_check = r["summary"]["by_check"]["board_outline_overhang"]
        self.assertEqual(by_check["ERROR"], 0)
        self.assertEqual(by_check["WARN"], 0)
        self.assertEqual(by_check["INFO"], 1)

    def test_connector_mating_access_buried_blocked_keepout_and_vertical_exempt(self):
        board = {
            "units": "mm",
            "board_outline": [0, 0, 60, 40],
            "components": [
                # Buried USB-C connector (mating face 15mm from edge) -> WARN
                {"ref": "J_USB1", "side": "top", "x": 20.0, "y": 20.0, "width": 8.0, "height": 6.0, "package": "USB_C", "mating_side": "left"},
                # Edge-mounted HDMI with explicit mating_keepout intruded by C1 -> ERROR
                {
                    "ref": "J_HDMI",
                    "side": "top",
                    "x": 56.0,
                    "y": 20.0,
                    "width": 6.0,
                    "height": 12.0,
                    "package": "HDMI",
                    "mating_side": "right",
                    "mating_keepout": [[58.0, 14.0], [64.0, 14.0], [64.0, 26.0], [58.0, 26.0]],
                },
                {"ref": "C1", "side": "top", "x": 59.0, "y": 20.0, "width": 2.0, "height": 2.0},
                # Vertical pin header buried deep inside board -> MUST NOT be flagged
                {"ref": "J_HDR", "side": "top", "x": 30.0, "y": 20.0, "width": 2.5, "height": 10.0, "package": "PIN_HEADER_1x4"},
                # Edge-mounted RJ45 with default corridor blocked by R1 -> WARN
                {"ref": "J_ETH", "side": "top", "x": 30.0, "y": 5.0, "width": 10.0, "height": 4.0, "package": "RJ45", "mating_side": "bottom"},
                {"ref": "R1", "side": "top", "x": 30.0, "y": 1.5, "width": 2.0, "height": 1.5},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("connector_mating_access",)))
        by_check = r["summary"]["by_check"]["connector_mating_access"]
        self.assertEqual(by_check["ERROR"], 1)
        self.assertEqual(by_check["WARN"], 2)

    def test_th_opposite_side_clearance_error_warn_and_exempt(self):
        board = {
            "units": "mm",
            "components": [
                {"ref": "J1", "side": "top", "x": 10.0, "y": 10.0, "width": 8.0, "height": 4.0},
                {"ref": "U_BOT_HIT", "side": "bottom", "x": 10.0, "y": 10.0, "width": 3.0, "height": 3.0},
                {"ref": "U_BOT_NEAR", "side": "bottom", "x": 13.0, "y": 10.0, "width": 2.0, "height": 2.0},  # left edge 12.0, pad right 11.8 -> 0.2mm gap -> WARN
            ],
            "pads": [
                # Own top comp J1 TH pad hitting bottom U_BOT_HIT -> ERROR, and 0.2mm from U_BOT_NEAR -> WARN
                {"id": "p_th1", "net": "SIG", "layer": "Multi", "x": 11.0, "y": 10.0, "width": 1.6, "height": 1.6, "drill": 0.9, "comp": "J1"},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("th_opposite_side_clearance",)))
        by_check = r["summary"]["by_check"]["th_opposite_side_clearance"]
        self.assertEqual(by_check["ERROR"], 1)
        self.assertEqual(by_check["WARN"], 1)

    def test_tall_component_rework_clearance_gated_and_flagged(self):
        # 1. Without height_mm metadata -> skipped silently
        board_no_h = {
            "units": "mm",
            "components": [
                {"ref": "L1", "side": "top", "x": 10.0, "y": 10.0, "width": 4.0, "height": 4.0},
                {"ref": "U1", "side": "top", "x": 14.5, "y": 10.0, "width": 4.0, "height": 4.0, "package": "QFN-32"},
            ],
        }
        r0 = gc.run_audit(board_no_h, gc.CheckConfig(enabled_checks=("tall_component_rework_clearance",)))
        self.assertEqual(r0["summary"]["by_check"]["tall_component_rework_clearance"]["WARN"], 0)

        # 2. With height_mm >= 5.0 near QFN (gap 0.5mm < 1.0mm) -> WARN
        board_h = {
            "units": "mm",
            "components": [
                {"ref": "L1", "side": "top", "x": 10.0, "y": 10.0, "width": 4.0, "height": 4.0, "height_mm": 6.5},
                {"ref": "U1", "side": "top", "x": 14.5, "y": 10.0, "width": 4.0, "height": 4.0, "package": "QFN-32", "height_mm": 0.9},
            ],
        }
        r1 = gc.run_audit(board_h, gc.CheckConfig(enabled_checks=("tall_component_rework_clearance",)))
        self.assertEqual(r1["summary"]["by_check"]["tall_component_rework_clearance"]["WARN"], 1)

    def test_mounting_hole_rotated_component_obb(self):
        # M3 head Ø=6.0mm (r=3.0mm) at (10,10).
        # 10x1mm bar at (10, 14.5) rotated 0 deg: gap = 4.5 - 0.5 - 3.0 = 1.0mm (safe).
        # Same bar rotated 90 deg: extends down to y = 14.5 - 5.0 = 9.5 -> overlaps head -> ERROR!
        board = {
            "units": "mm",
            "mounting_holes": [{"id": "MH1", "x": 10.0, "y": 10.0, "drill_mm": 3.2, "screw_size": "M3"}],
            "components": [
                {"ref": "BAR1", "side": "top", "x": 10.0, "y": 14.5, "width": 10.0, "height": 1.0, "rotation": 90.0},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("mounting_hole_screw_head_clearance",)))
        self.assertEqual(r["summary"]["by_check"]["mounting_hole_screw_head_clearance"]["ERROR"], 1)

    def test_mounting_hole_vias_and_grounding_ring_exemption(self):
        board = {
            "units": "mm",
            "mounting_holes": [
                {"id": "MH1", "x": 10.0, "y": 10.0, "drill_mm": 3.2, "pad_diameter_mm": 5.0, "screw_size": "M3", "net": "GND", "plated": True},
            ],
            "vias": [
                # Foreign-net via under screw head -> ERROR
                {"id": "v_sig", "net": "VCC", "x": 12.2, "y": 10.0, "diameter": 0.6, "hole": 0.3},
                # Same-net GND stitching via inside plated grounding ring (dist 2.0 <= 2.5+1.0) -> exempt
                {"id": "v_gnd_ring", "net": "GND", "x": 12.0, "y": 10.0, "diameter": 0.6, "hole": 0.3},
                # Same-net non-tented via outside grounding ring? Use larger head or smaller pad_d
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("mounting_hole_screw_head_clearance",)))
        by_check = r["summary"]["by_check"]["mounting_hole_screw_head_clearance"]
        self.assertEqual(by_check["ERROR"], 1)
        self.assertEqual(by_check["WARN"], 0)

        # Now unplated hole with same-net non-tented via under head -> WARN
        board2 = {
            "units": "mm",
            "mounting_holes": [
                {"id": "MH2", "x": 10.0, "y": 10.0, "drill_mm": 3.2, "head_diameter_mm": 9.0, "screw_size": "M3", "net": "GND", "plated": False},
            ],
            "vias": [
                {"id": "v_gnd_out", "net": "GND", "x": 13.8, "y": 10.0, "diameter": 0.6, "hole": 0.3, "tented": False},
            ],
        }
        r2 = gc.run_audit(board2, gc.CheckConfig(enabled_checks=("mounting_hole_screw_head_clearance",)))
        self.assertEqual(r2["summary"]["by_check"]["mounting_hole_screw_head_clearance"]["WARN"], 1)

    def test_mounting_hole_foreign_net_pour_overlap(self):
        board = {
            "units": "mm",
            "mounting_holes": [
                {"id": "MH1", "x": 10.0, "y": 10.0, "drill_mm": 3.2, "screw_size": "M3", "net": "GND", "plated": True},
            ],
            "pours": [
                # Same-net GND pour -> allowed
                {"id": "p_gnd", "net": "GND", "layer": "Top", "bbox": [0, 0, 20, 20]},
                # Foreign-net VCC pour overlapping screw head -> ERROR
                {"id": "p_vcc", "net": "VCC", "layer": "Top", "bbox": [8, 8, 12, 12]},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("mounting_hole_screw_head_clearance",)))
        self.assertEqual(r["summary"]["by_check"]["mounting_hole_screw_head_clearance"]["ERROR"], 1)


    def test_world_space_aabb_body_bbox_not_double_rotated(self):
        """A 4-element [xmin, ymin, xmax, ymax] body_bbox is already world-space and must not be rotated again."""
        # Two 0603 caps rotated 270 deg (0.8mm wide in X, 1.6mm tall in Y), 1.50mm apart in X -> 0.70mm real gap.
        board = {
            "units": "mm",
            "components": [
                {"ref": "C13", "side": "top", "rotation": 270.0, "body_bbox": [9.6, 9.2, 10.4, 10.8], "bbox_source": "assembly"},
                {"ref": "C14", "side": "top", "rotation": 270.0, "body_bbox": [11.1, 9.2, 11.9, 10.8], "bbox_source": "assembly"},
            ],
            "pads": [],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("component_body_collision",)))
        self.assertEqual(r["summary"]["by_check"]["component_body_collision"]["ERROR"], 0)
        self.assertEqual(r["summary"]["by_check"]["component_body_collision"]["WARN"], 0)

    # ------------------------------------------------------------------
    # New P0/P1 Routing, DFM, HDI, QFN, Crystal & Power Hard Gates
    # ------------------------------------------------------------------
    def test_trace_to_trace_pad_clearance_and_exemptions(self):
        board = {
            "units": "mm",
            "layer_count": 4,
            "tracks": [
                # Too narrow (< 0.09 mm on 4L)
                _seg("w1", "SIG_NARROW", "Top", 0, 0, 5, 0, 0.07),
                # Foreign trace-to-trace violation: gap = 0.18 - 0.12 = 0.06 < 0.09
                _seg("t1", "NET_A", "Top", 10, 0, 15, 0, 0.12),
                _seg("t2", "NET_B", "Top", 10, 0.18, 15, 0.18, 0.12),
                # Clean trace-to-trace: gap = 0.25 - 0.12 = 0.13 >= 0.09
                _seg("t3", "NET_C", "Top", 20, 0, 25, 0, 0.12),
                _seg("t4", "NET_D", "Top", 20, 0.25, 25, 0.25, 0.12),
            ],
            "pads": [
                # Same-comp fine-pitch IC (pitch 0.50 < 0.55, gap 0.12 >= 0.10 hard short) -> exempt
                {"id": "ic1", "net": "PA0", "layer": "Top", "x": 30.0, "y": 0.0, "width": 0.38, "height": 0.8, "comp": "U1", "num": "1"},
                {"id": "ic2", "net": "PA1", "layer": "Top", "x": 30.5, "y": 0.0, "width": 0.38, "height": 0.8, "comp": "U1", "num": "2"},
                # Cross-comp SMD pad-to-pad gap 0.10 < 0.15 -> ERROR
                {"id": "c1", "net": "X1", "layer": "Top", "x": 40.0, "y": 0.0, "width": 0.5, "height": 0.5, "comp": "R1", "num": "1"},
                {"id": "c2", "net": "X2", "layer": "Top", "x": 40.6, "y": 0.0, "width": 0.5, "height": 0.5, "comp": "R2", "num": "1"},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_to_trace_pad_clearance",)))
        kinds = [f["details"]["kind"] for f in r["findings"]]
        self.assertIn("min_trace_width", kinds)
        self.assertIn("trace_to_trace", kinds)
        self.assertIn("smd_pad_to_pad", kinds)
        self.assertEqual(len([k for k in kinds if k == "smd_pad_to_pad"]), 1)

    def test_solder_mask_bridge_web(self):
        # Silent skip when solder_mask_expansion is absent
        r_skip = gc.run_audit(
            {"units": "mm", "pads": [_pad("p1", "A", "Top", 0, 0, 0.5, 0.5), _pad("p2", "B", "Top", 0.65, 0, 0.5, 0.5)]},
            gc.CheckConfig(enabled_checks=("solder_mask_bridge_web",)),
        )
        self.assertEqual(len(r_skip["findings"]), 0)

        # Violation: edge_gap = 0.20, exp = 0.06 each -> web = 0.08 < 0.10 (green) / 0.13 (black)
        board = {
            "units": "mm",
            "solder_mask_color": "black",
            "pads": [
                {"id": "p1", "net": "A", "layer": "Top", "x": 0.0, "y": 0.0, "width": 0.5, "height": 0.5, "solder_mask_expansion": 0.06},
                {"id": "p2", "net": "B", "layer": "Top", "x": 0.70, "y": 0.0, "width": 0.5, "height": 0.5, "solder_mask_expansion": 0.06},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("solder_mask_bridge_web",)))
        self.assertEqual(len(r["findings"]), 1)
        self.assertEqual(r["findings"][0]["details"]["min_web_mm"], 0.13)

    def test_qfn_stencil_window_pane(self):
        # Silent skip when absent
        r_skip = gc.run_audit(
            {"units": "mm", "pads": [{"id": "ep", "net": "GND", "layer": "Top", "x": 0, "y": 0, "width": 3.0, "height": 3.0, "comp": "U1"}]},
            gc.CheckConfig(enabled_checks=("qfn_stencil_window_pane",)),
        )
        self.assertEqual(len(r_skip["findings"]), 0)

        # Unsegmented 1:1 opening -> ERROR on 9 mm^2 pad
        board_bad = {
            "units": "mm",
            "pads": [{
                "id": "ep", "net": "GND", "layer": "Top", "x": 0, "y": 0, "width": 3.0, "height": 3.0, "comp": "U1",
                "paste_apertures": [{"x": 0, "y": 0, "w": 2.9, "h": 2.9}],
            }],
        }
        r_bad = gc.run_audit(board_bad, gc.CheckConfig(enabled_checks=("qfn_stencil_window_pane",)))
        self.assertEqual(r_bad["summary"]["by_check"]["qfn_stencil_window_pane"]["ERROR"], 1)

        # Clean 2x2 window-pane grid (~64% coverage, 0.4 mm web)
        board_ok = {
            "units": "mm",
            "pads": [{
                "id": "ep", "net": "GND", "layer": "Top", "x": 0, "y": 0, "width": 3.0, "height": 3.0, "comp": "U1",
                "paste_apertures": [
                    {"x": -0.8, "y": -0.8, "w": 1.2, "h": 1.2},
                    {"x": 0.8, "y": -0.8, "w": 1.2, "h": 1.2},
                    {"x": -0.8, "y": 0.8, "w": 1.2, "h": 1.2},
                    {"x": 0.8, "y": 0.8, "w": 1.2, "h": 1.2},
                ],
            }],
        }
        r_ok = gc.run_audit(board_ok, gc.CheckConfig(enabled_checks=("qfn_stencil_window_pane",)))
        self.assertEqual(len(r_ok["findings"]), 0)

    def test_drill_to_copper_and_hole_to_hole(self):
        board = {
            "units": "mm",
            "vias": [
                _via("v1", "GND", 0.0, 0.0, d=0.5, hole=0.3),
                _via("v2", "GND", 0.4, 0.0, d=0.5, hole=0.3),  # same-net wall gap 0.10 < 0.20 -> ERROR
            ],
            "tracks": [
                _seg("s1", "SIG1", "Top", 0.0, 0.35, 5.0, 0.35, 0.15),  # gap = 0.35 - 0.15 - 0.075 = 0.125 < 0.20
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("drill_to_copper_and_hole_to_hole",)))
        kinds = [f["details"]["kind"] for f in r["findings"]]
        self.assertIn("hole_to_hole", kinds)
        self.assertIn("drill_to_copper", kinds)

    def test_bga_vip_pofv_exemption_and_microvia(self):
        board = {
            "units": "mm",
            "components": [{"ref": "U1", "package": "BGA-100", "x": 0, "y": 0, "width": 5, "height": 5}],
            "pads": [
                {"id": "p1", "net": "NET1", "layer": "Top", "x": 0, "y": 0, "width": 0.3, "height": 0.3, "comp": "U1", "num": "A1"},
                {"id": "p2", "net": "NET2", "layer": "Top", "x": 2, "y": 0, "width": 0.3, "height": 0.3, "comp": "U1", "num": "A2"},
            ],
            "vias": [
                # POFV exempts drill_in_pad ERROR -> INFO
                _via("v_pofv", "NET1", 0, 0, d=0.25, hole=0.10, via_fill="pofv"),
                # No POFV -> ERROR in bga_vip_without_pofv_and_microvia
                _via("v_nopofv", "NET2", 2, 0, d=0.25, hole=0.10),
                # Microvia with drill > 0.10 and aspect ratio > 0.75 (0.10 / 0.12 = 0.83)
                _via("v_uv", "NET3", 5, 0, d=0.25, hole=0.12, viaType="microvia"),
            ],
            "stackup": {"dielectric_mm": 0.10},
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("via_pad_clearance", "bga_vip_without_pofv_and_microvia")))
        vpc = [f for f in r["findings"] if f["check"] == "via_pad_clearance" and f["net"] == "NET1"]
        self.assertTrue(any(f["severity"] == "INFO" and f["details"]["kind"] == "drill_in_pad_pofv" for f in vpc))
        bga_kinds = [f["details"]["kind"] for f in r["findings"] if f["check"] == "bga_vip_without_pofv_and_microvia"]
        self.assertIn("bga_vip_without_pofv", bga_kinds)
        self.assertIn("microvia_drill_limit", bga_kinds)
        self.assertIn("microvia_aspect_ratio", bga_kinds)

    def test_qfn_thermal_via_pitch_tenting_and_density(self):
        board = {
            "units": "mm",
            "pads": [
                {"id": "ep_empty", "net": "GND", "layer": "Top", "x": 0, "y": 0, "width": 3.0, "height": 3.0, "comp": "U1"},
                {"id": "ep_bad", "net": "GND", "layer": "Top", "x": 10, "y": 0, "width": 3.0, "height": 3.0, "comp": "U2"},
                # Mechanical shield lug should be excluded
                {"id": "lug", "net": "GND", "layer": "Top", "x": 20, "y": 0, "width": 3.0, "height": 3.0, "comp": "SHD1"},
            ],
            "vias": [
                _via("tv1", "GND", 9.8, 0, d=0.45, hole=0.25, tented=True),
                _via("tv2", "GND", 10.2, 0, d=0.45, hole=0.25, tented=False),  # pitch 0.40 < 0.65
            ],
            "pours": [
                {"id": "gnd_in", "net": "GND", "layer": "Bottom", "bbox": [8, -2, 12, 2], "connect_mode": "spoke"},
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("thermal_via_array_density", "qfn_thermal_via_pitch_and_tenting")))
        dens = [f for f in r["findings"] if f["check"] == "thermal_via_array_density"]
        self.assertEqual(len(dens), 1)
        self.assertEqual(dens[0]["details"]["pad_id"], "ep_empty")
        qfn_kinds = [f["details"]["kind"] for f in r["findings"] if f["check"] == "qfn_thermal_via_pitch_and_tenting"]
        self.assertIn("thermal_via_pitch", qfn_kinds)
        self.assertIn("thermal_via_tented_no_pofv", qfn_kinds)
        self.assertIn("thermal_plane_spoke_connect", qfn_kinds)

    def test_via_dfm_limits_pth_and_plugged_drill(self):
        board = {
            "units": "mm",
            "layer_count": 2,
            "pads": [
                {"id": "pth1", "net": "VIN", "layer": "Multi", "x": 0, "y": 0, "width": 1.2, "height": 1.2, "holeDiameter": 1.0},  # AR = 0.10 < 0.18
            ],
            "vias": [
                _via("vp", "GND", 5, 0, d=0.9, hole=0.6, plugged=True),  # > 0.50 plugged drill
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("via_dfm_limits",)))
        metrics = [f["details"]["metric"] for f in r["findings"]]
        self.assertIn("pth_annular_ring", metrics)
        self.assertIn("plugged_via_drill", metrics)

    def test_crystal_layout_symmetry_keepout_and_side(self):
        board = {
            "units": "mm",
            "components": [
                {"ref": "Y1", "side": "top", "x": 5, "y": 5, "width": 4, "height": 4},
                {"ref": "C1", "side": "bottom", "x": 8, "y": 5, "width": 1, "height": 0.5},
            ],
            "pads": [
                {"id": "yp1", "net": "XTAL_IN", "layer": "Top", "x": 4, "y": 5, "width": 0.5, "height": 0.5, "comp": "Y1", "num": "1"},
                {"id": "c1p1", "net": "XTAL_IN", "layer": "Bottom", "x": 8, "y": 5, "width": 0.5, "height": 0.5, "comp": "C1", "num": "1"},
            ],
            "tracks": [
                _seg("x1", "XTAL_IN", "Top", 4, 5, 6, 5, 0.15),      # 2 mm
                _seg("x2", "XTAL_OUT", "Bottom", 4, 6, 9, 6, 0.15),  # 5 mm (|dL| = 3.0 > 2.0, diff layer)
                _seg("sw1", "SW1", "Inner1", 3, 5, 7, 5, 0.3),       # Aggressor under Y1 keepout
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("crystal_layout_check",)))
        kinds = [f["details"]["kind"] for f in r["findings"]]
        self.assertIn("crystal_pair_length_mismatch", kinds)
        self.assertIn("crystal_pair_layer_mismatch", kinds)
        self.assertIn("crystal_keepout_violation", kinds)
        self.assertIn("crystal_load_cap_opposite_side", kinds)

    def test_sw_bst_pour_area_and_test_point(self):
        board = {
            "units": "mm",
            "pours": [{"id": "sw_p", "net": "SW1", "layer": "Top", "bbox": [0, 0, 6, 6]}],  # 36 mm^2 > 25
            "pads": [{"id": "tp1", "net": "SW1", "layer": "Top", "x": 1, "y": 1, "width": 0.8, "height": 0.8, "comp": "TP1", "is_test_pad": True}],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("sw_bst_via_check",)))
        kinds = [f["details"]["kind"] for f in r["findings"]]
        self.assertIn("sw_pour_area_excessive", kinds)
        self.assertIn("sw_test_point_attached", kinds)

    def test_power_via_and_trace_ampacity(self):
        # Silent skip when rail_currents_a absent
        r_skip = gc.run_audit(
            {"units": "mm", "tracks": [_seg("p1", "VBUS", "Top", 0, 0, 5, 0, 0.2)]},
            gc.CheckConfig(enabled_checks=("power_via_ampacity_count", "power_trace_ampacity_ipc2152")),
        )
        self.assertEqual(len(r_skip["findings"]), 0)

        board = {
            "units": "mm",
            "copper_weight_oz": 1.0,
            "rail_currents_a": {"VBUS": 3.0},
            "tracks": [
                _seg("p1", "VBUS", "Top", 0, 0, 5, 0, 0.5),     # needs 1.14 mm
                _seg("p2", "VBUS", "Bottom", 5, 0, 10, 0, 1.5),
            ],
            "vias": [_via("v1", "VBUS", 5, 0, d=0.5, hole=0.3)],  # needs 15 vias, has 1 -> ERROR
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("power_via_ampacity_count", "power_trace_ampacity_ipc2152")))
        self.assertEqual(r["summary"]["by_check"]["power_via_ampacity_count"]["ERROR"], 1)
        self.assertEqual(r["summary"]["by_check"]["power_trace_ampacity_ipc2152"]["ERROR"], 1)

    def test_trace_to_board_edge_and_slot_clearance(self):
        board = {
            "units": "mm",
            "board_outline": [[0, 0], [20, 0], [20, 20], [0, 20]],
            "cutouts": [
                {"polygon": [[8, 8], [12, 8], [12, 12], [8, 12]], "plated": False},
                {"polygon": [[14, 14], [16, 14], [16, 16], [14, 16]], "plated": True},
            ],
            "tracks": [
                _seg("e1", "SIG1", "Top", 0.2, 2, 0.2, 6, 0.15),   # edge gap 0.125 < 0.25 -> ERROR
                _seg("s1", "SIG2", "Top", 7.85, 9, 7.85, 11, 0.15),  # slot gap 0.075 < 0.20 -> ERROR
                _seg("p1", "SIG3", "Top", 13.9, 14, 13.9, 16, 0.15),  # plated cutout -> exempt
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_to_board_edge_and_slot_clearance",)))
        kinds = [f["details"]["kind"] for f in r["findings"]]
        self.assertEqual(kinds.count("trace_to_board_edge"), 1)
        self.assertEqual(kinds.count("trace_to_cutout"), 1)

    def test_pad_entry_thermal_symmetry_and_ground_tie(self):
        board = {
            "units": "mm",
            "components": [{"ref": "R1", "package": "0402", "side": "top", "x": 0, "y": 0, "width": 1.0, "height": 0.5}],
            "pads": [
                {"id": "r1_1", "net": "SIG", "layer": "Top", "x": -0.45, "y": 0, "width": 0.5, "height": 0.5, "comp": "R1", "num": "1"},
                {"id": "r1_2", "net": "AGND", "layer": "Top", "x": 0.45, "y": 0, "width": 0.5, "height": 0.5, "comp": "R1", "num": "2"},
            ],
            "tracks": [
                _seg("ra", "SIG", "Top", -2, 0, -0.45, 0, 0.15),
                _seg("rb", "AGND", "Top", 0.45, 0, 2, 0, 0.50),  # ratio 3.33x > 2.0 -> WARN
            ],
            "vias": [
                # Two separated AGND/PGND tie points (> 2.0 mm apart)
                _via("va1", "AGND", 10, 0, d=0.5, hole=0.3),
                _via("vp1", "PGND", 10.1, 0, d=0.5, hole=0.3),
                _via("va2", "AGND", 20, 0, d=0.5, hole=0.3),
                _via("vp2", "PGND", 20.1, 0, d=0.5, hole=0.3),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("pad_entry_thermal_symmetry", "agnd_pgnd_single_point_tie")))
        self.assertEqual(r["summary"]["by_check"]["pad_entry_thermal_symmetry"]["WARN"], 1)
        self.assertEqual(r["summary"]["by_check"]["agnd_pgnd_single_point_tie"]["WARN"], 1)


    def test_thermal_pad_excludes_passive_capacitors_and_resistors(self):
        board = {
            "units": "mm",
            "components": [
                {"ref": "C4", "x": 10, "y": 10, "layer": "Top"},
                {"ref": "R1", "x": 20, "y": 10, "layer": "Top"},
                {"ref": "U1", "x": 30, "y": 10, "layer": "Top"},
            ],
            "pads": [
                {"id": "c4_1", "comp": "C4", "num": "1", "net": "GND", "layer": "Top", "x": 9, "y": 10, "w": 1.6, "h": 1.8},
                {"id": "r1_1", "comp": "R1", "num": "1", "net": "GND", "layer": "Top", "x": 19, "y": 10, "w": 1.6, "h": 1.8},
                {"id": "u1_ep", "comp": "U1", "num": "EP", "net": "GND", "layer": "Top", "x": 30, "y": 10, "w": 3.0, "h": 3.0},
            ],
            "vias": [],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("thermal_via_array_density", "qfn_thermal_via_pitch_and_tenting")))
        fs = r["findings"]
        self.assertEqual(len(fs), 1)
        self.assertIn("U1.EP", fs[0]["message"])

    # ------------------------------------------------------------------
    # Cross-layer same-net overlap / tight parallel fold-back
    # ------------------------------------------------------------------
    def test_cross_layer_same_net_overlap_error_warn_and_clean(self):
        board = {
            "units": "mm",
            "tracks": [
                # +3V3: F.Cu vs B.Cu direct vertical overlap (cdist=0, ov=4.0 mm) -> ERROR
                _seg("p3_top", "+3V3", "F.Cu", 0, 0, 4, 0, 0.50),
                _seg("p3_bot", "+3V3", "B.Cu", 0, 0, 4, 0, 0.50),
                # SIG_ERR: F.Cu vs B.Cu reverse fold-back directly overlapping (ov=0.5 mm >= 0.30 mm) -> ERROR
                _seg("se_top", "SIG_ERR", "F.Cu", 0, 5, 2, 5, 0.25),
                _seg("se_bot", "SIG_ERR", "B.Cu", 2, 5, 1.5, 5, 0.25),
                # SIG_WARN: tight parallel fold-back (w=0.30, cdist=0.40 -> edge_gap=0.10 mm, ov=1.2 mm >= 0.80 mm) -> WARN
                _seg("sw_top", "SIG_WARN", "F.Cu", 0, 10, 2, 10, 0.30),
                _seg("sw_bot", "SIG_WARN", "B.Cu", 0.5, 10.40, 1.7, 10.40, 0.30),
                # GND: cross-layer direct overlap -> MUST be skipped
                _seg("g_top", "GND", "F.Cu", 0, 15, 5, 15, 0.50),
                _seg("g_bot", "GND", "B.Cu", 0, 15, 5, 15, 0.50),
                # SIG_ORTHO: 90 deg orthogonal cross-layer crossing -> MUST NOT be reported
                _seg("o_top", "SIG_ORTHO", "F.Cu", 0, 20, 4, 20, 0.25),
                _seg("o_bot", "SIG_ORTHO", "B.Cu", 2, 18, 2, 22, 0.25),
                # SIG_STUB: short via fanout stub (ov=0.25 mm < 0.30 mm) -> MUST NOT be reported
                _seg("st_top", "SIG_STUB", "F.Cu", 0, 25, 2, 25, 0.25),
                _seg("st_bot", "SIG_STUB", "B.Cu", 1.75, 25, 3, 25, 0.25),
                # SIG_SHORT_WARN: edge_gap=0.10 mm but ov=0.50 mm (< 0.80 mm) -> MUST NOT be reported
                _seg("shw_top", "SIG_SHORT_WARN", "F.Cu", 0, 30, 2, 30, 0.30),
                _seg("shw_bot", "SIG_SHORT_WARN", "B.Cu", 0.5, 30.40, 1.0, 30.40, 0.30),
                # SIG_FAR: edge_gap=0.20 mm (> 0.15 mm) -> MUST NOT be reported
                _seg("far_top", "SIG_FAR", "F.Cu", 0, 35, 4, 35, 0.30),
                _seg("far_bot", "SIG_FAR", "B.Cu", 0, 35.50, 4, 35.50, 0.30),
                # SIG_SAME_LAYER: same layer overlap -> not handled by cross-layer check
                _seg("sl_a", "SIG_SAME_LAYER", "F.Cu", 0, 40, 4, 40, 0.30),
                _seg("sl_b", "SIG_SAME_LAYER", "F.Cu", 0, 40, 4, 40, 0.30),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("cross_layer_same_net_overlap",)))
        by_net = {f["net"]: f for f in r["findings"]}
        self.assertEqual(set(by_net.keys()), {"+3V3", "SIG_ERR", "SIG_WARN"})
        self.assertEqual(r["summary"]["by_check"]["cross_layer_same_net_overlap"], {"ERROR": 2, "WARN": 1, "INFO": 0})
        self.assertEqual(r["summary"]["totals"], {"ERROR": 2, "WARN": 1, "INFO": 0})
        self.assertEqual(by_net["+3V3"]["severity"], "ERROR")
        self.assertEqual(by_net["+3V3"]["details"]["kind"], "direct_overlap")
        self.assertEqual(by_net["SIG_ERR"]["severity"], "ERROR")
        self.assertEqual(by_net["SIG_ERR"]["details"]["kind"], "direct_overlap")
        self.assertAlmostEqual(by_net["SIG_ERR"]["details"]["overlap_mm"], 0.50, places=2)
        self.assertEqual(by_net["SIG_WARN"]["severity"], "WARN")
        self.assertEqual(by_net["SIG_WARN"]["details"]["kind"], "near_parallel")
        self.assertAlmostEqual(by_net["SIG_WARN"]["details"]["edge_gap_mm"], 0.10, places=3)

import math  # noqa: E402


if __name__ == "__main__":
    unittest.main()
