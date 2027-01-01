#!/usr/bin/env python3
"""Tests for power-audit hardening (via-cluster bottleneck, current inference, cross-layer teardrop guard)."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = ROOT / "skills" / "pcb-design" / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import pcb_geom_check as gc  # noqa: E402
from _geom.checks_width import infer_current_from_label, resolve_rail_currents  # noqa: E402
from adapters.easyeda_pro import normalize_pcb_payload  # noqa: E402


def _seg(seg_id: str, net: str, layer: str, sx: float, sy: float, ex: float, ey: float, w: float) -> dict:
    return {"id": seg_id, "net": net, "layer": layer, "sx": sx, "sy": sy, "ex": ex, "ey": ey, "width": w}


def _via(via_id: str, net: str, x: float, y: float, d: float = 0.6, hole: float = 0.3) -> dict:
    return {"id": via_id, "net": net, "x": x, "y": y, "d": d, "hole": hole}


def _pad(pad_id: str, net: str, layer: str, x: float, y: float, w: float = 0.8, h: float = 0.8) -> dict:
    return {"id": pad_id, "net": net, "layer": layer, "x": x, "y": y, "w": w, "h": h}


class TestPowerViaClusterBottleneck(unittest.TestCase):
    def test_cluster_bottleneck_catches_isolated_single_via_despite_total_count(self):
        # 5 vias clustered near x=0, 1 isolated via at x=20 (total=6 >= ceil(3.0/0.50))
        board = {
            "units": "mm",
            "rail_currents_a": {"VBUS": 3.0},
            "tracks": [
                _seg("t1", "VBUS", "Top", 0, 0, 20, 0, 1.5),
                _seg("t2", "VBUS", "Bottom", 0, 0, 20, 0, 1.5),
            ],
            "vias": [
                _via("v1", "VBUS", 0.0, 0.0),
                _via("v2", "VBUS", 0.8, 0.0),
                _via("v3", "VBUS", 0.0, 0.8),
                _via("v4", "VBUS", 0.8, 0.8),
                _via("v5", "VBUS", 0.4, 0.4),
                _via("v6", "VBUS", 20.0, 0.0),  # isolated bottleneck cluster
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("power_via_ampacity_count",)))
        findings = r["findings"]
        # Both clusters fail WARN (12), and both have < 6 -> 2 ERRORs
        errors = [f for f in findings if f["severity"] == "ERROR"]
        self.assertEqual(len(errors), 2)
        self.assertTrue(all(f["details"]["kind"] == "power_via_cluster_ampacity" for f in errors))
        sizes = sorted(f["details"]["cluster_size"] for f in errors)
        self.assertEqual(sizes, [1, 5])

    def test_two_tier_thresholds_error_warn_pass(self):
        # 3.0 A -> ERROR < 6, WARN < 12, PASS >= 12
        def _run_with_n(n: int) -> list[dict]:
            vias = [_via(f"v{i}", "VBUS", (i % 4) * 0.6, (i // 4) * 0.6) for i in range(n)]
            board = {
                "units": "mm",
                "rail_currents_a": {"VBUS": 3.0},
                "tracks": [
                    _seg("t1", "VBUS", "Top", 0, 0, 10, 0, 1.5),
                    _seg("t2", "VBUS", "Bottom", 0, 0, 10, 0, 1.5),
                ],
                "vias": vias,
            }
            return gc.run_audit(board, gc.CheckConfig(enabled_checks=("power_via_ampacity_count",)))["findings"]

        f5 = _run_with_n(5)
        self.assertEqual(len(f5), 1)
        self.assertEqual(f5[0]["severity"], "ERROR")
        self.assertEqual(f5[0]["details"]["kind"], "power_via_cluster_ampacity")
        self.assertEqual(f5[0]["details"]["error_min_vias"], 6)
        self.assertEqual(f5[0]["details"]["warn_min_vias"], 12)

        f6 = _run_with_n(6)
        self.assertEqual(len(f6), 1)
        self.assertEqual(f6[0]["severity"], "WARN")
        self.assertEqual(f6[0]["details"]["kind"], "power_via_cluster_ampacity")

        f12 = _run_with_n(12)
        self.assertEqual(len(f12), 0)

    def test_zero_config_single_via_bottleneck(self):
        board_bad = {
            "units": "mm",
            "tracks": [
                _seg("t1", "VBUS_IN", "Top", 0, 0, 5, 0, 0.8),
                _seg("t2", "VBUS_IN", "Bottom", 5, 0, 10, 0, 0.8),
            ],
            "vias": [_via("v1", "VBUS_IN", 5, 0)],
        }
        r_bad = gc.run_audit(board_bad, gc.CheckConfig(enabled_checks=("power_via_ampacity_count",)))
        self.assertEqual(len(r_bad["findings"]), 1)
        self.assertEqual(r_bad["findings"][0]["severity"], "ERROR")
        self.assertEqual(r_bad["findings"][0]["details"]["kind"], "power_single_via_bottleneck")

        # Two parallel vias within 2.5 mm should NOT trigger single-via bottleneck
        board_ok = {
            "units": "mm",
            "tracks": [
                _seg("t1", "VBUS_IN", "Top", 0, 0, 5, 0, 0.8),
                _seg("t2", "VBUS_IN", "Bottom", 5, 0, 10, 0, 0.8),
            ],
            "vias": [_via("v1", "VBUS_IN", 5, 0), _via("v2", "VBUS_IN", 5, 1.0)],
        }
        r_ok = gc.run_audit(board_ok, gc.CheckConfig(enabled_checks=("power_via_ampacity_count",)))
        self.assertEqual(len(r_ok["findings"]), 0)

        # Ordinary signal net should NOT trigger power_single_via_bottleneck
        board_sig = {
            "units": "mm",
            "tracks": [
                _seg("t1", "SIG_CLK", "Top", 0, 0, 5, 0, 0.2),
                _seg("t2", "SIG_CLK", "Bottom", 5, 0, 10, 0, 0.2),
            ],
            "vias": [_via("v1", "SIG_CLK", 5, 0)],
        }
        r_sig = gc.run_audit(board_sig, gc.CheckConfig(enabled_checks=("power_via_ampacity_count",)))
        self.assertEqual(len(r_sig["findings"]), 0)


class TestNetclassCurrentInference(unittest.TestCase):
    def test_label_parsing(self):
        self.assertAlmostEqual(infer_current_from_label("PWR_20V_65W"), 3.25)
        self.assertAlmostEqual(infer_current_from_label("PWR_5V_3A"), 3.0)
        self.assertAlmostEqual(infer_current_from_label("USB_5V_2.4A_OUT"), 2.4)
        self.assertIsNone(infer_current_from_label("UART_TX"))
        self.assertIsNone(infer_current_from_label("GND"))

    def test_resolve_rail_currents_precedence_and_sources(self):
        raw = {
            "rail_currents_a": {"VBUS": 5.0},
            "net_classes": {"PWR_20V_65W": ["VBUS", "PD_IN"]},
            "netclass_map": {"SYS_5V": "PWR_5V_3A"},
        }
        currents, inferred = resolve_rail_currents(raw, ["VBUS", "PD_IN", "SYS_5V", "SIG_12V_24W"])
        self.assertEqual(currents["VBUS"], 5.0)  # explicit wins over 3.25
        self.assertNotIn("VBUS", inferred)
        self.assertAlmostEqual(currents["PD_IN"], 3.25)
        self.assertIn("PD_IN", inferred)
        self.assertAlmostEqual(currents["SYS_5V"], 3.0)
        self.assertAlmostEqual(currents["SIG_12V_24W"], 2.0)

    def test_ipc2152_uses_inferred_current_and_reports_missing_when_info_enabled(self):
        board_inferred = {
            "units": "mm",
            "copper_weight_oz": 1.0,
            "net_classes": {"PWR_20V_65W": ["PD_IN"]},
            "tracks": [_seg("p1", "PD_IN", "Top", 0, 0, 10, 0, 0.5)],  # needs 0.38*3.25=1.235 mm
        }
        r = gc.run_audit(board_inferred, gc.CheckConfig(enabled_checks=("power_trace_ampacity_ipc2152",)))
        self.assertEqual(r["summary"]["by_check"]["power_trace_ampacity_ipc2152"]["ERROR"], 1)
        self.assertAlmostEqual(r["findings"][0]["details"]["current_a"], 3.25)
        self.assertEqual(r["findings"][0]["details"]["current_source"], "inferred")

        # Missing currents with report_info=True -> INFO emitted instead of silent skip
        board_missing = {
            "units": "mm",
            "tracks": [_seg("p1", "VBUS", "Top", 0, 0, 5, 0, 0.2)],
        }
        r_info = gc.run_audit(
            board_missing,
            gc.CheckConfig(enabled_checks=("power_trace_ampacity_ipc2152",), report_info=True),
        )
        self.assertTrue(any(f["severity"] == "INFO" and f["details"].get("kind") == "rail_currents_missing" for f in r_info["findings"]))

    def test_easyeda_pro_adapter_infers_and_flags_missing(self):
        raw_inferred = {
            "netClasses": {"PWR_20V_65W": ["PD_BUS"]},
            "tracks": [
                {"id": "t1", "net": "PD_BUS", "layer": 1, "startX": 0, "startY": 0, "endX": 100, "endY": 0, "width": 20},
            ],
        }
        out_inferred = normalize_pcb_payload(raw_inferred, units="mm")
        self.assertAlmostEqual(out_inferred["rail_currents_a"]["PD_BUS"], 3.25)
        self.assertEqual(out_inferred["metadata_coverage"]["by_field"]["rail_currents_a"]["source"], "inferred")
        self.assertFalse(out_inferred["metadata_coverage"]["rail_currents_missing"])

        raw_missing = {
            "tracks": [
                {"id": "t1", "net": "VBUS", "layer": 1, "startX": 0, "startY": 0, "endX": 100, "endY": 0, "width": 20},
            ],
        }
        out_missing = normalize_pcb_payload(raw_missing, units="mm")
        self.assertTrue(out_missing["metadata_coverage"]["rail_currents_missing"])
        self.assertIn("VBUS", out_missing["metadata_coverage"]["rail_currents_missing_nets"])


class TestTeardropCrossLayerGuard(unittest.TestCase):
    def test_cross_layer_width_step_at_via_is_not_exempted(self):
        # On Top: long 0.25 mm nominal trace + short 0.5 mm segment widened to 0.40 mm touching via.
        # On Bottom: continues at 0.40 mm (> nominal 0.25 + 0.02) -> cross-layer width step, NOT teardrop.
        board = {
            "units": "mm",
            "tracks": [
                _seg("s1", "VBAT", "Top", 0.0, 0.0, 10.0, 0.0, 0.25),
                _seg("s2", "VBAT", "Top", 10.0, 0.0, 10.5, 0.0, 0.40),
                _seg("s3", "VBAT", "Bottom", 10.5, 0.0, 16.0, 0.0, 0.40),
            ],
            "vias": [_via("v1", "VBAT", 10.5, 0.0, d=0.6, hole=0.3)],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_width_uniformity",), report_info=True))
        errors = [f for f in r["findings"] if f["severity"] == "ERROR"]
        self.assertGreaterEqual(len(errors), 1)
        self.assertFalse(
            any(f["severity"] == "INFO" and f["details"].get("exempt_reason") == "teardrop_step" for f in r["findings"])
        )

    def test_true_teardrop_at_via_with_same_width_opposite_layer_remains_exempt(self):
        # Opposite layer continues at 0.25 mm (same as nominal) -> genuine teardrop widening at via.
        board = {
            "units": "mm",
            "tracks": [
                _seg("s1", "SIG_TD", "Top", 0.0, 0.0, 10.0, 0.0, 0.25),
                _seg("s2", "SIG_TD", "Top", 10.0, 0.0, 10.5, 0.0, 0.40),
                _seg("s3", "SIG_TD", "Bottom", 10.5, 0.0, 16.0, 0.0, 0.25),
            ],
            "vias": [_via("v1", "SIG_TD", 10.5, 0.0, d=0.6, hole=0.3)],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("trace_width_uniformity",), report_info=True))
        self.assertEqual(r["summary"]["totals"]["ERROR"], 0)
        self.assertEqual(r["summary"]["totals"]["WARN"], 0)
        self.assertTrue(
            any(f["severity"] == "INFO" and f["details"].get("exempt_reason") == "teardrop_step" for f in r["findings"])
        )


if __name__ == "__main__":
    unittest.main()
