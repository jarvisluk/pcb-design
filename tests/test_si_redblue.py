#!/usr/bin/env python3
"""Unit tests for Red/Blue-approved SI script fixes (M1, M8-A, M8-B)."""

from __future__ import annotations

import sys
import unittest
import warnings
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "skills" / "pcb-design" / "scripts"
sys.path.insert(0, str(SCRIPTS_DIR))

import pcb_si_check as si
from _si.checks_safety_weave import _layer_has_spread_glass
from _si.models import (
    CLOCK_PERIODIC_RE,
    HIGH_SPEED_NET_RE,
    NetSpeedTier,
    classify_net_speed_tier,
)
from _si.parsing import (
    _estimate_copper_layer_count,
    _extract_stackup_list,
    _infer_stackup,
    parse_board,
)


class TestM1StackupExtractionAndGuardrails(unittest.TestCase):
    def test_extract_stackup_list_variants(self):
        layers = [
            {"name": "Top", "type": "signal"},
            {"name": "Bottom", "type": "plane"},
        ]
        self.assertEqual(_extract_stackup_list(layers), layers)
        self.assertEqual(_extract_stackup_list({"layers": layers}), layers)
        self.assertEqual(_extract_stackup_list({"stackup": layers}), layers)
        self.assertEqual(_extract_stackup_list({"copper_layers": layers}), layers)
        self.assertEqual(_extract_stackup_list(None), [])
        # Invalid non-dict entries filtered out
        mixed = ["bad", 123, None, layers[0], layers[1]]
        self.assertEqual(_extract_stackup_list(mixed), layers)
        self.assertEqual(_extract_stackup_list({"layers": ["bad", None]}), [])

    def test_estimate_copper_layer_count_wrapper_and_dielectric(self):
        raw = {
            "stackup": {
                "layers": [
                    {"name": "Top", "type": "signal"},
                    {"name": "Core1", "type": "dielectric"},
                    {"name": "In1.Cu", "type": "plane"},
                    {"name": "Core2", "type": "core"},
                    {"name": "In2.Cu", "type": "plane"},
                    {"name": "Prepreg", "type": "prepreg"},
                    {"name": "Bottom", "type": "signal"},
                ]
            }
        }
        self.assertEqual(_estimate_copper_layer_count(raw), 4)

    def test_empty_after_filter_warns_and_surfaces_finding(self):
        raw = {"stackup": {"layers": ["invalid", 42, None]}, "tracks": [], "pours": []}
        sw: list[str] = []
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            _infer_stackup(raw, [], [], stackup_warnings=sw)
        self.assertTrue(any("no valid layer dicts" in str(w.message) for w in caught))
        self.assertEqual(len(sw), 1)

        with warnings.catch_warnings(record=True):
            warnings.simplefilter("always")
            report = si.run_audit(raw, si.SIConfig(enabled_checks=()))
        self.assertEqual(report["summary"]["by_check"]["stackup_validation"]["WARN"], 1)

    def test_odd_copper_layer_count_warns_and_surfaces_finding(self):
        raw = {
            "stackup": {
                "copper_layers": [
                    {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.5},
                    {"name": "In1.Cu", "type": "plane", "z_mm": 0.5, "dielectric_below_mm": 0.5},
                    {"name": "Bottom", "type": "signal", "z_mm": 1.0, "dielectric_below_mm": 0.0},
                ]
            },
            "tracks": [],
            "pours": [],
        }
        sw: list[str] = []
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            _infer_stackup(raw, [], [], stackup_warnings=sw)
        self.assertTrue(any("odd copper layer count (3)" in str(w.message) for w in caught))
        self.assertEqual(len(sw), 1)

        with warnings.catch_warnings(record=True):
            warnings.simplefilter("always")
            report = si.run_audit(raw, si.SIConfig(enabled_checks=()))
        self.assertEqual(report["summary"]["by_check"]["stackup_validation"]["WARN"], 1)

    def test_layer_has_spread_glass_accepts_dict_wrapper(self):
        raw = {
            "stackup": {
                "layers": [
                    {"name": "Top", "type": "signal", "glass_style": "1067"},
                    {"name": "In1.Cu", "type": "plane", "net": "GND"},
                    {"name": "In2.Cu", "type": "plane", "net": "GND"},
                    {"name": "Bottom", "type": "signal", "glass_style": "1067"},
                ]
            }
        }
        self.assertEqual(_layer_has_spread_glass(raw, {"Top"}), "1067")


class TestM8ARegexBoundaries(unittest.TestCase):
    POSITIVE_HS = (
        "SPI_CLK",
        "SPI_SCK",
        "I2S_CLK_IN",
        "SYS_CLK_24M",
        "REFCLK_100M",
        "WIFI_RF",
        "BT_RF_IN",
        "DDR4_DQ0",
        "USB3_TX_P",
        "PCIE_RX0_N",
    )
    POSITIVE_CLK = (
        "SPI_CLK",
        "SPI_SCK",
        "I2S_CLK_IN",
        "SYS_CLK_24M",
        "REFCLK_100M",
    )
    NEGATIVE_ALL = (
        "NFC_NRF_A",
        "NFC_NRF_B",
        "NRF_RESET",
        "SWDIO",
        "SWCLK",
        "SWITCH_1",
    )

    def test_high_speed_positive_matches(self):
        for net in self.POSITIVE_HS:
            with self.subTest(net=net):
                self.assertIsNotNone(HIGH_SPEED_NET_RE.search(net), f"Expected HS match for {net}")

    def test_clock_positive_matches(self):
        for net in self.POSITIVE_CLK:
            with self.subTest(net=net):
                self.assertIsNotNone(CLOCK_PERIODIC_RE.search(net), f"Expected CLK match for {net}")

    def test_negative_non_matches(self):
        for net in self.NEGATIVE_ALL:
            with self.subTest(net=net):
                self.assertIsNone(CLOCK_PERIODIC_RE.search(net), f"Unexpected CLK match for {net}")
                self.assertIsNone(HIGH_SPEED_NET_RE.search(net), f"Unexpected HS match for {net}")


class TestM8BNetSpeedTier(unittest.TestCase):
    def test_fail_closed_defaults_and_overrides(self):
        # Unclassified USB stays HIGH_SPEED
        self.assertEqual(classify_net_speed_tier("USB_DP"), NetSpeedTier.HIGH_SPEED)
        self.assertEqual(classify_net_speed_tier("USB_D_P"), NetSpeedTier.HIGH_SPEED)
        # Explicit USB2_FS / STANDARD override downgrades USB
        self.assertEqual(
            classify_net_speed_tier("USB_DP", net_speed_tiers={"USB_DP": "USB2_FS"}),
            NetSpeedTier.STANDARD,
        )
        self.assertEqual(
            classify_net_speed_tier("USB_D_P", netclass="STANDARD"),
            NetSpeedTier.STANDARD,
        )
        # LED* stays STANDARD (NOT STATIC_OR_COIL) unless explicitly marked static DC
        self.assertEqual(classify_net_speed_tier("LED_DATA"), NetSpeedTier.STANDARD)
        self.assertEqual(classify_net_speed_tier("LED1"), NetSpeedTier.STANDARD)
        self.assertEqual(
            classify_net_speed_tier("LED_PWR", net_speed_tiers={"LED_PWR": "STATIC_DC"}),
            NetSpeedTier.STATIC_OR_COIL,
        )
        # Pure coil net -> STATIC_OR_COIL
        self.assertEqual(classify_net_speed_tier("NFC_COIL_P"), NetSpeedTier.STATIC_OR_COIL)
        self.assertEqual(classify_net_speed_tier("COIL1"), NetSpeedTier.STATIC_OR_COIL)

    def test_antipad_slot_crossing_downgrades_static_or_coil_to_info(self):
        base_stackup = [
            {"name": "Top", "type": "signal", "z_mm": 0.0, "dielectric_below_mm": 0.18, "er": 4.2},
            {"name": "In1.Cu", "type": "plane", "net": "GND", "z_mm": 0.18, "dielectric_below_mm": 1.20, "er": 4.2},
            {"name": "In2.Cu", "type": "plane", "net": "GND", "z_mm": 1.38, "dielectric_below_mm": 0.18, "er": 4.2},
            {"name": "Bottom", "type": "signal", "z_mm": 1.56, "dielectric_below_mm": 0.0, "er": 4.2},
        ]
        vias = [
            {"id": f"v{i}", "net": f"SIG{i}", "x": 10.0, "y": 8.0 + i * 0.9, "d": 0.5, "hole": 0.3, "antipad_mm": 1.0}
            for i in range(4)
        ]

        # 1. Unclassified USB_DP stays HIGH_SPEED -> ERROR
        hs_board = {
            "units": "mm",
            "stackup": base_stackup,
            "vias": vias,
            "tracks": [{"id": "t1", "net": "USB_DP", "layer": "Top", "sx": 5.0, "sy": 9.35, "ex": 15.0, "ey": 9.35, "w": 0.2}],
        }
        r_hs = si.run_audit(hs_board, si.SIConfig(enabled_checks=("antipad_slot_crossing",)))
        self.assertGreaterEqual(r_hs["summary"]["by_check"]["antipad_slot_crossing"]["ERROR"], 1)

        # 2. Pure coil net -> downgraded to INFO (never silently dropped)
        coil_board = {
            "units": "mm",
            "stackup": base_stackup,
            "vias": vias,
            "tracks": [{"id": "t1", "net": "NFC_COIL_P", "layer": "Top", "sx": 5.0, "sy": 9.35, "ex": 15.0, "ey": 9.35, "w": 0.2}],
        }
        r_coil = si.run_audit(coil_board, si.SIConfig(enabled_checks=("antipad_slot_crossing",)))
        self.assertEqual(r_coil["summary"]["by_check"]["antipad_slot_crossing"]["ERROR"], 0)
        self.assertEqual(r_coil["summary"]["by_check"]["antipad_slot_crossing"]["WARN"], 0)
        self.assertGreaterEqual(r_coil["summary"]["by_check"]["antipad_slot_crossing"]["INFO"], 1)
        self.assertEqual(r_coil["findings"][0]["details"]["speed_tier"], "STATIC_OR_COIL")

    def test_diff_pair_local_skew_downgrades_static_or_coil_to_info(self):
        # Same geometry as late-compensation skew test: 3.0 mm local skew
        def _make_board(pos_net: str, neg_net: str, **extra) -> dict:
            board = {
                "units": "mm",
                "diffPairs": [{"name": "PAIR1", "pos": pos_net, "neg": neg_net, **extra}],
                "tracks": [
                    {"id": "p1", "net": pos_net, "layer": "Top", "sx": 0, "sy": 0, "ex": 2, "ey": 0, "w": 0.12},
                    {"id": "p2", "net": pos_net, "layer": "Top", "sx": 2, "sy": 0, "ex": 2, "ey": 2.0, "w": 0.12},
                    {"id": "p3", "net": pos_net, "layer": "Top", "sx": 2, "sy": 2.0, "ex": 4, "ey": 2.0, "w": 0.12},
                    {"id": "p4", "net": pos_net, "layer": "Top", "sx": 4, "sy": 2.0, "ex": 4, "ey": 0, "w": 0.12},
                    {"id": "p5", "net": pos_net, "layer": "Top", "sx": 4, "sy": 0, "ex": 30, "ey": 0, "w": 0.12},
                    {"id": "n1", "net": neg_net, "layer": "Top", "sx": 0, "sy": -0.3, "ex": 26, "ey": -0.3, "w": 0.12},
                    {"id": "n2", "net": neg_net, "layer": "Top", "sx": 26, "sy": -0.3, "ex": 26, "ey": -2.3, "w": 0.12},
                    {"id": "n3", "net": neg_net, "layer": "Top", "sx": 26, "sy": -2.3, "ex": 28, "ey": -2.3, "w": 0.12},
                    {"id": "n4", "net": neg_net, "layer": "Top", "sx": 28, "sy": -2.3, "ex": 28, "ey": -0.3, "w": 0.12},
                    {"id": "n5", "net": neg_net, "layer": "Top", "sx": 28, "sy": -0.3, "ex": 30, "ey": -0.3, "w": 0.12},
                ],
            }
            return board

        # Pure coil pair -> downgraded to INFO (never silently dropped)
        r_coil = si.run_audit(
            _make_board("NFC_COIL_P", "NFC_COIL_N"),
            si.SIConfig(enabled_checks=("diff_pair_local_skew",)),
        )
        self.assertEqual(r_coil["summary"]["by_check"]["diff_pair_local_skew"]["ERROR"], 0)
        self.assertEqual(r_coil["summary"]["by_check"]["diff_pair_local_skew"]["WARN"], 0)
        self.assertEqual(r_coil["summary"]["by_check"]["diff_pair_local_skew"]["INFO"], 1)
        self.assertEqual(r_coil["findings"][0]["details"]["speed_tier"], "STATIC_OR_COIL")

        # Explicit manifest override to STATIC_OR_COIL -> downgraded to INFO
        r_ov = si.run_audit(
            _make_board("USB3_TX_P", "USB3_TX_N", speed_tier="STATIC_OR_COIL"),
            si.SIConfig(enabled_checks=("diff_pair_local_skew",)),
        )
        self.assertEqual(r_ov["summary"]["by_check"]["diff_pair_local_skew"]["ERROR"], 0)
        self.assertEqual(r_ov["summary"]["by_check"]["diff_pair_local_skew"]["WARN"], 0)
        self.assertEqual(r_ov["summary"]["by_check"]["diff_pair_local_skew"]["INFO"], 1)


if __name__ == "__main__":
    unittest.main()
