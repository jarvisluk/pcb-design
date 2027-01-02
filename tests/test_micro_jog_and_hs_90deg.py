#!/usr/bin/env python3
"""Unit tests for micro_jog_kink and highspeed_90deg_bend geometry detectors."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "skills" / "pcb-design" / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from pcb_geom_check import CheckConfig, run_audit  # noqa: E402


def _seg(net: str, sx: float, sy: float, ex: float, ey: float, width: float = 0.127, layer: str = "F.Cu") -> dict:
    return {
        "net": net,
        "layer": layer,
        "sx": sx,
        "sy": sy,
        "ex": ex,
        "ey": ey,
        "width": width,
    }


def _via(net: str, x: float, y: float, diameter: float = 0.45, hole: float = 0.25) -> dict:
    return {"net": net, "x": x, "y": y, "diameter": diameter, "hole": hole}


def _pad(net: str, x: float, y: float, w: float = 0.5, h: float = 0.8, layer: str = "F.Cu") -> dict:
    return {"net": net, "layer": layer, "x": x, "y": y, "width": w, "height": h}


class TestMicroJogAndHs90Deg(unittest.TestCase):
    def test_z_dogleg_45_horizontal_45_near_via_caught_error_on_hs(self) -> None:
        # 45-deg -> tiny 0.25 mm horizontal -> 45-deg dogleg on diff-pair net right near a via
        # d_perp = 0.25 * sin(45°) ≈ 0.177 mm (in (0.02, 0.45])
        board = {
            "units": "mm",
            "diffPairs": [{"name": "DFP2_SSTX", "pos": "DFP2_SSTX_P", "neg": "DFP2_SSTX_N"}],
            "tracks": [
                _seg("DFP2_SSTX_P", 0.0, 0.0, 2.0, 2.0, 0.127),
                _seg("DFP2_SSTX_P", 2.0, 2.0, 2.25, 2.0, 0.127),
                _seg("DFP2_SSTX_P", 2.25, 2.0, 4.25, 4.0, 0.127),
            ],
            "vias": [_via("DFP2_SSTX_P", 2.1, 2.2)],
            "pads": [],
        }
        rep = run_audit(board, CheckConfig(enabled_checks=("micro_jog_kink",)))
        hits = [f for f in rep["findings"] if f["check"] == "micro_jog_kink"]
        self.assertEqual(len(hits), 1)
        self.assertEqual(hits[0]["severity"], "ERROR")
        self.assertEqual(hits[0]["details"]["kind"], "z_micro_jog")
        self.assertAlmostEqual(hits[0]["details"]["lateral_offset_mm"], 0.25 * math.sin(math.radians(45.0)), places=3)

    def test_pad_exit_vertical_tiny_oblique_jog_vertical_kink_caught(self) -> None:
        # Pad at (0, 0). Trace exits vertically to (0, 0.5), then tiny 0.25 mm oblique jog
        # (dx=0.05, dy=0.25 -> ~11.3° deflection from vertical), then continues vertically.
        # Caught as micro_jog_kink (z_micro_jog) on general signal net as WARN.
        board = {
            "units": "mm",
            "tracks": [
                _seg("SIG_DATA", 0.0, 0.0, 0.0, 0.5, 0.15),
                _seg("SIG_DATA", 0.0, 0.5, 0.05, 0.75, 0.15),
                _seg("SIG_DATA", 0.05, 0.75, 0.05, 3.0, 0.15),
            ],
            "pads": [_pad("SIG_DATA", 0.0, 0.0, 0.6, 0.6)],
        }
        rep = run_audit(board, CheckConfig(enabled_checks=("micro_jog_kink",)))
        hits = [f for f in rep["findings"] if f["check"] == "micro_jog_kink"]
        self.assertGreaterEqual(len(hits), 1)
        self.assertTrue(all(h["severity"] == "WARN" for h in hits))
        self.assertTrue(any(h["details"]["kind"] == "z_micro_jog" for h in hits))

    def test_2seg_micro_angle_kink_near_pad_caught_and_inside_pad_exempt(self) -> None:
        # Outside pad: 0.25 mm segment at 10 deg deflection right outside a via/pad -> caught as ERROR on HS net
        board_outside = {
            "units": "mm",
            "tracks": [
                _seg("DFP2_SSRX_P", 0.0, 0.0, 0.25, 0.044, 0.127),  # ~10 deg
                _seg("DFP2_SSRX_P", 0.25, 0.044, 3.25, 0.044, 0.127),
            ],
            "pads": [_pad("DFP2_SSRX_P", 0.0, 0.0, 0.25, 0.25)],
            "vias": [_via("DFP2_SSRX_P", 0.1, 0.05)],
        }
        rep_out = run_audit(board_outside, CheckConfig(enabled_checks=("micro_jog_kink",)))
        hits_out = [f for f in rep_out["findings"] if f["check"] == "micro_jog_kink"]
        self.assertEqual(len(hits_out), 1)
        self.assertEqual(hits_out[0]["severity"], "ERROR")
        self.assertEqual(hits_out[0]["details"]["kind"], "micro_angle_kink")

        # Fully inside pad bbox: internal pad-center alignment segment -> NOT flagged
        board_inside = {
            "units": "mm",
            "tracks": [
                _seg("DFP2_SSRX_P", 0.0, 0.0, 0.20, 0.035, 0.127),  # ~10 deg, fully inside 1.0x1.0 pad
                _seg("DFP2_SSRX_P", 0.20, 0.035, 3.20, 0.035, 0.127),
            ],
            "pads": [_pad("DFP2_SSRX_P", 0.0, 0.0, 1.0, 1.0)],
        }
        rep_in = run_audit(board_inside, CheckConfig(enabled_checks=("micro_jog_kink",)))
        hits_in = [f for f in rep_in["findings"] if f["check"] == "micro_jog_kink"]
        self.assertEqual(len(hits_in), 0)

    def test_large_intentional_obstacle_detour_not_flagged(self) -> None:
        # d_perp > 0.5 mm and len(s2) > 0.8 mm -> must NOT trigger micro_jog_kink
        board = {
            "units": "mm",
            "tracks": [
                _seg("DFP2_SSTX_P", 0.0, 0.0, 3.0, 0.0, 0.127),
                _seg("DFP2_SSTX_P", 3.0, 0.0, 3.9, 0.9, 0.127),  # len=1.27 mm, d_perp=0.9 mm
                _seg("DFP2_SSTX_P", 3.9, 0.9, 6.9, 0.9, 0.127),
            ],
        }
        rep = run_audit(board, CheckConfig(enabled_checks=("micro_jog_kink",)))
        self.assertEqual(len(rep["findings"]), 0)

    def test_normal_45_chamfered_diff_pair_turn_not_flagged(self) -> None:
        board = {
            "units": "mm",
            "diffPairs": [{"name": "DFP2_SSTX", "pos": "DFP2_SSTX_P", "neg": "DFP2_SSTX_N"}],
            "tracks": [
                _seg("DFP2_SSTX_P", 0.0, 0.0, 3.0, 0.0, 0.127),
                _seg("DFP2_SSTX_P", 3.0, 0.0, 4.0, 1.0, 0.127),
                _seg("DFP2_SSTX_P", 4.0, 1.0, 4.0, 4.0, 0.127),
                _seg("DFP2_SSTX_N", 0.0, 0.3, 2.88, 0.3, 0.127),
                _seg("DFP2_SSTX_N", 2.88, 0.3, 3.7, 1.12, 0.127),
                _seg("DFP2_SSTX_N", 3.7, 1.12, 3.7, 4.0, 0.127),
            ],
        }
        rep = run_audit(board, CheckConfig(enabled_checks=("micro_jog_kink", "highspeed_90deg_bend")))
        self.assertEqual(len(rep["findings"]), 0)

    def test_highspeed_90deg_bend_error_on_diff_pair(self) -> None:
        board = {
            "units": "mm",
            "diffPairs": [{"name": "DFP2_SSTX", "pos": "DFP2_SSTX_P", "neg": "DFP2_SSTX_N"}],
            "tracks": [
                _seg("DFP2_SSTX_P", 0.0, 0.0, 3.0, 0.0, 0.127),
                _seg("DFP2_SSTX_P", 3.0, 0.0, 3.0, 3.0, 0.127),
            ],
        }
        rep = run_audit(board, CheckConfig(enabled_checks=("highspeed_90deg_bend",)))
        hits = [f for f in rep["findings"] if f["check"] == "highspeed_90deg_bend"]
        self.assertEqual(len(hits), 1)
        self.assertEqual(hits[0]["severity"], "ERROR")
        self.assertAlmostEqual(hits[0]["details"]["angle_deg"], 90.0, places=1)

    def test_highspeed_90deg_t_junction_not_flagged(self) -> None:
        board = {
            "units": "mm",
            "diffPairs": [{"name": "DFP2_SSTX", "pos": "DFP2_SSTX_P", "neg": "DFP2_SSTX_N"}],
            "tracks": [
                _seg("DFP2_SSTX_P", 0.0, 0.0, 6.0, 0.0, 0.127),
                _seg("DFP2_SSTX_P", 3.0, 0.0, 3.0, 3.0, 0.127),
            ],
        }
        rep = run_audit(board, CheckConfig(enabled_checks=("highspeed_90deg_bend",)))
        self.assertEqual(len(rep["findings"]), 0)

    def test_90deg_on_slow_gpio_and_power_not_flagged(self) -> None:
        board = {
            "units": "mm",
            "tracks": [
                _seg("LED_STATUS", 0.0, 0.0, 3.0, 0.0, 0.15),
                _seg("LED_STATUS", 3.0, 0.0, 3.0, 3.0, 0.15),
                _seg("3V3", 0.0, 5.0, 3.0, 5.0, 0.5),
                _seg("3V3", 3.0, 5.0, 3.0, 8.0, 0.5),
            ],
        }
        rep = run_audit(board, CheckConfig(enabled_checks=("highspeed_90deg_bend",)))
        self.assertEqual(len(rep["findings"]), 0)

    def test_highspeed_90deg_inside_pad_not_flagged(self) -> None:
        board = {
            "units": "mm",
            "diffPairs": [{"name": "DFP2_SSTX", "pos": "DFP2_SSTX_P", "neg": "DFP2_SSTX_N"}],
            "tracks": [
                _seg("DFP2_SSTX_P", 0.0, 0.0, 3.0, 0.0, 0.127),
                _seg("DFP2_SSTX_P", 3.0, 0.0, 3.0, 3.0, 0.127),
            ],
            "pads": [_pad("DFP2_SSTX_P", 3.0, 0.0, 0.6, 0.6)],
        }
        rep = run_audit(board, CheckConfig(enabled_checks=("highspeed_90deg_bend",)))
        self.assertEqual(len(rep["findings"]), 0)


if __name__ == "__main__":
    unittest.main()
