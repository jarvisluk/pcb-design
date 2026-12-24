#!/usr/bin/env python3
"""Unit tests for diff-pair bridge and via-geometry checks:
- high_speed_short_via_bridge
- diff_pair_via_inline_orientation
- meander_in_via_crossing_zone
"""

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
    layer: str,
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


def _via(
    via_id: str,
    net: str,
    x: float,
    y: float,
    d: float = 0.5,
    hole: float = 0.3,
) -> dict:
    return {"id": via_id, "net": net, "x": x, "y": y, "d": d, "hole": hole}


def _usb3_bridge_board(
    minor_len: float = 4.0,
    crossing_net: str | None = "GPIO_EN",
    extra_diff_pairs: list[dict] | None = None,
    pair_name: str = "UP_SSTX",
    pos_net: str = "UP_SSTXP",
    neg_net: str = "UP_SSTXM",
) -> dict:
    x_start = 10.0
    x_end = x_start + minor_len
    x_mid = 0.5 * (x_start + x_end)
    tracks = [
        # P leg: Top (0->10), Bottom bridge (10->x_end), Top (x_end->x_end+12)
        _seg("p_t1", pos_net, "Top", 0.0, 0.0, x_start, 0.0, 0.15),
        _seg("p_b1", pos_net, "Bottom", x_start, 0.0, x_end, 0.0, 0.15),
        _seg("p_t2", pos_net, "Top", x_end, 0.0, x_end + 12.0, 0.0, 0.15),
        # N leg: Top (0->10), Bottom bridge (10->x_end), Top (x_end->x_end+12)
        _seg("n_t1", neg_net, "Top", 0.0, 0.3, x_start, 0.3, 0.15),
        _seg("n_b1", neg_net, "Bottom", x_start, 0.3, x_end, 0.3, 0.15),
        _seg("n_t2", neg_net, "Top", x_end, 0.3, x_end + 12.0, 0.3, 0.15),
    ]
    if crossing_net is not None:
        tracks.append(_seg("fx", crossing_net, "Top", x_mid, -2.0, x_mid, 2.0, 0.15))
    vias = [
        _via("vp1", pos_net, x_start, 0.0),
        _via("vp2", pos_net, x_end, 0.0),
        _via("vn1", neg_net, x_start, 0.3),
        _via("vn2", neg_net, x_end, 0.3),
    ]
    dps = [{"name": pair_name, "p": pos_net, "n": neg_net}]
    if extra_diff_pairs:
        dps.extend(extra_diff_pairs)
    return {"units": "mm", "tracks": tracks, "vias": vias, "pads": [], "diffPairs": dps}


class TestGeomBridgeRules(unittest.TestCase):
    # ------------------------------------------------------------------
    # 1. high_speed_short_via_bridge
    # ------------------------------------------------------------------
    def test_hs_bridge_triggers_warn_on_lower_speed_crossing(self):
        board = _usb3_bridge_board(minor_len=4.0, crossing_net="GPIO_EN")
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("high_speed_short_via_bridge",)))
        self.assertEqual(len(r["findings"]), 1, msg=r["findings"])
        f = r["findings"][0]
        self.assertEqual(f["severity"], "WARN")
        self.assertEqual(f["check"], "high_speed_short_via_bridge")
        self.assertEqual(f["layer"], "Bottom")
        self.assertTrue(f["details"]["speed_inversion"])
        self.assertEqual(f["details"]["crossed_nets"], ["GPIO_EN"])
        self.assertAlmostEqual(f["details"]["minor_length_mm"], 4.0, places=3)
        self.assertEqual(f["coords_mm"], [[12.0, 0.15]])

    def test_hs_bridge_same_tier_crossing_exempt(self):
        board = _usb3_bridge_board(
            minor_len=4.0,
            crossing_net="PCIE_TX0P",
            extra_diff_pairs=[{"name": "PCIE_TX0", "p": "PCIE_TX0P", "n": "PCIE_TX0M"}],
        )
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("high_speed_short_via_bridge",)))
        self.assertEqual(r["findings"], [], msg=r["findings"])

    def test_hs_bridge_gnd_only_crossing_exempt(self):
        board = _usb3_bridge_board(minor_len=4.0, crossing_net="GND")
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("high_speed_short_via_bridge",)))
        self.assertEqual(r["findings"], [], msg=r["findings"])

    def test_hs_bridge_long_minor_layer_exempt(self):
        board = _usb3_bridge_board(minor_len=10.0, crossing_net="GPIO_EN")
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("high_speed_short_via_bridge",)))
        self.assertEqual(r["findings"], [], msg=r["findings"])

    def test_hs_bridge_custom_max_len_triggers(self):
        board = _usb3_bridge_board(minor_len=10.0, crossing_net="GPIO_EN")
        r = gc.run_audit(
            board,
            gc.CheckConfig(
                enabled_checks=("high_speed_short_via_bridge",),
                hs_bridge_max_len_mm=12.0,
            ),
        )
        self.assertEqual(len(r["findings"]), 1, msg=r["findings"])
        self.assertEqual(r["findings"][0]["severity"], "WARN")

    def test_hs_bridge_usb2_pair_exempt(self):
        board = _usb3_bridge_board(
            minor_len=4.0,
            crossing_net="GPIO_EN",
            pair_name="DN1_USB2",
            pos_net="DN1_DP",
            neg_net="DN1_DM",
        )
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("high_speed_short_via_bridge",)))
        self.assertEqual(r["findings"], [], msg=r["findings"])

    def test_hs_bridge_fanout_stub_not_bridge(self):
        # Short Bottom fanout stub at the end of a long Top trunk (only 1 transition via to Top).
        # Extra vias sit far away on Top/Bottom without forming a minor->major->minor bridge.
        board = {
            "units": "mm",
            "diffPairs": [{"name": "UP_SSTX", "p": "UP_SSTXP", "n": "UP_SSTXM"}],
            "pads": [],
            "tracks": [
                _seg("p_b_stub", "UP_SSTXP", "Bottom", 0.0, 0.0, 2.0, 0.0, 0.15),
                _seg("p_t_trunk", "UP_SSTXP", "Top", 2.0, 0.0, 20.0, 0.0, 0.15),
                _seg("n_b_stub", "UP_SSTXM", "Bottom", 0.0, 0.3, 2.0, 0.3, 0.15),
                _seg("n_t_trunk", "UP_SSTXM", "Top", 2.0, 0.3, 20.0, 0.3, 0.15),
                _seg("fx", "GPIO_EN", "Top", 1.0, -2.0, 1.0, 2.0, 0.15),
            ],
            "vias": [
                _via("vp1", "UP_SSTXP", 2.0, 0.0),
                _via("vp2", "UP_SSTXP", 20.0, 0.0),
                _via("vn1", "UP_SSTXM", 2.0, 0.3),
                _via("vn2", "UP_SSTXM", 20.0, 0.3),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("high_speed_short_via_bridge",)))
        self.assertEqual(r["findings"], [], msg=r["findings"])

    # ------------------------------------------------------------------
    # 2. diff_pair_via_inline_orientation
    # ------------------------------------------------------------------
    def test_inline_via_triggers_warn_zero_deg(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "DP1", "p": "DP1_P", "n": "DP1_N"}],
            "pads": [],
            "vias": [
                _via("vp", "DP1_P", 10.0, 0.0),
                _via("vn", "DP1_N", 11.0, 0.0),
            ],
            "tracks": [
                _seg("sp", "DP1_P", "Top", 5.0, 0.0, 10.0, 0.0, 0.15),
                _seg("sn", "DP1_N", "Top", 11.0, 0.0, 16.0, 0.0, 0.15),
            ],
        }
        r = gc.run_audit(
            board, gc.CheckConfig(enabled_checks=("diff_pair_via_inline_orientation",))
        )
        self.assertEqual(len(r["findings"]), 1, msg=r["findings"])
        f = r["findings"][0]
        self.assertEqual(f["severity"], "WARN")
        self.assertEqual(f["check"], "diff_pair_via_inline_orientation")
        self.assertEqual(f["layer"], "Top")
        self.assertAlmostEqual(f["details"]["angle_deg"], 0.0, places=2)
        self.assertAlmostEqual(f["details"]["via_dist_mm"], 1.0, places=3)
        self.assertEqual(f["coords_mm"], [[10.0, 0.0], [11.0, 0.0]])

    def test_inline_via_staggered_diagonal_triggers(self):
        # Inter-via vector dx=1.0, dy=0.3 -> atan2(0.3, 1.0) ~= 16.7 deg < 35 deg
        board = {
            "units": "mm",
            "diffPairs": [{"name": "DP1", "p": "DP1_P", "n": "DP1_N"}],
            "pads": [],
            "vias": [
                _via("vp", "DP1_P", 10.0, 0.0),
                _via("vn", "DP1_N", 11.0, 0.3),
            ],
            "tracks": [
                _seg("sp", "DP1_P", "Bottom", 6.0, 0.0, 10.0, 0.0, 0.15),
            ],
        }
        r = gc.run_audit(
            board, gc.CheckConfig(enabled_checks=("diff_pair_via_inline_orientation",))
        )
        self.assertEqual(len(r["findings"]), 1, msg=r["findings"])
        f = r["findings"][0]
        self.assertEqual(f["layer"], "Bottom")
        self.assertAlmostEqual(f["details"]["angle_deg"], 16.7, delta=0.2)

    def test_perpendicular_90_deg_via_pair_exempt(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "DP1", "p": "DP1_P", "n": "DP1_N"}],
            "pads": [],
            "vias": [
                _via("vp", "DP1_P", 10.0, 0.0),
                _via("vn", "DP1_N", 10.0, 0.8),
            ],
            "tracks": [
                _seg("sp", "DP1_P", "Top", 5.0, 0.0, 10.0, 0.0, 0.15),
                _seg("sn", "DP1_N", "Top", 5.0, 0.8, 10.0, 0.8, 0.15),
            ],
        }
        r = gc.run_audit(
            board, gc.CheckConfig(enabled_checks=("diff_pair_via_inline_orientation",))
        )
        self.assertEqual(r["findings"], [], msg=r["findings"])

    def test_inline_via_short_segment_ignored(self):
        board = {
            "units": "mm",
            "diffPairs": [{"name": "DP1", "p": "DP1_P", "n": "DP1_N"}],
            "pads": [],
            "vias": [
                _via("vp", "DP1_P", 10.0, 0.0),
                _via("vn", "DP1_N", 11.0, 0.0),
            ],
            "tracks": [
                _seg("sp", "DP1_P", "Top", 9.8, 0.0, 10.0, 0.0, 0.15),  # len=0.20 < 0.25
            ],
        }
        r = gc.run_audit(
            board, gc.CheckConfig(enabled_checks=("diff_pair_via_inline_orientation",))
        )
        self.assertEqual(r["findings"], [], msg=r["findings"])

    # ------------------------------------------------------------------
    # 3. meander_in_via_crossing_zone
    # ------------------------------------------------------------------
    def _meander_board(self, via_net: str, via_x: float, via_y: float) -> dict:
        # Coupled pair along y=0 (P) and y=0.3 (N) from x=0 to x=20 (nom_pitch=0.30, max_dist=0.60),
        # with a short length-tuning meander bump on P dipping to y=-0.5 (0.80 mm from N > max_dist).
        # Extra length on P = 1.0 mm <= 1.27 mm so it classifies as length_tuning_meander.
        return {
            "units": "mm",
            "diffPairs": [{"name": "USB2_A", "p": "USB2_DP", "n": "USB2_DM"}],
            "pads": [],
            "tracks": [
                _seg("p1", "USB2_DP", "Top", 0.0, 0.0, 9.0, 0.0, 0.15),
                _seg("pm1", "USB2_DP", "Top", 9.0, 0.0, 9.0, -0.5, 0.15),
                _seg("pm2", "USB2_DP", "Top", 9.0, -0.5, 9.5, -0.5, 0.15),
                _seg("pm3", "USB2_DP", "Top", 9.5, -0.5, 9.5, 0.0, 0.15),
                _seg("p2", "USB2_DP", "Top", 9.5, 0.0, 20.0, 0.0, 0.15),
                _seg("n1", "USB2_DM", "Top", 0.0, 0.3, 20.0, 0.3, 0.15),
            ],
            "vias": [
                _via("v_foreign", via_net, via_x, via_y),
            ],
        }

    def test_meander_near_foreign_signal_via_triggers_warn(self):
        board = self._meander_board("SPI_CLK", 9.25, -0.8)  # 0.30 mm from pm2 (y=-0.5)
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("meander_in_via_crossing_zone",)))
        self.assertEqual(len(r["findings"]), 1, msg=r["findings"])
        f = r["findings"][0]
        self.assertEqual(f["severity"], "WARN")
        self.assertEqual(f["check"], "meander_in_via_crossing_zone")
        self.assertEqual(f["layer"], "Top")
        self.assertEqual(f["details"]["foreign_via_net"], "SPI_CLK")
        self.assertAlmostEqual(f["details"]["distance_mm"], 0.3, places=3)

    def test_meander_clean_open_area_exempt(self):
        board = self._meander_board("SPI_CLK", 9.25, -2.2)  # 1.70 mm from pm2 >= 0.70 mm
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("meander_in_via_crossing_zone",)))
        self.assertEqual(r["findings"], [], msg=r["findings"])

    def test_meander_near_gnd_via_exempt(self):
        board = self._meander_board("GND", 9.25, -0.8)
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("meander_in_via_crossing_zone",)))
        self.assertEqual(r["findings"], [], msg=r["findings"])

    # ------------------------------------------------------------------
    # 4. CLI --only and --json integration
    # ------------------------------------------------------------------
    def test_cli_only_and_json_flags(self):
        board = _usb3_bridge_board(minor_len=4.0, crossing_net="GPIO_EN")
        with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as tf:
            json.dump(board, tf)
            tmp_path = tf.name
        try:
            proc = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT_PATH),
                    tmp_path,
                    "--only",
                    "high_speed_short_via_bridge,diff_pair_via_inline_orientation,meander_in_via_crossing_zone",
                    "--json",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr)
            report = json.loads(proc.stdout)
            self.assertEqual(report["summary"]["totals"]["ERROR"], 0)
            self.assertEqual(report["summary"]["by_check"]["high_speed_short_via_bridge"]["WARN"], 1)
            self.assertIn("diff_pair_via_inline_orientation", report["summary"]["by_check"])
            self.assertIn("meander_in_via_crossing_zone", report["summary"]["by_check"])
        finally:
            Path(tmp_path).unlink(missing_ok=True)


if __name__ == "__main__":
    unittest.main()
