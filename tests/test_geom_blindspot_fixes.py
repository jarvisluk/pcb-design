"""Unit tests for power_neckdown, long marginal dangling stubs, and 0-deg/foldback bad_angle fixes."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "skills" / "pcb-design" / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from _geom.checks_topology import check_bad_angles, check_dangling_trace_stub
from _geom.checks_width import check_power_neckdown
from _geom.models import ALL_CHECKS, CHECK_GROUPS, CheckConfig, Pad, Segment, Via


def _seg(
    seg_id: str,
    net: str,
    layer: str,
    sx: float,
    sy: float,
    ex: float,
    ey: float,
    width: float,
) -> Segment:
    return Segment(seg_id=seg_id, net=net, layer=layer, sx=sx, sy=sy, ex=ex, ey=ey, width=width)


class TestPowerNeckdown(unittest.TestCase):
    def test_registered_in_all_checks_and_groups(self) -> None:
        self.assertIn("power_neckdown", ALL_CHECKS)
        self.assertIn("power_neckdown", CHECK_GROUPS["power"])
        self.assertIn("power_neckdown", CHECK_GROUPS["dfm"])
        self.assertIn("power_neckdown", CHECK_GROUPS["geometry"])

    def test_flags_long_narrow_power_neckdown_as_error(self) -> None:
        segs = {
            "VBUS_UFP": [
                _seg("s1", "VBUS_UFP", "Top", 0.0, 0.0, 10.0, 0.0, 0.5),
                _seg("s2", "VBUS_UFP", "Bottom", 10.0, 0.0, 19.53, 0.0, 0.15),
            ]
        }
        findings = check_power_neckdown(segs, {}, config=CheckConfig())
        self.assertEqual(len(findings), 1)
        f = findings[0]
        self.assertEqual(f.check, "power_neckdown")
        self.assertEqual(f.severity, "ERROR")
        self.assertEqual(f.net, "VBUS_UFP")
        self.assertEqual(f.details["kind"], "power_trunk_neckdown")
        self.assertAlmostEqual(f.details["run_length_mm"], 9.53, places=2)
        self.assertAlmostEqual(f.details["min_width_mm"], 0.15, places=3)

    def test_ignores_short_power_pad_escape(self) -> None:
        segs = {
            "VBUS_UFP": [
                _seg("s1", "VBUS_UFP", "Top", 0.0, 0.0, 10.0, 0.0, 0.5),
                _seg("s2", "VBUS_UFP", "Top", 10.0, 0.0, 11.0, 0.0, 0.15),  # 1.0 mm < 1.5 mm
            ]
        }
        findings = check_power_neckdown(segs, {}, config=CheckConfig())
        self.assertEqual(findings, [])

    def test_ignores_gnd_net(self) -> None:
        segs = {
            "GND": [
                _seg("s1", "GND", "Top", 0.0, 0.0, 10.0, 0.0, 0.8),
                _seg("s2", "GND", "Top", 10.0, 0.0, 15.0, 0.0, 0.15),
            ]
        }
        findings = check_power_neckdown(segs, {}, config=CheckConfig())
        self.assertEqual(findings, [])

    def test_ignores_wide_power_net_above_abs_threshold(self) -> None:
        segs = {
            "+5V_SYS": [
                _seg("s1", "+5V_SYS", "Top", 0.0, 0.0, 10.0, 0.0, 0.8),
                _seg("s2", "+5V_SYS", "Top", 10.0, 0.0, 15.0, 0.0, 0.30),  # >= 0.25 mm
            ]
        }
        findings = check_power_neckdown(segs, {}, config=CheckConfig())
        self.assertEqual(findings, [])

    def test_flags_thin_signal_below_012_and_median(self) -> None:
        segs = {
            "SIG_NOM": [_seg("n1", "SIG_NOM", "Top", 0.0, 5.0, 20.0, 5.0, 0.15)],
            "HUB_OC0": [_seg("t1", "HUB_OC0", "Top", 0.0, 0.0, 0.377, 0.0, 0.1124)],
        }
        findings = check_power_neckdown(segs, {}, config=CheckConfig())
        self.assertEqual(len(findings), 1)
        f = findings[0]
        self.assertEqual(f.severity, "WARN")
        self.assertEqual(f.net, "HUB_OC0")
        self.assertEqual(f.details["kind"], "thin_signal_trace")

    def test_flags_ultra_thin_signal_below_010_as_error(self) -> None:
        segs = {
            "SIG_NOM": [_seg("n1", "SIG_NOM", "Top", 0.0, 5.0, 20.0, 5.0, 0.15)],
            "TINY_SIG": [_seg("t1", "TINY_SIG", "Top", 0.0, 0.0, 1.0, 0.0, 0.09)],
        }
        findings = check_power_neckdown(segs, {}, config=CheckConfig())
        self.assertEqual(len(findings), 1)
        self.assertEqual(findings[0].severity, "ERROR")

    def test_signal_at_012_is_clean(self) -> None:
        segs = {
            "SIG_NOM": [_seg("n1", "SIG_NOM", "Top", 0.0, 5.0, 20.0, 5.0, 0.15)],
            "OK_SIG": [_seg("t1", "OK_SIG", "Top", 0.0, 0.0, 5.0, 0.0, 0.12)],
        }
        findings = check_power_neckdown(segs, {}, config=CheckConfig())
        self.assertEqual(findings, [])


class TestLongMarginalDanglingStub(unittest.TestCase):
    def test_long_stub_grazing_track_body_reports_error(self) -> None:
        # Main horizontal track along y=0.0, width 0.15 (half=0.075).
        # Long dead-end stub runs from via at (0, 6.63) down to (0, 0.16),
        # where distance to main centerline is 0.16 (just above 0.15 sum of half-widths
        # or inside marginal zone: 0.15 < 0.16 <= 0.15 + tol).
        segs = {
            "UFP_MUX_SEL": [
                _seg("main", "UFP_MUX_SEL", "Bottom", -5.0, 0.0, 5.0, 0.0, 0.15),
                _seg("stub", "UFP_MUX_SEL", "Bottom", 0.0, 6.63, 0.0, 0.16, 0.15),
            ]
        }
        vias = {
            "UFP_MUX_SEL": [
                Via(via_id="v1", net="UFP_MUX_SEL", x=0.0, y=6.63, diameter=0.45, hole=0.2),
            ]
        }
        pads = {
            "UFP_MUX_SEL": [
                Pad(pad_id="p1", net="UFP_MUX_SEL", layer="Bottom", x=-5.0, y=0.0, width=0.5, height=0.5, is_through_hole=False),
                Pad(pad_id="p2", net="UFP_MUX_SEL", layer="Bottom", x=5.0, y=0.0, width=0.5, height=0.5, is_through_hole=False),
            ]
        }
        findings = check_dangling_trace_stub(segs, vias, pads, [], set(), CheckConfig())
        errs = [f for f in findings if f.severity == "ERROR" and f.net == "UFP_MUX_SEL"]
        self.assertTrue(errs, f"Expected ERROR dangling stub, got: {findings}")
        self.assertGreaterEqual(errs[0].details["stub_length_mm"], 6.0)

    def test_clean_connected_trace_has_no_dangling_stub(self) -> None:
        segs = {
            "SIG_OK": [
                _seg("s1", "SIG_OK", "Top", 0.0, 0.0, 5.0, 0.0, 0.15),
            ]
        }
        pads = {
            "SIG_OK": [
                Pad(pad_id="p1", net="SIG_OK", layer="Top", x=0.0, y=0.0, width=0.5, height=0.5, is_through_hole=False),
                Pad(pad_id="p2", net="SIG_OK", layer="Top", x=5.0, y=0.0, width=0.5, height=0.5, is_through_hole=False),
            ]
        }
        findings = check_dangling_trace_stub(segs, {}, pads, [], set(), CheckConfig())
        self.assertEqual(findings, [])


class TestZeroDegFoldbackAndAcidTrap(unittest.TestCase):
    def test_zero_deg_overlap_at_junction_reports_error(self) -> None:
        # Three segments meeting at (0, 0), two overlapping at 0.0 deg.
        segs = {
            "SIG_J": [
                _seg("s1", "SIG_J", "Top", -5.0, 0.0, 0.0, 0.0, 0.15),
                _seg("s2", "SIG_J", "Top", 0.0, 0.0, 5.0, 0.0, 0.15),
                _seg("s3", "SIG_J", "Top", 0.0, 0.0, 3.0, 0.0, 0.15),
            ]
        }
        findings = check_bad_angles(segs, set(), CheckConfig())
        errs = [
            f for f in findings
            if f.severity == "ERROR" and f.details.get("kind") == "acute_junction"
            and f.details.get("angle_deg", 99.0) <= 1.0
        ]
        self.assertTrue(errs, f"Expected 0-deg acute_junction ERROR, got: {findings}")

    def test_extreme_180_short_bevel_foldback_on_normal_net_is_error(self) -> None:
        # U-turn with a 0.07 mm bevel on a non-critical net (turn=180 deg)
        segs = {
            "UFP_SBU1": [
                _seg("sa", "UFP_SBU1", "Bottom", 0.0, 0.0, 2.0, 0.0, 0.15),
                _seg("sm", "UFP_SBU1", "Bottom", 2.0, 0.0, 2.0, 0.07, 0.15),
                _seg("sc", "UFP_SBU1", "Bottom", 2.0, 0.07, 0.0, 0.07, 0.15),
            ]
        }
        findings = check_bad_angles(segs, set(), CheckConfig())
        fb = [f for f in findings if f.details.get("kind") == "short_bevel_foldback"]
        self.assertTrue(fb, f"Expected short_bevel_foldback finding, got: {findings}")
        self.assertEqual(fb[0].severity, "ERROR")


if __name__ == "__main__":
    unittest.main()
