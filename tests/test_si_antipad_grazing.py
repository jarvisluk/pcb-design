"""Unit tests for the via_antipad_grazing check in pcb_si_check."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "skills" / "pcb-design" / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from _si.checks_plane import check_via_antipad_grazing
from _si.cli import main as si_main
from _si.cli import run_audit
from _si.models import (
    ALL_CHECKS,
    BoardData,
    DiffPair,
    StackupLayer,
    Track,
    Via,
    _P1Config,
)


def _make_board(
    tracks: list[Track],
    vias: list[Via],
    diff_pairs: list[DiffPair] | None = None,
) -> BoardData:
    stackup = [
        StackupLayer(name="Top", layer_type="signal", index=0, z_mm=0.0, dielectric_below_mm=0.18),
        StackupLayer(name="In1.Cu", layer_type="plane", index=1, z_mm=0.18, dielectric_below_mm=0.80, net="GND"),
        StackupLayer(name="In2.Cu", layer_type="plane", index=2, z_mm=0.98, dielectric_below_mm=0.18, net="GND"),
        StackupLayer(name="Bottom", layer_type="signal", index=3, z_mm=1.16),
    ]
    return BoardData(
        units_input="mm",
        unit_scale=1.0,
        stackup=stackup,
        tracks=tracks,
        vias=vias,
        pads=[],
        diff_pairs=diff_pairs or [],
        pours=[],
        board_outline=None,
        cutouts=[],
        components=[],
    )


class TestViaAntipadGrazing(unittest.TestCase):
    def test_registered_in_all_checks(self) -> None:
        self.assertIn("via_antipad_grazing", ALL_CHECKS)

    def test_merged_2via_peanut_antipad_warn(self) -> None:
        # Two foreign signal vias 0.80 mm apart (<= 1.05 mm), centered at (5.0, 0.55) and (5.8, 0.55).
        # HS trace runs along y=0.0 -> distance to segment is 0.55 mm (< 0.65 mm).
        board = _make_board(
            tracks=[Track(id="t1", net="USB_DP", layer="Top", sx=0.0, sy=0.0, ex=10.0, ey=0.0, width=0.15)],
            vias=[
                Via(id="v1", net="SIG_A", x=5.0, y=0.55, diameter=0.45, drill=0.2, antipad_mm=0.75),
                Via(id="v2", net="SIG_B", x=5.8, y=0.55, diameter=0.45, drill=0.2, antipad_mm=0.75),
            ],
            diff_pairs=[DiffPair(name="USB", pos_net="USB_DP", neg_net="USB_DM")],
        )
        findings = check_via_antipad_grazing(board, _P1Config())
        merged = [f for f in findings if f.details.get("kind") == "merged_2via_antipad"]
        self.assertEqual(len(merged), 1)
        self.assertEqual(merged[0].severity, "WARN")
        self.assertEqual(merged[0].rule, "via_antipad_grazing")
        self.assertEqual(merged[0].details["via_ids"], ["v1", "v2"])
        self.assertAlmostEqual(merged[0].details["distance_mm"], 0.55, places=3)
        self.assertAlmostEqual(merged[0].details["via_pair_spacing_mm"], 0.80, places=3)
        # Single via distance is 0.55 mm >= 0.48 mm -> no single_via_antipad finding
        single = [f for f in findings if f.details.get("kind") == "single_via_antipad"]
        self.assertEqual(single, [])

    def test_single_via_warn_and_error(self) -> None:
        # v_warn at y=0.42 (0.35 <= 0.42 < 0.48 -> WARN)
        # v_err  at y=0.30 (< 0.35 -> ERROR)
        board = _make_board(
            tracks=[Track(id="t1", net="USB_DP", layer="Top", sx=0.0, sy=0.0, ex=20.0, ey=0.0, width=0.15)],
            vias=[
                Via(id="v_warn", net="SIG_A", x=4.0, y=0.42, diameter=0.45, drill=0.2, antipad_mm=0.75),
                Via(id="v_err", net="SIG_B", x=14.0, y=0.30, diameter=0.45, drill=0.2, antipad_mm=0.75),
            ],
        )
        findings = check_via_antipad_grazing(board, _P1Config())
        by_via = {f.details["via_id"]: f for f in findings if f.details.get("kind") == "single_via_antipad"}
        self.assertEqual(set(by_via.keys()), {"v_warn", "v_err"})
        self.assertEqual(by_via["v_warn"].severity, "WARN")
        self.assertEqual(by_via["v_err"].severity, "ERROR")
        self.assertAlmostEqual(by_via["v_warn"].details["distance_mm"], 0.42, places=3)
        self.assertAlmostEqual(by_via["v_err"].details["distance_mm"], 0.30, places=3)

    def test_same_net_and_same_diff_pair_exempt(self) -> None:
        board = _make_board(
            tracks=[Track(id="t1", net="USB_DP", layer="Top", sx=0.0, sy=0.0, ex=10.0, ey=0.0, width=0.15)],
            vias=[
                Via(id="v_same", net="USB_DP", x=3.0, y=0.10, diameter=0.45, drill=0.2, antipad_mm=0.75),
                Via(id="v_pair", net="USB_DM", x=3.5, y=0.10, diameter=0.45, drill=0.2, antipad_mm=0.75),
            ],
            diff_pairs=[DiffPair(name="USB", pos_net="USB_DP", neg_net="USB_DM")],
        )
        findings = check_via_antipad_grazing(board, _P1Config())
        self.assertEqual(findings, [])

    def test_gnd_via_exempt(self) -> None:
        board = _make_board(
            tracks=[Track(id="t1", net="PCIE_TX0P", layer="Top", sx=0.0, sy=0.0, ex=10.0, ey=0.0, width=0.15)],
            vias=[
                Via(id="g1", net="GND", x=4.0, y=0.10, diameter=0.45, drill=0.2, antipad_mm=0.75),
                Via(id="g2", net="AGND", x=4.6, y=0.10, diameter=0.45, drill=0.2, antipad_mm=0.75),
            ],
        )
        findings = check_via_antipad_grazing(board, _P1Config())
        self.assertEqual(findings, [])

    def test_clean_clearance_pass(self) -> None:
        # Pair spacing > 1.05 mm and single via distance >= 0.48 mm
        board = _make_board(
            tracks=[Track(id="t1", net="USB_DP", layer="Top", sx=0.0, sy=0.0, ex=10.0, ey=0.0, width=0.15)],
            vias=[
                Via(id="v1", net="SIG_A", x=2.0, y=0.55, diameter=0.45, drill=0.2, antipad_mm=0.75),
                Via(id="v2", net="SIG_B", x=3.2, y=0.55, diameter=0.45, drill=0.2, antipad_mm=0.75),
                # Close pair (0.8 mm spacing) but far from trace (0.70 mm >= 0.65 mm)
                Via(id="v3", net="SIG_C", x=7.0, y=0.70, diameter=0.45, drill=0.2, antipad_mm=0.75),
                Via(id="v4", net="SIG_D", x=7.8, y=0.70, diameter=0.45, drill=0.2, antipad_mm=0.75),
            ],
        )
        findings = check_via_antipad_grazing(board, _P1Config())
        self.assertEqual(findings, [])

    def test_deduplicates_per_net_and_via_reporting_min_distance(self) -> None:
        board = _make_board(
            tracks=[
                Track(id="t1", net="USB_DP", layer="Top", sx=0.0, sy=0.0, ex=5.0, ey=0.0, width=0.15),
                Track(id="t2", net="USB_DP", layer="Top", sx=5.0, sy=0.0, ex=10.0, ey=0.0, width=0.15),
                Track(id="t3", net="USB_DP", layer="Top", sx=4.8, sy=0.05, ex=5.2, ey=0.05, width=0.15),
            ],
            vias=[
                Via(id="v1", net="SIG_A", x=5.0, y=0.45, diameter=0.45, drill=0.2, antipad_mm=0.75),
            ],
        )
        findings = check_via_antipad_grazing(board, _P1Config())
        self.assertEqual(len(findings), 1)
        self.assertEqual(findings[0].details["track_id"], "t3")
        self.assertAlmostEqual(findings[0].details["distance_mm"], 0.40, places=3)

    def test_standard_net_ignored(self) -> None:
        board = _make_board(
            tracks=[Track(id="t1", net="LED_STATUS", layer="Top", sx=0.0, sy=0.0, ex=10.0, ey=0.0, width=0.15)],
            vias=[Via(id="v1", net="SIG_A", x=5.0, y=0.10, diameter=0.45, drill=0.2, antipad_mm=0.75)],
        )
        findings = check_via_antipad_grazing(board, _P1Config())
        self.assertEqual(findings, [])

    def test_cli_only_and_threshold_flags(self) -> None:
        raw = {
            "units": "mm",
            "stackup": [
                {"name": "Top", "type": "signal", "dielectric_below_mm": 0.18},
                {"name": "In1.Cu", "type": "plane", "net": "GND", "dielectric_below_mm": 0.8},
                {"name": "In2.Cu", "type": "plane", "net": "GND", "dielectric_below_mm": 0.18},
                {"name": "Bottom", "type": "signal"},
            ],
            "tracks": [
                {"id": "t1", "net": "USB_DP", "layer": "Top", "x1": 0.0, "y1": 0.0, "x2": 10.0, "y2": 0.0, "width": 0.15}
            ],
            "vias": [
                {"id": "v1", "net": "SIG_A", "x": 5.0, "y": 0.46, "diameter": 0.45, "drill": 0.2, "antipad_mm": 0.75}
            ],
            "diff_pairs": [{"name": "USB", "pos": "USB_DP", "neg": "USB_DM"}],
        }
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "board.json"
            p.write_text(json.dumps(raw), encoding="utf-8")
            # Default threshold 0.48 catches 0.46 as WARN
            rc_default = si_main([str(p), "--only", "via_antipad_grazing", "--fail-on-warn"])
            self.assertEqual(rc_default, 1)
            # Lowered threshold 0.40 ignores 0.46
            rc_tight = si_main([str(p), "--only", "via_antipad_grazing", "--antipad-graze-mm", "0.40", "--fail-on-warn"])
            self.assertEqual(rc_tight, 0)

        rep = run_audit(raw)
        self.assertIn("via_antipad_grazing", rep["summary"]["by_check"])
        self.assertEqual(rep["summary"]["by_check"]["via_antipad_grazing"]["WARN"], 1)


if __name__ == "__main__":
    unittest.main()
