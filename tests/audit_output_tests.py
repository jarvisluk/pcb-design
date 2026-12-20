#!/usr/bin/env python3
"""Cross-script CLI parity, zero-truncation JSON, --summary-only, and display-filter tests."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "skills" / "pcb-design" / "scripts"


class AuditOutputParityTests(unittest.TestCase):
    def test_geom_summary_only_and_display_filters_preserve_audit_truth(self) -> None:
        # 12 bad_angle findings: 1 ERROR on USB3_TX_P (Top), 11 WARNs on GPIO_* (Bottom)
        tracks = [
            {"id": "u1", "net": "USB3_TX_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 5, "ey": 0, "w": 0.12},
            {"id": "u2", "net": "USB3_TX_P", "layer": "Top", "sx": 5, "sy": 0, "ex": 5, "ey": 5, "w": 0.12},
        ]
        for i in range(11):
            y = 10 + i * 5
            tracks.append({"id": f"ga{i}", "net": f"GPIO_{i}", "layer": "Bottom", "sx": 0, "sy": y, "ex": 5, "ey": y, "w": 0.2})
            tracks.append({"id": f"gb{i}", "net": f"GPIO_{i}", "layer": "Bottom", "sx": 5, "sy": y, "ex": 5, "ey": y + 3, "w": 0.2})

        board = {"units": "mm", "tracks": tracks}
        with tempfile.TemporaryDirectory() as td:
            in_path = Path(td) / "board.json"
            out_path = Path(td) / "nested" / "geom.json"
            in_path.write_text(json.dumps(board), encoding="utf-8")

            # 1) --summary-only + --out-json: full JSON on disk, compact summary + root-cause groups on stdout
            p_sum = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), str(in_path), "--only", "bad_angle", "--out-json", str(out_path), "--summary-only"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_sum.returncode, 1)
            self.assertIn("Full untruncated JSON written to:", p_sum.stdout)
            self.assertIn("Top root-cause groups by (check, net)", p_sum.stdout)
            self.assertNotIn("Findings by check", p_sum.stdout)
            saved = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertEqual(len(saved["findings"]), 12)

            # 2) --min-severity ERROR + --net USB3* filters display only; unfiltered totals stay visible
            p_flt = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), str(in_path), "--only", "bad_angle", "--min-severity", "ERROR", "--net", "USB3*"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_flt.returncode, 1)
            self.assertIn("Display filter (min-severity=ERROR; net=USB3*): showing 1/12 findings (unfiltered totals: ERROR=1, WARN=11, INFO=0)", p_flt.stdout)
            self.assertIn("USB3_TX_P", p_flt.stdout)
            self.assertNotIn("on net GPIO_0", p_flt.stdout)

    def test_antenna_cli_max_per_check_caps_text_only_never_json(self) -> None:
        board = {
            "units": "mm",
            "board_outline": [[0, 0], [50, 0], [50, 40], [0, 40]],
            "antenna_zones": [
                {
                    "id": "ANT1",
                    "polygon": [[18, 34], [32, 34], [32, 40], [18, 40]],
                    "layers": "ALL",
                }
            ],
            "vias": [{"x": 20.0 + i * 1.0, "y": 37.0, "od": 0.4, "net": "SIG"} for i in range(8)],
        }
        with tempfile.TemporaryDirectory() as td:
            in_path = Path(td) / "ant.json"
            out_path = Path(td) / "nested" / "ant_report.json"
            in_path.write_text(json.dumps(board), encoding="utf-8")

            proc = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_antenna_check.py"), str(in_path), "--only", "antenna_via_pad_intrusion", "--max-per-check", "2", "--out-json", str(out_path)],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc.returncode, 1)
            self.assertIn("... (6 more in antenna_via_pad_intrusion;", proc.stdout)
            saved = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertEqual(len(saved["findings"]), 8)
            self.assertEqual(saved["summary"]["totals"]["ERROR"], 8)
            self.assertFalse(saved["summary"]["passed"])

    def test_silkscreen_only_out_json_and_summary_only(self) -> None:
        board = {
            "units": "mm",
            "silk_texts": [
                {"id": "t1", "text": "R1", "layer": "TopSilk", "x": 10, "y": 10, "height": 0.5, "stroke_width": 0.1},
                {"id": "t2", "text": "R2", "layer": "BottomSilk", "x": 20, "y": 20, "height": 0.5, "stroke_width": 0.1},
            ],
        }
        with tempfile.TemporaryDirectory() as td:
            in_path = Path(td) / "silk.json"
            out_path = Path(td) / "sub" / "silk_report.json"
            in_path.write_text(json.dumps(board), encoding="utf-8")

            proc = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_silkscreen_check.py"), str(in_path), "--only", "silk_dfm", "--layer", "top_silk", "--out-json", str(out_path)],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc.returncode, 1)
            self.assertTrue(out_path.exists())
            saved = json.loads(out_path.read_text(encoding="utf-8"))
            # Full JSON has both TopSilk and BottomSilk DFM errors, while display filtered to top_silk
            self.assertGreaterEqual(len(saved["findings"]), 2)
            self.assertIn("Display filter (layer=top_silk):", proc.stdout)

    def test_si_fail_on_warn_and_nested_out_json(self) -> None:
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB3_TX", "pos": "USB3_TX_P", "neg": "USB3_TX_N", "data_rate_gbps": 5.0}],
            "tracks": [
                {"id": "p1", "net": "USB3_TX_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 60, "ey": 0, "w": 0.12},
                {"id": "n1", "net": "USB3_TX_N", "layer": "Top", "sx": 0, "sy": -0.3, "ex": 60, "ey": -0.3, "w": 0.12},
            ],
        }
        with tempfile.TemporaryDirectory() as td:
            in_path = Path(td) / "si.json"
            out_path = Path(td) / "deep" / "dir" / "si_report.json"
            in_path.write_text(json.dumps(board), encoding="utf-8")

            proc = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_si_check.py"), str(in_path), "--only", "fiber_weave_skew_risk", "--fail-on-warn", "--summary-only", "--out-json", str(out_path)],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc.returncode, 1)
            self.assertTrue(out_path.exists())
            self.assertIn("Full untruncated JSON written to:", proc.stdout)
            saved = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertEqual(saved["summary"]["totals"]["WARN"], 1)


if __name__ == "__main__":
    unittest.main()
