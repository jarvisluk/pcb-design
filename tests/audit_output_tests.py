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

    def test_adaptive_spillover_count_disable_json_out_json_and_drilldown(self) -> None:
        # 60 bad_angle findings: 1 ERROR on USB3_TX_P (Top), 59 WARNs on GPIO_* (Bottom)
        tracks = [
            {"id": "u1", "net": "USB3_TX_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 5, "ey": 0, "w": 0.12},
            {"id": "u2", "net": "USB3_TX_P", "layer": "Top", "sx": 5, "sy": 0, "ex": 5, "ey": 5, "w": 0.12},
        ]
        for i in range(59):
            y = 10 + i * 5
            tracks.append({"id": f"ga{i}", "net": f"GPIO_{i}", "layer": "Bottom", "sx": 0, "sy": y, "ex": 5, "ey": y, "w": 0.2})
            tracks.append({"id": f"gb{i}", "net": f"GPIO_{i}", "layer": "Bottom", "sx": 5, "sy": y, "ex": 5, "ey": y + 3, "w": 0.2})

        board = {"units": "mm", "tracks": tracks}
        tmp_dir = Path(tempfile.gettempdir())
        with tempfile.TemporaryDirectory() as td:
            in_path = Path(td) / "large_board.json"
            in_path.write_text(json.dumps(board), encoding="utf-8")

            # 1) Default text run (>50 findings): auto-spills to tempfile.gettempdir() + compact stdout
            p_auto = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), str(in_path), "--only", "bad_angle"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_auto.returncode, 1)
            self.assertIn("Adaptive spillover active", p_auto.stdout)
            self.assertIn("Top root-cause groups by (check, net)", p_auto.stdout)
            self.assertNotIn("Findings by check", p_auto.stdout)
            spill_path: Path | None = None
            for line in p_auto.stdout.splitlines():
                if line.startswith("Full untruncated JSON written to: "):
                    spill_path = Path(line.split("Full untruncated JSON written to: ", 1)[1].strip())
                    break
            self.assertIsNotNone(spill_path)
            assert spill_path is not None
            try:
                self.assertTrue(spill_path.exists())
                self.assertEqual(spill_path.parent.resolve(), tmp_dir.resolve())
                saved = json.loads(spill_path.read_text(encoding="utf-8"))
                self.assertEqual(len(saved["findings"]), 60)
            finally:
                spill_path.unlink(missing_ok=True)

            # 2) --spillover-threshold 0: disables auto-spillover and prints all 60 inline
            p_off = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), str(in_path), "--only", "bad_angle", "--spillover-threshold", "0"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_off.returncode, 1)
            self.assertNotIn("Adaptive spillover active", p_off.stdout)
            self.assertIn("Findings by check (60/60 shown):", p_off.stdout)

            # 3) --json: never triggers auto-spillover
            p_json = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), str(in_path), "--only", "bad_angle", "--json"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_json.returncode, 1)
            parsed = json.loads(p_json.stdout)
            self.assertEqual(len(parsed["findings"]), 60)

            # 4) Explicit --out-json: reuses target file, does NOT write a duplicate temp file
            before_tmp = set(tmp_dir.glob("pcb_audit_pcb_geom_check_*.json"))
            explicit_out = Path(td) / "explicit.json"
            p_out = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), str(in_path), "--only", "bad_angle", "--out-json", str(explicit_out)],
                capture_output=True, text=True, check=False,
            )
            after_tmp = set(tmp_dir.glob("pcb_audit_pcb_geom_check_*.json"))
            self.assertEqual(p_out.returncode, 1)
            self.assertEqual(after_tmp - before_tmp, set())
            self.assertIn(f"Full untruncated JSON written to: {explicit_out}", p_out.stdout)
            self.assertIn("Adaptive spillover active", p_out.stdout)
            self.assertEqual(len(json.loads(explicit_out.read_text(encoding="utf-8"))["findings"]), 60)

            # 5) Drill-down filter matching 1 finding stays inline (no spillover) while keeping audit truth
            p_drill = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), str(in_path), "--only", "bad_angle", "--min-severity", "ERROR", "--net", "USB3*"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_drill.returncode, 1)
            self.assertNotIn("Adaptive spillover active", p_drill.stdout)
            self.assertIn("Display filter (min-severity=ERROR; net=USB3*): showing 1/60 findings (unfiltered totals: ERROR=1, WARN=59, INFO=0)", p_drill.stdout)

    def test_adaptive_spillover_byte_threshold_under_50_findings(self) -> None:
        # 20 findings (<50) with long net names so rendered text exceeds 16 KB
        tracks = []
        for i in range(20):
            y = i * 5
            long_net = f"LONG_SIGNAL_NET_{i:02d}_" + ("X" * 800)
            tracks.append({"id": f"a{i}", "net": long_net, "layer": "Top", "sx": 0, "sy": y, "ex": 5, "ey": y, "w": 0.2})
            tracks.append({"id": f"b{i}", "net": long_net, "layer": "Top", "sx": 5, "sy": y, "ex": 5, "ey": y + 3, "w": 0.2})

        board = {"units": "mm", "tracks": tracks}
        with tempfile.TemporaryDirectory() as td:
            in_path = Path(td) / "wide_text.json"
            in_path.write_text(json.dumps(board), encoding="utf-8")

            proc = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), str(in_path), "--only", "bad_angle"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc.returncode, 0)
            self.assertIn("Adaptive spillover active", proc.stdout)
            self.assertIn("bytes > 16384 bytes", proc.stdout)
            spill_path: Path | None = None
            for line in proc.stdout.splitlines():
                if line.startswith("Full untruncated JSON written to: "):
                    spill_path = Path(line.split("Full untruncated JSON written to: ", 1)[1].strip())
                    break
            self.assertIsNotNone(spill_path)
            assert spill_path is not None
            try:
                self.assertEqual(len(json.loads(spill_path.read_text(encoding="utf-8"))["findings"]), 20)
            finally:
                spill_path.unlink(missing_ok=True)

    def test_si_default_text_mode_does_not_crash_on_defaultdict(self) -> None:
        board = {
            "units": "mm",
            "diffPairs": [{"name": "USB3_TX", "pos": "USB3_TX_P", "neg": "USB3_TX_N", "data_rate_gbps": 5.0}],
            "tracks": [
                {"id": "p1", "net": "USB3_TX_P", "layer": "Top", "sx": 0, "sy": 0, "ex": 60, "ey": 0, "w": 0.12},
                {"id": "n1", "net": "USB3_TX_N", "layer": "Top", "sx": 0, "sy": -0.3, "ex": 60, "ey": -0.3, "w": 0.12},
            ],
        }
        proc = subprocess.run(
            [sys.executable, str(SCRIPTS_DIR / "pcb_si_check.py"), "-", "--only", "fiber_weave_skew_risk"],
            input=json.dumps(board),
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        self.assertIn("[fiber_weave_skew_risk] (1 finding(s))", proc.stdout)

    def test_sch_check_cli_parity_summary_filter_and_out_json(self) -> None:
        sch = {
            "sch_components": [
                {"ref": "U1", "value": "MCU", "x": 0, "y": 0},
                {"ref": "C1", "value": "100nF", "x": 200, "y": 0},
            ],
            "sch_pins": [
                {"ref": "U1", "pin": "1", "name": "VDD", "net": "VCC3V3", "x": 10, "y": 0},
                {"ref": "U1", "pin": "2", "name": "GND", "net": "GND", "x": 10, "y": -10},
                {"ref": "C1", "pin": "1", "name": "1", "net": "VCC3V3", "x": 200, "y": 0},
                {"ref": "C1", "pin": "2", "name": "2", "net": "GND", "x": 200, "y": -10},
            ],
            "netlist": {"VCC3V3": ["U1.1", "C1.1"], "GND": ["U1.2", "C1.2"]},
        }
        with tempfile.TemporaryDirectory() as td:
            out_path = Path(td) / "sch_out.json"
            proc = subprocess.run(
                [
                    sys.executable, str(SCRIPTS_DIR / "pcb_sch_check.py"), "-",
                    "--only", "decoupling_proximity",
                    "--summary-only", "--net", "VCC*",
                    "--out-json", str(out_path),
                ],
                input=json.dumps(sch),
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr)
            self.assertTrue(out_path.exists())
            self.assertIn("Full untruncated JSON written to:", proc.stdout)
            self.assertIn("Display filter (net=VCC*):", proc.stdout)

    def test_filtered_spillover_preserves_display_filter_banner(self) -> None:
        # 55 GPIO_* + 5 SIG_* bad_angle findings -> filter --net GPIO_* still exceeds 50
        tracks = []
        for i in range(55):
            y = i * 5
            tracks.append({"id": f"ga{i}", "net": f"GPIO_{i}", "layer": "Top", "sx": 0, "sy": y, "ex": 5, "ey": y, "w": 0.2})
            tracks.append({"id": f"gb{i}", "net": f"GPIO_{i}", "layer": "Top", "sx": 5, "sy": y, "ex": 5, "ey": y + 3, "w": 0.2})
        for i in range(5):
            y = 400 + i * 5
            tracks.append({"id": f"sa{i}", "net": f"SIG_{i}", "layer": "Top", "sx": 0, "sy": y, "ex": 5, "ey": y, "w": 0.2})
            tracks.append({"id": f"sb{i}", "net": f"SIG_{i}", "layer": "Top", "sx": 5, "sy": y, "ex": 5, "ey": y + 3, "w": 0.2})

        proc = subprocess.run(
            [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), "-", "--only", "bad_angle", "--net", "GPIO_*"],
            input=json.dumps({"units": "mm", "tracks": tracks}),
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        self.assertIn("Display filter (net=GPIO_*): showing 55/60 findings", proc.stdout)
        self.assertIn("Adaptive spillover active (55 matched/60 total findings > 50)", proc.stdout)
        for line in proc.stdout.splitlines():
            if line.startswith("Full untruncated JSON written to: "):
                Path(line.split("Full untruncated JSON written to: ", 1)[1].strip()).unlink(missing_ok=True)

    def test_unknown_only_check_exits_2_across_all_5_scripts(self) -> None:
        scripts = [
            "pcb_geom_check.py",
            "pcb_si_check.py",
            "pcb_sch_check.py",
            "pcb_silkscreen_check.py",
            "pcb_antenna_check.py",
        ]
        for name in scripts:
            proc = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / name), "-", "--only", "no_such_check_xyz"],
                input=json.dumps({"units": "mm"}),
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc.returncode, 2, msg=f"{name} stderr={proc.stderr}")
            self.assertIn("Unknown check(s):", proc.stderr, msg=name)
            self.assertNotIn("Traceback", proc.stderr, msg=name)

    def test_negative_cap_flags_rejected_and_count_spillover_short_circuits(self) -> None:
        proc = subprocess.run(
            [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), "-", "--max-print", "-1"],
            input=json.dumps({"units": "mm"}),
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(proc.returncode, 2)

        sys.path.insert(0, str(SCRIPTS_DIR))
        try:
            import _audit_output
            calls: list[bool] = []

            def fake_format(report, **kwargs):
                calls.append(bool(kwargs.get("summary_only")))
                return "SUMMARY" if kwargs.get("summary_only") else "FULL"

            report = {
                "summary": {"totals": {"ERROR": 0, "WARN": 60, "INFO": 0}, "passed": True},
                "findings": [{"severity": "WARN", "check": "c", "net": f"N{i}"} for i in range(60)],
            }
            with tempfile.TemporaryDirectory() as td:
                out_path = str(Path(td) / "reused.json")
                rendered = _audit_output.render_adaptive_text_report(
                    report,
                    script_name="test_short_circuit",
                    format_fn=fake_format,
                    out_json_path=out_path,
                    spillover_threshold=50,
                )
            self.assertEqual(calls, [True])
            self.assertIn("Adaptive spillover active", rendered)
        finally:
            if str(SCRIPTS_DIR) in sys.path:
                sys.path.remove(str(SCRIPTS_DIR))

    def test_spillover_oserror_falls_back_to_full_stdout(self) -> None:
        sys.path.insert(0, str(SCRIPTS_DIR))
        try:
            import _audit_output
            from unittest import mock

            def fake_format(report, **kwargs):
                return "SUMMARY" if kwargs.get("summary_only") else "FULL_FALLBACK_TEXT"

            report = {
                "summary": {"totals": {"ERROR": 0, "WARN": 60, "INFO": 0}, "passed": True},
                "findings": [{"severity": "WARN", "check": "c", "net": f"N{i}"} for i in range(60)],
            }
            with mock.patch.object(_audit_output, "write_spillover_json", side_effect=OSError("read-only tmp")):
                rendered = _audit_output.render_adaptive_text_report(
                    report,
                    script_name="test_fallback",
                    format_fn=fake_format,
                    spillover_threshold=50,
                )
            self.assertEqual(rendered, "FULL_FALLBACK_TEXT")
        finally:
            if str(SCRIPTS_DIR) in sys.path:
                sys.path.remove(str(SCRIPTS_DIR))


if __name__ == "__main__":
    unittest.main()
