#!/usr/bin/env python3
"""Red/Blue-approved geometry audit tests (M3, M4, M5, M6, M7)."""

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
    **extra,
) -> dict:
    obj = {
        "id": pad_id,
        "net": net,
        "layer": layer,
        "x": x,
        "y": y,
        "width": w,
        "height": h,
        "holeDiameter": 0.3 if th else 0.0,
    }
    obj.update(extra)
    return obj


class TestGeomRedBlue(unittest.TestCase):
    # ------------------------------------------------------------------
    # M3: track_body anchor with dynamic min_overlap guardrail
    # ------------------------------------------------------------------
    def test_m3_track_body_solid_overlap_connected(self):
        board = {
            "units": "mm",
            "pads": [
                _pad("p1", "PWR", "Top", 0.0, 0.0, w=1.0, h=1.0),
                _pad("p2", "PWR", "Top", 10.0, 0.0, w=1.0, h=1.0),
                _pad("p3", "PWR", "Top", 5.0, 5.0, w=1.0, h=1.0),
            ],
            "tracks": [
                # Wide horizontal bus (w=1.0 mm) along y=0
                _seg("bus", "PWR", "Top", 0.0, 0.0, 10.0, 0.0, w=1.0),
                # Perpendicular trace (w=0.2 mm) stopping at y=0.35 (d=0.35 <= 0.60 - 0.05 = 0.55)
                _seg("tap", "PWR", "Top", 5.0, 5.0, 5.0, 0.35, w=0.2),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("dangling_trace_stub",)))
        self.assertEqual(r["findings"], [], msg=r["findings"])

    def test_m3_track_body_grazing_dynamic_min_overlap_warns(self):
        # Wide-on-wide: seg_w=0.4, other_w=0.4 => half_sum=0.4, min_overlap=max(0.05, 0.25*0.4)=0.10.
        # Endpoint at d=0.32 has 0.08 mm overlap (< 0.10 mm dynamic min_overlap!) -> MUST WARN, never silent pass.
        board = {
            "units": "mm",
            "pads": [
                _pad("p1", "BUS", "Top", 0.0, 0.0, w=0.8, h=0.8),
                _pad("p2", "BUS", "Top", 10.0, 0.0, w=0.8, h=0.8),
                _pad("p3", "BUS", "Top", 5.0, 5.0, w=0.8, h=0.8),
            ],
            "tracks": [
                _seg("bus", "BUS", "Top", 0.0, 0.0, 10.0, 0.0, w=0.4),
                _seg("tap", "BUS", "Top", 5.0, 5.0, 5.0, 0.32, w=0.4),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("dangling_trace_stub",)))
        self.assertEqual(len(r["findings"]), 1)
        f = r["findings"][0]
        self.assertEqual(f["severity"], "WARN")
        self.assertEqual(f["details"]["kind"], "marginal_track_body_overlap")
        self.assertIn("marginal copper overlap", f["message"])

    def test_m3_track_body_no_overlap_remains_dangling(self):
        board = {
            "units": "mm",
            "pads": [
                _pad("p1", "BUS", "Top", 0.0, 0.0, w=0.8, h=0.8),
                _pad("p2", "BUS", "Top", 10.0, 0.0, w=0.8, h=0.8),
                _pad("p3", "BUS", "Top", 5.0, 5.0, w=0.8, h=0.8),
            ],
            "tracks": [
                _seg("bus", "BUS", "Top", 0.0, 0.0, 10.0, 0.0, w=0.4),
                # d=0.60 > half_sum=0.40 -> clearly disconnected floating stub
                _seg("tap", "BUS", "Top", 5.0, 5.0, 5.0, 0.60, w=0.4),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("dangling_trace_stub",)))
        self.assertEqual(len(r["findings"]), 1)
        self.assertEqual(r["findings"][0]["details"]["kind"], "dangling_end_stub")

    # ------------------------------------------------------------------
    # M7: --fab-preset & strict AND drill_in_pad downgrade
    # ------------------------------------------------------------------
    def test_m7_fab_preset_annular_ring_default_vs_jlcpcb_4l(self):
        # Via with annular ring = (0.46 - 0.30) / 2 = 0.08 mm
        board = {
            "units": "mm",
            "vias": [_via("v1", "SIG", 1.0, 1.0, d=0.46, hole=0.30)],
        }
        # Default preset (2-layer safe): 0.08 < 0.10 -> ERROR
        r_def = gc.run_audit(board, gc.CheckConfig(enabled_checks=("via_dfm_limits",)))
        ar_def = [f for f in r_def["findings"] if f["details"].get("metric") == "annular_ring"]
        self.assertEqual(len(ar_def), 1)
        self.assertEqual(ar_def[0]["severity"], "ERROR")

        # CLI --fab-preset jlcpcb-4l-std: 0.075 <= 0.08 < 0.10 -> WARN
        with tempfile.TemporaryDirectory() as tmp:
            bp = Path(tmp) / "board.json"
            bp.write_text(json.dumps(board), encoding="utf-8")
            proc = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT_PATH),
                    str(bp),
                    "--fab-preset",
                    "jlcpcb-4l-std",
                    "--only",
                    "via_dfm_limits",
                    "--json",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr + proc.stdout)
            report = json.loads(proc.stdout)
            ar_jlc = [f for f in report["findings"] if f["details"].get("metric") == "annular_ring"]
            self.assertEqual(len(ar_jlc), 1)
            self.assertEqual(ar_jlc[0]["severity"], "WARN")
            self.assertEqual(ar_jlc[0]["details"]["fab_preset"], "jlcpcb-4l-std")

        # Below 0.075 mm -> still ERROR even on jlcpcb-4l-std
        board_tiny = {
            "units": "mm",
            "vias": [_via("v2", "SIG", 1.0, 1.0, d=0.44, hole=0.30)],  # AR = 0.07 mm
        }
        preset = gc.FAB_PRESETS["jlcpcb-4l-std"]
        r_tiny = gc.run_audit(
            board_tiny,
            gc.CheckConfig(
                enabled_checks=("via_dfm_limits",),
                fab_preset="jlcpcb-4l-std",
                warn_annular_ring_mm=preset["warn_annular_ring_mm"],
                error_annular_ring_mm=preset["error_annular_ring_mm"],
            ),
        )
        ar_tiny = [f for f in r_tiny["findings"] if f["details"].get("metric") == "annular_ring"]
        self.assertEqual(len(ar_tiny), 1)
        self.assertEqual(ar_tiny[0]["severity"], "ERROR")

    def test_m7_drill_in_pad_strict_and_test_pad_no_paste(self):
        cases = [
            # (label, pad_kwargs, via_net, expected_sev)
            ("smd_swclk_with_paste", {"net": "SWCLK", "comp": "U1", "has_paste": True}, "SWCLK", "ERROR"),
            ("smd_r1_net_tp1_unknown_paste", {"net": "TP1", "comp": "R1"}, "TP1", "ERROR"),
            ("tp1_with_paste", {"net": "SWDIO", "comp": "TP1", "has_paste": True}, "SWDIO", "ERROR"),
            ("tp1_unknown_paste", {"net": "SWDIO", "comp": "TP1"}, "SWDIO", "ERROR"),
            ("tp1_no_paste", {"net": "SWDIO", "comp": "TP1", "has_paste": False}, "SWDIO", "WARN"),
            ("explicit_test_pad_no_paste", {"net": "DBG", "comp": "P1", "is_test_pad": True, "has_paste": False}, "DBG", "WARN"),
            ("non_test_pad_no_paste", {"net": "SIG", "comp": "U1", "has_paste": False}, "SIG", "ERROR"),
            ("foreign_tp1_no_paste", {"net": "NET_A", "comp": "TP1", "has_paste": False}, "NET_B", "ERROR"),
        ]
        for label, pkw, vnet, expected in cases:
            with self.subTest(label=label):
                board = {
                    "units": "mm",
                    "pads": [_pad("p1", pkw.pop("net"), "Top", 1.0, 1.0, w=0.8, h=0.8, **pkw)],
                    "vias": [_via("v1", vnet, 1.0, 1.0, d=0.5, hole=0.3)],
                }
                r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("via_pad_clearance",)))
                self.assertEqual(len(r["findings"]), 1, msg=f"{label}: {r['findings']}")
                self.assertEqual(r["findings"][0]["severity"], expected, msg=f"{label}: {r['findings'][0]}")

    # ------------------------------------------------------------------
    # M4/M5: keepout/RF INFO downgrade (never silent drop, acute strict)
    #        and pad_oblique_exit fine-pitch/acute guardrails
    # ------------------------------------------------------------------
    def test_m4_m5_keepout_downgrades_to_info_never_drops_and_keeps_acute_error(self):
        board = {
            "units": "mm",
            "tracks": [
                # 90-deg meander inside keepout zone -> INFO (not dropped!)
                _seg("m1", "HF_COIL_A", "Top", 12.0, 12.0, 16.0, 12.0, 0.25),
                _seg("m2", "HF_COIL_A", "Top", 16.0, 12.0, 16.0, 16.0, 0.25),
                # Acute micro-hook inside keepout zone -> MUST stay ERROR
                _seg("a1", "HF_COIL_A", "Top", 20.0, 12.0, 22.0, 12.0, 0.25),
                _seg("a2", "HF_COIL_A", "Top", 22.0, 12.0, 21.97, 12.03, 0.25),
                # Feedline -> radiator width step inside keepout -> INFO
                _seg("w1", "ANT_RAD", "Top", 12.0, 20.0, 18.0, 20.0, 0.25),
                _seg("w2", "ANT_RAD", "Top", 18.0, 20.0, 22.0, 20.0, 0.60),
                # 50-ohm feedline in rf_nets -> trace_width_uniformity stays ERROR
                _seg("f1", "RF_FEED_50OHM", "Top", 0.0, 0.0, 6.0, 0.0, 0.25),
                _seg("f2", "RF_FEED_50OHM", "Top", 6.0, 0.0, 10.0, 0.0, 0.60),
            ],
            "vias": [
                _via("vg", "GND", 0.0, 0.0, d=0.5, hole=0.3),
                _via("vr", "HF_COIL_A", 20.0, 20.0, d=0.5, hole=0.3),
            ],
        }
        manifest = {
            "version": 1,
            "exemptions": {
                "rf_nets": ["RF_FEED_50OHM"],
                "keepout_zones": [
                    {
                        "name": "ANT_ZONE",
                        "nets": ["HF_COIL_*", "ANT_RAD"],
                        "layers": ["ALL"],
                        "bbox_mm": [10.0, 10.0, 30.0, 30.0],
                    }
                ],
            },
        }
        # Note: report_info=False! Findings must STILL be present as INFO (never silently dropped).
        r = gc.run_audit(
            board,
            gc.CheckConfig(
                enabled_checks=("bad_angle", "trace_width_uniformity", "gnd_stitching_via_distance"),
                rules_manifest=manifest,
                report_info=False,
            ),
        )
        b90 = [
            f for f in r["findings"]
            if f["check"] == "bad_angle" and f["details"].get("kind") == "right_angle_90"
        ]
        self.assertTrue(b90)
        self.assertTrue(all(f["severity"] == "INFO" and f["details"].get("exempted_by") == "manifest:keepout:ANT_ZONE" for f in b90))

        acute = [
            f for f in r["findings"]
            if f["check"] == "bad_angle" and f["details"].get("kind") == "acute_micro_hook"
        ]
        self.assertTrue(acute)
        self.assertTrue(all(f["severity"] == "ERROR" for f in acute))

        rad_w = [f for f in r["findings"] if f["check"] == "trace_width_uniformity" and f["net"] == "ANT_RAD"]
        self.assertTrue(rad_w)
        self.assertTrue(all(f["severity"] == "INFO" and f["details"].get("exempted_by") == "manifest:keepout:ANT_ZONE" for f in rad_w))

        feed_w = [f for f in r["findings"] if f["check"] == "trace_width_uniformity" and f["net"] == "RF_FEED_50OHM"]
        self.assertTrue(feed_w)
        self.assertTrue(all(f["severity"] == "ERROR" for f in feed_w))

        gst = [f for f in r["findings"] if f["check"] == "gnd_stitching_via_distance"]
        self.assertTrue(gst)
        self.assertTrue(all(f["severity"] == "INFO" and f["details"].get("exempted_by") == "manifest:keepout:ANT_ZONE" for f in gst))

    def test_m5_pad_oblique_exit_severity_tiers(self):
        board = {
            "units": "mm",
            "pads": [
                # Fine-pitch IC pads (pitch = 0.50 mm <= 0.65 mm) -> ERROR
                _pad("u1_1", "SIG_FP", "Top", 10.0, 10.0, w=0.6, h=0.25, comp="U1", num="1"),
                _pad("u1_2", "SIG_FP_B", "Top", 10.0, 10.5, w=0.6, h=0.25, comp="U1", num="2"),
                # Standard-pitch critical net (pitch = 1.27 mm) -> WARN
                _pad("u2_1", "SPI_CLK", "Top", 20.0, 10.0, w=0.8, h=0.5, comp="U2", num="1"),
                _pad("u2_2", "SPI_MOSI", "Top", 20.0, 11.27, w=0.8, h=0.5, comp="U2", num="2"),
                # Standard-pitch non-critical net (pitch = 1.27 mm) -> INFO
                _pad("u3_1", "LED_CTRL", "Top", 30.0, 10.0, w=0.8, h=0.5, comp="U3", num="1"),
                _pad("u3_2", "LED_STAT", "Top", 30.0, 11.27, w=0.8, h=0.5, comp="U3", num="2"),
            ],
            "tracks": [
                _seg("s_fp", "SIG_FP", "Top", 10.0, 10.0, 12.0, 12.0, 0.15),
                _seg("s_cr", "SPI_CLK", "Top", 20.0, 10.0, 22.0, 12.0, 0.15),
                _seg("s_nc", "LED_CTRL", "Top", 30.0, 10.0, 32.0, 12.0, 0.15),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle",)))
        ob = {f["net"]: f for f in r["findings"] if f["details"].get("kind") == "pad_oblique_exit"}
        self.assertEqual(ob["SIG_FP"]["severity"], "ERROR")
        self.assertTrue(ob["SIG_FP"]["details"]["is_fine_pitch"])
        self.assertEqual(ob["SPI_CLK"]["severity"], "WARN")
        self.assertEqual(ob["LED_CTRL"]["severity"], "INFO")

    # ------------------------------------------------------------------
    # M6: Fail-Closed protocol tiers in check_diff_pair_uncoupled
    # ------------------------------------------------------------------
    def test_m6_diff_pair_uncoupled_fail_closed_tiers(self):
        board = {
            "units": "mm",
            "diffPairs": [
                {"name": "USB_UNCL", "posNet": "USB_DP", "negNet": "USB_DN"},
            ],
            "tracks": [
                # Coupled start then long uncoupled run
                _seg("p1", "USB_DP", "Top", 0.0, 0.0, 5.0, 0.0, 0.15),
                _seg("n1", "USB_DN", "Top", 0.0, 0.3, 5.0, 0.3, 0.15),
                _seg("p2", "USB_DP", "Top", 5.0, 0.0, 15.0, 0.0, 0.15),
                _seg("n2", "USB_DN", "Top", 5.0, 3.0, 15.0, 3.0, 0.15),
            ],
        }
        # 1. Unclassified USB defaults to USB2_HS (ERROR)
        r_def = gc.run_audit(board, gc.CheckConfig(enabled_checks=("diff_pair_uncoupled",)))
        self.assertTrue(r_def["findings"])
        self.assertEqual(r_def["findings"][0]["severity"], "ERROR")
        self.assertEqual(r_def["findings"][0]["details"]["protocol_tier"], "USB2_HS")
        self.assertEqual(r_def["findings"][0]["details"]["protocol_tier_source"], "default_fail_closed")

        # 2. Manifest USB2_FS -> WARN
        r_fs = gc.run_audit(
            board,
            gc.CheckConfig(
                enabled_checks=("diff_pair_uncoupled",),
                rules_manifest={"diff_pairs": {"USB_UNCL": {"class": "USB2_FS"}}},
            ),
        )
        self.assertTrue(r_fs["findings"])
        self.assertEqual(r_fs["findings"][0]["severity"], "WARN")
        self.assertEqual(r_fs["findings"][0]["details"]["protocol_tier"], "USB2_FS")

        # 3. Manifest STATIC_OR_COIL -> INFO
        r_coil = gc.run_audit(
            board,
            gc.CheckConfig(
                enabled_checks=("diff_pair_uncoupled",),
                rules_manifest={"diff_pairs": {"USB_UNCL": {"protocol_tier": "STATIC_OR_COIL"}}},
            ),
        )
        self.assertTrue(r_coil["findings"])
        self.assertEqual(r_coil["findings"][0]["severity"], "INFO")
        self.assertEqual(r_coil["findings"][0]["details"]["protocol_tier"], "STATIC_OR_COIL")

        # 4. Netclass declaration usb2_fs -> WARN
        r_nc = gc.run_audit(
            board,
            gc.CheckConfig(
                enabled_checks=("diff_pair_uncoupled",),
                rules_manifest={"net_classes": {"usb2_fs": ["USB_DP", "USB_DN"]}},
            ),
        )
        self.assertTrue(r_nc["findings"])
        self.assertEqual(r_nc["findings"][0]["severity"], "WARN")
        self.assertEqual(r_nc["findings"][0]["details"]["protocol_tier_source"], "net_class")

    # ------------------------------------------------------------------
    # S1: Floating parasitic micro-segment island (dangling_trace_stub)
    # ------------------------------------------------------------------
    def test_s1_parasitic_micro_segment_error_and_t_junction_pass(self):
        board = {
            "units": "mm",
            "pads": [
                _pad("p1", "NFC_ANT_SEL", "Top", 0.0, 0.0, w=0.5, h=0.5),
                _pad("p2", "NFC_ANT_SEL", "Top", 10.0, 0.0, w=0.5, h=0.5),
                _pad("p3", "SIG_OK", "Top", 0.0, 5.0, w=0.5, h=0.5),
                _pad("p4", "SIG_OK", "Top", 10.0, 5.0, w=0.5, h=0.5),
                _pad("p5", "SIG_OK", "Top", 5.0, 8.0, w=0.5, h=0.5),
            ],
            "tracks": [
                # Main track (w=5 mil = 0.127 mm)
                _seg("main", "NFC_ANT_SEL", "Top", 0.0, 0.0, 10.0, 0.0, w=0.127),
                # Real-world S1 case: 3.15 mil (0.08 mm) micro-segment floating 1.5 mil (0.038 mm)
                # parallel to main track so BOTH endpoints land in main's track_body
                _seg("micro", "NFC_ANT_SEL", "Top", 4.0, 0.038, 4.08, 0.038, w=0.127),
                # Valid perpendicular T-junction anchored to pad p5 -> MUST PASS
                _seg("ok_main", "SIG_OK", "Top", 0.0, 5.0, 10.0, 5.0, w=0.127),
                _seg("ok_tap", "SIG_OK", "Top", 5.0, 8.0, 5.0, 5.0, w=0.127),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("dangling_trace_stub",)))
        self.assertEqual(len(r["findings"]), 1, msg=r["findings"])
        f = r["findings"][0]
        self.assertEqual(f["severity"], "ERROR")
        self.assertEqual(f["net"], "NFC_ANT_SEL")
        self.assertEqual(f["details"]["kind"], "parasitic_micro_segment")
        self.assertEqual(f["details"]["segment_ids"], ["micro"])

    # ------------------------------------------------------------------
    # S2: Dead-end stub inside same-net copper pour
    # ------------------------------------------------------------------
    def test_s2_dangling_in_pour_stub_error(self):
        board = {
            "units": "mm",
            "pours": [
                {
                    "id": "pour_gnd_top",
                    "net": "GND",
                    "layer": "Top",
                    "polygon": [[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [0.0, 20.0]],
                },
            ],
            "vias": [
                _via("v_gnd", "GND", 9.70, 8.55, d=0.45, hole=0.20),
                _via("v_gnd_tiny", "GND", 3.0, 3.0, d=0.45, hole=0.20),
            ],
            "tracks": [
                # Real-world S2 case: GND trace from via (381.9, 336.6) mil -> (435.4, 299.2) mil
                # stopping dead inside Top GND copper pour with no pad/via/track
                _seg("gnd_stub", "GND", "Top", 9.70, 8.55, 11.06, 7.60, w=0.15),
                # Tiny < 0.20 mm thermal-spoke stub -> MUST PASS
                _seg("gnd_spoke", "GND", "Top", 3.0, 3.0, 3.15, 3.0, w=0.15),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("dangling_trace_stub",)))
        self.assertEqual(len(r["findings"]), 1, msg=r["findings"])
        f = r["findings"][0]
        self.assertEqual(f["severity"], "ERROR")
        self.assertEqual(f["net"], "GND")
        self.assertEqual(f["details"]["kind"], "dangling_in_pour_stub")
        self.assertEqual(f["details"]["segment_ids"], ["gnd_stub"])

    # ------------------------------------------------------------------
    # S3: Standalone non-45° slanted segment (bad_angle)
    # ------------------------------------------------------------------
    def test_s3_standalone_non_45_segment_severity_tiers(self):
        import math

        # VCC5V 46.7 mil (1.186 mm) at -117.6 deg -> dev45 = 17.4 deg > 8.0 deg -> ERROR
        l1 = 46.7 * 0.0254
        a1 = math.radians(-117.6)
        sx1, sy1 = 10.0, 10.0
        ex1, ey1 = sx1 + l1 * math.cos(a1), sy1 + l1 * math.sin(a1)

        # Moderate off-45 segment: 0.8 mm at 5.0 deg (len < 1.0 mm, 3.0 < dev <= 8.0) -> WARN
        a2 = math.radians(5.0)
        sx2, sy2 = 20.0, 10.0
        ex2, ey2 = sx2 + 0.8 * math.cos(a2), sy2 + 0.8 * math.sin(a2)

        # Long slanted segment (C29/C30 GND): 95.23 mil (2.42 mm) at 7.1 deg off 45 (len >= 1.0 mm, dev >= 5.0) -> ERROR
        l3 = 95.23 * 0.0254
        a3 = math.radians(-90.0 + 7.1)
        sx3, sy3 = 30.0, 10.0
        ex3, ey3 = sx3 + l3 * math.cos(a3), sy3 + l3 * math.sin(a3)

        board = {
            "units": "mm",
            "pads": [
                _pad("p_vcc", "VCC5V", "Top", sx1, sy1, w=0.6, h=0.6),
                _pad("p_gnd_c30", "GND", "Top", ex3, ey3, w=0.6, h=0.6),
            ],
            "vias": [
                _via("v_vcc", "VCC5V", ex1, ey1, d=0.45, hole=0.20),
                _via("v_gnd_c29", "GND", sx3, sy3, d=0.45, hole=0.20),
            ],
            "tracks": [
                _seg("s_vcc_bad", "VCC5V", "Top", sx1, sy1, ex1, ey1, w=0.20),
                _seg("s_mod", "LED_CTRL", "Top", sx2, sy2, ex2, ey2, w=0.15),
                _seg("s_gnd_long", "GND", "Top", sx3, sy3, ex3, ey3, w=0.15),
            ],
        }
        r = gc.run_audit(board, gc.CheckConfig(enabled_checks=("bad_angle",)))
        by_net = {
            f["net"]: f for f in r["findings"] if f["details"].get("kind") == "non_45_segment"
        }
        self.assertIn("VCC5V", by_net, msg=r["findings"])
        self.assertEqual(by_net["VCC5V"]["severity"], "ERROR")
        self.assertIn("GND", by_net, msg=r["findings"])
        self.assertEqual(by_net["GND"]["severity"], "ERROR")
        self.assertIn("LED_CTRL", by_net, msg=r["findings"])
        self.assertEqual(by_net["LED_CTRL"]["severity"], "WARN")


if __name__ == "__main__":
    unittest.main()
