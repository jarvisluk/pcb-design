"""Self-contained unittest suite for Phase 2 PCB Geometric Optimizer."""

from __future__ import annotations

import json
import math
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

# Ensure package parent (`src/`) is importable when run via unittest discover
SRC_DIR = Path(__file__).resolve().parents[2]
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from pcb_optimizer_p2 import (
    MM_TO_MIL,
    DeltaPatch,
    audit_diff_pair_uncoupled,
    audit_via_symmetry,
    cli,
    emit_lceda_js,
    map_layer,
    mm_to_mil,
    run_diff_coupled_pass,
    run_via_symmetry_pass,
    transform_xy,
)
from pcb_optimizer_p2.pass_diff_coupled import (
    _segment_clearance_to_obstacles,
    dist,
)


def _track_length(tracks, net):
    return sum(
        math.hypot(t["x2"] - t["x1"], t["y2"] - t["y1"])
        for t in tracks
        if t.get("net") == net
    )


def _find_sharp_bend(tracks, net):
    """Return description if any two consecutive segments meet at < 100 degrees."""
    segs = [t for t in tracks if t.get("net") == net]
    for i in range(len(segs)):
        for j in range(i + 1, len(segs)):
            a1 = (segs[i]["x1"], segs[i]["y1"])
            a2 = (segs[i]["x2"], segs[i]["y2"])
            b1 = (segs[j]["x1"], segs[j]["y1"])
            b2 = (segs[j]["x2"], segs[j]["y2"])
            shared = None
            v1 = v2 = None
            if dist(a2, b1) < 1e-3:
                shared, v1, v2 = a2, (a1[0] - a2[0], a1[1] - a2[1]), (b2[0] - b1[0], b2[1] - b1[1])
            elif dist(a1, b2) < 1e-3:
                shared, v1, v2 = a1, (a2[0] - a1[0], a2[1] - a1[1]), (b1[0] - b2[0], b1[1] - b2[1])
            elif dist(a1, b1) < 1e-3:
                shared, v1, v2 = a1, (a2[0] - a1[0], a2[1] - a1[1]), (b2[0] - b1[0], b2[1] - b1[1])
            elif dist(a2, b2) < 1e-3:
                shared, v1, v2 = a2, (a1[0] - a2[0], a1[1] - a2[1]), (b1[0] - b2[0], b1[1] - b2[1])
            if shared is None:
                continue
            l1 = math.hypot(*v1)
            l2 = math.hypot(*v2)
            if l1 < 1e-4 or l2 < 1e-4:
                continue
            cos_ang = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)))
            angle_deg = math.degrees(math.acos(cos_ang))
            if angle_deg < 100.0:
                return f"angle={angle_deg:.1f}deg at {shared} between {segs[i]} and {segs[j]}"
    return None


class TestDiffCoupledRouter(unittest.TestCase):
    def test_coupled_astar_around_obstacle_zero_collision_and_skew(self):
        # Uncoupled USB diff pair running from x=10 to x=24, split wide around y=10
        # with an obstacle pad directly at (17, 10).
        board = {
            "tracks": [
                # P leg routed far above obstacle (y=13) -> uncoupled > 3*0.2 = 0.6 mm
                {"x1": 10.0, "y1": 9.8, "x2": 13.0, "y2": 13.0, "width": 0.2, "layer": "F.Cu", "net": "USB_DP"},
                {"x1": 13.0, "y1": 13.0, "x2": 21.0, "y2": 13.0, "width": 0.2, "layer": "F.Cu", "net": "USB_DP"},
                {"x1": 21.0, "y1": 13.0, "x2": 24.0, "y2": 9.8, "width": 0.2, "layer": "F.Cu", "net": "USB_DP"},
                # N leg routed straight/low (y=7) -> uncoupled & unequal length
                {"x1": 10.0, "y1": 10.2, "x2": 12.0, "y2": 7.0, "width": 0.2, "layer": "F.Cu", "net": "USB_DM"},
                {"x1": 12.0, "y1": 7.0, "x2": 22.0, "y2": 7.0, "width": 0.2, "layer": "F.Cu", "net": "USB_DM"},
                {"x1": 22.0, "y1": 7.0, "x2": 24.0, "y2": 10.2, "width": 0.2, "layer": "F.Cu", "net": "USB_DM"},
                # Blocking track on another net
                {"x1": 16.5, "y1": 9.5, "x2": 17.5, "y2": 10.5, "width": 0.25, "layer": "F.Cu", "net": "BLK_SIG"},
            ],
            "vias": [
                {"x": 17.0, "y": 10.0, "diameter": 0.6, "drill": 0.3, "net": "BLK_VIA", "layers": ["F.Cu", "B.Cu"]},
            ],
            "pads": [
                {"ref": "U1", "pin": "1", "x": 10.0, "y": 9.8, "width": 0.4, "height": 0.4, "drill": 0.0, "net": "USB_DP", "layer": "F.Cu"},
                {"ref": "U1", "pin": "2", "x": 10.0, "y": 10.2, "width": 0.4, "height": 0.4, "drill": 0.0, "net": "USB_DM", "layer": "F.Cu"},
                {"ref": "J1", "pin": "1", "x": 24.0, "y": 9.8, "width": 0.4, "height": 0.4, "drill": 0.0, "net": "USB_DP", "layer": "F.Cu"},
                {"ref": "J1", "pin": "2", "x": 24.0, "y": 10.2, "width": 0.4, "height": 0.4, "drill": 0.0, "net": "USB_DM", "layer": "F.Cu"},
                # Obstacle pad directly on centerline
                {"ref": "R1", "pin": "1", "x": 17.0, "y": 10.0, "width": 1.2, "height": 1.2, "drill": 0.0, "net": "OBS_PAD", "layer": "F.Cu"},
            ],
            "diffPairs": [
                {"name": "USB0", "p": "USB_DP", "n": "USB_DM", "protocol": "USB2"},
            ],
        }

        issues = audit_diff_pair_uncoupled(board, nominal_gap=0.2, fanout_radius=2.0)
        self.assertEqual(len(issues), 1)
        self.assertEqual(issues[0]["type"], "diff_pair_uncoupled")

        patch, report = run_diff_coupled_pass(
            board,
            nominal_gap=0.2,
            min_clr=0.18,
            grid_step=0.25,
            max_skew_mm=0.08,
        )
        self.assertEqual(len(report["routed"]), 1)
        self.assertEqual(len(patch.remove_tracks), 6)
        self.assertGreater(len(patch.add_tracks), 0)

        # Verify 0 clearance collisions for every added P and N segment
        ignore = {"USB_DP", "USB_DM"}
        for seg in patch.add_tracks:
            clr = _segment_clearance_to_obstacles(
                (seg["x1"], seg["y1"]),
                (seg["x2"], seg["y2"]),
                width=seg["width"],
                layer=seg["layer"],
                ignore_nets=ignore,
                tracks=board["tracks"],
                pads=board["pads"],
                vias=board["vias"],
            )
            self.assertGreaterEqual(clr, 0.18 - 1e-3, f"Collision detected on {seg}: clr={clr}")

        # Verify length skew <= 0.127 mm (5 mil)
        lp = _track_length(patch.add_tracks, "USB_DP")
        ln = _track_length(patch.add_tracks, "USB_DM")
        self.assertLessEqual(abs(lp - ln), 0.127, f"Skew too high: Lp={lp}, Ln={ln}")

        # Verify no 90-degree bends on either leg
        self.assertIsNone(_find_sharp_bend(patch.add_tracks, "USB_DP"))
        self.assertIsNone(_find_sharp_bend(patch.add_tracks, "USB_DM"))


class TestViaSymmetry(unittest.TestCase):
    def test_mirror_via_and_gnd_stitch_generation(self):
        board = {
            "tracks": [
                {"x1": 5.0, "y1": 20.0, "x2": 15.0, "y2": 20.0, "width": 0.2, "layer": "F.Cu", "net": "OTHER_NET"},
            ],
            "vias": [
                # Only P leg has a via -> asymmetric!
                {"x": 10.0, "y": 10.0, "diameter": 0.5, "drill": 0.25, "net": "PCIE_P", "layers": ["F.Cu", "B.Cu"]},
            ],
            "pads": [],
            "diffPairs": [
                {"name": "PCIE0", "p": "PCIE_P", "n": "PCIE_N", "protocol": "PCIe"},
            ],
        }

        issues = audit_via_symmetry(board, asymmetry_threshold_mm=1.0, max_vias_per_net=4)
        self.assertEqual(len(issues), 1)
        self.assertEqual(issues[0]["type"], "diff_pair_via_asymmetry")

        patch, report = run_via_symmetry_pass(
            board,
            mirror_max_dist_mm=0.8,
            min_clr_mm=0.18,
            gnd_stitch_max_dist_mm=1.2,
            add_gnd_stitch=True,
        )
        self.assertEqual(len(report["mirror_vias_added"]), 1)
        self.assertEqual(len(report["gnd_stitch_vias_added"]), 1)

        mirror_via = report["mirror_vias_added"][0]
        self.assertEqual(mirror_via["net"], "PCIE_N")
        d_mirror = dist((10.0, 10.0), (mirror_via["x"], mirror_via["y"]))
        self.assertLessEqual(d_mirror, 0.8 + 1e-4)
        # No overlap with partner via (diameter=0.5, min_clr=0.18 -> center dist >= 0.68)
        self.assertGreaterEqual(d_mirror, 0.5 + 0.18 - 1e-3)

        gnd_via = report["gnd_stitch_vias_added"][0]
        self.assertEqual(gnd_via["net"], "GND")
        mid = ((10.0 + mirror_via["x"]) * 0.5, (10.0 + mirror_via["y"]) * 0.5)
        self.assertLessEqual(dist(mid, (gnd_via["x"], gnd_via["y"])), 1.2 + 1e-4)
        self.assertEqual(len(patch.add_vias), 2)

    def test_signal_via_count_limit_flagged(self):
        board = {
            "tracks": [],
            "vias": [
                {"x": float(i) * 2.0, "y": 5.0, "diameter": 0.5, "drill": 0.25, "net": "HDMI_P", "layers": ["F.Cu", "B.Cu"]}
                for i in range(5)
            ] + [
                {"x": float(i) * 2.0, "y": 5.7, "diameter": 0.5, "drill": 0.25, "net": "HDMI_N", "layers": ["F.Cu", "B.Cu"]}
                for i in range(5)
            ],
            "pads": [],
            "diffPairs": [
                {"name": "HDMI0", "p": "HDMI_P", "n": "HDMI_N", "protocol": "HDMI"},
            ],
        }
        issues = audit_via_symmetry(board, asymmetry_threshold_mm=1.0, max_vias_per_net=4)
        types = [iss["type"] for iss in issues]
        self.assertEqual(types.count("signal_via_count_limit"), 2)
        self.assertNotIn("diff_pair_via_asymmetry", types)


class TestEasyEDAProAdapter(unittest.TestCase):
    def test_codegen_coordinates_layers_and_footer(self):
        patch = DeltaPatch(
            remove_tracks=[
                {"x1": 10.0, "y1": 20.0, "x2": 15.0, "y2": 20.0, "layer": "F.Cu", "net": "USB_DP"}
            ],
            add_tracks=[
                {"x1": 10.0, "y1": 20.0, "x2": 15.0, "y2": 20.0, "width": 0.2, "layer": "B.Cu", "net": "USB_DP"}
            ],
            add_vias=[
                {"x": 15.0, "y": 20.0, "diameter": 0.5, "drill": 0.25, "net": "USB_DP"}
            ],
        )
        board_h = 60.0
        js = emit_lceda_js(patch, board_height_mm=board_h)

        # Layer mapping assertions
        self.assertEqual(map_layer("F.Cu"), 1)
        self.assertEqual(map_layer("B.Cu"), 2)

        # Exact mm -> mil and Y-down -> Y-up transform assertions
        x_mil, y_mil = transform_xy(10.0, 20.0, board_height_mm=board_h)
        self.assertAlmostEqual(x_mil, 10.0 * MM_TO_MIL, places=3)
        self.assertAlmostEqual(y_mil, (60.0 - 20.0) * MM_TO_MIL, places=3)
        self.assertIn(f"{mm_to_mil(10.0)}", js)
        self.assertIn(f"{mm_to_mil(40.0)}", js)
        self.assertIn("eda.pcb_PrimitiveLine.create(", js)
        self.assertIn("eda.pcb_PrimitiveVia.create(", js)
        self.assertIn("await eda.pcb_Document.save();", js)
        self.assertIn("await eda.pcb_Drc.check(true, false, false);", js)
        self.assertIn('"USB_DP", 2,', js)  # B.Cu -> 2

        # Optional JS syntax check if node is installed
        if shutil.which("node"):
            with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False) as tmp:
                tmp.write(js)
                tmp_path = tmp.name
            try:
                res = subprocess.run(
                    ["node", "--check", tmp_path],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(res.returncode, 0, f"node --check failed: {res.stderr}")
            finally:
                Path(tmp_path).unlink(missing_ok=True)


class TestCLI(unittest.TestCase):
    def test_cli_end_to_end(self):
        board = {
            "tracks": [
                {"x1": 10.0, "y1": 10.0, "x2": 12.0, "y2": 12.0, "width": 0.2, "layer": "F.Cu", "net": "DP"},
                {"x1": 12.0, "y1": 12.0, "x2": 20.0, "y2": 12.0, "width": 0.2, "layer": "F.Cu", "net": "DP"},
                {"x1": 20.0, "y1": 12.0, "x2": 22.0, "y2": 10.0, "width": 0.2, "layer": "F.Cu", "net": "DP"},
                {"x1": 10.0, "y1": 10.4, "x2": 12.0, "y2": 8.0, "width": 0.2, "layer": "F.Cu", "net": "DN"},
                {"x1": 12.0, "y1": 8.0, "x2": 20.0, "y2": 8.0, "width": 0.2, "layer": "F.Cu", "net": "DN"},
                {"x1": 20.0, "y1": 8.0, "x2": 22.0, "y2": 10.4, "width": 0.2, "layer": "F.Cu", "net": "DN"},
            ],
            "vias": [
                {"x": 22.0, "y": 10.0, "diameter": 0.5, "drill": 0.25, "net": "DP", "layers": ["F.Cu", "B.Cu"]},
            ],
            "pads": [
                {"ref": "U1", "pin": "1", "x": 10.0, "y": 10.0, "width": 0.4, "height": 0.4, "drill": 0.0, "net": "DP", "layer": "F.Cu"},
                {"ref": "U1", "pin": "2", "x": 10.0, "y": 10.4, "width": 0.4, "height": 0.4, "drill": 0.0, "net": "DN", "layer": "F.Cu"},
                {"ref": "J1", "pin": "1", "x": 22.0, "y": 10.0, "width": 0.4, "height": 0.4, "drill": 0.0, "net": "DP", "layer": "F.Cu"},
                {"ref": "J1", "pin": "2", "x": 22.0, "y": 10.4, "width": 0.4, "height": 0.4, "drill": 0.0, "net": "DN", "layer": "F.Cu"},
            ],
            "diffPairs": [
                {"name": "PAIR0", "p": "DP", "n": "DN", "protocol": "USB"},
            ],
        }
        with tempfile.TemporaryDirectory() as td:
            board_file = Path(td) / "audit_board.json"
            patch_file = Path(td) / "patch_p2.json"
            js_file = Path(td) / "out.js"
            board_file.write_text(json.dumps(board), encoding="utf-8")

            rc = cli.main(
                [
                    "--board", str(board_file),
                    "--out-patch", str(patch_file),
                    "--emit-lceda-js", str(js_file),
                    "--board-height", "60.0",
                ]
            )
            self.assertEqual(rc, 0)
            self.assertTrue(patch_file.exists())
            self.assertTrue(js_file.exists())

            patch_data = json.loads(patch_file.read_text(encoding="utf-8"))
            for key in ("remove_tracks", "add_tracks", "move_vias", "add_vias", "remove_vias"):
                self.assertIn(key, patch_data)
            self.assertGreater(len(patch_data["add_tracks"]), 0)
            self.assertGreater(len(patch_data["add_vias"]), 0)

            js_text = js_file.read_text(encoding="utf-8")
            self.assertIn("await eda.pcb_Document.save();", js_text)
            self.assertIn("await eda.pcb_Drc.check(true, false, false);", js_text)


if __name__ == "__main__":
    unittest.main()
