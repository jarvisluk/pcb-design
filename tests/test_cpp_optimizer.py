"""End-to-end integration tests for the zero-dependency C++20 pcb_optimizer."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
SCRIPTS_DIR = REPO_ROOT / "skills" / "pcb-design" / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import pcb_optimizer  # noqa: E402


class TestCppOptimizer(unittest.TestCase):
    def _sample_board(self) -> dict:
        return {
            "units": "mm",
            "tracks": [
                # 90-degree corner for gloss
                {"id": "t_c1", "net": "CLK", "layer": "Top", "x1": 0, "y1": 0, "x2": 2, "y2": 0, "width": 0.15},
                {"id": "t_c2", "net": "CLK", "layer": "Top", "x1": 2, "y1": 0, "x2": 2, "y2": 2, "width": 0.15},
                # 3-segment micro-jog kink
                {"id": "t_k1", "net": "SIG_K", "layer": "Top", "x1": 0, "y1": 5, "x2": 2, "y2": 5, "width": 0.15},
                {"id": "t_k2", "net": "SIG_K", "layer": "Top", "x1": 2, "y1": 5, "x2": 2, "y2": 5.2, "width": 0.15},
                {"id": "t_k3", "net": "SIG_K", "layer": "Top", "x1": 2, "y1": 5.2, "x2": 4, "y2": 5.2, "width": 0.15},
                # Grazing clearance violation for shove (0.28 center dist - 0.2 width = 0.08 < 0.15)
                {"id": "t_s1", "net": "NET_A", "layer": "Top", "x1": 10, "y1": 0, "x2": 15, "y2": 0, "width": 0.20},
                {"id": "t_s2", "net": "NET_B", "layer": "Top", "x1": 10, "y1": 0.28, "x2": 15, "y2": 0.28, "width": 0.20},
                # Power net narrow trunk + short pad neck
                {"id": "t_pn", "net": "+3V3", "layer": "Top", "x1": 20, "y1": 0, "x2": 20.5, "y2": 0, "width": 0.20},
                {"id": "t_pt", "net": "+3V3", "layer": "Top", "x1": 20.5, "y1": 0, "x2": 26, "y2": 0, "width": 0.20},
                # Uncoupled diff pair (pitch 0.65 vs target 0.30)
                {"id": "t_dp", "net": "USB_P", "layer": "Top", "x1": 0, "y1": 12, "x2": 6, "y2": 12, "width": 0.15},
                {"id": "t_dn", "net": "USB_N", "layer": "Top", "x1": 0, "y1": 12.65, "x2": 4, "y2": 12.65, "width": 0.15},
            ],
            "vias": [
                {"id": "v_pwr1", "net": "+3V3", "x": 26, "y": 0, "diameter": 0.5, "hole": 0.3, "startLayer": "Top", "endLayer": "Bottom"},
            ],
            "pads": [
                {"id": "U1.1", "comp_id": "U1", "net": "FAN1", "layer": "Top", "x": 30, "y": 10, "width": 0.5, "height": 0.5, "rotation": 45},
            ],
            "components": [
                {"ref": "U1", "layer": "Top", "x": 30, "y": 10, "width": 2.0, "height": 2.0, "rotation": 0},
                {"ref": "U2", "layer": "Top", "x": 32.5, "y": 10, "width": 2.0, "height": 2.0, "rotation": 0},
            ],
            "diffPairs": [
                {"name": "USB", "p": "USB_P", "n": "USB_N", "width": 0.15, "gap": 0.15},
            ],
            "rail_currents_a": {
                "+3V3": 2.0,
            },
        }

    def test_auto_fix_all_passes(self) -> None:
        board = self._sample_board()
        patch = pcb_optimizer.auto_fix(board, passes="gloss,shove,power,diff")
        for key in ("summary", "tracks_removed", "tracks_added", "vias_added", "vias_moved", "components_moved", "blocked_items"):
            self.assertIn(key, patch)

        by_pass = {p["name"]: p for p in patch["summary"]["passes"]}
        self.assertGreaterEqual(by_pass["gloss"]["fixed"], 2)
        self.assertGreaterEqual(by_pass["shove"]["fixed"], 1)
        self.assertGreaterEqual(by_pass["power"]["fixed"], 2)
        self.assertEqual(by_pass["diff"]["fixed"], 1)
        self.assertGreaterEqual(len(patch["vias_added"]), 1)

        # Determinism check (ignoring elapsed_ms)
        patch2 = pcb_optimizer.auto_fix(board, passes="gloss,shove,power,diff")
        self.assertEqual(patch["tracks_removed"], patch2["tracks_removed"])
        self.assertEqual(patch["tracks_added"], patch2["tracks_added"])
        self.assertEqual(patch["vias_added"], patch2["vias_added"])

    def test_inspect_zone(self) -> None:
        board = self._sample_board()
        res = pcb_optimizer.inspect_zone(board, x=12.5, y=0.14, radius_mm=2.0)
        self.assertEqual(res["counts"]["tracks"], 2)
        self.assertAlmostEqual(res["corridor_gap_mm"], 0.08, places=3)

    def test_primitives_and_nudge_rollback(self) -> None:
        board = self._sample_board()
        r_fan = pcb_optimizer.run_primitive(board, {
            "op": "fanout_pad",
            "pad_id": "U1.1",
            "dir_deg": 90,
            "trunk_width": 0.30,
            "total_len": 1.5,
            "neck_len": 0.5,
            "neck_width": 0.15,
        })
        self.assertTrue(r_fan["ok"])
        self.assertEqual(len(r_fan["tracks_added"]), 2)

        r_diff = pcb_optimizer.run_primitive(board, {
            "op": "route_diff_centerline",
            "p_net": "DP2",
            "n_net": "DN2",
            "layer": "Top",
            "centerline": [[0, 20], [5, 20], [5, 24]],
            "width": 0.15,
            "gap": 0.15,
            "add_transition_vias": True,
            "end_layer": "Bottom",
            "gnd_net": "GND",
        })
        self.assertTrue(r_diff["ok"])
        self.assertEqual(len(r_diff["vias_added"]), 4)

        # Nudge U1 right by 1.0 -> collides with U2 -> must rollback with ok=False
        r_bad = pcb_optimizer.run_primitive(board, {
            "op": "nudge_component",
            "ref": "U1",
            "dx": 1.0,
            "dy": 0.0,
        })
        self.assertFalse(r_bad["ok"])
        self.assertEqual(len(r_bad["components_moved"]), 0)
        self.assertEqual(len(r_bad["blocked_items"]), 1)

        # Nudge U1 left by 1.0 -> succeeds
        r_ok = pcb_optimizer.run_primitive(board, {
            "op": "nudge_component",
            "ref": "U1",
            "dx": -1.0,
            "dy": 0.0,
        })
        self.assertTrue(r_ok["ok"])
        self.assertEqual(len(r_ok["components_moved"]), 1)

    def test_cli_mode(self) -> None:
        board = self._sample_board()
        with tempfile.TemporaryDirectory() as tmp:
            in_p = Path(tmp) / "board.json"
            out_p = Path(tmp) / "patch.json"
            in_p.write_text(json.dumps(board), encoding="utf-8")
            proc = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_optimizer.py"), "--mode", "auto-fix", "--in", str(in_p), "--out", str(out_p)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            patch = json.loads(out_p.read_text(encoding="utf-8"))
            self.assertIn("summary", patch)


if __name__ == "__main__":
    unittest.main()
