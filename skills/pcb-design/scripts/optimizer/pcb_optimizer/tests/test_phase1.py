"""Self-contained unittest suite for Phase 1 Transactional PCB Geometric Optimizer."""

from __future__ import annotations

import json
import math
import os
import sys
import tempfile
import unittest

# Ensure parent `src/` is on sys.path so `import pcb_optimizer` works regardless of cwd
_SRC_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from pcb_optimizer.adapters.kicad_adapter import apply_patch_to_kicad
from pcb_optimizer.cli import main as cli_main
from pcb_optimizer.passes.pass_angle_staircase import run_angle_staircase
from pcb_optimizer.passes.pass_antipad_astar import (
    find_antipad_crossings,
    run_antipad_astar,
)
from pcb_optimizer.passes.pass_serpentine_3w import (
    detect_narrow_serpentines,
    run_serpentine_3w,
)
from pcb_optimizer.passes.pass_via_escape import (
    find_drill_in_pad_vias,
    run_via_escape,
)
from pcb_optimizer.pcb_opt_core import (
    BoardModel,
    DeltaPatch,
    NetGraph,
    Pad,
    SpatialGrid,
    Track,
    Transaction,
    Via,
    point_to_seg_dist,
    pt_dist,
)


class TestCoreAndTransaction(unittest.TestCase):
    def test_board_model_lengths_and_bbox(self) -> None:
        data = {
            "tracks": [
                {"x1": 0, "y1": 0, "x2": 3, "y2": 4, "width": 0.2, "layer": "F.Cu", "net": "USB3_P"},
                {"x1": 0, "y1": 1, "x2": 5, "y2": 1, "width": 0.2, "layer": "F.Cu", "net": "USB3_N"},
            ],
            "vias": [],
            "pads": [],
            "diffPairs": [{"name": "USB3_TX", "p": "USB3_P", "n": "USB3_N", "protocol": "USB3"}],
        }
        board = BoardModel.from_dict(data)
        lens = board.net_lengths()
        self.assertAlmostEqual(lens["USB3_P"], 5.0, places=4)
        self.assertAlmostEqual(lens["USB3_N"], 5.0, places=4)
        self.assertEqual(board.bbox, (-1.0, -1.0, 6.0, 5.0))
        self.assertEqual(board.diff_pairs["USB3_P"]["protocol"], "USB3")
        self.assertAlmostEqual(board.diff_pair_skews()["USB3_TX"]["skew"], 0.0, places=4)

    def test_spatial_grid_clearance(self) -> None:
        board = BoardModel(
            tracks=[
                Track(0, 0, 10, 0, 0.2, "F.Cu", "SIG_A"),
                Track(0, 0.5, 10, 0.5, 0.2, "F.Cu", "SIG_B"),
            ]
        )
        grid = SpatialGrid(cell_size=1.0).build(board)
        clr, blocker = grid.min_clearance_for_track(board.tracks[0], board)
        # Edge-to-edge = 0.5 - (0.1 + 0.1) = 0.3 mm
        self.assertAlmostEqual(clr, 0.3, places=4)
        self.assertIn("SIG_B", blocker or "")

    def test_net_graph_loops_and_overlaps(self) -> None:
        board = BoardModel(
            tracks=[
                # Triangle loop on SIG1
                Track(0, 0, 2, 0, 0.2, "F.Cu", "SIG1"),
                Track(2, 0, 1, 2, 0.2, "F.Cu", "SIG1"),
                Track(1, 2, 0, 0, 0.2, "F.Cu", "SIG1"),
                # Subsumed narrow under wide on SIG2
                Track(0, 5, 4, 5, 0.4, "F.Cu", "SIG2"),
                Track(1, 5, 3, 5, 0.15, "F.Cu", "SIG2"),
            ]
        )
        self.assertEqual(NetGraph.count_loops(board, nets=["SIG1"]), 1)
        overlaps = NetGraph.detect_same_net_overlaps(board, nets=["SIG2"])
        self.assertEqual(len(overlaps), 1)
        self.assertEqual(overlaps[0]["kind"], "subsumed_narrow_under_wide")
        dangling = NetGraph.detect_dangling_endpoints(board, net="SIG2")
        self.assertEqual(len(dangling), 4)

    def test_transaction_rollback_on_clearance_collision(self) -> None:
        board = BoardModel(
            tracks=[
                Track(0, 0, 5, 0, 0.2, "F.Cu", "NET_A"),
                Track(0, 0.30, 5, 0.30, 0.2, "F.Cu", "NET_B"),
            ]
        )
        txn = Transaction(board, min_clearance=0.16, pass_name="test")
        # Attempt to add track with edge clearance 0.05 < 0.16
        ok, err, patch = txn.try_apply(
            add_tracks=[Track(0, 0.25, 5, 0.25, 0.2, "F.Cu", "NET_A")]
        )
        self.assertFalse(ok)
        self.assertIsNone(patch)
        self.assertIn("clearance_violation", err or "")
        self.assertEqual(len(board.tracks), 2)
        self.assertEqual(txn.rolled_back, 1)

    def test_transaction_rollback_on_new_loop(self) -> None:
        board = BoardModel(
            tracks=[
                Track(0, 0, 2, 0, 0.2, "F.Cu", "SIG"),
                Track(2, 0, 1, 2, 0.2, "F.Cu", "SIG"),
            ]
        )
        txn = Transaction(board, pass_name="test_loop")
        ok, err, _ = txn.try_apply(add_tracks=[Track(1, 2, 0, 0, 0.2, "F.Cu", "SIG")])
        self.assertFalse(ok)
        self.assertIn("new_closed_loop", err or "")
        self.assertEqual(len(board.tracks), 2)

    def test_transaction_rollback_on_new_overlap(self) -> None:
        board = BoardModel(
            tracks=[Track(0, 0, 5, 0, 0.2, "F.Cu", "SIG")]
        )
        txn = Transaction(board, pass_name="test_ov")
        ok, err, _ = txn.try_apply(add_tracks=[Track(1, 0, 3, 0, 0.15, "F.Cu", "SIG")])
        self.assertFalse(ok)
        self.assertIn("new_same_net_overlap", err or "")
        self.assertEqual(len(board.tracks), 1)

    def test_transaction_rollback_on_diff_pair_skew(self) -> None:
        board = BoardModel(
            tracks=[
                Track(0, 0, 5, 0, 0.2, "F.Cu", "DP"),
                Track(0, 1, 5, 1, 0.2, "F.Cu", "DN"),
            ],
            diff_pairs=[{"name": "USB3", "p": "DP", "n": "DN", "protocol": "USB3"}],
        )
        txn = Transaction(board, pass_name="test_skew")
        # Elongate DP by 0.20 mm -> exceeds USB3 0.127 mm limit and increases skew
        ok, err, _ = txn.try_apply(
            remove_tracks=[board.tracks[0]],
            add_tracks=[Track(0, 0, 5.2, 0, 0.2, "F.Cu", "DP")],
        )
        self.assertFalse(ok)
        self.assertIn("diff_skew", err or "")
        self.assertAlmostEqual(board.net_lengths()["DP"], 5.0, places=4)

    def test_delta_patch_json_roundtrip(self) -> None:
        board = BoardModel(tracks=[Track(0, 0, 2, 0, 0.2, "F.Cu", "SIG")])
        txn = Transaction(board, pass_name="roundtrip")
        ok, err, patch = txn.try_apply(
            remove_tracks=[board.tracks[0]],
            add_tracks=[Track(0, 0, 2, 0, 0.25, "F.Cu", "SIG")],
            reason="widen",
        )
        self.assertTrue(ok, err)
        assert patch is not None
        raw = patch.to_json()
        loaded = DeltaPatch.from_dict(json.loads(raw))
        self.assertEqual(len(loaded.remove_tracks), 1)
        self.assertEqual(len(loaded.add_tracks), 1)


class TestOptimizationPasses(unittest.TestCase):
    def test_pass_antipad_astar_reroutes_around_cluster(self) -> None:
        # 3 GND vias within 1.2 mm of each other around (5, 0)
        gnd_vias = [
            Via(4.6, 0.1, 0.5, 0.25, "GND", ["F.Cu", "B.Cu"]),
            Via(5.0, -0.1, 0.5, 0.25, "GND", ["F.Cu", "B.Cu"]),
            Via(5.4, 0.1, 0.5, 0.25, "GND", ["F.Cu", "B.Cu"]),
        ]
        # Track passing right through the cluster
        sig_track = Track(2.0, 0.0, 8.0, 0.0, 0.2, "F.Cu", "CLK")
        board = BoardModel(tracks=[sig_track], vias=gnd_vias)

        crossings = find_antipad_crossings(board)
        self.assertEqual(len(crossings), 1)

        res = run_antipad_astar(board)
        self.assertEqual(res["committed"], 1, res)
        self.assertEqual(res["rolled_back"], 0)
        self.assertEqual(NetGraph.count_loops(board, nets=["CLK"]), 0)
        # Ensure no remaining CLK segment crosses inside 0.40 mm of any GND via
        for t in board.tracks:
            if t.net == "CLK":
                for v in gnd_vias:
                    self.assertGreater(
                        point_to_seg_dist(v.x, v.y, t.x1, t.y1, t.x2, t.y2),
                        0.40,
                    )

    def test_pass_via_escape_anti_loop(self) -> None:
        # SMD pad at (5, 5), via drilled right inside pad at (5.05, 5.0)
        # connected by a short stub from (5, 5) to (5.05, 5.0) and a B.Cu exit track
        pad = Pad("U1", "1", 5.0, 5.0, 0.6, 0.6, 0.0, "NET1", "F.Cu")
        via = Via(5.05, 5.0, 0.5, 0.25, "NET1", ["F.Cu", "B.Cu"])
        stub = Track(5.0, 5.0, 5.05, 5.0, 0.2, "F.Cu", "NET1")
        exit_b = Track(5.05, 5.0, 8.0, 5.0, 0.2, "B.Cu", "NET1")
        board = BoardModel(tracks=[stub, exit_b], vias=[via], pads=[pad])

        self.assertEqual(len(find_drill_in_pad_vias(board)), 1)

        res = run_via_escape(board)
        self.assertGreaterEqual(res["committed"], 1, res)
        # Via should now be outside pad_radius (0.3) + via_radius (0.25) + 0.15 = 0.70 mm
        new_via = board.vias[0]
        self.assertGreaterEqual(pt_dist(new_via.x, new_via.y, pad.x, pad.y), 0.70 - 1e-3)
        # CRITICAL ANTI-LOOP CHECK: zero closed loops, zero overlaps!
        self.assertEqual(NetGraph.count_loops(board, nets=["NET1"]), 0)
        self.assertEqual(NetGraph.count_overlaps(board, nets=["NET1"]), 0)
        # 3D pad-to-track connectivity intact
        self.assertEqual(len(find_drill_in_pad_vias(board)), 0)

    def test_pass_via_escape_skips_diff_pair_if_delta_too_large(self) -> None:
        pad = Pad("U1", "1", 5.0, 5.0, 0.6, 0.6, 0.0, "DP", "F.Cu")
        via = Via(5.0, 5.0, 0.5, 0.25, "DP", ["F.Cu", "B.Cu"])
        board = BoardModel(
            tracks=[],
            vias=[via],
            pads=[pad],
            diff_pairs=[{"name": "USB3", "p": "DP", "n": "DN", "protocol": "USB3"}],
        )
        res = run_via_escape(board)
        self.assertEqual(res["committed"], 0)
        self.assertEqual(board.vias[0].x, 5.0)
        self.assertEqual(board.vias[0].y, 5.0)

    def test_pass_via_escape_close_redundant_via(self) -> None:
        # Two same-net vias 0.8 mm apart (< 1.50 mm) on F.Cu/B.Cu
        v1 = Via(2.0, 2.0, 0.5, 0.25, "NET2", ["F.Cu", "B.Cu"])
        v2 = Via(2.8, 2.0, 0.5, 0.25, "NET2", ["F.Cu", "B.Cu"])
        p1 = Pad("R1", "1", 1.0, 2.0, 0.5, 0.5, 0.0, "NET2", "F.Cu")
        p2 = Pad("R2", "1", 5.0, 2.0, 0.5, 0.5, 0.0, "NET2", "B.Cu")
        tracks = [
            Track(1.0, 2.0, 2.0, 2.0, 0.2, "F.Cu", "NET2"),
            Track(2.0, 2.0, 2.8, 2.0, 0.2, "F.Cu", "NET2"),
            Track(2.8, 2.0, 5.0, 2.0, 0.2, "B.Cu", "NET2"),
        ]
        board = BoardModel(tracks=tracks, vias=[v1, v2], pads=[p1, p2])
        res = run_via_escape(board)
        self.assertEqual(res["committed"], 1, res)
        self.assertEqual(len(board.vias), 1)
        # Pads remain connected in a single 3D component
        self.assertEqual(len(NetGraph.pad_components(board, "NET2")), 1)
        self.assertEqual(NetGraph.count_loops(board, nets=["NET2"]), 0)

    def test_pass_angle_chamfer_90_corner(self) -> None:
        board = BoardModel(
            tracks=[
                Track(0.0, 0.0, 2.0, 0.0, 0.2, "F.Cu", "SIG"),
                Track(2.0, 0.0, 2.0, 2.0, 0.2, "F.Cu", "SIG"),
            ]
        )
        res = run_angle_staircase(board, chamfer_dist=0.20)
        self.assertEqual(res["committed"], 1, res)
        self.assertEqual(len(board.tracks), 3)
        # Middle segment should be 45-degree miter of length 0.20 * sqrt(2)
        miter = board.tracks[1]
        self.assertAlmostEqual(miter.length(), 0.20 * math.sqrt(2.0), places=3)

    def test_pass_angle_staircase_and_collinear_collapse(self) -> None:
        # 4 micro-segments (< 0.20 mm each) forming a staircase
        stair = [
            Track(0.0, 0.0, 0.1, 0.0, 0.15, "F.Cu", "ST"),
            Track(0.1, 0.0, 0.1, 0.1, 0.15, "F.Cu", "ST"),
            Track(0.1, 0.1, 0.2, 0.1, 0.15, "F.Cu", "ST"),
            Track(0.2, 0.1, 0.2, 0.2, 0.15, "F.Cu", "ST"),
        ]
        # 3 collinear segments on another net
        coll = [
            Track(0.0, 3.0, 1.0, 3.0, 0.2, "F.Cu", "CL"),
            Track(1.0, 3.0, 2.0, 3.0, 0.2, "F.Cu", "CL"),
            Track(2.0, 3.0, 3.0, 3.0, 0.2, "F.Cu", "CL"),
        ]
        board = BoardModel(tracks=stair + coll)
        res = run_angle_staircase(board)
        self.assertEqual(res["committed"], 2, res)
        st_tracks = [t for t in board.tracks if t.net == "ST"]
        cl_tracks = [t for t in board.tracks if t.net == "CL"]
        self.assertEqual(len(st_tracks), 1)  # clean 45-deg diagonal
        self.assertEqual(len(cl_tracks), 1)  # merged single segment

    def test_pass_serpentine_3w_rebuild(self) -> None:
        # Narrow U-turn on width=0.20 mm track:
        # bridge length = 0.40 mm (< 4*0.20 = 0.80 mm, i.e. gap 0.20 mm < 3W = 0.60 mm)
        tracks = [
            Track(0.0, 0.0, 2.0, 0.0, 0.2, "F.Cu", "SERP"),
            Track(2.0, 0.0, 2.0, 1.5, 0.2, "F.Cu", "SERP"),
            Track(2.0, 1.5, 2.4, 1.5, 0.2, "F.Cu", "SERP"),  # narrow bridge = 0.40 mm
            Track(2.4, 1.5, 2.4, 0.0, 0.2, "F.Cu", "SERP"),
            Track(2.4, 0.0, 6.0, 0.0, 0.2, "F.Cu", "SERP"),
        ]
        orig_len = sum(t.length() for t in tracks)
        board = BoardModel(tracks=tracks)

        hits = detect_narrow_serpentines(board)
        self.assertEqual(len(hits), 1)

        res = run_serpentine_3w(board)
        self.assertEqual(res["committed"], 1, res)
        new_len = board.net_lengths()["SERP"]
        self.assertLessEqual(abs(new_len - orig_len), 0.03)
        # Rebuilt serpentine must have no remaining narrow (< 3W) U-turns
        self.assertEqual(len(detect_narrow_serpentines(board)), 0)
        self.assertEqual(NetGraph.count_loops(board, nets=["SERP"]), 0)

    def test_cli_end_to_end(self) -> None:
        board_data = {
            "tracks": [
                {"x1": 0.0, "y1": 0.0, "x2": 2.0, "y2": 0.0, "width": 0.2, "layer": "F.Cu", "net": "SIG"},
                {"x1": 2.0, "y1": 0.0, "x2": 2.0, "y2": 2.0, "width": 0.2, "layer": "F.Cu", "net": "SIG"},
            ],
            "vias": [],
            "pads": [],
            "diffPairs": [],
        }
        with tempfile.TemporaryDirectory() as td:
            board_path = os.path.join(td, "audit_board.json")
            patch_path = os.path.join(td, "patch.json")
            with open(board_path, "w", encoding="utf-8") as fh:
                json.dump(board_data, fh)
            rc = cli_main([
                "--board", board_path,
                "--out-patch", patch_path,
                "--passes", "angle",
            ])
            self.assertEqual(rc, 0)
            self.assertTrue(os.path.exists(patch_path))
            with open(patch_path, "r", encoding="utf-8") as fh:
                patch = json.load(fh)
            self.assertEqual(len(patch["remove_tracks"]), 2)
            self.assertEqual(len(patch["add_tracks"]), 3)

    def test_kicad_adapter_graceful_without_pcbnew(self) -> None:
        with self.assertRaises(RuntimeError):
            apply_patch_to_kicad("nonexistent.kicad_pcb", {})


if __name__ == "__main__":
    unittest.main()
