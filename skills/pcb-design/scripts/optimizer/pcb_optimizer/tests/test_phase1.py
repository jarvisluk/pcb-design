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

from pcb_optimizer.adapters.kicad_adapter import _consolidate_patch, apply_patch_to_kicad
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
    _octilinear_dogleg,
    find_drill_in_pad_vias,
    run_via_escape,
)
from pcb_optimizer.pcb_opt_core import (
    CLEARANCE_SAFETY_MARGIN,
    MIN_CLEARANCE_FLOOR,
    BoardModel,
    DeltaPatch,
    NetGraph,
    Pad,
    SpatialGrid,
    Track,
    Transaction,
    Via,
    count_bad_angle_segments,
    count_bad_vertex_angles,
    is_power_net,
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

    def test_netclass_clearance_floor_and_kicad_pro(self) -> None:
        # 1. Default clearance floor must be >= 0.135 mm
        self.assertGreaterEqual(MIN_CLEARANCE_FLOOR, 0.135)
        self.assertTrue(is_power_net("VBUS_DFP1"))
        self.assertTrue(is_power_net("+3V3"))
        self.assertTrue(is_power_net("GND"))
        self.assertFalse(is_power_net("DFP1_CC2"))

        # 2. Load .kicad_pro with Default=0.12 and PWR_5V=0.20 assigned to VBUS_DFP1
        pro_data = {
            "net_settings": {
                "classes": [
                    {"name": "Default", "clearance": 0.12},
                    {"name": "PWR_5V", "clearance": 0.20},
                ],
                "netclass_assignments": {
                    "VBUS_DFP1": ["PWR_5V"],
                },
                "netclass_patterns": [
                    {"netclass": "PWR_5V", "pattern": "VBUS_*"},
                ],
            }
        }
        with tempfile.TemporaryDirectory() as td:
            pro_path = os.path.join(td, "board.kicad_pro")
            with open(pro_path, "w", encoding="utf-8") as fh:
                json.dump(pro_data, fh)
            board = BoardModel(
                pads=[Pad("C48", "1", 5.0, 5.0, 0.6, 0.6, 0.0, "VBUS_DFP1", "F.Cu")],
                vias=[Via(5.0, 5.0, 0.5, 0.25, "DFP1_CC2", ["F.Cu", "B.Cu"])],
            )
            board.load_kicad_pro(pro_path)
            # Pairwise required clearance = max(0.135, 0.20) + 0.005 = 0.205 mm
            req = board.required_clearance("DFP1_CC2", "VBUS_DFP1", base_min_clr=0.12)
            self.assertAlmostEqual(req, 0.20 + CLEARANCE_SAFETY_MARGIN, places=4)
            # Pattern match works for VBUS_DFP2 too
            req2 = board.required_clearance("DFP2_CC2", "VBUS_DFP2", base_min_clr=0.12)
            self.assertAlmostEqual(req2, 0.20 + CLEARANCE_SAFETY_MARGIN, places=4)

            # SpatialGrid rejects a via at 0.15 mm edge clearance (< 0.205 mm)
            grid = SpatialGrid(cell_size=1.0).build(board)
            test_via = Via(5.0, 5.70, 0.5, 0.25, "DFP1_CC2", ["F.Cu", "B.Cu"])
            # edge distance = 0.70 - 0.30 (pad half) - 0.25 (via rad) = 0.15 < 0.205
            ok, clr, blocker = grid.check_via_clearance(test_via, board, min_clr=0.12)
            self.assertFalse(ok)
            self.assertAlmostEqual(clr, 0.15, places=4)
            self.assertIn("VBUS_DFP1", blocker or "")

            # Even without .kicad_pro, 0.120 mm clearance is rejected (floor >= 0.135 + 0.005 = 0.140)
            plain_board = BoardModel(
                pads=[Pad("C54", "1", 5.0, 5.0, 0.6, 0.6, 0.0, "VBUS_DFP2", "F.Cu")],
            )
            plain_grid = SpatialGrid(cell_size=1.0).build(plain_board)
            near_via = Via(5.0, 5.67, 0.5, 0.25, "DFP2_CC2", ["F.Cu", "B.Cu"])
            # edge distance = 0.67 - 0.30 - 0.25 = 0.120 < 0.140
            ok2, clr2, _ = plain_grid.check_via_clearance(near_via, plain_board, min_clr=0.12)
            self.assertFalse(ok2)
            self.assertAlmostEqual(clr2, 0.12, places=4)

    def test_via_escape_multilayer_pad_radius_no_dangling_stub(self) -> None:
        # Via inside SMD pad with:
        # - F.Cu stub to pad center
        # - tiny 0.0194 mm F.Cu stub completely inside the via copper pad radius
        # - B.Cu track starting offset by 0.15 mm (inside via radius 0.25 + 0.02 = 0.27)
        # - In1.Cu track also attached within via radius
        pad = Pad("U1", "1", 5.0, 5.0, 0.6, 0.6, 0.0, "DFP3_REF", "F.Cu")
        via = Via(5.0, 5.0, 0.5, 0.25, "DFP3_REF", ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"])
        stub = Track(5.0, 5.0, 5.0, 5.0, 0.2, "F.Cu", "DFP3_REF")
        micro_stub = Track(5.0, 5.0, 5.0194, 5.0, 0.2, "F.Cu", "DFP3_REF")
        exit_b = Track(5.15, 5.0, 8.0, 5.0, 0.2, "B.Cu", "DFP3_REF")
        exit_in1 = Track(5.0, 5.15, 5.0, 8.0, 0.2, "In1.Cu", "DFP3_REF")
        p_far_b = Pad("R1", "1", 8.0, 5.0, 0.5, 0.5, 0.0, "DFP3_REF", "B.Cu")
        p_far_in1 = Pad("R2", "1", 5.0, 8.0, 0.5, 0.5, 0.0, "DFP3_REF", "In1.Cu")
        board = BoardModel(
            tracks=[stub, micro_stub, exit_b, exit_in1],
            vias=[via],
            pads=[pad, p_far_b, p_far_in1],
        )
        res = run_via_escape(board)
        self.assertEqual(res["committed"], 1, res)
        # Single 3D connected component across all 3 pads
        self.assertEqual(len(NetGraph.pad_components(board, "DFP3_REF")), 1)
        # Zero dangling endpoints (no orphaned 0.0194 mm stub!)
        self.assertEqual(NetGraph.count_dangling_endpoints(board, nets=["DFP3_REF"]), 0)
        # Zero new bad-angle segments
        self.assertEqual(count_bad_angle_segments(board.tracks), 0)

    def test_transaction_rollback_on_bad_angle_and_dangling(self) -> None:
        # Bad angle guard: replacing a 0° track with a ~20° track must roll back
        board = BoardModel(
            tracks=[Track(0.0, 0.0, 2.0, 0.0, 0.2, "F.Cu", "SIG")],
            pads=[
                Pad("U1", "1", 0.0, 0.0, 0.5, 0.5, 0.0, "SIG", "F.Cu"),
                Pad("U2", "1", 2.0, 0.0, 0.5, 0.5, 0.0, "SIG", "F.Cu"),
            ],
        )
        txn = Transaction(board, pass_name="test_angle_guard")
        ok, err, _ = txn.try_apply(
            remove_tracks=[board.tracks[0]],
            add_tracks=[Track(0.0, 0.0, 2.0, 0.7, 0.2, "F.Cu", "SIG")],
        )
        self.assertFalse(ok)
        self.assertIn("new_bad_angle", err or "")

        # Dangling endpoint guard: removing a track bridging two pads must roll back
        ok2, err2, _ = txn.try_apply(
            remove_tracks=[board.tracks[0]],
            add_tracks=[Track(0.0, 0.0, 1.0, 0.0, 0.2, "F.Cu", "SIG")],
        )
        self.assertFalse(ok2)
        self.assertIn("new_dangling_endpoint", err2 or "")

    def test_transaction_rollback_on_loop_0_05mm_snap(self) -> None:
        # Almost-closed triangle whose gap is 0.04 mm (<= 0.05 mm snap tolerance!)
        # Under old 0.01 mm tol this would NOT be caught; under 0.05 mm tol it MUST roll back.
        board = BoardModel(
            tracks=[
                Track(0.0, 0.0, 2.0, 0.0, 0.2, "F.Cu", "LOOP_SIG"),
                Track(2.0, 0.0, 2.0, 2.0, 0.2, "F.Cu", "LOOP_SIG"),
            ]
        )
        txn = Transaction(board, pass_name="test_loop_snap")
        # Diagonal from (2.0, 2.0) to (0.04, 0.0) leaves a 0.04 mm gap to (0.0, 0.0)
        ok, err, _ = txn.try_apply(
            add_tracks=[Track(2.0, 2.0, 0.04, 0.0, 0.2, "F.Cu", "LOOP_SIG")]
        )
        self.assertFalse(ok)
        self.assertIn("new_closed_loop", err or "")

    def test_kicad_adapter_consolidate_patch(self) -> None:
        mid_trk = {"x1": 1.0, "y1": 0.0, "x2": 2.0, "y2": 0.0, "width": 0.2, "layer": "F.Cu", "net": "N1"}
        orig_trk = {"x1": 0.0, "y1": 0.0, "x2": 1.0, "y2": 0.0, "width": 0.2, "layer": "F.Cu", "net": "N1"}
        final_trk = {"x1": 0.0, "y1": 0.0, "x2": 3.0, "y2": 0.0, "width": 0.2, "layer": "F.Cu", "net": "N1"}
        patch = {
            "remove_tracks": [orig_trk, mid_trk],
            "add_tracks": [mid_trk, final_trk],
            "move_vias": [
                {"from": {"x": 1.0, "y": 1.0, "net": "N1"}, "to": {"x": 1.5, "y": 1.0, "net": "N1"}},
                {"from": {"x": 1.5, "y": 1.0, "net": "N1"}, "to": {"x": 2.0, "y": 1.0, "net": "N1"}},
                {"from": {"x": 3.0, "y": 3.0, "net": "N2"}, "to": {"x": 3.0, "y": 3.0, "net": "N2"}},
            ],
            "remove_vias": [],
            "add_vias": [],
            "modify_widths": [],
        }
        out = _consolidate_patch(patch)
        self.assertEqual(len(out["remove_tracks"]), 1)
        self.assertEqual(out["remove_tracks"][0], orig_trk)
        self.assertEqual(len(out["add_tracks"]), 1)
        self.assertEqual(out["add_tracks"][0], final_trk)
        self.assertEqual(len(out["move_vias"]), 1)
        self.assertEqual(out["move_vias"][0]["from"]["x"], 1.0)
        self.assertEqual(out["move_vias"][0]["to"]["x"], 2.0)

    def test_exact_obb_rectangular_pad_clearance(self) -> None:
        # 1. Axis-aligned rectangular SMD pad C54 (1.2 x 0.6 mm) on VBUS_DFP2
        # Via edge distance to long edge at y = 5.0 + 0.30 = 5.30:
        # via diameter 0.50 (r = 0.25) centered at (5.0, 5.67) -> edge clearance = 0.120 mm
        pad_c54 = Pad.from_dict({
            "ref": "C54", "pin": "1", "x": 5.0, "y": 5.0,
            "w": 1.2, "h": 0.6, "drill": 0.0, "net": "VBUS_DFP2", "layer": "F.Cu",
        })
        board = BoardModel(pads=[pad_c54])
        grid = SpatialGrid(cell_size=1.0).build(board)
        via_bad = Via(5.0, 5.67, 0.5, 0.25, "DFP2_CC2", ["F.Cu", "B.Cu"])
        ok, clr, blocker = grid.check_via_clearance(via_bad, board, min_clr=0.127)
        self.assertFalse(ok)
        self.assertAlmostEqual(clr, 0.120, places=4)
        self.assertIn("C54.1:VBUS_DFP2", blocker or "")

        # Via safely at 0.17 mm clearance passes
        via_ok = Via(5.0, 5.72, 0.5, 0.25, "DFP2_CC2", ["F.Cu", "B.Cu"])
        ok_good, clr_good, _ = grid.check_via_clearance(via_ok, board, min_clr=0.127)
        self.assertTrue(ok_good)
        self.assertAlmostEqual(clr_good, 0.170, places=4)

        # 2. Rotated rectangular SMD pad C48 (1.2 x 0.6 mm rotated 90 deg -> 0.6 x 1.2 effective)
        pad_c48 = Pad.from_dict({
            "ref": "C48", "pin": "1", "x": 10.0, "y": 5.0,
            "sx": 1.2, "sy": 0.6, "angle": 90.0, "drill": 0.0, "net": "VBUS_DFP1", "layer": "F.Cu",
        })
        bx0, by0, bx1, by1 = pad_c48.bbox()
        self.assertAlmostEqual(bx1 - bx0, 0.6, places=4)
        self.assertAlmostEqual(by1 - by0, 1.2, places=4)
        board_rot = BoardModel(pads=[pad_c48])
        grid_rot = SpatialGrid(cell_size=1.0).build(board_rot)
        # Long edge is now at x = 10.30; via at x = 10.67 has edge clearance 0.120 mm -> REJECTED
        via_rot_bad = Via(10.67, 5.40, 0.5, 0.25, "DFP1_CC2", ["F.Cu", "B.Cu"])
        ok_r, clr_r, blocker_r = grid_rot.check_via_clearance(via_rot_bad, board_rot, min_clr=0.127)
        self.assertFalse(ok_r)
        self.assertAlmostEqual(clr_r, 0.120, places=4)
        self.assertIn("C48.1:VBUS_DFP1", blocker_r or "")

    def test_bad_vertex_angle_rollback_and_dogleg_orientation(self) -> None:
        # 1. Verify count_bad_vertex_angles classification
        pad = Pad("U1", "1", 0.0, 0.0, 0.5, 0.5, 0.0, "N1", "F.Cu")
        board = BoardModel(pads=[pad])
        # Obtuse 135° bend -> 0 bad
        self.assertEqual(
            count_bad_vertex_angles(
                board,
                affected_nets={"N1"},
                tracks=[Track(0, 0, 1, 0, 0.2, "F.Cu", "N1"), Track(1, 0, 2, 1, 0.2, "F.Cu", "N1")],
            ),
            0,
        )
        # Acute 45° hairpin -> 1 bad
        self.assertEqual(
            count_bad_vertex_angles(
                board,
                affected_nets={"N1"},
                tracks=[Track(0, 0, 1, 0, 0.2, "F.Cu", "N1"), Track(1, 0, 0, 1, 0.2, "F.Cu", "N1")],
            ),
            1,
        )
        # Sharp 90° corner NOT on pad/via -> 1 bad
        self.assertEqual(
            count_bad_vertex_angles(
                board,
                affected_nets={"N1"},
                tracks=[Track(1, 0, 2, 0, 0.2, "F.Cu", "N1"), Track(2, 0, 2, 1, 0.2, "F.Cu", "N1")],
            ),
            1,
        )
        # Sharp 90° corner ON pad -> 0 bad
        self.assertEqual(
            count_bad_vertex_angles(
                board,
                affected_nets={"N1"},
                tracks=[Track(-1, 0, 0, 0, 0.2, "F.Cu", "N1"), Track(0, 0, 0, 1, 0.2, "F.Cu", "N1")],
            ),
            0,
        )

        # 2. Transaction rolls back when adding a segment that creates an acute 45° or 90° turn
        b_txn = BoardModel(tracks=[Track(0.0, 0.0, 2.0, 0.0, 0.2, "F.Cu", "SIG")])
        txn = Transaction(b_txn, pass_name="test_vertex_guard")
        ok, err, _ = txn.try_apply(
            add_tracks=[Track(2.0, 0.0, 1.0, 1.0, 0.2, "F.Cu", "SIG")]
        )
        self.assertFalse(ok)
        self.assertIn("new_bad_vertex_angle", err or "")

        ok90, err90, _ = txn.try_apply(
            add_tracks=[Track(2.0, 0.0, 2.0, 1.0, 0.2, "F.Cu", "SIG")]
        )
        self.assertFalse(ok90)
        self.assertIn("new_bad_vertex_angle", err90 or "")

        # 3. _octilinear_dogleg picks the H/V-first orientation to form a 135° obtuse bend at p_other
        # Existing track comes from (-2, 0) to p_other=(0, 0) going +x.
        # Target new_via is at (2, 1):
        #   45°-first: (0,0)->(1,1)->(2,1) gives 135° at (0,0) and 135° at (1,1) -> 0 bad
        # Target new_via is at (2, 1) coming FROM (0,0) when existing track is (-1, -1)->(0,0):
        #   45°-first: (0,0)->(1,1) is 180° collinear, then (1,1)->(2,1) is 135° -> 0 bad
        # Target new_via is at (2, 1) when existing track is (0, -2)->(0, 0) going +y:
        #   45°-first: (0,0)->(1,1) gives 135° (0 bad)
        #   H/V-first: (0,0)->(1,0) gives 90° sharp corner (1 bad)!
        existing = [Track(0.0, -2.0, 0.0, 0.0, 0.2, "F.Cu", "DG")]
        b_dg = BoardModel(tracks=existing)
        segs = _octilinear_dogleg(
            0.0, 0.0, 2.0, 1.0, 0.2, "F.Cu", "DG",
            board=b_dg, context_tracks=existing,
        )
        self.assertEqual(len(segs), 2)
        self.assertEqual(
            count_bad_vertex_angles(b_dg, affected_nets={"DG"}, tracks=existing + segs),
            0,
        )
        # Reverse order: starting from (2, 1) to p_other=(0, 0) where existing goes +y from (0,-2) to (0,0):
        #   45°-first from (2,1): (2,1)->(1,0)->(0,0) hits (0,0) horizontally -> 90° BAD!
        #   H/V-first from (2,1): (2,1)->(1,1)->(0,0) hits (0,0) diagonally -> 135° GOOD!
        segs_rev = _octilinear_dogleg(
            2.0, 1.0, 0.0, 0.0, 0.2, "F.Cu", "DG",
            board=b_dg, context_tracks=existing,
        )
        self.assertEqual(len(segs_rev), 2)
        self.assertEqual(
            count_bad_vertex_angles(b_dg, affected_nets={"DG"}, tracks=existing + segs_rev),
            0,
        )


if __name__ == "__main__":
    unittest.main()
