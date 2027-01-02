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
from pcb_optimizer.passes.pass_staircase_straighten import run_staircase_straighten
from pcb_optimizer.passes.pass_stub_prune import run_stub_prune
from pcb_optimizer.passes.pass_via_escape import (
    _octilinear_dogleg,
    find_drill_in_pad_vias,
    run_via_escape,
)
from pcb_optimizer.passes.pass_width_normalize import run_width_normalize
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

    def test_stub_prune_dangling_and_vl103_3v3_redundant_branch(self) -> None:
        # (a) Multi-segment dangling stub on VBUS_UFP (B.Cu) branching off a connected trunk
        p_a = Pad("J1", "1", 10.0, 10.0, 0.8, 0.8, 0.0, "VBUS_UFP", "B.Cu")
        p_b = Pad("U1", "1", 16.0, 10.0, 0.8, 0.8, 0.0, "VBUS_UFP", "B.Cu")
        vbus_tracks = [
            Track(10.0, 10.0, 13.0, 10.0, 0.4, "B.Cu", "VBUS_UFP"),
            Track(13.0, 10.0, 16.0, 10.0, 0.4, "B.Cu", "VBUS_UFP"),
            # 2-segment dead dangling stub (lengths ~0.2828 and ~0.7386 mm)
            Track(13.0, 10.0, 13.2, 10.2, 0.25, "B.Cu", "VBUS_UFP"),
            Track(13.2, 10.2, 13.7223, 10.7223, 0.25, "B.Cu", "VBUS_UFP"),
        ]

        # (b) Exact VL103_3V3 redundant parallel mini-branch on F.Cu
        p_3v3_a = Pad("U2", "1", 22.020, 25.000, 0.5, 0.5, 0.0, "VL103_3V3", "F.Cu")
        p_3v3_b = Pad("C1", "1", 25.420, 27.200, 0.5, 0.5, 0.0, "VL103_3V3", "F.Cu")
        main_3v3 = [
            Track(22.020, 25.000, 24.220, 27.200, 0.150, "F.Cu", "VL103_3V3"),
            Track(24.220, 27.200, 25.420, 27.200, 0.150, "F.Cu", "VL103_3V3"),
        ]
        branch_pts = [
            (22.300, 25.300),
            (22.400, 25.300),
            (23.200, 26.100),
            (23.600, 26.500),
            (23.700, 26.600),
            (23.900, 26.600),
            (24.400, 27.100),
        ]
        branch_3v3 = [
            Track(branch_pts[k][0], branch_pts[k][1], branch_pts[k + 1][0], branch_pts[k + 1][1], 0.120, "F.Cu", "VL103_3V3")
            for k in range(len(branch_pts) - 1)
        ]

        board = BoardModel(
            tracks=vbus_tracks + main_3v3 + branch_3v3,
            pads=[p_a, p_b, p_3v3_a, p_3v3_b],
        )
        res = run_stub_prune(board)
        self.assertGreaterEqual(res["committed"], 3, res)

        # VBUS_UFP: both dangling stub segments peeled back, main trunk intact
        rem_vbus = [t for t in board.tracks if t.net == "VBUS_UFP"]
        self.assertEqual(len(rem_vbus), 2)
        self.assertEqual(len(NetGraph.pad_components(board, "VBUS_UFP")), 1)
        self.assertEqual(NetGraph.count_dangling_endpoints(board, nets=["VBUS_UFP"]), 0)

        # VL103_3V3: entire 6-segment mini-branch removed, main 2 segments & connectivity intact
        rem_3v3 = [t for t in board.tracks if t.net == "VL103_3V3"]
        self.assertEqual(len(rem_3v3), 2)
        self.assertEqual(len(NetGraph.pad_components(board, "VL103_3V3")), 1)
        self.assertEqual(NetGraph.count_dangling_endpoints(board, nets=["VL103_3V3"]), 0)

    def test_width_normalize_and_staircase_straighten_5v_sys(self) -> None:
        # Exact +5V_SYS F.Cu chain from (23.6, 25.7) to (26.5, 25.45) with:
        #  - isolated 0.12 -> 0.25 -> 0.12 capsule bulge at (25.5, 26.2) -> (25.6, 26.3)
        #  - 17-segment micro-staircase wrapping around VL103_REXT via near (26.1, 26.0)
        segs_spec = [
            ((23.600, 25.700), (23.800, 25.700), 0.400),
            ((23.800, 25.700), (24.400, 25.700), 0.400),
            ((24.400, 25.700), (24.500, 25.700), 0.250),
            ((24.500, 25.700), (24.600, 25.700), 0.120),
            ((24.600, 25.700), (24.800, 25.900), 0.120),
            ((24.800, 25.900), (24.900, 25.900), 0.120),
            ((24.900, 25.900), (25.100, 26.100), 0.120),
            ((25.100, 26.100), (25.400, 26.100), 0.120),
            ((25.400, 26.100), (25.500, 26.200), 0.120),
            ((25.500, 26.200), (25.600, 26.300), 0.250),  # BULGE!
            ((25.600, 26.300), (25.700, 26.400), 0.120),
            ((25.700, 26.400), (25.800, 26.400), 0.120),
            ((25.800, 26.400), (26.000, 26.600), 0.120),
            ((26.000, 26.600), (26.200, 26.600), 0.120),
            ((26.200, 26.600), (26.300, 26.500), 0.120),
            ((26.300, 26.500), (26.400, 26.500), 0.120),
            ((26.400, 26.500), (26.600, 26.300), 0.120),
            ((26.600, 26.300), (26.600, 26.000), 0.120),
            ((26.600, 26.000), (26.500, 25.900), 0.120),
            ((26.500, 25.900), (26.500, 25.450), 0.120),
        ]
        tracks = [
            Track(p1[0], p1[1], p2[0], p2[1], w, "F.Cu", "+5V_SYS")
            for p1, p2, w in segs_spec
        ]
        rext_via = Via(26.100, 26.000, 0.500, 0.250, "VL103_REXT", ["F.Cu", "B.Cu"])
        p_start = Pad("U1", "1", 23.600, 25.700, 0.5, 0.5, 0.0, "+5V_SYS", "F.Cu")
        p_end = Pad("C2", "1", 26.500, 25.450, 0.5, 0.5, 0.0, "+5V_SYS", "F.Cu")

        board = BoardModel(tracks=tracks, vias=[rext_via], pads=[p_start, p_end])

        # Step 1: width_normalize removes the 0.12->0.25->0.12 capsule bulge
        w_res = run_width_normalize(board, min_clearance=0.14, enable_power_stepup=False)
        self.assertGreaterEqual(w_res["committed"], 1, w_res)
        bulge_segs = [
            t for t in board.tracks
            if abs(t.x1 - 25.5) < 0.01 and abs(t.y1 - 26.2) < 0.01
        ]
        self.assertEqual(len(bulge_segs), 1)
        self.assertAlmostEqual(bulge_segs[0].width, 0.120, places=3)

        # Step 2: staircase_straighten collapses the 17 micro-segments around VL103_REXT
        s_res = run_staircase_straighten(board, min_clearance=0.14)
        self.assertGreaterEqual(s_res["committed"], 1, s_res)
        self.assertLessEqual(len(board.tracks), 6, f"Expected <= 6 segments, got {len(board.tracks)}")
        self.assertEqual(len(NetGraph.pad_components(board, "+5V_SYS")), 1)
        self.assertEqual(count_bad_angle_segments(board.tracks), 0)
        self.assertEqual(count_bad_vertex_angles(board, affected_nets={"+5V_SYS"}), 0)

        # Verify clearance to VL103_REXT via is strictly >= 0.14 mm
        grid = SpatialGrid(cell_size=1.0).build(board)
        for t in board.tracks:
            ok, clr, blocker = grid.check_track_clearance(t, board, min_clr=0.14)
            self.assertTrue(ok, f"Clearance failed: {clr} blocker={blocker}")

        # Verify _consolidate_patch drops modify_widths on tracks removed by staircase_straighten
        combined = {
            "remove_tracks": [r for p in s_res["patches"] for r in p.remove_tracks],
            "add_tracks": [a for p in s_res["patches"] for a in p.add_tracks],
            "move_vias": [],
            "remove_vias": [],
            "add_vias": [],
            "modify_widths": [m for p in w_res["patches"] for m in p.modify_widths],
        }
        cons = _consolidate_patch(combined)
        self.assertEqual(len(cons["modify_widths"]), 0)

    def test_all_layer_pth_and_npth_clearance_and_hole_clearance(self) -> None:
        # Real-board J2.S1 PTH GND pad and J1 NPTH alignment hole exported with layer="All"
        j2_s1 = Pad("J2", "S1", 24.32, 57.5, 1.2, 2.2, 0.65, "GND", "All", rotation=0.0)
        j1_npth = Pad("J1", "", 67.11, 4.3, 0.65, 0.65, 0.65, "", "All", rotation=180.0)
        board = BoardModel(pads=[j2_s1, j1_npth])
        grid = SpatialGrid(cell_size=1.0).build(board)

        # Track on F.Cu and B.Cu passing within copper clearance of J2.S1 (width 1.2 => x_max=24.92)
        for lyr in ("F.Cu", "B.Cu"):
            t_hit = Track(25.00, 56.0, 25.00, 59.0, 0.15, lyr, "VBUS_UFP")
            ok, clr, blocker = grid.check_track_clearance(t_hit, board, min_clr=0.16)
            self.assertFalse(ok, f"Expected collision on {lyr} with J2.S1 PTH")
            self.assertIn("J2.S1", blocker or "")

            t_clear = Track(25.30, 56.0, 25.30, 59.0, 0.15, lyr, "VBUS_UFP")
            ok_c, _, _ = grid.check_track_clearance(t_clear, board, min_clr=0.16)
            self.assertTrue(ok_c, f"Expected clear track on {lyr}")

            # Same-net GND track on B.Cu is allowed to connect to J2.S1
            t_gnd = Track(24.32, 57.5, 26.0, 57.5, 0.25, lyr, "GND")
            ok_g, _, _ = grid.check_track_clearance(t_gnd, board, min_clr=0.16)
            self.assertTrue(ok_g, f"Expected same-net GND track allowed on {lyr}")

            # NPTH hole (net="", drill=0.65 => r_hole=0.325):
            # Copper clearance >= 0.16 satisfied at dist=0.585 (0.585 - 0.325 - 0.075 = 0.185 >= 0.16),
            # but hole-to-copper clearance req is max(0.20, 0.16) + 0.02 = 0.22 mm (0.185 < 0.22)!
            t_hole_fail = Track(67.695, 3.0, 67.695, 5.6, 0.15, lyr, "SIG_A")
            ok_hf, d_hf, blk_hf = grid.check_track_clearance(t_hole_fail, board, min_clr=0.16)
            self.assertFalse(ok_hf, f"Expected hole clearance violation on {lyr}, got ok")
            self.assertIn("pad_hole:J1.", blk_hf or "")
            self.assertLess(d_hf, 0.22)

            # Even a track with net="" must NEVER be considered same-net with NPTH pad (net="")
            t_empty_net = Track(67.11, 4.3, 68.5, 4.3, 0.15, lyr, "")
            ok_e, _, blk_e = grid.check_track_clearance(t_empty_net, board, min_clr=0.16)
            self.assertFalse(ok_e, f"NPTH must block even empty-net track on {lyr}")
            self.assertIn("J1.", blk_e or "")

            # Clear of NPTH hole (>= 0.22 mm hole clearance)
            t_hole_ok = Track(67.74, 3.0, 67.74, 5.6, 0.15, lyr, "SIG_A")
            ok_ho, _, _ = grid.check_track_clearance(t_hole_ok, board, min_clr=0.16)
            self.assertTrue(ok_ho, f"Expected NPTH hole-clear track allowed on {lyr}")

    def test_stub_prune_preserves_pth_and_via_and_prunes_vl103_3v3_after_25_nets(self) -> None:
        # 1. GND track anchored on B.Cu to layer="All" PTH pad (J2.S1) and a via
        j2_s1 = Pad("J2", "S1", 24.32, 57.5, 1.2, 2.2, 0.65, "GND", "All")
        gnd_via = Via(28.0, 57.5, 0.50, 0.25, "GND", ["F.Cu", "B.Cu"])
        gnd_b_track = Track(24.32, 57.5, 28.0, 57.5, 0.25, "B.Cu", "GND")
        gnd_f_track = Track(28.0, 57.5, 30.0, 57.5, 0.25, "F.Cu", "GND")
        gnd_f_pad = Pad("U9", "1", 30.0, 57.5, 0.5, 0.5, 0.0, "GND", "F.Cu")

        # 2. VBUS_UFP dangling stub off a valid trunk
        vbus_p1 = Pad("J3", "1", 10.0, 10.0, 0.8, 0.8, 0.0, "VBUS_UFP", "B.Cu")
        vbus_p2 = Pad("U3", "1", 16.0, 10.0, 0.8, 0.8, 0.0, "VBUS_UFP", "B.Cu")
        vbus_trunk1 = Track(10.0, 10.0, 13.0, 10.0, 0.4, "B.Cu", "VBUS_UFP")
        vbus_trunk2 = Track(13.0, 10.0, 16.0, 10.0, 0.4, "B.Cu", "VBUS_UFP")
        vbus_stub = Track(13.0, 10.0, 13.0, 11.2, 0.2, "B.Cu", "VBUS_UFP")

        tracks = [gnd_b_track, gnd_f_track, vbus_trunk1, vbus_trunk2, vbus_stub]
        pads = [j2_s1, gnd_f_pad, vbus_p1, vbus_p2]
        vias = [gnd_via]

        # 3. Add 25 alphabetically earlier nets (AAA_00..AAA_24) each with a redundant branch
        # to verify Part B never aborts after 20 total commits before reaching VL103_3V3.
        for k in range(25):
            nn = f"AAA_{k:02d}"
            y0 = 100.0 + k * 2.0
            pads.append(Pad(f"RA{k}", "1", 10.0, y0, 0.4, 0.4, 0.0, nn, "F.Cu"))
            pads.append(Pad(f"RB{k}", "1", 14.0, y0, 0.4, 0.4, 0.0, nn, "F.Cu"))
            tracks.append(Track(10.0, y0, 14.0, y0, 0.15, "F.Cu", nn))
            tracks.append(Track(11.0, y0 + 0.10, 13.0, y0 + 0.10, 0.12, "F.Cu", nn))

        # 4. Exact VL103_3V3 redundant parallel branch from real board
        pads.append(Pad("U1", "1", 22.02, 25.0, 0.4, 0.4, 0.0, "VL103_3V3", "F.Cu"))
        pads.append(Pad("C1", "1", 25.42, 27.2, 0.4, 0.4, 0.0, "VL103_3V3", "F.Cu"))
        tracks.extend([
            Track(22.02, 25.0, 24.22, 27.2, 0.15, "F.Cu", "VL103_3V3"),
            Track(24.22, 27.2, 25.42, 27.2, 0.15, "F.Cu", "VL103_3V3"),
            Track(22.3, 25.3, 22.4, 25.3, 0.12, "F.Cu", "VL103_3V3"),
            Track(22.4, 25.3, 23.2, 26.1, 0.12, "F.Cu", "VL103_3V3"),
            Track(23.2, 26.1, 23.6, 26.5, 0.12, "F.Cu", "VL103_3V3"),
            Track(23.6, 26.5, 23.7, 26.6, 0.12, "F.Cu", "VL103_3V3"),
            Track(23.7, 26.6, 23.9, 26.6, 0.12, "F.Cu", "VL103_3V3"),
            Track(23.9, 26.6, 24.4, 27.1, 0.12, "F.Cu", "VL103_3V3"),
        ])

        board = BoardModel(tracks=tracks, vias=vias, pads=pads)
        res = run_stub_prune(board, min_clearance=0.16)
        self.assertGreaterEqual(res["committed"], 27, res)

        # GND PTH + via tracks preserved (1 component, 2 tracks)
        gnd_rem = [t for t in board.tracks if t.net == "GND"]
        self.assertEqual(len(gnd_rem), 2)
        self.assertEqual(len(NetGraph.pad_components(board, "GND")), 1)

        # VBUS_UFP stub pruned, trunk preserved
        vbus_rem = [t for t in board.tracks if t.net == "VBUS_UFP"]
        self.assertEqual(len(vbus_rem), 2)
        self.assertEqual(len(NetGraph.pad_components(board, "VBUS_UFP")), 1)

        # VL103_3V3 parallel branch pruned cleanly to the 2 main trunk segments
        vl_rem = [t for t in board.tracks if t.net == "VL103_3V3"]
        self.assertEqual(len(vl_rem), 2, vl_rem)
        self.assertEqual(len(NetGraph.pad_components(board, "VL103_3V3")), 1)

    def test_staircase_straighten_protects_interior_via_tjunction_and_overlap(self) -> None:
        # (a) Interior via on a short staircase must NEVER be bypassed
        p1 = Pad("U1", "1", 10.0, 10.0, 0.4, 0.4, 0.0, "DFP3_RX1_P", "F.Cu")
        p2 = Pad("J1", "1", 11.2, 10.4, 0.4, 0.4, 0.0, "DFP3_RX1_P", "F.Cu")
        v_mid = Via(10.6, 10.2, 0.45, 0.20, "DFP3_RX1_P", ["F.Cu", "B.Cu"])
        t_a = [
            Track(10.0, 10.0, 10.2, 10.0, 0.12, "F.Cu", "DFP3_RX1_P"),
            Track(10.2, 10.0, 10.4, 10.2, 0.12, "F.Cu", "DFP3_RX1_P"),
            Track(10.4, 10.2, 10.6, 10.2, 0.12, "F.Cu", "DFP3_RX1_P"),
            Track(10.6, 10.2, 10.8, 10.2, 0.12, "F.Cu", "DFP3_RX1_P"),
            Track(10.8, 10.2, 11.0, 10.4, 0.12, "F.Cu", "DFP3_RX1_P"),
            Track(11.0, 10.4, 11.2, 10.4, 0.12, "F.Cu", "DFP3_RX1_P"),
        ]
        board_a = BoardModel(tracks=t_a, vias=[v_mid], pads=[p1, p2])
        res_a = run_staircase_straighten(board_a, min_clearance=0.14)
        self.assertEqual(res_a["committed"], 0, res_a)
        self.assertTrue(
            any(abs(t.x1 - 10.6) < 0.01 and abs(t.y1 - 10.2) < 0.01 or
                abs(t.x2 - 10.6) < 0.01 and abs(t.y2 - 10.2) < 0.01
                for t in board_a.tracks)
        )

        # (b) Interior mid-segment T-junction (+1V05) must NEVER be bypassed
        t_b = [
            Track(20.0, 20.0, 20.2, 20.0, 0.15, "F.Cu", "+1V05"),
            Track(20.2, 20.0, 20.4, 20.2, 0.15, "F.Cu", "+1V05"),
            Track(20.4, 20.2, 20.6, 20.2, 0.15, "F.Cu", "+1V05"),
            Track(20.6, 20.2, 20.8, 20.4, 0.15, "F.Cu", "+1V05"),
            Track(20.8, 20.4, 21.0, 20.4, 0.15, "F.Cu", "+1V05"),
            # Separate tap landing within (0.15+0.15)/2 + 0.05 = 0.20 mm of (20.4, 20.2)
            Track(20.4, 20.2, 20.4, 21.2, 0.15, "F.Cu", "+1V05"),
        ]
        p_b = [
            Pad("L3", "1", 20.0, 20.0, 0.4, 0.4, 0.0, "+1V05", "F.Cu"),
            Pad("U1", "1", 21.0, 20.4, 0.4, 0.4, 0.0, "+1V05", "F.Cu"),
            Pad("C9", "1", 20.4, 21.2, 0.4, 0.4, 0.0, "+1V05", "F.Cu"),
        ]
        board_b = BoardModel(tracks=t_b, pads=p_b)
        res_b = run_staircase_straighten(board_b, min_clearance=0.14)
        self.assertEqual(res_b["committed"], 0, res_b)
        self.assertEqual(len(NetGraph.pad_components(board_b, "+1V05")), 1)

        # (c) _has_same_net_overlap rejects replacement overlapping another same-net track
        from pcb_optimizer.passes.pass_staircase_straighten import _has_same_net_overlap
        existing = [
            Track(30.0, 30.0, 31.0, 30.0, 0.15, "F.Cu", "NET_OV"),
            Track(30.0, 30.2, 30.3, 30.2, 0.15, "F.Cu", "NET_OV"),
        ]
        cand_overlap = [Track(30.1, 30.01, 30.9, 30.01, 0.15, "F.Cu", "NET_OV")]
        self.assertTrue(_has_same_net_overlap(cand_overlap, existing, {id(existing[1])}))
        cand_disjoint = [Track(30.0, 30.5, 31.0, 30.5, 0.15, "F.Cu", "NET_OV")]
        self.assertFalse(_has_same_net_overlap(cand_disjoint, existing, {id(existing[1])}))

    def test_stub_prune_never_deletes_short_pad_exit_track(self) -> None:
        # Short track exiting a pad center whose far end is 0.08 mm beyond the pad edge
        # (<= old 0.10 mm PAD_ANCHOR_TOL). Must NEVER be pruned as a redundant branch.
        pad = Pad("C37", "2", 10.0, 10.0, 0.6, 0.6, 0.0, "NET_EXIT", "F.Cu")
        # Pad right edge is at x = 10.30; far end at x = 10.38 is 0.08 mm from pad edge
        exit_track = Track(10.0, 10.0, 10.38, 10.0, 0.15, "F.Cu", "NET_EXIT")
        # Another track on the same net/layer starting at 10.38 going to a second pad
        # (disconnected case test below covers sole track; here also test single sole exit track)
        board_sole = BoardModel(tracks=[exit_track], pads=[pad])
        res_sole = run_stub_prune(board_sole, min_clearance=0.14)
        self.assertEqual(res_sole["committed"], 0, res_sole)
        self.assertEqual(len(board_sole.tracks), 1)

        # Even when a separate track exists near 10.38 (within 0.08 mm of pad edge),
        # deleting exit_track would leave C37 Pad 2 with 0 copper-contact tracks (<= 0.02 mm).
        pad2 = Pad("U1", "17", 15.0, 10.0, 0.5, 0.5, 0.0, "NET_EXIT", "F.Cu")
        next_track = Track(10.38, 10.0, 15.0, 10.0, 0.15, "F.Cu", "NET_EXIT")
        board_pair = BoardModel(tracks=[exit_track, next_track], pads=[pad, pad2])
        res_pair = run_stub_prune(board_pair, min_clearance=0.14)
        self.assertEqual(res_pair["committed"], 0, res_pair)
        self.assertEqual(len(board_pair.tracks), 2)
        self.assertEqual(len(NetGraph.pad_components(board_pair, "NET_EXIT")), 1)

    def test_pass_angle_symmetric_3seg_dfp1_mux_tx_pair(self) -> None:
        # Exact U9.4/U9.3 -> C45.2/C44.2 (DFP1_MUX_TX_N/P) fan-out with adjacent GND pads
        pads = [
            Pad("U9", "5", 20.250, 44.000, 0.25, 0.60, 0.0, "GND", "F.Cu"),
            Pad("U9", "4", 20.750, 44.000, 0.25, 0.60, 0.0, "DFP1_MUX_TX_N", "F.Cu"),
            Pad("U9", "3", 21.250, 44.000, 0.25, 0.60, 0.0, "DFP1_MUX_TX_P", "F.Cu"),
            Pad("U9", "2", 21.750, 44.000, 0.25, 0.60, 0.0, "GND", "F.Cu"),
            Pad("C45", "2", 20.450, 42.280, 0.50, 0.50, 0.0, "DFP1_MUX_TX_N", "F.Cu"),
            Pad("C44", "2", 21.550, 42.280, 0.50, 0.50, 0.0, "DFP1_MUX_TX_P", "F.Cu"),
        ]
        tracks = [
            Track(20.750, 44.000, 20.450, 42.280, 0.160, "F.Cu", "DFP1_MUX_TX_N"),
            Track(21.250, 44.000, 21.550, 42.280, 0.160, "F.Cu", "DFP1_MUX_TX_P"),
        ]
        board = BoardModel(
            tracks=tracks,
            pads=pads,
            diff_pairs=[
                {"name": "DFP1_MUX_TX", "p": "DFP1_MUX_TX_P", "n": "DFP1_MUX_TX_N", "protocol": "USB3"}
            ],
        )
        res = run_angle_staircase(board, min_clearance=0.14)
        self.assertEqual(res["committed"], 1, res)
        self.assertEqual(res["rolled_back"], 0, res)

        n_segs = [t for t in board.tracks if t.net == "DFP1_MUX_TX_N"]
        p_segs = [t for t in board.tracks if t.net == "DFP1_MUX_TX_P"]
        self.assertEqual(len(n_segs), 3)
        self.assertEqual(len(p_segs), 3)

        # Verify centered frac=0.5 V-45°-V geometry: 0.710 mm, 0.4243 mm, 0.710 mm
        expected_lens = [0.710, 0.300 * math.sqrt(2.0), 0.710]
        for segs in (n_segs, p_segs):
            for seg, exp_len in zip(segs, expected_lens):
                self.assertAlmostEqual(seg.length(), exp_len, places=3)

        # Zero skew and zero bad angles
        skew_info = board.diff_pair_skews()["DFP1_MUX_TX"]
        self.assertAlmostEqual(skew_info["skew"], 0.0, places=3)
        self.assertEqual(count_bad_angle_segments(board.tracks), 0)
        self.assertEqual(count_bad_vertex_angles(board, affected_nets={"DFP1_MUX_TX_P", "DFP1_MUX_TX_N"}), 0)

    def test_vbus_mid_2seg_chamfer_and_power_width_backoff(self) -> None:
        # Exact VBUS_MID B.Cu corner with Q3_DRAIN obstacle at y=6.2 (0.40 mm below y=5.8)
        pads = [
            Pad("J6", "1", 20.2, 5.8, 0.5, 0.5, 0.0, "VBUS_MID", "B.Cu"),
            Pad("C10", "1", 23.75, 10.2, 0.6, 0.6, 0.0, "VBUS_MID", "B.Cu"),
        ]
        tracks = [
            Track(20.2, 5.8, 23.2, 5.8, 0.20, "B.Cu", "VBUS_MID"),
            Track(23.2, 5.8, 23.2, 6.0, 0.20, "B.Cu", "VBUS_MID"),
            Track(23.2, 6.0, 23.4, 6.0, 0.20, "B.Cu", "VBUS_MID"),
            Track(23.4, 6.0, 23.4, 9.85, 0.35, "B.Cu", "VBUS_MID"),
            Track(23.4, 9.85, 23.75, 10.2, 0.35, "B.Cu", "VBUS_MID"),
            # Nominal 0.50 mm power trunk elsewhere on VBUS_MID
            Track(24.4, 7.8, 24.4, 10.2, 0.50, "B.Cu", "VBUS_MID"),
            # Nearby Q3_DRAIN obstacle blocking 0.35/0.50 mm along y=5.8
            Track(19.5, 6.2, 22.05, 6.2, 0.15, "B.Cu", "Q3_DRAIN"),
            Track(22.05, 6.2, 22.6723, 6.8223, 0.15, "B.Cu", "Q3_DRAIN"),
        ]
        vias = [
            Via(22.6723, 6.8223, 0.40, 0.20, "Q3_DRAIN", ["F.Cu", "B.Cu"]),
        ]
        board = BoardModel(tracks=tracks, vias=vias, pads=pads)

        # 1. staircase_straighten collapses the 2-seg 0.20 mm corner into (23.2,5.8)->(23.4,6.0)
        s_res = run_staircase_straighten(board, min_clearance=0.165)
        self.assertGreaterEqual(s_res["committed"], 1, s_res)
        diag = [
            t for t in board.tracks
            if t.net == "VBUS_MID" and (
                (abs(t.x1 - 23.2) < 1e-3 and abs(t.y1 - 5.8) < 1e-3 and abs(t.x2 - 23.4) < 1e-3 and abs(t.y2 - 6.0) < 1e-3)
                or (abs(t.x2 - 23.2) < 1e-3 and abs(t.y2 - 5.8) < 1e-3 and abs(t.x1 - 23.4) < 1e-3 and abs(t.y1 - 6.0) < 1e-3)
            )
        ]
        self.assertEqual(len(diag), 1, f"Expected collapsed 45-deg diagonal, tracks={board.tracks}")
        self.assertEqual(count_bad_vertex_angles(board, affected_nets={"VBUS_MID"}), 0)

        # 2. width_normalize uses backoff ladder to widen diagonal >= 0.35 mm and y=5.8 run to 0.30 mm
        w_res = run_width_normalize(board, min_clearance=0.165, enable_power_stepup=True)
        self.assertGreaterEqual(w_res["committed"], 1, w_res)
        self.assertGreaterEqual(diag[0].width, 0.35 - 1e-3)
        horiz = [
            t for t in board.tracks
            if t.net == "VBUS_MID" and abs(t.y1 - 5.8) < 1e-3 and abs(t.y2 - 5.8) < 1e-3
        ]
        self.assertEqual(len(horiz), 1)
        # 0.40 - (0.30/2 + 0.15/2) = 0.175 >= 0.165; 0.35 would be 0.150 < 0.165
        self.assertAlmostEqual(horiz[0].width, 0.30, places=2)

    def test_width_normalize_anti_bulge_guard_and_016_020_ladder(self) -> None:
        # 1. Short interior segment (0.4 mm <= 1.0 mm) flanked by 0.12 mm neighbors
        #    MUST NOT be widened into an isolated 0.12 -> 0.25 -> 0.12 bulge even if
        #    there is open space around the middle segment while neighbors are blocked.
        pads = [
            Pad("U1", "1", 0.0, 0.0, 0.4, 0.4, 0.0, "+5V_TEST", "F.Cu"),
            Pad("U2", "1", 4.4, 0.0, 0.4, 0.4, 0.0, "+5V_TEST", "F.Cu"),
        ]
        t_left = Track(0.0, 0.0, 2.0, 0.0, 0.12, "F.Cu", "+5V_TEST")
        t_mid = Track(2.0, 0.0, 2.4, 0.0, 0.12, "F.Cu", "+5V_TEST")
        t_right = Track(2.4, 0.0, 4.4, 0.0, 0.12, "F.Cu", "+5V_TEST")
        # Nominal 0.40 mm trunk elsewhere on +5V_TEST
        t_nom = Track(10.0, 0.0, 12.0, 0.0, 0.40, "F.Cu", "+5V_TEST")
        # Obstacles tight against t_left and t_right preventing them from widening past 0.12 mm
        # (center_dist = 0.275, w_obs = 0.10 => edge_gap = 0.275 - 0.05 - 0.06 = 0.165 >= 0.16;
        #  if t_left widened to 0.16, edge_gap = 0.145 < 0.16 -> blocked)
        obs_left = Track(0.2, 0.275, 1.8, 0.275, 0.10, "F.Cu", "OBS_L")
        obs_right = Track(2.6, 0.275, 4.2, 0.275, 0.10, "F.Cu", "OBS_R")

        board_bulge = BoardModel(
            tracks=[t_left, t_mid, t_right, t_nom, obs_left, obs_right],
            pads=pads,
        )
        run_width_normalize(board_bulge, min_clearance=0.16, enable_power_stepup=True)
        self.assertAlmostEqual(t_left.width, 0.12, places=3)
        self.assertAlmostEqual(t_mid.width, 0.12, places=3)
        self.assertAlmostEqual(t_right.width, 0.12, places=3)

        # 2. Long/continuous segments step up cleanly to 0.20 mm and 0.16 mm on the extended ladder
        t_20 = Track(0.0, 5.0, 3.0, 5.0, 0.12, "F.Cu", "+5V_STEP")
        t_16 = Track(3.0, 5.0, 6.0, 5.0, 0.12, "F.Cu", "+5V_STEP")
        t_nom2 = Track(6.0, 5.0, 8.0, 5.0, 0.40, "F.Cu", "+5V_STEP")
        # For t_20: obs at dy=0.315, w=0.10 -> 0.315 - 0.05 - 0.10 = 0.165 >= 0.16 (allows 0.20, blocks 0.25)
        # For t_16: obs at dy=0.295, w=0.10 -> 0.295 - 0.05 - 0.08 = 0.165 >= 0.16 (allows 0.16, blocks 0.20)
        obs_20 = Track(0.2, 5.315, 2.8, 5.315, 0.10, "F.Cu", "OBS_20")
        obs_16 = Track(3.2, 5.295, 5.8, 5.295, 0.10, "F.Cu", "OBS_16")
        pads2 = [
            Pad("U3", "1", 0.0, 5.0, 0.4, 0.4, 0.0, "+5V_STEP", "F.Cu"),
            Pad("U4", "1", 8.0, 5.0, 0.4, 0.4, 0.0, "+5V_STEP", "F.Cu"),
        ]
        board_step = BoardModel(
            tracks=[t_20, t_16, t_nom2, obs_20, obs_16],
            pads=pads2,
        )
        res_step = run_width_normalize(board_step, min_clearance=0.16, enable_power_stepup=True)
        self.assertGreaterEqual(res_step["committed"], 2, res_step)
        self.assertAlmostEqual(t_20.width, 0.20, places=3)
        self.assertAlmostEqual(t_16.width, 0.16, places=3)


if __name__ == "__main__":
    unittest.main()
