#!/usr/bin/env python3
"""Unit and CLI integration tests for _audit_triage, waivers, --tier gating, and --worklist."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "skills" / "pcb-design" / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import _audit_triage
from _geom.models import ALL_CHECKS as GEOM_CHECKS
from _si.models import ALL_CHECKS as SI_CHECKS
import pcb_antenna_check
import pcb_sch_check
import pcb_silkscreen_check


class AuditTriageUnitTests(unittest.TestCase):
    def test_all_five_checkers_covered_explicitly(self) -> None:
        dynamic_checks = {
            "trace_width_uniformity",
            "via_pad_clearance",
            "dangling_trace_stub",
            "mounting_hole_screw_head_clearance",
            "via_dfm_limits",
            "bad_angle",
            "bga_vip_without_pofv_and_microvia",
        }
        all_known = (
            set(GEOM_CHECKS)
            | set(SI_CHECKS)
            | set(pcb_sch_check.ALL_CHECKS)
            | set(pcb_silkscreen_check.ALL_CHECKS)
            | set(pcb_antenna_check.ALL_CHECKS)
        )
        missing = [
            c for c in sorted(all_known) if c not in dynamic_checks and c not in _audit_triage._STATIC_TIER_MAP
        ]
        self.assertEqual(missing, [], f"Uncovered checks in _audit_triage: {missing}")

    def test_classify_tier_context_overrides(self) -> None:
        # trace_width_uniformity
        self.assertEqual(
            _audit_triage.classify_tier({"check": "trace_width_uniformity", "severity": "ERROR", "details": {"net_class": "power"}}),
            "p0",
        )
        self.assertEqual(
            _audit_triage.classify_tier({"check": "trace_width_uniformity", "severity": "WARN", "details": {"net_class": "signal", "explicit_min_width_mm": 0.25}}),
            "p0",
        )
        self.assertEqual(
            _audit_triage.classify_tier({"check": "trace_width_uniformity", "severity": "WARN", "details": {"net_class": "high_speed"}}),
            "p1",
        )
        self.assertEqual(
            _audit_triage.classify_tier({"check": "trace_width_uniformity", "severity": "WARN", "details": {"net_class": "signal"}}),
            "p2",
        )

        # via_pad_clearance
        for kind in ("drill_in_pad", "drill_intrusion_foreign_pad", "via_short_foreign_pad"):
            self.assertEqual(
                _audit_triage.classify_tier({"check": "via_pad_clearance", "severity": "ERROR", "details": {"kind": kind}}),
                "p0",
            )
        self.assertEqual(
            _audit_triage.classify_tier({"check": "via_pad_clearance", "severity": "WARN", "details": {"kind": "via_to_pad_clearance"}}),
            "p1",
        )

        # severity-driven checks
        for chk in ("dangling_trace_stub", "mounting_hole_screw_head_clearance", "via_dfm_limits"):
            self.assertEqual(_audit_triage.classify_tier({"check": chk, "severity": "ERROR"}), "p0")
            self.assertEqual(_audit_triage.classify_tier({"check": chk, "severity": "WARN"}), "p1")
            self.assertEqual(_audit_triage.classify_tier({"check": chk, "severity": "INFO"}), "p2")

        # bad_angle
        self.assertEqual(
            _audit_triage.classify_tier({"check": "bad_angle", "severity": "WARN", "details": {"kind": "asymmetric_diff_oblique_bend"}}),
            "p1",
        )
        self.assertEqual(
            _audit_triage.classify_tier({"check": "bad_angle", "severity": "WARN", "details": {"kind": "non_45_bend"}}),
            "p2",
        )

        # bga_vip_without_pofv_and_microvia
        self.assertEqual(
            _audit_triage.classify_tier({"check": "bga_vip_without_pofv_and_microvia", "severity": "ERROR", "details": {"kind": "bga_vip_without_pofv"}}),
            "p0",
        )
        self.assertEqual(
            _audit_triage.classify_tier({"check": "bga_vip_without_pofv_and_microvia", "severity": "WARN", "details": {"kind": "microvia_aspect_ratio"}}),
            "p1",
        )

    def test_classify_tier_static_examples(self) -> None:
        self.assertEqual(_audit_triage.classify_tier({"check": "power_trace_ampacity_ipc2152"}), "p0")
        self.assertEqual(_audit_triage.classify_tier({"check": "reference_plane_split_crossing"}), "p0")
        self.assertEqual(_audit_triage.classify_tier({"check": "isolation_barrier_and_hv_clearance"}), "p0")
        self.assertEqual(_audit_triage.classify_tier({"check": "ddr4_reference_plane_net_check"}), "p0")
        self.assertEqual(_audit_triage.classify_tier({"check": "diff_pair_skew"}), "p1")
        self.assertEqual(_audit_triage.classify_tier({"check": "antipad_slot_crossing"}), "p1")
        self.assertEqual(_audit_triage.classify_tier({"check": "inter_net_crosstalk_spacing"}), "p1")
        self.assertEqual(_audit_triage.classify_tier({"check": "micro_jog_kink"}), "p2")
        self.assertEqual(_audit_triage.classify_tier({"check": "via_antipad_grazing"}), "p2")
        self.assertEqual(_audit_triage.classify_tier({"check": "fiber_weave_skew_risk"}), "p2")
        self.assertEqual(_audit_triage.classify_tier({"check": "antenna_copper_pour_intrusion"}), "p0")
        self.assertEqual(_audit_triage.classify_tier({"check": "sch_erc_floating_and_single_pin"}), "p0")
        self.assertEqual(_audit_triage.classify_tier({"check": "silk_to_pad"}), "p1")
        self.assertEqual(_audit_triage.classify_tier({"check": "silk_overlap"}), "p2")

    def test_waiver_schema_validation_rejects_wildcards_and_missing_anchors(self) -> None:
        with self.assertRaises(ValueError):
            _audit_triage.validate_waivers({"waivers": [{"id": "W1", "check": "*", "approved_by": "user", "match": {"entity_ids": ["v1"]}}]})
        with self.assertRaises(ValueError):
            _audit_triage.validate_waivers({"waivers": [{"id": "W2", "check": "via_*", "approved_by": "user", "match": {"entity_ids": ["v1"]}}]})
        with self.assertRaises(ValueError):
            _audit_triage.validate_waivers({"waivers": [{"id": "W3", "check": "via_pad_clearance", "approved_by": "user", "match": {}}]})
        with self.assertRaises(ValueError):
            _audit_triage.validate_waivers({"waivers": [{"id": "W4", "check": "via_pad_clearance", "approved_by": "user", "match": {"coord_mm": [1.0, 2.0], "radius_mm": -1}}]})

    def test_waiver_approval_lock_matching_and_stale(self) -> None:
        waivers = _audit_triage.validate_waivers({
            "waivers": [
                {"id": "W-ENT", "check": "via_pad_clearance", "approved_by": "user", "match": {"entity_ids": ["v_1"]}},
                {"id": "W-COORD", "check": "closed_loop", "approved_by": "user", "match": {"coord_mm": [10.0, 20.0]}},
                {"id": "W-BBOX", "check": "antenna_trace_intrusion", "approved_by": "user", "match": {"bbox_mm": [0, 0, 5, 5]}},
                {"id": "W-AGENT", "check": "power_trace_ampacity_ipc2152", "approved_by": "agent", "match": {"entity_ids": ["s_9"]}},
                {"id": "W-STALE", "check": "sw_bst_via_check", "approved_by": "user", "match": {"coord_mm": [99.0, 99.0]}},
            ]
        })
        findings = [
            {"check": "via_pad_clearance", "severity": "ERROR", "net": "N1", "coords_mm": [[50, 50]], "details": {"kind": "drill_in_pad", "via_id": "v_1"}},
            {"check": "closed_loop", "severity": "ERROR", "net": "N2", "coords_mm": [[10.3, 20.0]], "details": {}},
            {"check": "antenna_trace_intrusion", "severity": "ERROR", "net": "RF", "coords_mm": [2.0, 3.0], "details": {}},
            {"check": "power_trace_ampacity_ipc2152", "severity": "ERROR", "net": "5V", "coords_mm": [[1.0, 1.0]], "details": {"seg_id": "s_9"}},
        ]
        res = _audit_triage.apply_waivers(findings, waivers)
        self.assertEqual(len(res["waived_findings"]), 3)
        self.assertEqual(len(res["active_findings"]), 1)
        self.assertEqual(res["active_findings"][0]["check"], "power_trace_ampacity_ipc2152")
        self.assertEqual(res["stale_waivers"], ["W-STALE"])
        self.assertEqual(res["rejected_waivers"], ["W-AGENT"])

    def test_net_group_normalization_and_clustering(self) -> None:
        self.assertEqual(_audit_triage.normalize_net_group("USB3_TX_P"), "USB3_TX")
        self.assertEqual(_audit_triage.normalize_net_group("USB3_TX_N"), "USB3_TX")
        self.assertEqual(_audit_triage.normalize_net_group("CAN+"), "CAN")
        self.assertEqual(_audit_triage.normalize_net_group("CAN-"), "CAN")

        report = {
            "findings": [
                {"check": "diff_pair_skew", "severity": "WARN", "net": "USB3_TX_P", "message": "p leg", "coords_mm": [[10.0, 10.0]], "details": {}},
                {"check": "diff_pair_via_asymmetry", "severity": "WARN", "net": "USB3_TX_N", "message": "n leg", "coords_mm": [[11.5, 10.0]], "details": {}},
                {"check": "diff_pair_skew", "severity": "WARN", "net": "USB3_TX_P", "message": "far leg", "coords_mm": [[30.0, 30.0]], "details": {}},
                {"check": "via_antipad_grazing", "severity": "WARN", "net": "SIG1", "message": "p2 graze", "coords_mm": [[5.0, 5.0]], "details": {}},
            ]
        }
        wl = _audit_triage.build_worklist(report, script_name="pcb_geom_check", tiers=("p1",), cluster_radius_mm=2.0)
        self.assertEqual(wl["active_by_tier"], {"p0": 0, "p1": 3, "p2": 1})
        self.assertEqual(wl["active_in_tier"], 3)
        self.assertEqual(wl["total_cards"], 2)
        self.assertEqual(wl["cards"][0]["card_id"], "P1-01")
        self.assertEqual(wl["cards"][0]["count"], 2)
        self.assertEqual(wl["cards"][0]["net_group"], "USB3_TX")
        self.assertEqual(len(wl["cards"][0]["fp"]), 6)

        txt = _audit_triage.render_worklist_text(wl)
        self.assertIn("Active by tier: P0=0 | P1=3 | P2=1", txt)
        self.assertIn("Exit gate (--tier p1): FAIL (3 active in tier)", txt)
        parsed = json.loads(_audit_triage.render_worklist_json(wl))
        self.assertEqual(parsed["total_cards"], 2)


class AuditTriageCliIntegrationTests(unittest.TestCase):
    def test_geom_backward_compat_and_tier_gate(self) -> None:
        # Single non-45 bend on GPIO (bad_angle -> WARN -> P2, exit 0 without --fail-on-warn)
        board = {
            "units": "mm",
            "tracks": [
                {"id": "g1", "net": "GPIO_1", "layer": "Top", "sx": 0, "sy": 0, "ex": 5, "ey": 0, "w": 0.2},
                {"id": "g2", "net": "GPIO_1", "layer": "Top", "sx": 5, "sy": 0, "ex": 5, "ey": 5, "w": 0.2},
            ],
        }
        with tempfile.TemporaryDirectory() as td:
            in_path = Path(td) / "board.json"
            in_path.write_text(json.dumps(board), encoding="utf-8")

            p_legacy = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), str(in_path), "--only", "bad_angle"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_legacy.returncode, 0)
            self.assertNotIn("Active by tier:", p_legacy.stdout)

            p_p0 = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), str(in_path), "--only", "bad_angle", "--tier", "p0", "--worklist"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_p0.returncode, 0)
            self.assertIn("Active by tier: P0=0 | P1=0 | P2=1", p_p0.stdout)
            self.assertIn("Exit gate (--tier p0): PASS (0 active in tier)", p_p0.stdout)

            p_p2 = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_geom_check.py"), str(in_path), "--only", "bad_angle", "--tier", "p2", "--worklist", "--worklist-format", "json"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_p2.returncode, 1)
            wl = json.loads(p_p2.stdout)
            self.assertEqual(wl["active_in_tier"], 1)
            self.assertEqual(wl["cards"][0]["card_id"], "P2-01")

    def test_antenna_waiver_and_agent_lock_cli(self) -> None:
        board = {
            "units": "mm",
            "board_outline": [[0, 0], [50, 0], [50, 40], [0, 40]],
            "antenna_zones": [
                {"id": "ANT1", "polygon": [[18, 34], [32, 34], [32, 40], [18, 40]], "layers": "ALL"}
            ],
            "vias": [{"x": 25.0, "y": 37.0, "od": 0.4, "net": "SIG"}],
        }
        with tempfile.TemporaryDirectory() as td:
            in_path = Path(td) / "ant.json"
            in_path.write_text(json.dumps(board), encoding="utf-8")

            w_agent = Path(td) / "waivers_agent.json"
            w_agent.write_text(json.dumps({
                "waivers": [
                    {"id": "WA", "check": "antenna_via_pad_intrusion", "approved_by": "agent", "match": {"coord_mm": [25.0, 37.0]}}
                ]
            }), encoding="utf-8")
            p_agent = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_antenna_check.py"), str(in_path), "--only", "antenna_via_pad_intrusion", "--tier", "p0", "--waivers", str(w_agent), "--worklist"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_agent.returncode, 1)
            self.assertIn("Rejected waivers", p_agent.stdout)

            w_user = Path(td) / "waivers_user.json"
            w_user.write_text(json.dumps({
                "waivers": [
                    {"id": "WU", "check": "antenna_via_pad_intrusion", "approved_by": "user", "match": {"coord_mm": [25.0, 37.0], "radius_mm": 0.5}}
                ]
            }), encoding="utf-8")
            p_user = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "pcb_antenna_check.py"), str(in_path), "--only", "antenna_via_pad_intrusion", "--tier", "p0", "--waivers", str(w_user), "--worklist"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_user.returncode, 0)
            self.assertIn("waived=1", p_user.stdout)
            self.assertIn("Exit gate (--tier p0): PASS (0 active in tier)", p_user.stdout)

    def test_si_sch_silk_worklist_flags_accepted(self) -> None:
        empty_board = {"units": "mm"}
        with tempfile.TemporaryDirectory() as td:
            in_path = Path(td) / "empty.json"
            in_path.write_text(json.dumps(empty_board), encoding="utf-8")
            for script in ("pcb_si_check.py", "pcb_sch_check.py", "pcb_silkscreen_check.py"):
                proc = subprocess.run(
                    [sys.executable, str(SCRIPTS_DIR / script), str(in_path), "--tier", "p0", "--worklist", "--worklist-format", "json"],
                    capture_output=True, text=True, check=False,
                )
                self.assertEqual(proc.returncode, 0, f"{script} failed: {proc.stderr}")
                wl = json.loads(proc.stdout)
                self.assertTrue(wl["passed"])
                self.assertEqual(wl["selected_tiers"], ["p0"])


if __name__ == "__main__":
    unittest.main()
