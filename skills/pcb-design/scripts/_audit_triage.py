#!/usr/bin/env python3
"""Zero-dependency audit triage, fingerprinted waiver, and worklist clustering engine.

Provides:
- classify_tier(finding_dict, script_name) -> "p0" | "p1" | "p2"
- load_waivers(path) / validate_waivers(data) / apply_waivers(findings, waivers)
- normalize_net_group(net)
- build_worklist(...) / render_worklist_text(...) / render_worklist_json(...)
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any, Sequence

TIERS: tuple[str, ...] = ("p0", "p1", "p2")
TIER_RANK: dict[str, int] = {"p0": 0, "p1": 1, "p2": 2}
DEFAULT_WAIVER_RADIUS_MM: float = 0.5
DEFAULT_CLUSTER_RADIUS_MM: float = 2.0

_WILDCARD_CHARS = ("*", "?", "[", "]")

_STATIC_TIER_MAP: dict[str, str] = {
    # --- pcb_geom_check: P0 ---
    "power_trace_ampacity_ipc2152": "p0",
    "power_neckdown": "p0",
    "self_crossing": "p0",
    "power_via_ampacity_count": "p0",
    "trace_to_trace_pad_clearance": "p0",
    "drill_to_copper_and_hole_to_hole": "p0",
    "closed_loop": "p0",
    "sw_bst_via_check": "p0",
    "crystal_layout_check": "p0",
    "gnd_stitching_via_distance": "p0",
    "component_body_collision": "p0",
    "foreign_pad_in_body": "p0",
    "board_outline_overhang": "p0",
    "trace_to_board_edge_and_slot_clearance": "p0",
    "agnd_pgnd_single_point_tie": "p0",
    "solder_mask_bridge_web": "p0",
    # --- pcb_geom_check: P1 ---
    "highspeed_90deg_bend": "p1",
    "diff_pair_via_asymmetry": "p1",
    "diff_pair_skew": "p1",
    "diff_pair_length_limit": "p1",
    "high_speed_short_via_bridge": "p1",
    "diff_pair_via_inline_orientation": "p1",
    "meander_in_via_crossing_zone": "p1",
    "power_plane_via_transition": "p1",
    "single_layer_via_stub": "p1",
    "signal_via_count_limit": "p1",
    "connector_mating_access": "p1",
    "th_opposite_side_clearance": "p1",
    "tall_component_rework_clearance": "p1",
    "qfn_stencil_window_pane": "p1",
    "qfn_thermal_via_pitch_and_tenting": "p1",
    "thermal_via_array_density": "p1",
    "pad_entry_thermal_symmetry": "p1",
    "same_net_overlap": "p1",
    "cross_layer_same_net_overlap": "p2",
    # --- pcb_geom_check: P2 ---
    "micro_jog_kink": "p2",
    "micro_segment_staircase": "p2",
    "staircase_routing": "p2",
    "diff_pair_uncoupled": "p2",
    "narrow_serpentine": "p2",
    "close_redundant_via": "p2",
    "same_net_trace_in_pour": "p2",
    # --- pcb_si_check: P0 ---
    "reference_plane_split_crossing": "p0",
    "ref_plane_transition_return": "p0",
    "isolation_barrier_and_hv_clearance": "p0",
    "ddr4_reference_plane_net_check": "p0",
    # --- pcb_si_check: P1 ---
    "antipad_slot_crossing": "p1",
    "inter_net_crosstalk_spacing": "p1",
    "diff_pair_coupling_loose": "p1",
    "inter_layer_broadside_crosstalk": "p1",
    "via_stub_length": "p1",
    "diff_pair_local_skew": "p1",
    "diff_pair_breakout_and_meander_5w": "p1",
    "diff_pair_inter_pair_skew": "p1",
    "ac_coupling_cap_pad_void_and_placement": "p1",
    "diff_pair_via_antipad_and_nfp": "p1",
    "dcdc_inductor_copper_keepout": "p1",
    "dcdc_hot_loop_l2_gnd_and_cin_vias": "p1",
    "esd_tvs_path_via_and_stub": "p1",
    "kelvin_sense_noise_crossing": "p1",
    "stackup_validation": "p1",
    # --- pcb_si_check: P2 ---
    "via_antipad_grazing": "p2",
    "fiber_weave_skew_risk": "p2",
    "plane_edge_clearance": "p2",
    # --- pcb_sch_check: P0 ---
    "sch_erc_floating_and_single_pin": "p0",
    "sch_power_rail_conflict_and_net_typo": "p0",
    "usb_cc_and_esd_order": "p0",
    # --- pcb_sch_check: P1 ---
    "sch_pullup_i2c_reset_straps": "p1",
    "decoupling_proximity": "p1",
    "dcdc_local_loop": "p1",
    "crystal_load_caps": "p1",
    "rf_matching_network": "p1",
    "sch_chassis_shield_bond": "p1",
    "sch_hs_ac_coupling_and_series_term": "p1",
    # --- pcb_silkscreen_check: P1 / P2 ---
    "silk_to_pad": "p1",
    "silk_to_hole": "p1",
    "silk_to_edge": "p2",
    "silk_dfm": "p2",
    "silk_overlap": "p2",
    "silkscreen_owner_distance": "p2",
    "silkscreen_owner_ambiguity": "p2",
    "silkscreen_orientation_consistency": "p2",
    "silk_outline_intrusion": "p2",
    "silk_under_component_body": "p2",
    # --- pcb_antenna_check: P0 / P1 ---
    "antenna_copper_pour_intrusion": "p0",
    "antenna_trace_intrusion": "p0",
    "antenna_via_pad_intrusion": "p0",
    "antenna_component_intrusion": "p0",
    "rf_feed_via_and_trace_check": "p0",
    "antenna_edge_placement": "p1",
    "antenna_cutout_vs_keepout": "p1",
    "antenna_orientation_check": "p1",
    "rf_matching_stub_and_ipex_void": "p1",
}

_FIX_HINTS: dict[str, str] = {
    "trace_width_uniformity": "Unify trace width to nominal class rule (widen bottlenecked power/explicit min-width runs).",
    "power_trace_ampacity_ipc2152": "Widen power trace or add parallel copper layer/pour to meet IPC-2152 current/temp rise.",
    "power_via_ampacity_count": "Add parallel power/GND vias to meet current-carrying capacity.",
    "via_pad_clearance": "Move via out of pad/drill intrusion zone or add POFV/blind-via process if intentional.",
    "via_dfm_limits": "Increase via pad/drill diameter or annular ring to meet fab DFM limits.",
    "drill_to_copper_and_hole_to_hole": "Increase drill-to-copper or hole-to-hole spacing to fab minimum.",
    "trace_to_trace_pad_clearance": "Reroute or narrow neckdown locally to restore copper-to-copper clearance.",
    "solder_mask_bridge_web": "Adjust pad/mask expansion or pitch so solder mask web meets fab minimum.",
    "bga_vip_without_pofv_and_microvia": "Use dogbone fanout or specify plugged/capped via-in-pad (POFV) for BGA pads.",
    "closed_loop": "Break redundant copper loop to prevent unintended return/antenna loops.",
    "dangling_trace_stub": "Trim open dangling trace stub back to the pad/via junction.",
    "sw_bst_via_check": "Keep SW/BST nodes short on a single outer layer with minimal copper area and no extra vias.",
    "crystal_layout_check": "Keep crystal traces short, matched, single-layer, and away from noisy nets/vias.",
    "gnd_stitching_via_distance": "Place a GND stitching via close to the signal layer-transition via.",
    "agnd_pgnd_single_point_tie": "Connect AGND and PGND at a single controlled star/net-tie point only.",
    "component_body_collision": "Separate overlapping component courtyards/bodies.",
    "foreign_pad_in_body": "Relocate component so no foreign pads sit under its body.",
    "board_outline_overhang": "Pull component/copper inside the board outline.",
    "trace_to_board_edge_and_slot_clearance": "Pull copper back from board edge or milled slot.",
    "mounting_hole_screw_head_clearance": "Clear pads/traces outside the screw head/washer keepout zone.",
    "reference_plane_split_crossing": "Reroute signal away from reference plane split or bridge with stitching cap/continuous plane.",
    "ref_plane_transition_return": "Add GND return stitching via adjacent to the layer-transition via.",
    "isolation_barrier_and_hv_clearance": "Restore creepage/clearance moat across isolation barrier.",
    "ddr4_reference_plane_net_check": "Assign DDR4 signals to a continuous matched GND/VDDQ reference plane.",
    "antipad_slot_crossing": "Reroute high-speed trace around antipad void/slot cluster.",
    "inter_net_crosstalk_spacing": "Increase edge-to-edge spacing (>=3W/5W) between parallel aggressor and victim nets.",
    "diff_pair_skew": "Add length-tuning meander on the shorter leg to match P/N skew.",
    "diff_pair_via_asymmetry": "Match via count, layer transitions, and spacing on both P and N legs.",
    "diff_pair_length_limit": "Shorten route or add repeater/redriver to meet max diff-pair length.",
    "bad_angle": "Replace acute/oblique bends with clean 45-degree miters.",
    "micro_segment_staircase": "Merge jagged micro-segments into a clean straight/45-degree trace.",
    "staircase_routing": "Replace stair-step segments with diagonal 45-degree routing.",
    "diff_pair_uncoupled": "Route P/N legs tightly coupled with consistent target spacing.",
    "via_antipad_grazing": "Shift trace or via slightly to clear antipad edge.",
    "fiber_weave_skew_risk": "Apply zig-zag routing or panel rotation for long ultra-high-speed pairs.",
    "sch_erc_floating_and_single_pin": "Connect floating pin or explicitly mark NC if intentionally unused.",
    "sch_power_rail_conflict_and_net_typo": "Fix net naming typo or resolve conflicting power rail connections.",
    "usb_cc_and_esd_order": "Add 5.1k Rd on CC1/CC2 (UFP) and place ESD/TVS between connector and IC.",
    "decoupling_proximity": "Place decoupling cap adjacent to the IC power pin with short return to GND.",
    "silk_to_pad": "Move silkscreen text/lines clear of exposed pads and solder mask openings.",
    "silk_to_hole": "Move silkscreen clear of mounting holes, NPTHs, and untented vias.",
    "antenna_copper_pour_intrusion": "Remove copper pour from the antenna keepout zone on affected layers.",
    "antenna_trace_intrusion": "Reroute traces outside the antenna keepout zone.",
    "antenna_via_pad_intrusion": "Move vias/pads outside the antenna keepout zone.",
    "antenna_component_intrusion": "Relocate component outside the antenna keepout/aggressor moat.",
    "rf_feed_via_and_trace_check": "Keep RF feed single-layer, uniform width, with flanking GND stitching vias.",
}

_DIFF_SUFFIX_RE = re.compile(r"(?:[_\-](?:[PNM]|[+-])|[+-])$", re.IGNORECASE)


def parse_tiers_arg(raw: str | None) -> tuple[str, ...]:
    """Parse comma-separated --tier string (e.g. 'p0' or 'p0,p1') into canonical tuple."""
    if not raw or not raw.strip():
        return ()
    out: list[str] = []
    for tok in raw.split(","):
        t = tok.strip().lower()
        if not t:
            continue
        if t not in TIERS:
            raise ValueError(f"Invalid --tier value '{tok.strip()}' (expected p0, p1, or p2)")
        if t not in out:
            out.append(t)
    return tuple(sorted(out, key=lambda x: TIER_RANK[x]))


def classify_tier(finding_dict: dict[str, Any], script_name: str = "") -> str:
    """Classify a single finding dict into 'p0', 'p1', or 'p2'."""
    _ = script_name  # reserved for future script-scoped disambiguation
    check = str(finding_dict.get("check") or "").strip()
    severity = str(finding_dict.get("severity") or "").strip().upper()
    details = finding_dict.get("details") if isinstance(finding_dict.get("details"), dict) else {}
    kind = str(details.get("kind") or "").strip().lower()

    if check == "trace_width_uniformity":
        net_class = str(details.get("net_class") or "").strip().lower()
        has_explicit_min = (
            details.get("explicit_min_width_mm") is not None
            or str(details.get("rule") or "").strip().lower() == "explicit_min_width_mm"
            or "explicit_min_width" in kind
        )
        if net_class == "power" or has_explicit_min:
            return "p0"
        if net_class == "high_speed":
            return "p1"
        return "p2"

    if check == "via_pad_clearance":
        if kind in ("drill_in_pad", "drill_intrusion_foreign_pad", "via_short_foreign_pad"):
            return "p0"
        return "p1"

    if check in ("dangling_trace_stub", "mounting_hole_screw_head_clearance", "via_dfm_limits"):
        if severity == "ERROR":
            return "p0"
        return "p1" if severity == "WARN" else "p2"

    if check == "bad_angle":
        if kind == "asymmetric_diff_oblique_bend":
            return "p1"
        return "p2"

    if check == "bga_vip_without_pofv_and_microvia":
        if kind == "bga_vip_without_pofv":
            return "p0"
        return "p1"

    mapped = _STATIC_TIER_MAP.get(check)
    if mapped is not None:
        return mapped

    if severity == "ERROR":
        return "p1"
    return "p2"


def _has_wildcard(value: str) -> bool:
    return any(ch in value for ch in _WILDCARD_CHARS)


def validate_waivers(raw: Any) -> list[dict[str, Any]]:
    """Validate audit_waivers.json payload and return normalized waiver list.

    Raises ValueError on schema violations (wildcard checks, missing match anchor, bad coords).
    """
    if isinstance(raw, dict):
        items = raw.get("waivers")
        if not isinstance(items, list):
            raise ValueError("audit_waivers.json must contain a 'waivers' list")
    elif isinstance(raw, list):
        items = raw
    else:
        raise ValueError("audit_waivers.json must be a JSON object with 'waivers' list or a list")

    validated: list[dict[str, Any]] = []
    for idx, entry in enumerate(items):
        if not isinstance(entry, dict):
            raise ValueError(f"Waiver entry #{idx} must be a JSON object")
        wid = str(entry.get("id") or f"W-{idx + 1:03d}").strip()
        check = str(entry.get("check") or "").strip()
        if not check:
            raise ValueError(f"Waiver '{wid}' is missing required 'check' field")
        if check == "*" or _has_wildcard(check):
            raise ValueError(f"Waiver '{wid}' uses forbidden wildcard check '{check}'")

        match = entry.get("match")
        if not isinstance(match, dict):
            raise ValueError(f"Waiver '{wid}' is missing required 'match' object")

        entity_ids = match.get("entity_ids")
        coord_mm = match.get("coord_mm")
        bbox_mm = match.get("bbox_mm")

        has_entities = False
        norm_entities: list[str] = []
        if entity_ids is not None:
            if not isinstance(entity_ids, list):
                raise ValueError(f"Waiver '{wid}' match.entity_ids must be a list")
            norm_entities = [str(e).strip() for e in entity_ids if str(e).strip()]
            has_entities = bool(norm_entities)

        has_coord = False
        norm_coord: tuple[float, float] | None = None
        radius_mm = DEFAULT_WAIVER_RADIUS_MM
        if coord_mm is not None:
            if (
                not isinstance(coord_mm, (list, tuple))
                or len(coord_mm) != 2
                or not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in coord_mm)
            ):
                raise ValueError(f"Waiver '{wid}' match.coord_mm must be [x, y] numbers")
            norm_coord = (float(coord_mm[0]), float(coord_mm[1]))
            has_coord = True
            raw_r = match.get("radius_mm")
            if raw_r is not None:
                if not isinstance(raw_r, (int, float)) or isinstance(raw_r, bool) or float(raw_r) <= 0:
                    raise ValueError(f"Waiver '{wid}' match.radius_mm must be a positive number")
                radius_mm = float(raw_r)

        has_bbox = False
        norm_bbox: tuple[float, float, float, float] | None = None
        if bbox_mm is not None:
            if (
                not isinstance(bbox_mm, (list, tuple))
                or len(bbox_mm) != 4
                or not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in bbox_mm)
            ):
                raise ValueError(f"Waiver '{wid}' match.bbox_mm must be [x0, y0, x1, y1] numbers")
            x0, y0, x1, y1 = (float(v) for v in bbox_mm)
            norm_bbox = (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
            has_bbox = True

        if not (has_entities or has_coord or has_bbox):
            raise ValueError(
                f"Waiver '{wid}' match must specify at least one of entity_ids, coord_mm, or bbox_mm"
            )

        approved_by = str(entry.get("approved_by") or "").strip()
        validated.append(
            {
                "id": wid,
                "check": check,
                "approved_by": approved_by,
                "reason": str(entry.get("reason") or "").strip(),
                "match": {
                    "entity_ids": norm_entities,
                    "coord_mm": list(norm_coord) if norm_coord is not None else None,
                    "radius_mm": radius_mm,
                    "bbox_mm": list(norm_bbox) if norm_bbox is not None else None,
                },
            }
        )
    return validated


def load_waivers(path: str | Path) -> list[dict[str, Any]]:
    p = Path(path)
    raw = json.loads(p.read_text(encoding="utf-8"))
    return validate_waivers(raw)


def _extract_coords(finding: dict[str, Any]) -> list[tuple[float, float]]:
    """Extract normalized [(x, y), ...] coordinates from a finding dict."""
    raw = finding.get("coords_mm")
    pts: list[tuple[float, float]] = []
    if isinstance(raw, (list, tuple)) and raw:
        if (
            len(raw) == 2
            and isinstance(raw[0], (int, float))
            and not isinstance(raw[0], bool)
            and isinstance(raw[1], (int, float))
            and not isinstance(raw[1], bool)
        ):
            pts.append((float(raw[0]), float(raw[1])))
        else:
            for item in raw:
                if (
                    isinstance(item, (list, tuple))
                    and len(item) >= 2
                    and isinstance(item[0], (int, float))
                    and not isinstance(item[0], bool)
                    and isinstance(item[1], (int, float))
                    and not isinstance(item[1], bool)
                ):
                    pts.append((float(item[0]), float(item[1])))
    return pts


def _extract_entity_ids(finding: dict[str, Any]) -> set[str]:
    ids: set[str] = set()
    details = finding.get("details") if isinstance(finding.get("details"), dict) else {}
    for container in (finding, details):
        for key in ("entity_id", "element", "zone_id", "seg_id", "via_id", "pad_id", "id", "comp", "ref"):
            val = container.get(key)
            if isinstance(val, str) and val.strip():
                ids.add(val.strip())
        for list_key in ("entity_ids", "via_ids", "seg_ids", "pad_ids", "components", "refs"):
            val = container.get(list_key)
            if isinstance(val, list):
                for item in val:
                    s = str(item).strip()
                    if s:
                        ids.add(s)
    return ids


def _waiver_matches_finding(waiver: dict[str, Any], finding: dict[str, Any]) -> bool:
    if str(finding.get("check") or "").strip() != waiver["check"]:
        return False
    m = waiver["match"]
    ent_list: list[str] = m.get("entity_ids") or []
    if ent_list:
        f_ids = _extract_entity_ids(finding)
        if f_ids and any(e in f_ids for e in ent_list):
            return True

    coord = m.get("coord_mm")
    bbox = m.get("bbox_mm")
    pts = _extract_coords(finding) if (coord is not None or bbox is not None) else []

    if coord is not None and pts:
        cx, cy = float(coord[0]), float(coord[1])
        r = float(m.get("radius_mm") or DEFAULT_WAIVER_RADIUS_MM)
        for px, py in pts:
            if math.hypot(px - cx, py - cy) <= r:
                return True

    if bbox is not None and pts:
        x0, y0, x1, y1 = (float(v) for v in bbox)
        for px, py in pts:
            if x0 <= px <= x1 and y0 <= py <= y1:
                return True

    return False


def apply_waivers(
    findings: Sequence[dict[str, Any]],
    waivers: Sequence[dict[str, Any]] | None,
) -> dict[str, Any]:
    """Apply validated waivers to findings with approval lock (approved_by == 'user')."""
    if not waivers:
        return {
            "active_findings": list(findings),
            "waived_findings": [],
            "stale_waivers": [],
            "rejected_waivers": [],
        }

    approved: list[dict[str, Any]] = []
    rejected: list[str] = []
    for w in waivers:
        if w.get("approved_by") == "user":
            approved.append(w)
        else:
            rejected.append(str(w.get("id") or "unknown"))

    hit_counts: Counter[str] = Counter()
    active_findings: list[dict[str, Any]] = []
    waived_findings: list[dict[str, Any]] = []

    for f in findings:
        matched_id: str | None = None
        for w in approved:
            if _waiver_matches_finding(w, f):
                matched_id = str(w["id"])
                hit_counts[matched_id] += 1
                break
        if matched_id is not None:
            copied = dict(f)
            copied["_waived_by"] = matched_id
            waived_findings.append(copied)
        else:
            active_findings.append(f)

    stale = [str(w["id"]) for w in approved if hit_counts.get(str(w["id"]), 0) == 0]
    return {
        "active_findings": active_findings,
        "waived_findings": waived_findings,
        "stale_waivers": stale,
        "rejected_waivers": rejected,
    }


def normalize_net_group(net: str | None) -> str:
    """Normalize a net name (or comma-separated nets) so diff-pair legs share one group."""
    raw = str(net or "").strip()
    if not raw:
        return "(none)"
    tokens = [t.strip() for t in raw.split(",") if t.strip()]
    if not tokens:
        return "(none)"
    normed: list[str] = []
    for tok in tokens:
        base = _DIFF_SUFFIX_RE.sub("", tok).strip()
        normed.append(base or tok)
    uniq = sorted(set(normed))
    return uniq[0] if len(uniq) == 1 else ",".join(uniq)


def _min_pt_dist(pts_a: Sequence[tuple[float, float]], pts_b: Sequence[tuple[float, float]]) -> float:
    best = float("inf")
    for ax, ay in pts_a:
        for bx, by in pts_b:
            d = math.hypot(ax - bx, ay - by)
            if d < best:
                best = d
    return best


def _cluster_indices(
    coords_list: list[list[tuple[float, float]]],
    radius_mm: float,
) -> list[list[int]]:
    n = len(coords_list)
    if n == 0:
        return []
    parent = list(range(n))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    for i in range(n):
        if not coords_list[i]:
            continue
        for j in range(i + 1, n):
            if not coords_list[j]:
                continue
            if _min_pt_dist(coords_list[i], coords_list[j]) <= radius_mm:
                union(i, j)

    groups: dict[int, list[int]] = defaultdict(list)
    for i in range(n):
        groups[find(i)].append(i)
    return list(groups.values())


def _card_fingerprint(
    tier: str,
    net_group: str,
    checks: Sequence[str],
    center_mm: list[float] | None,
    entity_ids: Sequence[str],
) -> str:
    payload_obj = {
        "tier": tier,
        "net_group": net_group,
        "checks": sorted(set(checks)),
        "center_mm": [round(center_mm[0], 1), round(center_mm[1], 1)] if center_mm else None,
        "entity_ids": sorted(set(entity_ids)),
    }
    raw = json.dumps(payload_obj, sort_keys=True, ensure_ascii=False).encode("utf-8")
    return hashlib.sha1(raw).hexdigest()[:6]


def build_worklist(
    report: dict[str, Any],
    *,
    script_name: str = "",
    tiers: Sequence[str] | None = None,
    waivers: Sequence[dict[str, Any]] | None = None,
    cluster_radius_mm: float = DEFAULT_CLUSTER_RADIUS_MM,
    limit: int = 15,
) -> dict[str, Any]:
    """Cluster active findings into deterministic task cards filtered by tier & waivers."""
    all_findings = list(report.get("findings") or [])
    waiver_res = apply_waivers(all_findings, waivers)
    active_findings: list[dict[str, Any]] = waiver_res["active_findings"]

    active_by_tier: dict[str, int] = {"p0": 0, "p1": 0, "p2": 0}
    tiered_active: list[tuple[str, dict[str, Any]]] = []
    for f in active_findings:
        t = classify_tier(f, script_name)
        active_by_tier[t] += 1
        tiered_active.append((t, f))

    selected_tiers = tuple(sorted(set(tiers), key=lambda x: TIER_RANK[x])) if tiers else TIERS
    selected_set = set(selected_tiers)
    filtered_active = [(t, f) for t, f in tiered_active if t in selected_set]

    buckets: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
    for t, f in filtered_active:
        details = f.get("details") if isinstance(f.get("details"), dict) else {}
        net_val = str(f.get("net") or details.get("net") or f.get("zone_id") or "")
        ng = normalize_net_group(net_val)
        buckets[(t, ng)].append(f)

    raw_cards: list[dict[str, Any]] = []
    for (tier, net_group), items in buckets.items():
        coords_list = [_extract_coords(f) for f in items]
        clusters = _cluster_indices(coords_list, cluster_radius_mm)
        for comp_idxs in clusters:
            comp_items = [items[i] for i in comp_idxs]
            all_pts = [pt for i in comp_idxs for pt in coords_list[i]]
            if all_pts:
                xs = [p[0] for p in all_pts]
                ys = [p[1] for p in all_pts]
                center_mm: list[float] | None = [
                    round(sum(xs) / len(xs), 3),
                    round(sum(ys) / len(ys), 3),
                ]
                bbox_mm: list[float] | None = [
                    round(min(xs), 3),
                    round(min(ys), 3),
                    round(max(xs), 3),
                    round(max(ys), 3),
                ]
            else:
                center_mm = None
                bbox_mm = None

            entity_ids = sorted({eid for f in comp_items for eid in _extract_entity_ids(f)})
            checks = sorted({str(f.get("check") or "unknown") for f in comp_items})
            sev_counts = Counter(str(f.get("severity") or "").upper() for f in comp_items)
            primary_check = checks[0]
            first_msg = str(comp_items[0].get("message") or "").strip()
            if len(comp_items) == 1:
                summary = first_msg[:180]
            else:
                summary = f"{len(comp_items)} findings across {', '.join(checks)} (e.g. {first_msg[:120]})"

            fp = _card_fingerprint(tier, net_group, checks, center_mm, entity_ids)
            raw_cards.append(
                {
                    "tier": tier,
                    "fp": fp,
                    "net_group": net_group,
                    "count": len(comp_items),
                    "checks": checks,
                    "severities": dict(sev_counts),
                    "center_mm": center_mm,
                    "bbox_mm": bbox_mm,
                    "entity_ids": entity_ids,
                    "summary": summary,
                    "fix_hint": _FIX_HINTS.get(primary_check, "Inspect findings and adjust layout/routing to clear rule violation."),
                }
            )

    raw_cards.sort(
        key=lambda c: (
            TIER_RANK[c["tier"]],
            -c["count"],
            c["net_group"],
            c["checks"][0],
            c["center_mm"][0] if c["center_mm"] else 0.0,
            c["center_mm"][1] if c["center_mm"] else 0.0,
            c["fp"],
        )
    )

    tier_seq: Counter[str] = Counter()
    all_cards: list[dict[str, Any]] = []
    for c in raw_cards:
        t = c["tier"]
        tier_seq[t] += 1
        card_id = f"{t.upper()}-{tier_seq[t]:02d}"
        all_cards.append({"card_id": card_id, **c})

    shown_cards = all_cards if limit <= 0 else all_cards[:limit]
    return {
        "script": script_name,
        "selected_tiers": list(selected_tiers),
        "cluster_radius_mm": cluster_radius_mm,
        "active_by_tier": active_by_tier,
        "active_in_tier": len(filtered_active),
        "waived_count": len(waiver_res["waived_findings"]),
        "stale_waivers": waiver_res["stale_waivers"],
        "rejected_waivers": waiver_res["rejected_waivers"],
        "total_cards": len(all_cards),
        "shown_cards": len(shown_cards),
        "cards": shown_cards,
        "passed": len(filtered_active) == 0,
    }


def format_tier_summary_line(worklist: dict[str, Any]) -> str:
    abt = worklist.get("active_by_tier") or {}
    parts = [
        f"Active by tier: P0={abt.get('p0', 0)} | P1={abt.get('p1', 0)} | P2={abt.get('p2', 0)}"
    ]
    extras: list[str] = []
    if worklist.get("waived_count", 0):
        extras.append(f"waived={worklist['waived_count']}")
    stale = worklist.get("stale_waivers") or []
    if stale:
        extras.append(f"stale_waivers={len(stale)}")
    rejected = worklist.get("rejected_waivers") or []
    if rejected:
        extras.append(f"rejected_waivers={len(rejected)}")
    if extras:
        parts.append(f"({', '.join(extras)})")
    return " ".join(parts)


def render_worklist_text(worklist: dict[str, Any], *, out_json_path: str | None = None) -> str:
    selected = ",".join(t.upper() for t in (worklist.get("selected_tiers") or TIERS))
    status = "PASS" if worklist.get("passed") else "FAIL"
    script_label = worklist.get("script") or "audit"
    lines: list[str] = [
        f"PCB Audit Worklist ({script_label}, tier={selected}): {status}",
        format_tier_summary_line(worklist),
    ]
    if worklist.get("stale_waivers"):
        lines.append(f"Stale waivers (0 matches): {', '.join(worklist['stale_waivers'])}")
    if worklist.get("rejected_waivers"):
        lines.append(
            f"Rejected waivers (approved_by != 'user'): {', '.join(worklist['rejected_waivers'])}"
        )
    if out_json_path:
        lines.append(f"Full untruncated JSON written to: {out_json_path}")

    cards = worklist.get("cards") or []
    if cards:
        lines.append("")
        lines.append(f"Cards ({worklist['shown_cards']}/{worklist['total_cards']} shown, radius={worklist['cluster_radius_mm']} mm):")
        for c in cards:
            loc = f" @ ({c['center_mm'][0]:.2f}, {c['center_mm'][1]:.2f})" if c.get("center_mm") else ""
            checks_str = ",".join(c["checks"])
            lines.append(
                f"  [{c['card_id']}] fp={c['fp']} net={c['net_group']}{loc} n={c['count']} checks={checks_str}"
            )
            lines.append(f"    summary: {c['summary']}")
            lines.append(f"    fix: {c['fix_hint']}")
        if worklist["total_cards"] > worklist["shown_cards"]:
            rem = worklist["total_cards"] - worklist["shown_cards"]
            lines.append(f"  ... ({rem} more card(s); pass --worklist-limit 0 or --worklist-format json)")

    lines.append("")
    lines.append(
        f"Exit gate (--tier {selected.lower()}): {status} ({worklist['active_in_tier']} active in tier)"
    )
    return "\n".join(lines)


def render_worklist_json(worklist: dict[str, Any]) -> str:
    return json.dumps(worklist, ensure_ascii=False, indent=2)
