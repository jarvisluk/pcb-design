"""Phase 2: Paired Mirror-Via Symmetry Audit & Return GND Stitching Pass.

Pure Python 3 (standard library only). Units: millimeters (mm).
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .pass_diff_coupled import (
    DeltaPatch,
    Point,
    dist,
    point_to_segment_dist,
)


def _point_clearance(
    pt: Point,
    via_diameter: float,
    ignore_nets: set,
    tracks: Sequence[Dict[str, Any]],
    pads: Sequence[Dict[str, Any]],
    vias: Sequence[Dict[str, Any]],
    extra_vias: Sequence[Dict[str, Any]] = (),
) -> float:
    """Minimum edge-to-edge clearance from a through-via at `pt` to other-net features."""
    r = via_diameter * 0.5
    min_clr = float("inf")

    for tr in tracks:
        if tr.get("net") in ignore_nets:
            continue
        ta = (float(tr["x1"]), float(tr["y1"]))
        tb = (float(tr["x2"]), float(tr["y2"]))
        tw = float(tr.get("width", 0.15)) * 0.5
        d = point_to_segment_dist(pt, ta, tb) - r - tw
        if d < min_clr:
            min_clr = d

    for via in list(vias) + list(extra_vias):
        if via.get("net") in ignore_nets:
            continue
        vp = (float(via["x"]), float(via["y"]))
        vr = float(via.get("diameter", 0.6)) * 0.5
        d = dist(pt, vp) - r - vr
        if d < min_clr:
            min_clr = d

    for pad in pads:
        if pad.get("net") in ignore_nets:
            continue
        px = float(pad["x"])
        py = float(pad["y"])
        pw = float(pad.get("width", 0.5)) * 0.5
        ph = float(pad.get("height", 0.5)) * 0.5
        dx = max(abs(pt[0] - px) - pw, 0.0)
        dy = max(abs(pt[1] - py) - ph, 0.0)
        d = math.hypot(dx, dy) - r
        if d < min_clr:
            min_clr = d

    return min_clr


def _find_mirror_via_position(
    partner_pos: Point,
    via_diameter: float,
    max_dist: float,
    min_clr: float,
    tracks: Sequence[Dict[str, Any]],
    pads: Sequence[Dict[str, Any]],
    vias: Sequence[Dict[str, Any]],
    extra_vias: Sequence[Dict[str, Any]] = (),
) -> Optional[Point]:
    """Search concentric rings around `partner_pos` for a clean mirror via position.

    Constraints:
    - distance to partner via <= max_dist (default 0.8 mm)
    - clearance to partner via >= min_clr (no overlap)
    - edge-to-edge clearance to all other-net tracks/pads/vias >= min_clr (0.18 mm)
    """
    min_pair_dist = via_diameter + min_clr
    if min_pair_dist > max_dist + 1e-6:
        # Allow slightly tighter via diameter if needed? Keep strict check based on given diameter.
        return None

    radii: List[float] = []
    r = min_pair_dist
    while r <= max_dist + 1e-6:
        radii.append(min(r, max_dist))
        r += 0.05

    best_pt: Optional[Point] = None
    best_clr = -float("inf")

    for rad in radii:
        for k in range(16):
            angle = (2.0 * math.pi * k) / 16.0
            cand = (partner_pos[0] + rad * math.cos(angle), partner_pos[1] + rad * math.sin(angle))
            clr = _point_clearance(
                cand,
                via_diameter=via_diameter,
                ignore_nets=set(),
                tracks=tracks,
                pads=pads,
                vias=vias,
                extra_vias=extra_vias,
            )
            if clr >= min_clr and clr > best_clr:
                best_clr = clr
                best_pt = cand
        if best_pt is not None:
            return (round(best_pt[0], 4), round(best_pt[1], 4))

    return None


def _find_gnd_stitch_via(
    pair_mid: Point,
    via_diameter: float,
    max_dist: float,
    min_clr: float,
    gnd_net: str,
    tracks: Sequence[Dict[str, Any]],
    pads: Sequence[Dict[str, Any]],
    vias: Sequence[Dict[str, Any]],
    extra_vias: Sequence[Dict[str, Any]] = (),
) -> Optional[Point]:
    """Find an adjacent GND return stitching via position within `max_dist` (1.2 mm)."""
    min_rad = max(via_diameter + min_clr, 0.5)
    radii: List[float] = []
    r = min_rad
    while r <= max_dist + 1e-6:
        radii.append(min(r, max_dist))
        r += 0.1

    best_pt: Optional[Point] = None
    best_clr = -float("inf")
    ignore = {gnd_net}

    for rad in radii:
        for k in range(16):
            angle = (2.0 * math.pi * k) / 16.0
            cand = (pair_mid[0] + rad * math.cos(angle), pair_mid[1] + rad * math.sin(angle))
            clr = _point_clearance(
                cand,
                via_diameter=via_diameter,
                ignore_nets=ignore,
                tracks=tracks,
                pads=pads,
                vias=vias,
                extra_vias=extra_vias,
            )
            if clr >= min_clr and clr > best_clr:
                best_clr = clr
                best_pt = cand
        if best_pt is not None:
            return (round(best_pt[0], 4), round(best_pt[1], 4))

    return None


def audit_via_symmetry(
    board: Dict[str, Any],
    asymmetry_threshold_mm: float = 1.0,
    max_vias_per_net: int = 4,
) -> List[Dict[str, Any]]:
    """Audit `diff_pair_via_asymmetry` and `signal_via_count_limit` across diff pairs."""
    vias = board.get("vias", [])
    diff_pairs = board.get("diffPairs", [])
    issues: List[Dict[str, Any]] = []

    for dp in diff_pairs:
        p_net = dp["p"]
        n_net = dp["n"]
        name = dp.get("name", f"{p_net}/{n_net}")
        p_vias = [v for v in vias if v.get("net") == p_net]
        n_vias = [v for v in vias if v.get("net") == n_net]

        # 1. Signal via count limit per high-speed net
        for net_name, net_vias in ((p_net, p_vias), (n_net, n_vias)):
            if len(net_vias) > max_vias_per_net:
                issues.append(
                    {
                        "type": "signal_via_count_limit",
                        "pair": name,
                        "net": net_name,
                        "via_count": len(net_vias),
                        "limit": max_vias_per_net,
                    }
                )

        # 2. Diff-pair via asymmetry (mismatched counts or positions > 1.0 mm apart)
        count_mismatch = len(p_vias) != len(n_vias)
        unmatched_p: List[Dict[str, Any]] = []
        unmatched_n: List[Dict[str, Any]] = []
        max_pos_delta = 0.0

        for pv in p_vias:
            pp = (float(pv["x"]), float(pv["y"]))
            if not n_vias:
                unmatched_p.append(pv)
                continue
            d_min = min(dist(pp, (float(nv["x"]), float(nv["y"]))) for nv in n_vias)
            if d_min > max_pos_delta:
                max_pos_delta = d_min
            if d_min > asymmetry_threshold_mm:
                unmatched_p.append(pv)

        for nv in n_vias:
            np_ = (float(nv["x"]), float(nv["y"]))
            if not p_vias:
                unmatched_n.append(nv)
                continue
            d_min = min(dist(np_, (float(pv["x"]), float(pv["y"]))) for pv in p_vias)
            if d_min > max_pos_delta:
                max_pos_delta = d_min
            if d_min > asymmetry_threshold_mm:
                unmatched_n.append(nv)

        if count_mismatch or unmatched_p or unmatched_n:
            issues.append(
                {
                    "type": "diff_pair_via_asymmetry",
                    "pair": name,
                    "p": p_net,
                    "n": n_net,
                    "p_via_count": len(p_vias),
                    "n_via_count": len(n_vias),
                    "max_via_offset_mm": round(max_pos_delta, 4),
                    "threshold_mm": asymmetry_threshold_mm,
                    "unmatched_p": unmatched_p,
                    "unmatched_n": unmatched_n,
                }
            )

    return issues


def run_via_symmetry_pass(
    board: Dict[str, Any],
    asymmetry_threshold_mm: float = 1.0,
    mirror_max_dist_mm: float = 0.8,
    min_clr_mm: float = 0.18,
    gnd_stitch_max_dist_mm: float = 1.2,
    gnd_net: str = "GND",
    add_gnd_stitch: bool = True,
    max_vias_per_net: int = 4,
) -> Tuple[DeltaPatch, Dict[str, Any]]:
    """Audit via symmetry and emit atomic `DeltaPatch` entries for mirror & GND vias."""
    tracks = board.get("tracks", [])
    pads = board.get("pads", [])
    vias = board.get("vias", [])

    issues = audit_via_symmetry(
        board,
        asymmetry_threshold_mm=asymmetry_threshold_mm,
        max_vias_per_net=max_vias_per_net,
    )

    patch = DeltaPatch()
    added_mirror: List[Dict[str, Any]] = []
    added_gnd: List[Dict[str, Any]] = []
    unresolved: List[Dict[str, Any]] = []

    for issue in issues:
        if issue["type"] != "diff_pair_via_asymmetry":
            continue

        p_net = issue["p"]
        n_net = issue["n"]
        pairs_to_mirror = [
            (pv, n_net) for pv in issue["unmatched_p"]
        ] + [
            (nv, p_net) for nv in issue["unmatched_n"]
        ]

        for partner_via, target_net in pairs_to_mirror:
            partner_pos = (float(partner_via["x"]), float(partner_via["y"]))
            dia = float(partner_via.get("diameter", 0.5))
            drill = float(partner_via.get("drill", 0.25))

            mirror_pos = _find_mirror_via_position(
                partner_pos=partner_pos,
                via_diameter=dia,
                max_dist=mirror_max_dist_mm,
                min_clr=min_clr_mm,
                tracks=tracks,
                pads=pads,
                vias=vias,
                extra_vias=patch.add_vias,
            )
            if mirror_pos is None:
                unresolved.append(
                    {
                        "pair": issue["pair"],
                        "target_net": target_net,
                        "partner_pos": [round(partner_pos[0], 4), round(partner_pos[1], 4)],
                        "reason": "no_clear_mirror_site",
                    }
                )
                continue

            mirror_entry = {
                "x": mirror_pos[0],
                "y": mirror_pos[1],
                "diameter": dia,
                "drill": drill,
                "net": target_net,
            }
            patch.add_vias.append(mirror_entry)
            added_mirror.append(mirror_entry)

            if add_gnd_stitch:
                mid = (
                    (partner_pos[0] + mirror_pos[0]) * 0.5,
                    (partner_pos[1] + mirror_pos[1]) * 0.5,
                )
                gnd_pos = _find_gnd_stitch_via(
                    pair_mid=mid,
                    via_diameter=dia,
                    max_dist=gnd_stitch_max_dist_mm,
                    min_clr=min_clr_mm,
                    gnd_net=gnd_net,
                    tracks=tracks,
                    pads=pads,
                    vias=vias,
                    extra_vias=patch.add_vias,
                )
                if gnd_pos is not None:
                    gnd_entry = {
                        "x": gnd_pos[0],
                        "y": gnd_pos[1],
                        "diameter": dia,
                        "drill": drill,
                        "net": gnd_net,
                    }
                    patch.add_vias.append(gnd_entry)
                    added_gnd.append(gnd_entry)

    report = {
        "issues_found": len(issues),
        "issues": [
            {k: v for k, v in iss.items() if k not in ("unmatched_p", "unmatched_n")}
            for iss in issues
        ],
        "mirror_vias_added": added_mirror,
        "gnd_stitch_vias_added": added_gnd,
        "unresolved": unresolved,
    }
    return patch, report
