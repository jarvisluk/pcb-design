"""Tight (< 3W) parallel serpentine unfolding and 3W 45-deg rebuild pass.

Detects tight `< 3W` parallel U-turns (`narrow_serpentine`) on a net, unfolds
the tight run to its straight chord, computes lost length `delta_L`, and
rebuilds a compliant `gap >= 3 * width` (`pitch >= 4 * width`) 45-deg chamfered
serpentine in adjacent clear space preserving total net length within +-0.03 mm.
All edits are validated atomically via Transaction.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Tuple

from ..pcb_opt_core import (
    DEFAULT_MIN_CLEARANCE,
    NODE_SNAP_TOL,
    BoardModel,
    NetGraph,
    Track,
    Transaction,
    pt_dist,
    snap_coord,
)
from .pass_angle_staircase import _build_anchor_index, _chain_points, _extract_chains

LENGTH_TOL = 0.03


def _build_chamfered_meander(
    p_start: Tuple[float, float],
    p_end: Tuple[float, float],
    width: float,
    layer: str,
    net: str,
    target_length: float,
    side: float = 1.0,
    num_lobes: int = 1,
    gap_mult: float = 3.2,
) -> Optional[List[Track]]:
    """Build a 45-deg chamfered serpentine between p_start and p_end with gap >= 3*width.

    Uses exact closed-form geometry for `num_lobes` meanders so the resulting
    length matches `target_length` within tight tolerance.
    """
    sx, sy = p_start
    ex, ey = p_end
    vx, vy = ex - sx, ey - sy
    chord = math.hypot(vx, vy)
    if chord <= 1e-3:
        return None
    ux, uy = vx / chord, vy / chord
    nx, ny = -uy * side, ux * side

    # Edge-to-edge gap >= 3W => center-to-center pitch >= 4W
    pitch = max((gap_mult + 1.0) * width, 4.1 * width)
    lobe_span = pitch  # width of one lobe along chord
    total_span = (2 * num_lobes) * lobe_span
    chamfer = min(0.35 * pitch, 0.25)

    # Ensure we have room along the chord for the requested lobes
    if total_span + 2.0 * width > chord:
        return None

    # For a single rectangular lobe with 2 inner 45-deg chamfers at the top:
    # Each lobe adds extra length: 2 * h - 2 * c * (2 - sqrt(2))
    # (compared to the flat span it replaces)
    delta_needed = target_length - chord
    if delta_needed <= LENGTH_TOL:
        return [
            Track(
                x1=snap_coord(sx),
                y1=snap_coord(sy),
                x2=snap_coord(ex),
                y2=snap_coord(ey),
                width=width,
                layer=layer,
                net=net,
            )
        ]

    # Length contribution per lobe of height h and chamfer c (on the 2 top corners):
    # Top has 2 corners chamfered by c -> loss per lobe = 2 * c * (2 - sqrt(2))
    # Base has 2 corners chamfered by c -> total 4 corners per lobe? Use 2 top chamfers
    # plus 2 base chamfers (all 4 corners 45-deg mitered).
    c = chamfer
    loss_per_lobe = 4.0 * c * (2.0 - math.sqrt(2.0))
    # Wait: vertical rise goes up by h and back down by h => +2*h per lobe
    # So total extra length = num_lobes * (2*h - loss_per_lobe)
    h = (delta_needed / num_lobes + loss_per_lobe) * 0.5
    if h < 2.1 * c:
        # Reduce chamfer so corners remain valid 45-deg miters
        c = max(0.05, min(chamfer, 0.35 * (delta_needed / (2.0 * num_lobes))))
        loss_per_lobe = 4.0 * c * (2.0 - math.sqrt(2.0))
        h = (delta_needed / num_lobes + loss_per_lobe) * 0.5
    if h <= 2.0 * c:
        return None

    def to_xy(s: float, n: float) -> Tuple[float, float]:
        return (
            snap_coord(sx + ux * s + nx * n),
            snap_coord(sy + uy * s + ny * n),
        )

    lead_in = (chord - total_span) * 0.5
    pts: List[Tuple[float, float]] = [(snap_coord(sx), snap_coord(sy))]

    cur_s = lead_in
    for lobe in range(num_lobes):
        s0 = cur_s
        s1 = s0 + lobe_span
        # Entry base chamfer
        pts.append(to_xy(s0 - c, 0.0))
        pts.append(to_xy(s0, c))
        # Left rise + top-left chamfer
        pts.append(to_xy(s0, h - c))
        pts.append(to_xy(s0 + c, h))
        # Top flat + top-right chamfer
        pts.append(to_xy(s1 - c, h))
        pts.append(to_xy(s1, h - c))
        # Right drop + exit base chamfer
        pts.append(to_xy(s1, c))
        pts.append(to_xy(s1 + c, 0.0))
        cur_s = s1 + lobe_span

    pts.append((snap_coord(ex), snap_coord(ey)))

    # Deduplicate consecutive identical points
    clean_pts: List[Tuple[float, float]] = [pts[0]]
    for p in pts[1:]:
        if pt_dist(clean_pts[-1][0], clean_pts[-1][1], p[0], p[1]) > 1e-4:
            clean_pts.append(p)

    segs = [
        Track(
            x1=clean_pts[i][0],
            y1=clean_pts[i][1],
            x2=clean_pts[i + 1][0],
            y2=clean_pts[i + 1][1],
            width=width,
            layer=layer,
            net=net,
        )
        for i in range(len(clean_pts) - 1)
    ]

    # Fine-tune h by 1 exact residual step so total length matches target_length tightly
    actual_len = sum(t.length() for t in segs)
    err = target_length - actual_len
    if abs(err) > LENGTH_TOL * 0.5:
        h2 = h + err / (2.0 * num_lobes)
        if h2 > 2.0 * c:
            return _rebuild_with_exact_h(
                sx, sy, ex, ey, ux, uy, nx, ny, lead_in, lobe_span, num_lobes, h2, c, width, layer, net
            )
    return segs


def _rebuild_with_exact_h(
    sx: float,
    sy: float,
    ex: float,
    ey: float,
    ux: float,
    uy: float,
    nx: float,
    ny: float,
    lead_in: float,
    lobe_span: float,
    num_lobes: int,
    h: float,
    c: float,
    width: float,
    layer: str,
    net: str,
) -> List[Track]:
    def to_xy(s: float, n: float) -> Tuple[float, float]:
        return (
            snap_coord(sx + ux * s + nx * n),
            snap_coord(sy + uy * s + ny * n),
        )

    pts: List[Tuple[float, float]] = [(snap_coord(sx), snap_coord(sy))]
    cur_s = lead_in
    for _ in range(num_lobes):
        s0 = cur_s
        s1 = s0 + lobe_span
        pts.append(to_xy(s0 - c, 0.0))
        pts.append(to_xy(s0, c))
        pts.append(to_xy(s0, h - c))
        pts.append(to_xy(s0 + c, h))
        pts.append(to_xy(s1 - c, h))
        pts.append(to_xy(s1, h - c))
        pts.append(to_xy(s1, c))
        pts.append(to_xy(s1 + c, 0.0))
        cur_s = s1 + lobe_span
    pts.append((snap_coord(ex), snap_coord(ey)))

    clean_pts: List[Tuple[float, float]] = [pts[0]]
    for p in pts[1:]:
        if pt_dist(clean_pts[-1][0], clean_pts[-1][1], p[0], p[1]) > 1e-4:
            clean_pts.append(p)

    return [
        Track(
            x1=clean_pts[i][0],
            y1=clean_pts[i][1],
            x2=clean_pts[i + 1][0],
            y2=clean_pts[i + 1][1],
            width=width,
            layer=layer,
            net=net,
        )
        for i in range(len(clean_pts) - 1)
    ]


def detect_narrow_serpentines(
    board: BoardModel,
) -> List[Dict[str, Any]]:
    """Detect chains containing tight < 3W parallel U-turns."""
    hits: List[Dict[str, Any]] = []
    adj_map = NetGraph.build_adjacency(board, tol=NODE_SNAP_TOL)
    anchors_map = _build_anchor_index(board)
    for net, layer in sorted(adj_map.keys()):
        chains = _extract_chains(board, net, layer, adj_map=adj_map, anchors_map=anchors_map)
        for chain in chains:
            if len(chain) < 3:
                continue
            if any(tid >= len(board.tracks) for tid, _ in chain):
                continue
            pts = _chain_points(board, chain)
            tracks = [board.tracks[tid] for tid, _ in chain]
            widths = {round(t.width, 4) for t in tracks}
            if len(widths) > 1:
                continue
            width = tracks[0].width
            # U-turn pattern: consecutive segments (i, i+1, i+2) where i and i+2 are
            # antiparallel (dot < -0.9) and bridge length i+1 < 4 * width (gap < 3W)
            narrow_indices: List[int] = []
            for i in range(len(chain) - 2):
                v1x, v1y = pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]
                v2x, v2y = pts[i + 2][0] - pts[i + 1][0], pts[i + 2][1] - pts[i + 1][1]
                v3x, v3y = pts[i + 3][0] - pts[i + 2][0], pts[i + 3][1] - pts[i + 2][1]
                l1 = math.hypot(v1x, v1y)
                l2 = math.hypot(v2x, v2y)
                l3 = math.hypot(v3x, v3y)
                if l1 <= 0.05 or l2 <= 1e-4 or l3 <= 0.05:
                    continue
                dot = (v1x * v3x + v1y * v3y) / (l1 * l3)
                if dot < -0.90 and l2 < 4.0 * width - 1e-4:
                    narrow_indices.append(i)

            if narrow_indices:
                # Expand cluster around narrow U-turns up to the whole chain if small,
                # or bounding indices [first, last+3]
                start_i = max(0, narrow_indices[0])
                end_i = min(len(chain), narrow_indices[-1] + 3)
                cluster_tracks = [board.tracks[chain[k][0]] for k in range(start_i, end_i)]
                # If chain has lead-in/lead-out segments on the same baseline, include them
                # so the wider 3W serpentine has chord room
                if start_i > 0 and end_i < len(chain):
                    p_s = pts[0]
                    p_e = pts[-1]
                    cluster_tracks = tracks
                else:
                    p_s = pts[start_i]
                    p_e = pts[end_i]
                hits.append(
                    {
                        "net": net,
                        "layer": layer,
                        "width": width,
                        "tracks": cluster_tracks,
                        "p_start": p_s,
                        "p_end": p_e,
                    }
                )
    return hits


def run_serpentine_3w(
    board: BoardModel,
    min_clearance: float = DEFAULT_MIN_CLEARANCE,
    length_tol: float = LENGTH_TOL,
) -> Dict[str, Any]:
    """Unfold tight < 3W serpentines and rebuild compliant 3W 45-deg meanders."""
    txn = Transaction(board, min_clearance=min_clearance, pass_name="serpentine_3w")
    details: List[Dict[str, Any]] = []

    hits = detect_narrow_serpentines(board)
    for hit in hits:
        orig_tracks: List[Track] = hit["tracks"]
        width = hit["width"]
        layer = hit["layer"]
        net = hit["net"]
        p_start = hit["p_start"]
        p_end = hit["p_end"]
        orig_len = sum(t.length() for t in orig_tracks)

        committed = False
        last_err: Optional[str] = None
        for side in (1.0, -1.0):
            for num_lobes in (1, 2, 3):
                segs = _build_chamfered_meander(
                    p_start=p_start,
                    p_end=p_end,
                    width=width,
                    layer=layer,
                    net=net,
                    target_length=orig_len,
                    side=side,
                    num_lobes=num_lobes,
                )
                if not segs:
                    continue
                new_len = sum(t.length() for t in segs)
                if abs(new_len - orig_len) > length_tol:
                    continue
                ok, err, _ = txn.try_apply(
                    remove_tracks=orig_tracks,
                    add_tracks=segs,
                    reason=f"serpentine_3w:{net}:{layer}",
                )
                if ok:
                    committed = True
                    details.append(
                        {
                            "net": net,
                            "layer": layer,
                            "status": "committed",
                            "orig_len": snap_coord(orig_len),
                            "new_len": snap_coord(new_len),
                            "delta_len": snap_coord(new_len - orig_len),
                            "lobes": num_lobes,
                        }
                    )
                    break
                last_err = err
            if committed:
                break

        if not committed:
            details.append(
                {
                    "net": net,
                    "layer": layer,
                    "status": "rolled_back",
                    "error": last_err or "no_compliant_meander_fits",
                    "orig_len": snap_coord(orig_len),
                }
            )

    res = txn.stats()
    res["patches"] = txn.patches
    res["details"] = details
    return res
