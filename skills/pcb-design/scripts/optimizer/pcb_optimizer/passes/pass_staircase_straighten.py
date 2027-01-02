"""Multi-segment micro-staircase straightening pass.

Extracts maximal degree-2 polylines on each (net, layer) whose interior vertices
have no same-net pads (<= 0.10 mm, including through-hole / 'All'), no same-net
vias (<= via.radius + 0.08 mm), and no other same-net track touching within
(w1+w2)/2 + 0.05 mm. For qualifying polylines (>= 2 short segments <= 0.50 mm
or >= 1 micro-segment <= 0.25 mm), greedily collapses sub-chains P[i]..P[j]
into:
  1. A single straight octilinear segment (within 1.5 deg of 0/45/90/135 deg).
  2. A 2-segment octilinear dogleg (45-first or H/V-first).
  3. A 3-segment octilinear detour (offset +/-0.30, +/-0.55 mm) only when
     span >= 4 and the sub-chain has >= 3 short segments.

All edits are validated against same-net overlap and clearance pre-filters,
and committed strictly via Transaction.try_apply().
"""

from __future__ import annotations

import math
from collections import defaultdict
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple, Union

from ..pcb_opt_core import (
    DEFAULT_MIN_CLEARANCE,
    BoardModel,
    Pad,
    Track,
    Transaction,
    Via,
    collinear_overlap_length,
    segment_angle_error_45,
    snap_coord,
)
from .pass_stub_prune import (
    ENDPOINT_SNAP_TOL,
    _cluster_endpoints,
    _is_anchored_to_pad_or_via,
    _touches_other_track_interior,
)

SHORT_SEG_THRESH = 0.50
MICRO_SEG_THRESH = 0.25
PAD_INTERIOR_TOL = 0.10
VIA_INTERIOR_TOL = 0.08
TRACK_INTERIOR_TOL = 0.05
MAX_WINDOW = 12
MAX_WINDOW_EXTENDED = 16
MAX_ATTEMPTS_PER_POLYLINE = 120
OCTI_ANGLE_TOL_DEG = 1.5
MIN_SEG_LEN = 0.02
DETOUR_OFFSETS = (0.30, -0.30, 0.55, -0.55)
OVERLAP_REJECT_MM = 0.02

_INV_SQRT2 = 1.0 / math.sqrt(2.0)
_OCTI_DIRS: Tuple[Tuple[float, float], ...] = (
    (1.0, 0.0),
    (0.0, 1.0),
    (_INV_SQRT2, _INV_SQRT2),
    (_INV_SQRT2, -_INV_SQRT2),
)


def _extract_oriented_polylines(
    segs: List[Track],
    layer: str,
    net_pads: List[Pad],
    net_vias: List[Via],
) -> List[Tuple[List[Tuple[float, float]], List[Track]]]:
    """Return list of (points, ordered_tracks) for degree-2 chains >= 2 segments."""
    if len(segs) < 2:
        return []
    seg_clusters, cluster_eps, cluster_pos = _cluster_endpoints(segs, ENDPOINT_SNAP_TOL)

    def is_interior(cid: int) -> bool:
        eps = cluster_eps[cid]
        if len(eps) != 2:
            return False
        px, py = cluster_pos[cid]
        if _is_anchored_to_pad_or_via(
            px, py, layer, net_pads, net_vias, PAD_INTERIOR_TOL, VIA_INTERIOR_TOL
        ):
            return False
        s0, s1 = eps[0][0], eps[1][0]
        exclude = {s0, s1}
        # Exclude immediate chain neighbors (up to 3 hops through degree-2 vertices)
        # so consecutive 0.10-0.25 mm micro-staircase/corner segments do not falsely
        # trigger T-junction detection against the next segment in the same chain.
        for s_adj in (s0, s1):
            cur_s = s_adj
            cur_c = cid
            for _hop in range(2):
                sc1, sc2 = seg_clusters[cur_s]
                far_cid = sc2 if sc1 == cur_c else sc1
                if len(cluster_eps[far_cid]) != 2:
                    break
                f_eps = cluster_eps[far_cid]
                nxt_s = f_eps[0][0] if f_eps[1][0] == cur_s else f_eps[1][0]
                exclude.add(nxt_s)
                cur_c = far_cid
                cur_s = nxt_s
        w_max = max(segs[s0].width, segs[s1].width)
        if _touches_other_track_interior(
            px, py, w_max, segs, exclude, TRACK_INTERIOR_TOL
        ):
            return False
        return True

    visited: Set[int] = set()
    polylines: List[Tuple[List[Tuple[float, float]], List[Track]]] = []

    for i in range(len(segs)):
        if i in visited:
            continue
        c1, c2 = seg_clusters[i]
        if c1 == c2:
            visited.add(i)
            continue

        back_segs: List[int] = []
        seen_local = {i}
        cur_cid, cur_seg = c1, i
        while is_interior(cur_cid):
            eps = cluster_eps[cur_cid]
            nxt = eps[0][0] if eps[1][0] == cur_seg else eps[1][0]
            if nxt in seen_local:
                break
            seen_local.add(nxt)
            back_segs.append(nxt)
            nc1, nc2 = seg_clusters[nxt]
            cur_cid = nc2 if nc1 == cur_cid else nc1
            cur_seg = nxt
        start_cid = cur_cid

        fwd_segs: List[int] = []
        cur_cid, cur_seg = c2, i
        while is_interior(cur_cid):
            eps = cluster_eps[cur_cid]
            nxt = eps[0][0] if eps[1][0] == cur_seg else eps[1][0]
            if nxt in seen_local:
                break
            seen_local.add(nxt)
            fwd_segs.append(nxt)
            nc1, nc2 = seg_clusters[nxt]
            cur_cid = nc2 if nc1 == cur_cid else nc1
            cur_seg = nxt

        chain_idxs = list(reversed(back_segs)) + [i] + fwd_segs
        for si in chain_idxs:
            visited.add(si)
        if len(chain_idxs) < 2:
            continue

        # Orient track endpoints from start_cid -> end_cid
        ordered_tracks: List[Track] = []
        pts: List[Tuple[float, float]] = [cluster_pos[start_cid]]
        cur_cid = start_cid
        for si in chain_idxs:
            t = segs[si]
            sc1, sc2 = seg_clusters[si]
            if sc1 == cur_cid:
                next_cid = sc2
                pts.append((t.x2, t.y2))
            else:
                next_cid = sc1
                pts.append((t.x1, t.y1))
            if len(ordered_tracks) == 0:
                pts[0] = (t.x1, t.y1) if sc1 == cur_cid else (t.x2, t.y2)
            ordered_tracks.append(t)
            cur_cid = next_cid

        polylines.append((pts, ordered_tracks))

    return polylines


def _make_tracks(
    pts: Sequence[Tuple[float, float]], width: float, layer: str, net: str
) -> Optional[List[Track]]:
    out: List[Track] = []
    for k in range(len(pts) - 1):
        x1, y1 = snap_coord(pts[k][0]), snap_coord(pts[k][1])
        x2, y2 = snap_coord(pts[k + 1][0]), snap_coord(pts[k + 1][1])
        if math.hypot(x2 - x1, y2 - y1) < MIN_SEG_LEN:
            return None
        out.append(Track(x1, y1, x2, y2, width, layer, net))
    return out


def _dogleg_candidates(
    p1: Tuple[float, float], p2: Tuple[float, float]
) -> List[List[Tuple[float, float]]]:
    """Return 2-segment octilinear doglegs: 45-first and H/V-first."""
    x1, y1 = p1
    x2, y2 = p2
    dx = x2 - x1
    dy = y2 - y1
    adx = abs(dx)
    ady = abs(dy)
    if adx <= 1e-4 or ady <= 1e-4 or abs(adx - ady) <= 1e-4:
        return []
    diag = min(adx, ady)
    sx = 1.0 if dx >= 0 else -1.0
    sy = 1.0 if dy >= 0 else -1.0
    mid_diag = (snap_coord(x1 + sx * diag), snap_coord(y1 + sy * diag))
    if adx > ady:
        mid_hv = (snap_coord(x1 + sx * (adx - ady)), snap_coord(y1))
    else:
        mid_hv = (snap_coord(x1), snap_coord(y1 + sy * (ady - adx)))
    return [[p1, mid_diag, p2], [p1, mid_hv, p2]]


def _detour_candidates(
    p1: Tuple[float, float],
    p2: Tuple[float, float],
    offsets: Sequence[float] = DETOUR_OFFSETS,
) -> List[List[Tuple[float, float]]]:
    """Generate 3-segment octilinear detours with 135-deg obtuse bends around obstacles."""
    x1, y1 = p1
    x2, y2 = p2
    dx = x2 - x1
    dy = y2 - y1
    chord_len = math.hypot(dx, dy)
    if chord_len < 0.15:
        return []
    ux, uy = dx / chord_len, dy / chord_len

    best_m = max(_OCTI_DIRS, key=lambda d: abs(d[0] * ux + d[1] * uy))
    mx, my = best_m
    if mx * ux + my * uy < 0.0:
        mx, my = -mx, -my
    nx, ny = -my, mx

    delta_n = (x2 - x1) * nx + (y2 - y1) * ny
    out: List[List[Tuple[float, float]]] = []

    for off in offsets:
        d1 = off
        d2 = off - delta_n
        e1x = x1 + d1 * nx + abs(d1) * mx
        e1y = y1 + d1 * ny + abs(d1) * my
        e2x = x2 + d2 * nx - abs(d2) * mx
        e2y = y2 + d2 * ny - abs(d2) * my

        mid_proj = (e2x - e1x) * mx + (e2y - e1y) * my
        if mid_proj <= MIN_SEG_LEN:
            continue
        if abs(d1) < MIN_SEG_LEN and abs(d2) < MIN_SEG_LEN:
            continue
        pts = [p1]
        if abs(d1) >= MIN_SEG_LEN:
            pts.append((snap_coord(e1x), snap_coord(e1y)))
        if abs(d2) >= MIN_SEG_LEN:
            pts.append((snap_coord(e2x), snap_coord(e2y)))
        pts.append(p2)
        if 2 <= len(pts) <= 4:
            out.append(pts)

    return out


def _is_approx_90_corner(
    p0: Tuple[float, float], p1: Tuple[float, float], p2: Tuple[float, float], tol_deg: float = 10.0
) -> bool:
    v1x, v1y = p1[0] - p0[0], p1[1] - p0[1]
    v2x, v2y = p2[0] - p1[0], p2[1] - p1[1]
    l1 = math.hypot(v1x, v1y)
    l2 = math.hypot(v2x, v2y)
    if l1 < MIN_SEG_LEN or l2 < MIN_SEG_LEN:
        return False
    cos_a = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (l1 * l2)))
    ang_deg = math.degrees(math.acos(cos_a))
    return abs(ang_deg - 90.0) <= tol_deg


def _generate_candidates(
    p1: Tuple[float, float],
    p2: Tuple[float, float],
    span: int,
    short_count: int,
    width: float,
    layer: str,
    net: str,
    mid_pt_for_2seg: Optional[Tuple[float, float]] = None,
) -> List[List[Track]]:
    cands: List[List[Track]] = []
    # 1. Single straight octilinear segment
    if segment_angle_error_45(p1[0], p1[1], p2[0], p2[1]) <= OCTI_ANGLE_TOL_DEG:
        trks = _make_tracks([p1, p2], width, layer, net)
        if trks and len(trks) < span:
            cands.append(trks)
    # 2. 2-segment octilinear doglegs (also allow for a 2-segment ~90° micro-jog to chamfer to 135°)
    allow_2seg_chamfer = (
        span == 2
        and short_count >= 2
        and mid_pt_for_2seg is not None
        and _is_approx_90_corner(p1, mid_pt_for_2seg, p2)
    )
    for path in _dogleg_candidates(p1, p2):
        trks = _make_tracks(path, width, layer, net)
        if trks and (len(trks) < span or allow_2seg_chamfer):
            cands.append(trks)
    # 3. 3-segment octilinear detours (only when span >= 4 and >= 3 short segments)
    if span >= 4 and short_count >= 3:
        for path in _detour_candidates(p1, p2):
            trks = _make_tracks(path, width, layer, net)
            if trks and len(trks) < span:
                cands.append(trks)
    return cands


def _has_same_net_overlap(
    cand_tracks: Sequence[Track],
    layer_segs: Sequence[Track],
    exclude_ids: Set[int],
    min_overlap: float = OVERLAP_REJECT_MM,
) -> bool:
    for cand in cand_tracks:
        cb0, cb1, cb2, cb3 = cand.bbox(pad=0.05)
        for other in layer_segs:
            if id(other) in exclude_ids:
                continue
            if (
                max(other.x1, other.x2) + other.width * 0.5 + 0.05 < cb0
                or min(other.x1, other.x2) - other.width * 0.5 - 0.05 > cb2
                or max(other.y1, other.y2) + other.width * 0.5 + 0.05 < cb1
                or min(other.y1, other.y2) - other.width * 0.5 - 0.05 > cb3
            ):
                continue
            if collinear_overlap_length(cand, other) > min_overlap:
                return True
    return False


def _has_consecutive_shorts(lengths: Sequence[float], thresh: float, run_len: int) -> bool:
    streak = 0
    for ln in lengths:
        if ln <= thresh:
            streak += 1
            if streak >= run_len:
                return True
        else:
            streak = 0
    return False


def run_staircase_straighten(
    board_or_tx: Union[BoardModel, Transaction],
    min_clearance: float = DEFAULT_MIN_CLEARANCE,
    short_seg_thresh: float = SHORT_SEG_THRESH,
    max_window: int = MAX_WINDOW,
    max_attempts_per_polyline: int = MAX_ATTEMPTS_PER_POLYLINE,
) -> Dict[str, Any]:
    """Collapse multi-segment micro-staircases into clean octilinear runs."""
    if isinstance(board_or_tx, Transaction):
        txn = board_or_tx
        board = txn.board
    else:
        board = board_or_tx
        txn = Transaction(board, min_clearance=min_clearance, pass_name="staircase_straighten")

    details: List[Dict[str, Any]] = []

    pads_by_net: Dict[str, List[Pad]] = defaultdict(list)
    for p in board.pads:
        pads_by_net[p.net].append(p)
    vias_by_net: Dict[str, List[Via]] = defaultdict(list)
    for v in board.vias:
        vias_by_net[v.net].append(v)

    grouped_keys = sorted({(t.net, t.layer) for t in board.tracks})
    grid = txn.grid
    t_store = txn._id_to_track
    v_store = txn._id_to_via
    eff_min_clr = txn.min_clearance

    for net, layer in grouped_keys:
        net_pads = pads_by_net.get(net, [])
        net_vias = vias_by_net.get(net, [])

        for _outer in range(16):
            cur_segs = [t for t in board.tracks if t.net == net and t.layer == layer]
            polylines = _extract_oriented_polylines(cur_segs, layer, net_pads, net_vias)
            improved_any = False

            for pts, segs in polylines:
                seg_lens = [t.length() for t in segs]
                short_total = sum(1 for ln in seg_lens if ln <= short_seg_thresh)
                has_micro = any(ln <= MICRO_SEG_THRESH for ln in seg_lens)
                # Only process polylines with >= 2 short segments OR >= 1 micro-segment
                if short_total < 2 and not has_micro:
                    continue

                # Prefix sum of short segments for O(1) window checks
                prefix_short = [0] * (len(segs) + 1)
                for k, ln in enumerate(seg_lens):
                    prefix_short[k + 1] = prefix_short[k] + (1 if ln <= short_seg_thresh else 0)

                use_extended = _has_consecutive_shorts(seg_lens, short_seg_thresh, 4)
                local_max_span = MAX_WINDOW_EXTENDED if (use_extended and max_window == MAX_WINDOW) else max_window

                n_pts = len(pts)
                attempts_used = 0
                i = 0
                while i < n_pts - 2 and attempts_used < max_attempts_per_polyline:
                    j_max = min(n_pts - 1, i + local_max_span)
                    # Skip i quickly if the entire maximum window has no short segments
                    if prefix_short[j_max] - prefix_short[i] == 0:
                        i += 1
                        continue

                    collapsed = False
                    for j in range(j_max, i + 1, -1):
                        if attempts_used >= max_attempts_per_polyline:
                            break
                        short_count = prefix_short[j] - prefix_short[i]
                        if short_count == 0:
                            continue
                        span = j - i
                        sub_segs = segs[i:j]
                        w = snap_coord(min(t.width for t in sub_segs))
                        mid_pt = pts[i + 1] if span == 2 else None
                        cands = _generate_candidates(
                            pts[i], pts[j], span, short_count, w, layer, net,
                            mid_pt_for_2seg=mid_pt,
                        )
                        if not cands:
                            continue
                        exclude_ids = {id(t) for t in sub_segs}
                        for cand_tracks in cands:
                            if attempts_used >= max_attempts_per_polyline:
                                break
                            # Reject same-net collinear overlaps before calling try_apply
                            if _has_same_net_overlap(cand_tracks, cur_segs, exclude_ids):
                                continue
                            # Fast clearance pre-filter
                            clr_ok = True
                            for ct in cand_tracks:
                                ok_c, _, _ = grid.check_track_clearance(
                                    ct, board, min_clr=eff_min_clr,
                                    tracks_store=t_store, vias_store=v_store,
                                )
                                if not ok_c:
                                    clr_ok = False
                                    break
                            if not clr_ok:
                                continue

                            attempts_used += 1
                            ok, err, _ = txn.try_apply(
                                remove_tracks=sub_segs,
                                add_tracks=cand_tracks,
                                reason=f"staircase_straighten:{net}:{layer}",
                            )
                            if ok:
                                details.append({
                                    "kind": "staircase_straighten",
                                    "net": net,
                                    "layer": layer,
                                    "old_segs": span,
                                    "new_segs": len(cand_tracks),
                                    "status": "committed",
                                })
                                improved_any = True
                                collapsed = True
                                break
                        if collapsed:
                            break
                    if collapsed:
                        break
                    i += 1
                if improved_any:
                    break

            if not improved_any:
                break

    res = txn.stats()
    res["patches"] = txn.patches
    res["details"] = details
    return res
