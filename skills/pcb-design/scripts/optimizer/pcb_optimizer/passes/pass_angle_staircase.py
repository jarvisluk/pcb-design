"""Collinear/staircase collapse and 90-degree corner chamfering pass.

- Collapses collinear consecutive segments.
- Collapses 3+ micro-segment staircases (each step < 0.20 mm) into clean
  45-degree / orthogonal runs.
- Chamfers 90-degree corners (bad_angle) with 0.18-0.22 mm 45-degree miters
  on non-diff nets (and on diff nets only if length delta <= 0.02 mm).
All edits are validated atomically via Transaction.
"""

from __future__ import annotations

import math
from collections import defaultdict
from typing import Any, Dict, List, Set, Tuple

from ..pcb_opt_core import (
    DEFAULT_MIN_CLEARANCE,
    NODE_SNAP_TOL,
    BoardModel,
    NetGraph,
    Track,
    Transaction,
    is_bad_angle_segment,
    node_key,
    pt_dist,
    snap_coord,
)

MICRO_STEP_THRESH = 0.20
DEFAULT_CHAMFER = 0.20
MIN_CHAMFER = 0.18
MAX_CHAMFER = 0.22
MAX_DIFF_LEN_DELTA = 0.02
FANOUT_FRACTIONS = (0.5, 0.35, 0.65, 0.25, 0.75)


def _anchored_node_keys(board: BoardModel, net: str, layer: str) -> Set[Tuple[int, int]]:
    """Return quantized coordinates that host a pad or via on (net, layer)."""
    keys: Set[Tuple[int, int]] = set()
    for p in board.pads:
        if p.net == net and p.covers_layer(layer):
            keys.add(node_key(p.x, p.y))
    for v in board.vias:
        if v.net == net and (layer in v.layers or "*.Cu" in v.layers):
            keys.add(node_key(v.x, v.y))
    return keys


def _angle_deg(ax: float, ay: float, bx: float, by: float) -> float:
    la = math.hypot(ax, ay)
    lb = math.hypot(bx, by)
    if la <= 1e-9 or lb <= 1e-9:
        return 0.0
    cos_v = max(-1.0, min(1.0, (ax * bx + ay * by) / (la * lb)))
    return math.degrees(math.acos(cos_v))


def _build_pad_anchor_index(board: BoardModel) -> Dict[Tuple[str, str], Set[Tuple[int, int]]]:
    """Pre-index quantized pad anchor coordinates by (net, layer)."""
    all_layers = {t.layer for t in board.tracks}
    anchors: Dict[Tuple[str, str], Set[Tuple[int, int]]] = defaultdict(set)
    for p in board.pads:
        nk = node_key(p.x, p.y)
        if p.is_through_hole():
            for lyr in all_layers:
                anchors[(p.net, lyr)].add(nk)
        else:
            anchors[(p.net, p.layer)].add(nk)
    return anchors


def _symmetric_3seg_fanout(t: Track, frac: float) -> List[Track]:
    """Build 3-segment octilinear V-45°-V or H-45°-H fan-out for track `t`."""
    dx = t.x2 - t.x1
    dy = t.y2 - t.y1
    adx = abs(dx)
    ady = abs(dy)
    if min(adx, ady) <= 0.02 or max(adx, ady) <= min(adx, ady) + 0.02:
        return []

    if ady > adx:
        sy = 1.0 if dy >= 0 else -1.0
        s_total = ady - adx
        s1 = s_total * frac
        s2 = s_total - s1
        p1 = (snap_coord(t.x1), snap_coord(t.y1 + sy * s1))
        p2 = (snap_coord(t.x2), snap_coord(t.y2 - sy * s2))
    else:
        sx = 1.0 if dx >= 0 else -1.0
        s_total = adx - ady
        s1 = s_total * frac
        s2 = s_total - s1
        p1 = (snap_coord(t.x1 + sx * s1), snap_coord(t.y1))
        p2 = (snap_coord(t.x2 - sx * s2), snap_coord(t.y2))

    pts = [
        (snap_coord(t.x1), snap_coord(t.y1)),
        p1,
        p2,
        (snap_coord(t.x2), snap_coord(t.y2)),
    ]
    return [
        Track(
            x1=pts[k][0],
            y1=pts[k][1],
            x2=pts[k + 1][0],
            y2=pts[k + 1][1],
            width=t.width,
            layer=t.layer,
            net=t.net,
        )
        for k in range(len(pts) - 1)
        if pt_dist(pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1]) > 1e-4
    ]


def _dogleg_2seg_candidates(t: Track) -> List[List[Track]]:
    """Return [45°-first, H/V-first] 2-segment octilinear replacements for `t`."""
    dx = t.x2 - t.x1
    dy = t.y2 - t.y1
    adx = abs(dx)
    ady = abs(dy)
    if adx <= 1e-4 or ady <= 1e-4 or abs(adx - ady) <= 1e-4:
        return []
    diag = min(adx, ady)
    sx = 1.0 if dx >= 0 else -1.0
    sy = 1.0 if dy >= 0 else -1.0
    p_start = (snap_coord(t.x1), snap_coord(t.y1))
    p_end = (snap_coord(t.x2), snap_coord(t.y2))
    mid_diag_first = (snap_coord(t.x1 + sx * diag), snap_coord(t.y1 + sy * diag))
    mid_orth_first = (snap_coord(t.x2 - sx * diag), snap_coord(t.y2 - sy * diag))
    cands: List[List[Track]] = []
    for mid in (mid_diag_first, mid_orth_first):
        segs = [
            Track(p_start[0], p_start[1], mid[0], mid[1], t.width, t.layer, t.net),
            Track(mid[0], mid[1], p_end[0], p_end[1], t.width, t.layer, t.net),
        ]
        segs = [s for s in segs if s.length() > 1e-4]
        if segs:
            cands.append(segs)
    return cands


def _octilinear_connect(
    p1: Tuple[float, float], p2: Tuple[float, float]
) -> List[Tuple[float, float]]:
    """Connect p1 -> p2 using 1 or 2 clean 45-degree/orthogonal segments."""
    x1, y1 = p1
    x2, y2 = p2
    dx = x2 - x1
    dy = y2 - y1
    adx = abs(dx)
    ady = abs(dy)
    if adx <= 1e-4 or ady <= 1e-4 or abs(adx - ady) <= 1e-4:
        return [p1, p2]
    diag = min(adx, ady)
    sx = 1.0 if dx >= 0 else -1.0
    sy = 1.0 if dy >= 0 else -1.0
    mid = (snap_coord(x1 + sx * diag), snap_coord(y1 + sy * diag))
    return [p1, mid, p2]


def _build_anchor_index(board: BoardModel) -> Dict[Tuple[str, str], Set[Tuple[int, int]]]:
    """Pre-index quantized pad/via anchor coordinates by (net, layer)."""
    all_layers = {t.layer for t in board.tracks}
    anchors: Dict[Tuple[str, str], Set[Tuple[int, int]]] = defaultdict(set)
    for p in board.pads:
        nk = node_key(p.x, p.y)
        if p.is_through_hole():
            for lyr in all_layers:
                anchors[(p.net, lyr)].add(nk)
        else:
            anchors[(p.net, p.layer)].add(nk)
    for v in board.vias:
        nk = node_key(v.x, v.y)
        if "*.Cu" in v.layers:
            for lyr in all_layers:
                anchors[(v.net, lyr)].add(nk)
        else:
            for lyr in v.layers:
                anchors[(v.net, lyr)].add(nk)
    return anchors


def _extract_chains(
    board: BoardModel,
    net: str,
    layer: str,
    adj_map: Dict[Tuple[str, str], Dict[Tuple[int, int], List[Tuple[Tuple[int, int], int]]]] | None = None,
    anchors_map: Dict[Tuple[str, str], Set[Tuple[int, int]]] | None = None,
) -> List[List[Tuple[int, bool]]]:
    """Extract maximal simple chains of track indices on (net, layer).

    Each item is (track_idx, reversed_flag) oriented from start to end of chain.
    Splits at pads, vias, and nodes with degree != 2.
    """
    if adj_map is None:
        adj_map = NetGraph.build_adjacency(board, net=net, layer=layer, tol=NODE_SNAP_TOL)
    adj = adj_map.get((net, layer), {})
    if not adj:
        return []
    if anchors_map is not None:
        anchors = anchors_map.get((net, layer), set())
    else:
        anchors = _anchored_node_keys(board, net, layer)

    def is_interior(nk: Tuple[int, int]) -> bool:
        return len(adj.get(nk, ())) == 2 and nk not in anchors

    visited_edges: Set[int] = set()
    chains: List[List[Tuple[int, bool]]] = []

    def orient(tid: int, from_nk: Tuple[int, int]) -> Tuple[bool, Tuple[int, int]]:
        t = board.tracks[tid]
        n1 = node_key(t.x1, t.y1)
        n2 = node_key(t.x2, t.y2)
        if n1 == from_nk:
            return False, n2
        return True, n1

    # Start from non-interior vertices first
    for u in list(adj.keys()):
        if is_interior(u):
            continue
        for _v, tid in adj[u]:
            if tid in visited_edges or tid >= len(board.tracks):
                continue
            chain: List[Tuple[int, bool]] = []
            cur = u
            cur_tid = tid
            while True:
                if cur_tid >= len(board.tracks):
                    break
                visited_edges.add(cur_tid)
                rev, nxt = orient(cur_tid, cur)
                chain.append((cur_tid, rev))
                if not is_interior(nxt):
                    break
                next_candidates = [
                    eid for _w, eid in adj[nxt]
                    if eid not in visited_edges and eid < len(board.tracks)
                ]
                if not next_candidates:
                    break
                cur = nxt
                cur_tid = next_candidates[0]
            if len(chain) >= 2:
                chains.append(chain)

    return chains


def _chain_points(
    board: BoardModel, chain: List[Tuple[int, bool]]
) -> List[Tuple[float, float]]:
    pts: List[Tuple[float, float]] = []
    for idx, (tid, rev) in enumerate(chain):
        t = board.tracks[tid]
        p1 = (t.x2, t.y2) if rev else (t.x1, t.y1)
        p2 = (t.x1, t.y1) if rev else (t.x2, t.y2)
        if idx == 0:
            pts.append(p1)
        pts.append(p2)
    return pts


def run_angle_staircase(
    board: BoardModel,
    min_clearance: float = DEFAULT_MIN_CLEARANCE,
    micro_thresh: float = MICRO_STEP_THRESH,
    chamfer_dist: float = DEFAULT_CHAMFER,
    max_diff_len_delta: float = MAX_DIFF_LEN_DELTA,
) -> Dict[str, Any]:
    """Collapse collinear/micro-staircases and chamfer 90-degree corners."""
    txn = Transaction(board, min_clearance=min_clearance, pass_name="angle_staircase")
    details: List[Dict[str, Any]] = []
    chamfer = min(MAX_CHAMFER, max(MIN_CHAMFER, chamfer_dist))

    anchors_map = _build_anchor_index(board)

    # 1. Collinear collapse & micro-segment staircase collapse
    # Snapshot track objects per (net, layer) chain before mutations shift indices
    adj_map = NetGraph.build_adjacency(board, tol=NODE_SNAP_TOL)
    net_layers = sorted(adj_map.keys())

    phase1_chains: List[Tuple[str, str, List[Track], List[Tuple[float, float]]]] = []
    for net, layer in net_layers:
        chains = _extract_chains(board, net, layer, adj_map=adj_map, anchors_map=anchors_map)
        for chain in chains:
            if any(tid >= len(board.tracks) for tid, _ in chain):
                continue
            tracks = [board.tracks[tid] for tid, _ in chain]
            widths = {round(t.width, 4) for t in tracks}
            if len(widths) > 1:
                continue
            pts = _chain_points(board, chain)
            phase1_chains.append((net, layer, tracks, pts))

    for net, layer, tracks, pts in phase1_chains:
        is_diff = net in board.diff_pairs
        width = tracks[0].width

        # First collapse 3+ consecutive micro-segments (< micro_thresh)
        seg_lens = [
            pt_dist(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1])
            for i in range(len(pts) - 1)
        ]
        run_start: int | None = None
        changed = False
        i = 0
        while i < len(seg_lens):
            if seg_lens[i] < micro_thresh:
                if run_start is None:
                    run_start = i
            else:
                if run_start is not None and (i - run_start) >= 3:
                    rem_t = tracks[run_start:i]
                    new_pts = _octilinear_connect(pts[run_start], pts[i])
                    add_t = [
                        Track(
                            x1=snap_coord(new_pts[k][0]),
                            y1=snap_coord(new_pts[k][1]),
                            x2=snap_coord(new_pts[k + 1][0]),
                            y2=snap_coord(new_pts[k + 1][1]),
                            width=width,
                            layer=layer,
                            net=net,
                        )
                        for k in range(len(new_pts) - 1)
                        if pt_dist(new_pts[k][0], new_pts[k][1], new_pts[k + 1][0], new_pts[k + 1][1]) > 1e-4
                    ]
                    old_len = sum(t.length() for t in rem_t)
                    new_len = sum(t.length() for t in add_t)
                    if add_t and (not is_diff or abs(new_len - old_len) <= max_diff_len_delta):
                        ok, err, _ = txn.try_apply(
                            remove_tracks=rem_t,
                            add_tracks=add_t,
                            reason=f"staircase_collapse:{net}:{layer}",
                        )
                        details.append(
                            {
                                "kind": "staircase_collapse",
                                "net": net,
                                "layer": layer,
                                "status": "committed" if ok else "rolled_back",
                                "error": err,
                                "collapsed_segs": len(rem_t),
                            }
                        )
                        if ok:
                            changed = True
                            break
                run_start = None
            i += 1

        # Handle trailing micro-segment run
        if not changed and run_start is not None and (len(seg_lens) - run_start) >= 3:
            rem_t = tracks[run_start:len(seg_lens)]
            new_pts = _octilinear_connect(pts[run_start], pts[len(seg_lens)])
            add_t = [
                Track(
                    x1=snap_coord(new_pts[k][0]),
                    y1=snap_coord(new_pts[k][1]),
                    x2=snap_coord(new_pts[k + 1][0]),
                    y2=snap_coord(new_pts[k + 1][1]),
                    width=width,
                    layer=layer,
                    net=net,
                )
                for k in range(len(new_pts) - 1)
                if pt_dist(new_pts[k][0], new_pts[k][1], new_pts[k + 1][0], new_pts[k + 1][1]) > 1e-4
            ]
            old_len = sum(t.length() for t in rem_t)
            new_len = sum(t.length() for t in add_t)
            if add_t and (not is_diff or abs(new_len - old_len) <= max_diff_len_delta):
                ok, err, _ = txn.try_apply(
                    remove_tracks=rem_t,
                    add_tracks=add_t,
                    reason=f"staircase_collapse:{net}:{layer}",
                )
                details.append(
                    {
                        "kind": "staircase_collapse",
                        "net": net,
                        "layer": layer,
                        "status": "committed" if ok else "rolled_back",
                        "error": err,
                        "collapsed_segs": len(rem_t),
                    }
                )
                changed = changed or ok

        if changed:
            continue

        # Collapse collinear runs inside the chain
        j = 0
        while j < len(tracks) - 1:
            dx1 = pts[j + 1][0] - pts[j][0]
            dy1 = pts[j + 1][1] - pts[j][1]
            k = j + 1
            while k < len(tracks):
                dx2 = pts[k + 1][0] - pts[k][0]
                dy2 = pts[k + 1][1] - pts[k][1]
                if _angle_deg(dx1, dy1, dx2, dy2) <= 1.0:
                    k += 1
                else:
                    break
            if k - j >= 2:
                rem_t = tracks[j:k]
                merged = Track(
                    x1=snap_coord(pts[j][0]),
                    y1=snap_coord(pts[j][1]),
                    x2=snap_coord(pts[k][0]),
                    y2=snap_coord(pts[k][1]),
                    width=width,
                    layer=layer,
                    net=net,
                )
                ok, err, _ = txn.try_apply(
                    remove_tracks=rem_t,
                    add_tracks=[merged],
                    reason=f"collinear_collapse:{net}:{layer}",
                )
                details.append(
                    {
                        "kind": "collinear_collapse",
                        "net": net,
                        "layer": layer,
                        "status": "committed" if ok else "rolled_back",
                        "error": err,
                    }
                )
                if ok:
                    break
            j = k

    # 2. Chamfer 90-degree corners (rebuild adjacency once for phase 2)
    adj_map2 = NetGraph.build_adjacency(board, tol=NODE_SNAP_TOL)
    for net, layer in sorted(adj_map2.keys()):
        is_diff = net in board.diff_pairs
        chains = _extract_chains(board, net, layer, adj_map=adj_map2, anchors_map=anchors_map)
        for chain in chains:
            if any(tid >= len(board.tracks) for tid, _ in chain):
                continue
            pts = _chain_points(board, chain)
            chain_tracks = [board.tracks[tid] for tid, _ in chain]
            for i in range(len(chain_tracks) - 1):
                t1 = chain_tracks[i]
                t2 = chain_tracks[i + 1]
                if abs(t1.width - t2.width) > 0.01:
                    continue
                p_prev, p_mid, p_next = pts[i], pts[i + 1], pts[i + 2]
                v1x, v1y = p_prev[0] - p_mid[0], p_prev[1] - p_mid[1]
                v2x, v2y = p_next[0] - p_mid[0], p_next[1] - p_mid[1]
                l1 = math.hypot(v1x, v1y)
                l2 = math.hypot(v2x, v2y)
                if l1 <= 0.05 or l2 <= 0.05:
                    continue
                ang = _angle_deg(v1x, v1y, v2x, v2y)
                if not (85.0 <= ang <= 95.0):
                    continue

                d = min(chamfer, 0.45 * min(l1, l2))
                if d < 0.08:
                    continue
                delta_l = abs(d * (math.sqrt(2.0) - 2.0))
                if is_diff and delta_l > max_diff_len_delta:
                    details.append(
                        {
                            "kind": "chamfer_90",
                            "net": net,
                            "layer": layer,
                            "status": "skipped_diff_pair",
                            "delta_len": snap_coord(delta_l),
                        }
                    )
                    continue

                u1x, u1y = v1x / l1, v1y / l1
                u2x, u2y = v2x / l2, v2y / l2
                c1 = (snap_coord(p_mid[0] + u1x * d), snap_coord(p_mid[1] + u1y * d))
                c2 = (snap_coord(p_mid[0] + u2x * d), snap_coord(p_mid[1] + u2y * d))

                add_t = [
                    Track(snap_coord(p_prev[0]), snap_coord(p_prev[1]), c1[0], c1[1], t1.width, layer, net),
                    Track(c1[0], c1[1], c2[0], c2[1], t1.width, layer, net),
                    Track(c2[0], c2[1], snap_coord(p_next[0]), snap_coord(p_next[1]), t2.width, layer, net),
                ]
                ok, err, _ = txn.try_apply(
                    remove_tracks=[t1, t2],
                    add_tracks=add_t,
                    reason=f"chamfer_90:{net}:{layer}",
                )
                details.append(
                    {
                        "kind": "chamfer_90",
                        "net": net,
                        "layer": layer,
                        "status": "committed" if ok else "rolled_back",
                        "error": err,
                        "chamfer_mm": snap_coord(d),
                    }
                )
                if ok:
                    break

    # 3. Convert remaining non-octilinear segments using symmetric 3-segment
    #    V-45°-V / H-45°-H fan-outs (preferred on pad-to-pad fanouts) and
    #    2-segment doglegs (fallback / non-pad-to-pad primary).
    #    Paired diff-pair legs are converted atomically in a single Transaction
    #    so mirror-symmetric geometry preserves 0.000 mm added skew.
    pad_anchors = _build_pad_anchor_index(board)
    bad_tracks: List[Track] = []
    for t in list(board.tracks):
        if not is_bad_angle_segment(t):
            continue
        adx = abs(t.x2 - t.x1)
        ady = abs(t.y2 - t.y1)
        if min(adx, ady) <= 0.02 or max(adx, ady) <= min(adx, ady) + 0.02:
            continue
        bad_tracks.append(t)

    processed_ids: Set[int] = set()
    for t in bad_tracks:
        if id(t) in processed_ids:
            continue
        t_pads = pad_anchors.get((t.net, t.layer), set())
        t_is_p2p = node_key(t.x1, t.y1) in t_pads and node_key(t.x2, t.y2) in t_pads

        # Look for a matching diff-pair partner non-octilinear segment
        partner: Track | None = None
        if t.net in board.diff_pairs:
            dp_info = board.diff_pairs[t.net]
            partner_net = dp_info.get("n", "") if dp_info.get("role") == "p" else dp_info.get("p", "")
            adx_t = abs(t.x2 - t.x1)
            ady_t = abs(t.y2 - t.y1)
            for cand in bad_tracks:
                if id(cand) in processed_ids or id(cand) == id(t):
                    continue
                if cand.net != partner_net or cand.layer != t.layer:
                    continue
                if abs(cand.width - t.width) > 0.01:
                    continue
                if abs(abs(cand.x2 - cand.x1) - adx_t) <= 0.05 and abs(abs(cand.y2 - cand.y1) - ady_t) <= 0.05:
                    partner = cand
                    break

        if partner is not None:
            p_pads = pad_anchors.get((partner.net, partner.layer), set())
            p_is_p2p = node_key(partner.x1, partner.y1) in p_pads and node_key(partner.x2, partner.y2) in p_pads
            prefer_3seg = t_is_p2p or p_is_p2p

            cand_list_3: List[Tuple[str, float | None, List[Track], List[Track]]] = []
            for frac in FANOUT_FRACTIONS:
                s1 = _symmetric_3seg_fanout(t, frac)
                s2 = _symmetric_3seg_fanout(partner, frac)
                if s1 and s2:
                    cand_list_3.append(("fanout_3seg_pair", frac, s1, s2))

            cand_list_2: List[Tuple[str, float | None, List[Track], List[Track]]] = []
            d1_list = _dogleg_2seg_candidates(t)
            d2_list = _dogleg_2seg_candidates(partner)
            for d1, d2 in zip(d1_list, d2_list):
                cand_list_2.append(("dogleg_2seg_pair", None, d1, d2))

            ordered_pairs = (cand_list_3 + cand_list_2) if prefer_3seg else (cand_list_2 + cand_list_3)
            applied = False
            last_err: str | None = None
            for kind, frac, s1, s2 in ordered_pairs:
                ok, err, _ = txn.try_apply(
                    remove_tracks=[t, partner],
                    add_tracks=s1 + s2,
                    reason=f"{kind}:{t.net}+{partner.net}:{t.layer}:frac={frac}",
                )
                if ok:
                    processed_ids.add(id(t))
                    processed_ids.add(id(partner))
                    details.append(
                        {
                            "kind": kind,
                            "net": f"{t.net},{partner.net}",
                            "layer": t.layer,
                            "status": "committed",
                            "frac": frac,
                        }
                    )
                    applied = True
                    break
                last_err = err
            if not applied:
                details.append(
                    {
                        "kind": "fanout_3seg_pair" if prefer_3seg else "dogleg_2seg_pair",
                        "net": f"{t.net},{partner.net}",
                        "layer": t.layer,
                        "status": "rolled_back",
                        "error": last_err,
                    }
                )
            continue

        # Single segment (non-paired or unmatched partner)
        cand_3: List[Tuple[str, float | None, List[Track]]] = []
        for frac in FANOUT_FRACTIONS:
            segs = _symmetric_3seg_fanout(t, frac)
            if segs:
                cand_3.append(("fanout_3seg", frac, segs))
        cand_2: List[Tuple[str, float | None, List[Track]]] = [
            ("dogleg_2seg", None, segs) for segs in _dogleg_2seg_candidates(t)
        ]
        ordered = (cand_3 + cand_2) if t_is_p2p else (cand_2 + cand_3)
        applied = False
        last_err = None
        for kind, frac, segs in ordered:
            ok, err, _ = txn.try_apply(
                remove_tracks=[t],
                add_tracks=segs,
                reason=f"{kind}:{t.net}:{t.layer}:frac={frac}",
            )
            if ok:
                processed_ids.add(id(t))
                details.append(
                    {
                        "kind": kind,
                        "net": t.net,
                        "layer": t.layer,
                        "status": "committed",
                        "frac": frac,
                    }
                )
                applied = True
                break
            last_err = err
        if not applied:
            details.append(
                {
                    "kind": "fanout_3seg" if t_is_p2p else "dogleg_2seg",
                    "net": t.net,
                    "layer": t.layer,
                    "status": "rolled_back",
                    "error": last_err,
                }
            )

    res = txn.stats()
    res["patches"] = txn.patches
    res["details"] = details
    return res
