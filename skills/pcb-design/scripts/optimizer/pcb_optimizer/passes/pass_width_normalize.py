"""Trace width anomaly ("capsule") removal and safe narrow-power step-up pass.

Part A — Isolated Width-Anomaly ("Capsule") Removal:
    In any degree-2 chain on (net, layer) with no pad/via on interior vertices,
    finds 1-2 consecutive short segments (total length <= 1.0 mm) whose width
    differs from both adjacent neighbors where abs(w_prev - w_next) <= 0.02 mm
    (e.g., 0.120 -> 0.250 -> 0.120). Replaces with w_prev via Transaction.

Part B — Safe Narrow-Power Step-Up:
    For power nets (or nets whose nominal/max width >= 0.25 mm), tries widening
    narrow segments (w < w_nom - 0.05 mm) that do not directly touch a fine-pitch
    SMD pad (min(pad.w, pad.h) < target_w) up to their neighbor's width (or
    w_nom). Commits strictly when exact OBB pad & track/via clearances pass.
"""

from __future__ import annotations

from collections import defaultdict
from typing import Any, Dict, List, Set, Tuple, Union

from ..pcb_opt_core import (
    DEFAULT_MIN_CLEARANCE,
    BoardModel,
    Pad,
    Track,
    Transaction,
    Via,
    is_power_net,
    snap_coord,
)
from .pass_stub_prune import (
    ENDPOINT_SNAP_TOL,
    PAD_ANCHOR_TOL,
    _cluster_endpoints,
    _is_anchored_to_pad_or_via,
)

WIDTH_MATCH_TOL = 0.02
MAX_CAPSULE_LEN = 1.0
MAX_CAPSULE_SEGS = 2
POWER_NOM_THRESH = 0.25
POWER_STEP_DIFF_THRESH = 0.05


def _extract_degree2_chains(
    segs: List[Track],
    layer: str,
    net_pads: List[Pad],
    net_vias: List[Via],
) -> List[List[Track]]:
    """Extract ordered degree-2 chains of Track objects with no interior pad/via."""
    if len(segs) < 3:
        return []
    seg_clusters, cluster_eps, cluster_pos = _cluster_endpoints(segs, ENDPOINT_SNAP_TOL)

    def is_interior(cid: int) -> bool:
        if len(cluster_eps[cid]) != 2:
            return False
        px, py = cluster_pos[cid]
        return not _is_anchored_to_pad_or_via(px, py, layer, net_pads, net_vias, PAD_ANCHOR_TOL, PAD_ANCHOR_TOL)

    visited: Set[int] = set()
    chains: List[List[Track]] = []

    for i in range(len(segs)):
        if i in visited:
            continue
        c1, c2 = seg_clusters[i]
        if c1 == c2:
            visited.add(i)
            continue

        back: List[int] = []
        seen_local = {i}
        cur_cid, cur_seg = c1, i
        while is_interior(cur_cid):
            eps = cluster_eps[cur_cid]
            nxt = eps[0][0] if eps[1][0] == cur_seg else eps[1][0]
            if nxt in seen_local:
                break
            seen_local.add(nxt)
            back.append(nxt)
            nc1, nc2 = seg_clusters[nxt]
            cur_cid = nc2 if nc1 == cur_cid else nc1
            cur_seg = nxt

        fwd: List[int] = []
        cur_cid, cur_seg = c2, i
        while is_interior(cur_cid):
            eps = cluster_eps[cur_cid]
            nxt = eps[0][0] if eps[1][0] == cur_seg else eps[1][0]
            if nxt in seen_local:
                break
            seen_local.add(nxt)
            fwd.append(nxt)
            nc1, nc2 = seg_clusters[nxt]
            cur_cid = nc2 if nc1 == cur_cid else nc1
            cur_seg = nxt

        chain_idxs = list(reversed(back)) + [i] + fwd
        for si in chain_idxs:
            visited.add(si)
        if len(chain_idxs) >= 3:
            chains.append([segs[si] for si in chain_idxs])

    return chains


def _touches_fine_pitch_smd(
    t: Track, net_pads: List[Pad], target_w: float, tol: float = PAD_ANCHOR_TOL
) -> bool:
    for p in net_pads:
        if not p.is_smd() or not p.covers_layer(t.layer):
            continue
        if min(p.width, p.height) < target_w - 1e-4:
            if p.distance_to_point(t.x1, t.y1) <= tol or p.distance_to_point(t.x2, t.y2) <= tol:
                return True
    return False


def run_width_normalize(
    board_or_tx: Union[BoardModel, Transaction],
    min_clearance: float = DEFAULT_MIN_CLEARANCE,
    enable_power_stepup: bool = True,
) -> Dict[str, Any]:
    """Remove isolated capsule width anomalies (Part A) and step up narrow power segments (Part B)."""
    if isinstance(board_or_tx, Transaction):
        txn = board_or_tx
        board = txn.board
    else:
        board = board_or_tx
        txn = Transaction(board, min_clearance=min_clearance, pass_name="width_normalize")

    details: List[Dict[str, Any]] = []

    pads_by_net: Dict[str, List[Pad]] = defaultdict(list)
    for p in board.pads:
        pads_by_net[p.net].append(p)
    vias_by_net: Dict[str, List[Via]] = defaultdict(list)
    for v in board.vias:
        vias_by_net[v.net].append(v)

    grouped: Dict[Tuple[str, str], List[Track]] = defaultdict(list)
    for t in board.tracks:
        grouped[(t.net, t.layer)].append(t)

    # ------------------------------------------------------------------
    # Part A: Isolated Width-Anomaly ("Capsule") Removal
    # ------------------------------------------------------------------
    for (net, layer), segs in sorted(grouped.items()):
        net_pads = pads_by_net.get(net, [])
        net_vias = vias_by_net.get(net, [])
        chains = _extract_degree2_chains(segs, layer, net_pads, net_vias)
        for chain in chains:
            changed = True
            while changed:
                changed = False
                n = len(chain)
                for span in (1, 2):
                    if span > MAX_CAPSULE_SEGS or n < span + 2:
                        continue
                    for i in range(1, n - span):
                        w_prev = chain[i - 1].width
                        w_next = chain[i + span].width
                        if abs(w_prev - w_next) > WIDTH_MATCH_TOL:
                            continue
                        mid_segs = chain[i : i + span]
                        total_len = sum(t.length() for t in mid_segs)
                        if total_len > MAX_CAPSULE_LEN:
                            continue
                        if all(abs(t.width - w_prev) <= WIDTH_MATCH_TOL for t in mid_segs):
                            continue
                        if not any(abs(t.width - w_prev) > WIDTH_MATCH_TOL for t in mid_segs):
                            continue
                        target_w = snap_coord(w_prev)
                        mods = [(t, target_w) for t in mid_segs if abs(t.width - target_w) > 1e-4]
                        if not mods:
                            continue
                        ok, err, _ = txn.try_apply(
                            modify_widths=mods,
                            reason=f"capsule_width_norm:{net}:{layer}",
                        )
                        details.append({
                            "kind": "capsule_width_norm",
                            "net": net,
                            "layer": layer,
                            "span": span,
                            "old_widths": [round(t.width, 4) for t, _ in mods] if not ok else [None],
                            "new_width": target_w,
                            "status": "committed" if ok else "rolled_back",
                            "error": err,
                        })
                        if ok:
                            changed = True
                            break
                    if changed:
                        break

    # ------------------------------------------------------------------
    # Part B: Safe Narrow-Power Step-Up (with descending backoff ladder & propagation)
    # ------------------------------------------------------------------
    if enable_power_stepup:
        net_max_w: Dict[str, float] = defaultdict(float)
        for t in board.tracks:
            if t.width > net_max_w[t.net]:
                net_max_w[t.net] = t.width

        for _prop_round in range(3):
            round_changed = False
            for (net, layer), segs in sorted(grouped.items()):
                w_nom = net_max_w.get(net, 0.0)
                if not (is_power_net(net) or w_nom >= POWER_NOM_THRESH):
                    continue
                if w_nom < POWER_NOM_THRESH:
                    continue
                net_pads = pads_by_net.get(net, [])
                net_vias = vias_by_net.get(net, [])
                chains = _extract_degree2_chains(segs, layer, net_pads, net_vias)
                for chain in chains:
                    for i, t in enumerate(chain):
                        if t.width >= w_nom - POWER_STEP_DIFF_THRESH:
                            continue
                        nbr_widths: List[float] = []
                        has_both_nbrs = i > 0 and i + 1 < len(chain)
                        if i > 0:
                            nbr_widths.append(chain[i - 1].width)
                        if i + 1 < len(chain):
                            nbr_widths.append(chain[i + 1].width)
                        nbr_w = max(nbr_widths) if nbr_widths else t.width
                        is_short_mid = has_both_nbrs and t.length() <= MAX_CAPSULE_LEN
                        # Descending backoff ladder: try w_nom, neighbor_w, then standard steps
                        raw_ladder = [w_nom, nbr_w, 0.40, 0.35, 0.30, 0.25, 0.20, 0.16]
                        candidates = sorted(
                            {
                                snap_coord(w)
                                for w in raw_ladder
                                if snap_coord(w) > t.width + WIDTH_MATCH_TOL
                                and snap_coord(w) <= w_nom + 1e-4
                            },
                            reverse=True,
                        )
                        if is_short_mid:
                            # Anti-bulge guard: never widen a short interior segment above its neighbors
                            candidates = [
                                w_cand
                                for w_cand in candidates
                                if w_cand <= nbr_w + WIDTH_MATCH_TOL
                            ]
                        if not candidates:
                            continue
                        committed = False
                        last_err = None
                        last_target = candidates[0]
                        for target_w in candidates:
                            last_target = target_w
                            if _touches_fine_pitch_smd(t, net_pads, target_w):
                                last_err = "fine_pitch_smd"
                                continue
                            ok, err, _ = txn.try_apply(
                                modify_widths=[(t, target_w)],
                                reason=f"power_width_stepup:{net}:{layer}",
                            )
                            if ok:
                                details.append({
                                    "kind": "power_width_stepup",
                                    "net": net,
                                    "layer": layer,
                                    "new_width": target_w,
                                    "status": "committed",
                                    "error": None,
                                })
                                committed = True
                                round_changed = True
                                break
                            last_err = err
                        if not committed:
                            details.append({
                                "kind": "power_width_stepup",
                                "net": net,
                                "layer": layer,
                                "new_width": last_target,
                                "status": "rolled_back",
                                "error": last_err,
                            })
            if not round_changed:
                break

    res = txn.stats()
    res["patches"] = txn.patches
    res["details"] = details
    return res
