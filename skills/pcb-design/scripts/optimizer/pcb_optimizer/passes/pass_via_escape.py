"""Via escape (drill-in-pad) and redundant close-via elimination pass.

1. Detects drill-in-pad vias where via center is within
   `pad_radius + via_radius + 0.15 mm` of a same-net SMD pad.
   CRITICAL ANTI-LOOP RULE: Before adding an escape stub from pad center to
   the new via position, removes/re-terminates any existing same-layer stub
   connecting the pad to the old via, so it NEVER creates a closed loop or
   same-net overlap. Skips diff-pair vias unless length delta <= 0.02 mm.

2. Detects `close_redundant_via`: two same-net vias < 1.50 mm apart on the
   same layer span, and eliminates the redundant one via Transaction if
   3D pad connectivity holds.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Tuple

from ..pcb_opt_core import (
    DEFAULT_MIN_CLEARANCE,
    BoardModel,
    Pad,
    SpatialGrid,
    Track,
    Transaction,
    Via,
    layers_overlap,
    pt_dist,
    snap_coord,
)

VIA_PAD_MARGIN = 0.15
REDUNDANT_VIA_DIST = 1.50
MAX_DIFF_LEN_DELTA = 0.02
ENDPOINT_TOUCH_TOL = 0.05

ESCAPE_DIRS: List[Tuple[float, float]] = [
    (1.0, 0.0),
    (-1.0, 0.0),
    (0.0, 1.0),
    (0.0, -1.0),
    (math.sqrt(0.5), math.sqrt(0.5)),
    (math.sqrt(0.5), -math.sqrt(0.5)),
    (-math.sqrt(0.5), math.sqrt(0.5)),
    (-math.sqrt(0.5), -math.sqrt(0.5)),
]


def find_drill_in_pad_vias(
    board: BoardModel, margin: float = VIA_PAD_MARGIN
) -> List[Tuple[int, int]]:
    """Return list of (via_idx, pad_idx) violating via-to-same-net-SMD-pad spacing."""
    smd_pads_by_net: Dict[str, List[Tuple[int, Pad]]] = {}
    for pi, p in enumerate(board.pads):
        if p.is_smd():
            smd_pads_by_net.setdefault(p.net, []).append((pi, p))
    hits: List[Tuple[int, int]] = []
    for vi, v in enumerate(board.vias):
        cand_pads = smd_pads_by_net.get(v.net)
        if not cand_pads:
            continue
        for pi, p in cand_pads:
            if not layers_overlap([p.layer], v.layers):
                continue
            thresh = p.radius() + v.radius + margin
            if pt_dist(v.x, v.y, p.x, p.y) < thresh - 1e-6:
                hits.append((vi, pi))
                break
    return hits


def _build_reterminated_tracks(
    board: BoardModel,
    old_via: Via,
    new_x: float,
    new_y: float,
    pad: Pad,
    default_width: float = 0.2,
    tracks_for_net: Optional[List[Track]] = None,
) -> Tuple[List[Track], List[Track]]:
    """Build (remove_tracks, add_tracks) for moving `old_via` to `(new_x, new_y)`.

    Enforces the anti-loop rule: any existing same-layer stub connecting `pad`
    to `old_via` is removed and replaced with a single escape stub from pad
    center to `(new_x, new_y)`. Any other track ending at `old_via` is cleanly
    re-terminated to `(new_x, new_y)`.
    """
    rem_tracks: List[Track] = []
    add_tracks: List[Track] = []
    stub_width = default_width
    touch_tol = max(ENDPOINT_TOUCH_TOL, old_via.radius + 0.02)
    pad_touch_tol = max(ENDPOINT_TOUCH_TOL, pad.radius() + 0.05)

    has_pad_layer_stub = False
    src_tracks = tracks_for_net if tracks_for_net is not None else board.tracks

    for t in src_tracks:
        if t.net != old_via.net or not layers_overlap([t.layer], old_via.layers):
            continue
        d1_via = pt_dist(t.x1, t.y1, old_via.x, old_via.y)
        d2_via = pt_dist(t.x2, t.y2, old_via.x, old_via.y)
        d1_pad = pt_dist(t.x1, t.y1, pad.x, pad.y)
        d2_pad = pt_dist(t.x2, t.y2, pad.x, pad.y)

        # Case 1: Existing stub directly connecting pad to old via -> REMOVE
        if t.layer == pad.layer and (
            (d1_pad <= pad_touch_tol and d2_via <= touch_tol)
            or (d2_pad <= pad_touch_tol and d1_via <= touch_tol)
        ):
            rem_tracks.append(t)
            stub_width = t.width
            continue

        # Case 2: Other track ending at old via -> RE-TERMINATE to new via
        if d1_via <= touch_tol and d2_via > touch_tol:
            rem_tracks.append(t)
            stub_width = t.width if t.layer == pad.layer else stub_width
            if pt_dist(new_x, new_y, t.x2, t.y2) > 1e-4:
                add_tracks.append(
                    Track(
                        x1=snap_coord(new_x),
                        y1=snap_coord(new_y),
                        x2=snap_coord(t.x2),
                        y2=snap_coord(t.y2),
                        width=t.width,
                        layer=t.layer,
                        net=t.net,
                    )
                )
                if t.layer == pad.layer and d2_pad <= pad_touch_tol:
                    has_pad_layer_stub = True
        elif d2_via <= touch_tol and d1_via > touch_tol:
            rem_tracks.append(t)
            stub_width = t.width if t.layer == pad.layer else stub_width
            if pt_dist(t.x1, t.y1, new_x, new_y) > 1e-4:
                add_tracks.append(
                    Track(
                        x1=snap_coord(t.x1),
                        y1=snap_coord(t.y1),
                        x2=snap_coord(new_x),
                        y2=snap_coord(new_y),
                        width=t.width,
                        layer=t.layer,
                        net=t.net,
                    )
                )
                if t.layer == pad.layer and d1_pad <= pad_touch_tol:
                    has_pad_layer_stub = True

    # Add single clean escape stub from pad center to new via position
    if not has_pad_layer_stub and pt_dist(pad.x, pad.y, new_x, new_y) > 1e-4:
        add_tracks.append(
            Track(
                x1=snap_coord(pad.x),
                y1=snap_coord(pad.y),
                x2=snap_coord(new_x),
                y2=snap_coord(new_y),
                width=stub_width,
                layer=pad.layer,
                net=old_via.net,
            )
        )

    return rem_tracks, add_tracks


def _find_redundant_via_pairs(
    board: BoardModel, max_dist: float = REDUNDANT_VIA_DIST
) -> List[Tuple[int, int]]:
    groups: Dict[Tuple[str, Tuple[str, ...]], List[int]] = {}
    for i, v in enumerate(board.vias):
        key = (v.net, v.layer_span())
        groups.setdefault(key, []).append(i)
    pairs: List[Tuple[int, int]] = []
    thresh = max_dist - 1e-6
    for idxs in groups.values():
        m = len(idxs)
        for a in range(m):
            i = idxs[a]
            vi = board.vias[i]
            for b in range(a + 1, m):
                j = idxs[b]
                vj = board.vias[j]
                if pt_dist(vi.x, vi.y, vj.x, vj.y) < thresh:
                    pairs.append((i, j))
    return pairs


def run_via_escape(
    board: BoardModel,
    min_clearance: float = DEFAULT_MIN_CLEARANCE,
    margin: float = VIA_PAD_MARGIN,
    redundant_dist: float = REDUNDANT_VIA_DIST,
    max_diff_len_delta: float = MAX_DIFF_LEN_DELTA,
) -> Dict[str, Any]:
    """Escape drill-in-pad vias and merge/eliminate close redundant vias."""
    txn = Transaction(board, min_clearance=min_clearance, pass_name="via_escape")
    details: List[Dict[str, Any]] = []

    # Part A: Drill-in-pad escape
    dip_hits = find_drill_in_pad_vias(board, margin=margin)
    dip_items = [(board.vias[vi], board.pads[pi]) for vi, pi in dip_hits]

    for old_via, pad in dip_items:
        is_diff = old_via.net in board.diff_pairs
        min_dist = pad.radius() + old_via.radius + max(margin, min_clearance) + 0.02
        moved = False
        net_tracks = txn._affected_tracks_snapshot({old_via.net})

        # Pick direction away from pad center first if via is offset
        dirs = list(ESCAPE_DIRS)
        ovx, ovy = old_via.x - pad.x, old_via.y - pad.y
        if math.hypot(ovx, ovy) > 1e-4:
            dirs.sort(
                key=lambda d: -(d[0] * ovx + d[1] * ovy) / math.hypot(ovx, ovy)
            )

        for step_idx in range(8):
            dist = min_dist + step_idx * 0.15
            for dx, dy in dirs:
                nx = snap_coord(pad.x + dx * dist)
                ny = snap_coord(pad.y + dy * dist)
                new_via = Via(
                    x=nx,
                    y=ny,
                    diameter=old_via.diameter,
                    drill=old_via.drill,
                    net=old_via.net,
                    layers=list(old_via.layers),
                )
                ok_clr, _c, _b = txn.grid.check_via_clearance(
                    new_via, board, min_clr=min_clearance,
                    tracks_store=txn._id_to_track, vias_store=txn._id_to_via,
                )
                if not ok_clr:
                    continue

                rem_t, add_t = _build_reterminated_tracks(
                    board, old_via, nx, ny, pad, tracks_for_net=net_tracks
                )
                if is_diff:
                    old_len = sum(t.length() for t in rem_t)
                    new_len = sum(t.length() for t in add_t)
                    if abs(new_len - old_len) > max_diff_len_delta:
                        continue

                ok, err, _patch = txn.try_apply(
                    remove_tracks=rem_t,
                    add_tracks=add_t,
                    move_vias=[(old_via, new_via)],
                    reason=f"via_escape:{old_via.net}:{pad.ref}.{pad.pin}",
                )
                if ok:
                    moved = True
                    details.append(
                        {
                            "kind": "via_escape",
                            "net": old_via.net,
                            "pad": f"{pad.ref}.{pad.pin}",
                            "status": "committed",
                            "new_pos": [nx, ny],
                        }
                    )
                    break
            if moved:
                break

        if not moved:
            if is_diff:
                details.append(
                    {
                        "kind": "via_escape",
                        "net": old_via.net,
                        "pad": f"{pad.ref}.{pad.pin}",
                        "status": "skipped_diff_pair",
                    }
                )
            else:
                txn.attempted += 1
                txn.rolled_back += 1
                details.append(
                    {
                        "kind": "via_escape",
                        "net": old_via.net,
                        "pad": f"{pad.ref}.{pad.pin}",
                        "status": "no_clear_escape",
                    }
                )

    # Part B: Close redundant via elimination
    redundant_pairs = _find_redundant_via_pairs(board, max_dist=redundant_dist)
    pair_objs = [(board.vias[i], board.vias[j]) for i, j in redundant_pairs]
    removed_via_keys = set()

    for keep_v, drop_v in pair_objs:
        drop_key = (drop_v.net, round(drop_v.x, 4), round(drop_v.y, 4))
        keep_key = (keep_v.net, round(keep_v.x, 4), round(keep_v.y, 4))
        if drop_key in removed_via_keys or keep_key in removed_via_keys:
            continue

        # Re-terminate tracks touching drop_v to keep_v (only on drop_v.net)
        rem_t: List[Track] = []
        add_t: List[Track] = []
        touch_tol = max(ENDPOINT_TOUCH_TOL, drop_v.radius + 0.02)
        keep_tol = max(ENDPOINT_TOUCH_TOL, keep_v.radius + 0.02)
        net_tracks = txn._affected_tracks_snapshot({drop_v.net})
        for t in net_tracks:
            if not layers_overlap([t.layer], drop_v.layers):
                continue
            d1_drop = pt_dist(t.x1, t.y1, drop_v.x, drop_v.y)
            d2_drop = pt_dist(t.x2, t.y2, drop_v.x, drop_v.y)
            d1_keep = pt_dist(t.x1, t.y1, keep_v.x, keep_v.y)
            d2_keep = pt_dist(t.x2, t.y2, keep_v.x, keep_v.y)
            if (d1_drop <= touch_tol and d2_keep <= keep_tol) or (
                d2_drop <= touch_tol and d1_keep <= keep_tol
            ):
                rem_t.append(t)
                continue
            if d1_drop <= touch_tol:
                rem_t.append(t)
                if pt_dist(keep_v.x, keep_v.y, t.x2, t.y2) > 1e-4:
                    add_t.append(
                        Track(
                            x1=snap_coord(keep_v.x),
                            y1=snap_coord(keep_v.y),
                            x2=snap_coord(t.x2),
                            y2=snap_coord(t.y2),
                            width=t.width,
                            layer=t.layer,
                            net=t.net,
                        )
                    )
            elif d2_drop <= touch_tol:
                rem_t.append(t)
                if pt_dist(t.x1, t.y1, keep_v.x, keep_v.y) > 1e-4:
                    add_t.append(
                        Track(
                            x1=snap_coord(t.x1),
                            y1=snap_coord(t.y1),
                            x2=snap_coord(keep_v.x),
                            y2=snap_coord(keep_v.y),
                            width=t.width,
                            layer=t.layer,
                            net=t.net,
                        )
                    )

        ok, err, _patch = txn.try_apply(
            remove_tracks=rem_t,
            add_tracks=add_t,
            remove_vias=[drop_v],
            require_connectivity=True,
            reason=f"close_redundant_via:{drop_v.net}",
        )
        if ok:
            removed_via_keys.add(drop_key)
        details.append(
            {
                "kind": "close_redundant_via",
                "net": drop_v.net,
                "status": "committed" if ok else "rolled_back",
                "error": err,
            }
        )

    res = txn.stats()
    res["patches"] = txn.patches
    res["details"] = details
    return res
