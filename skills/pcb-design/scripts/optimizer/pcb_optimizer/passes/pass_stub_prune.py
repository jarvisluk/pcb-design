"""Dangling stub and redundant parallel mini-branch pruning pass.

Part A — Dangling Stub Pruning:
    Iteratively finds degree-1 endpoints (within 0.02 mm snap) on (net, layer)
    that are not anchored to any same-net pad (<= 0.05 mm), not anchored to any
    same-net via (<= via.od/2 + 0.05 mm), and not touching the interior of any
    other same-net track on the same layer (<= (w1+w2)/2 + 0.02 mm). Removes
    dangling segments until convergence so multi-segment stubs peel back fully.

Part B — Redundant Parallel Mini-Branch Pruning:
    Finds degree-2 chains (1..12 segments, total length <= 6.0 mm) on
    (net, layer) with no same-net pads or vias along their interior vertices
    (<= 0.05 mm), whose two endpoints touch junctions, pads/vias, or the copper
    interior of another same-net track on the same layer. Removes the chain
    transactionally if connectivity across all remaining same-net copper
    (pads, vias, and tracks, including mid-segment touches) is preserved.
"""

from __future__ import annotations

import math
from collections import defaultdict, deque
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple, Union

from ..pcb_opt_core import (
    DEFAULT_MIN_CLEARANCE,
    BoardModel,
    Pad,
    Track,
    Transaction,
    Via,
    layers_overlap,
    point_to_seg_dist,
    pt_dist,
)

ENDPOINT_SNAP_TOL = 0.02
PAD_ANCHOR_TOL = 0.10
VIA_ANCHOR_TOL = 0.10
TRACK_TOUCH_TOL = 0.02
MAX_BRANCH_SEGS = 12
MAX_BRANCH_LEN = 6.0


def _cluster_endpoints(
    segs: Sequence[Track], snap_tol: float = ENDPOINT_SNAP_TOL
) -> Tuple[List[Tuple[int, int]], Dict[int, List[Tuple[int, int]]], Dict[int, Tuple[float, float]]]:
    """Cluster endpoints of `segs` within Euclidean `snap_tol`.

    Returns:
        seg_clusters: list of (c1, c2) cluster IDs for each segment.
        cluster_eps: map cluster_id -> list of (seg_idx, end_idx in {0, 1}).
        cluster_pos: map cluster_id -> average (x, y) position.
    """
    n = len(segs)
    if n == 0:
        return [], {}, {}

    n_ep = 2 * n
    parent = list(range(n_ep))

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    inv = 1.0 / max(snap_tol, 1e-6)
    tol_sq = snap_tol * snap_tol
    buckets: Dict[Tuple[int, int], List[Tuple[float, float, int]]] = {}
    coords: List[Tuple[float, float]] = []

    for i, t in enumerate(segs):
        for ei, (px, py) in ((0, (t.x1, t.y1)), (1, (t.x2, t.y2))):
            eid = 2 * i + ei
            coords.append((px, py))
            cx = math.floor(px * inv)
            cy = math.floor(py * inv)
            for ox_c in (-1, 0, 1):
                for oy_c in (-1, 0, 1):
                    nbrs = buckets.get((cx + ox_c, cy + oy_c))
                    if not nbrs:
                        continue
                    for ox, oy, oid in nbrs:
                        dx = px - ox
                        dy = py - oy
                        if dx * dx + dy * dy <= tol_sq:
                            ra, rb = find(eid), find(oid)
                            if ra != rb:
                                parent[ra] = rb
            b = buckets.get((cx, cy))
            if b is None:
                buckets[(cx, cy)] = [(px, py, eid)]
            else:
                b.append((px, py, eid))

    root_to_cid: Dict[int, int] = {}
    seg_clusters: List[Tuple[int, int]] = []
    cluster_eps: Dict[int, List[Tuple[int, int]]] = defaultdict(list)
    cluster_sums: Dict[int, List[float]] = defaultdict(lambda: [0.0, 0.0, 0.0])

    for i in range(n):
        cids: List[int] = []
        for ei in (0, 1):
            eid = 2 * i + ei
            r = find(eid)
            cid = root_to_cid.get(r)
            if cid is None:
                cid = len(root_to_cid)
                root_to_cid[r] = cid
            cluster_eps[cid].append((i, ei))
            px, py = coords[eid]
            cs = cluster_sums[cid]
            cs[0] += px
            cs[1] += py
            cs[2] += 1.0
            cids.append(cid)
        seg_clusters.append((cids[0], cids[1]))

    cluster_pos = {
        cid: (s[0] / s[2], s[1] / s[2]) for cid, s in cluster_sums.items()
    }
    return seg_clusters, cluster_eps, cluster_pos


def _is_anchored_to_pad_or_via(
    x: float,
    y: float,
    layer: str,
    pads: Sequence[Pad],
    vias: Sequence[Via],
    pad_tol: float = PAD_ANCHOR_TOL,
    via_tol: float = VIA_ANCHOR_TOL,
) -> bool:
    for p in pads:
        if p.covers_layer(layer) and p.distance_to_point(x, y) <= pad_tol:
            return True
    for v in vias:
        if layers_overlap([layer], v.layers) and pt_dist(x, y, v.x, v.y) <= v.radius + via_tol:
            return True
    return False


def _would_orphan_via_on_layer(
    removed_tracks: Sequence[Track],
    layer: str,
    layer_segs: Sequence[Track],
    net_vias: Sequence[Via],
    via_tol: float = VIA_ANCHOR_TOL,
) -> bool:
    """Return True if removing `removed_tracks` leaves any same-net via with 0 tracks on `layer`."""
    if not net_vias:
        return False
    removed_ids = {id(t) for t in removed_tracks}
    for v in net_vias:
        if not layers_overlap([layer], v.layers):
            continue
        touched_removed = any(
            point_to_seg_dist(v.x, v.y, t.x1, t.y1, t.x2, t.y2) <= v.radius + t.width * 0.5 + via_tol
            for t in removed_tracks
        )
        if not touched_removed:
            continue
        still_connected = any(
            id(o) not in removed_ids
            and point_to_seg_dist(v.x, v.y, o.x1, o.y1, o.x2, o.y2) <= v.radius + o.width * 0.5 + via_tol
            for o in layer_segs
        )
        if not still_connected:
            return True
    return False


def _touches_other_track_interior(
    x: float,
    y: float,
    width: float,
    segs: Sequence[Track],
    exclude_indices: Set[int],
    tol: float = TRACK_TOUCH_TOL,
) -> bool:
    for idx, o in enumerate(segs):
        if idx in exclude_indices:
            continue
        thresh = (width + o.width) * 0.5 + tol
        if (
            x < min(o.x1, o.x2) - thresh
            or x > max(o.x1, o.x2) + thresh
            or y < min(o.y1, o.y2) - thresh
            or y > max(o.y1, o.y2) + thresh
        ):
            continue
        if point_to_seg_dist(x, y, o.x1, o.y1, o.x2, o.y2) <= thresh:
            return True
    return False


CELL_SIZE = 2.0
_MAX_INDEX_CELLS = 256


class _NetCopperIndex:
    """Cached 2D spatial-bucketed copper index for a single net."""

    def __init__(
        self,
        net_tracks: Sequence[Track],
        net_pads: Sequence[Pad],
        net_vias: Sequence[Via],
        cell_size: float = CELL_SIZE,
        snap_tol: float = ENDPOINT_SNAP_TOL,
        pad_tol: float = PAD_ANCHOR_TOL,
        via_tol: float = VIA_ANCHOR_TOL,
        touch_tol: float = TRACK_TOUCH_TOL,
    ) -> None:
        self.tracks: List[Track] = list(net_tracks)
        self.pads: List[Pad] = list(net_pads)
        self.vias: List[Via] = list(net_vias)
        self.cell_size = cell_size
        self.inv = 1.0 / max(cell_size, 1e-6)
        self.max_tol = max(snap_tol, pad_tol, via_tol, touch_tol)

        self.track_buckets: Dict[Tuple[str, int, int], List[int]] = defaultdict(list)
        self.via_buckets: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        self.pad_buckets: Dict[Tuple[str, int, int], List[int]] = defaultdict(list)
        self.large_tracks: Dict[str, List[int]] = defaultdict(list)
        self.large_pads: Dict[str, List[int]] = defaultdict(list)

        self.track_bboxes: List[Tuple[float, float, float, float]] = []
        self.track_cells: List[Tuple[int, int, int, int]] = []
        self.via_cells: List[Tuple[int, int, int, int]] = []
        self.pad_cells: List[Tuple[int, int, int, int]] = []

        track_layers_set: Set[str] = set()
        pad_layers_set: Set[str] = set()

        inv = self.inv
        max_tol = self.max_tol

        for i, t in enumerate(self.tracks):
            track_layers_set.add(t.layer)
            pad = t.width * 0.5 + max_tol
            min_x = min(t.x1, t.x2) - pad
            max_x = max(t.x1, t.x2) + pad
            min_y = min(t.y1, t.y2) - pad
            max_y = max(t.y1, t.y2) + pad
            self.track_bboxes.append((min_x, max_x, min_y, max_y))
            cx0 = math.floor(min_x * inv)
            cy0 = math.floor(min_y * inv)
            cx1 = math.floor(max_x * inv)
            cy1 = math.floor(max_y * inv)
            self.track_cells.append((cx0, cy0, cx1, cy1))
            if (cx1 - cx0 + 1) * (cy1 - cy0 + 1) > _MAX_INDEX_CELLS:
                self.large_tracks[t.layer].append(i)
            else:
                for cx in range(cx0, cx1 + 1):
                    for cy in range(cy0, cy1 + 1):
                        self.track_buckets[(t.layer, cx, cy)].append(i)

        for j, v in enumerate(self.vias):
            pad = v.radius + max_tol
            cx0 = math.floor((v.x - pad) * inv)
            cy0 = math.floor((v.y - pad) * inv)
            cx1 = math.floor((v.x + pad) * inv)
            cy1 = math.floor((v.y + pad) * inv)
            self.via_cells.append((cx0, cy0, cx1, cy1))
            for cx in range(cx0, cx1 + 1):
                for cy in range(cy0, cy1 + 1):
                    self.via_buckets[(cx, cy)].append(j)

        for k, p in enumerate(self.pads):
            bx0, by0, bx1, by1 = p.bbox(max_tol)
            cx0 = math.floor(bx0 * inv)
            cy0 = math.floor(by0 * inv)
            cx1 = math.floor(bx1 * inv)
            cy1 = math.floor(by1 * inv)
            self.pad_cells.append((cx0, cy0, cx1, cy1))
            lyr_key = "__ALL__" if p.is_through_hole() else p.layer
            if lyr_key != "__ALL__":
                pad_layers_set.add(lyr_key)
            if (cx1 - cx0 + 1) * (cy1 - cy0 + 1) > _MAX_INDEX_CELLS:
                self.large_pads[lyr_key].append(k)
            else:
                for cx in range(cx0, cx1 + 1):
                    for cy in range(cy0, cy1 + 1):
                        self.pad_buckets[(lyr_key, cx, cy)].append(k)

        self.track_layers: Tuple[str, ...] = tuple(sorted(track_layers_set))
        self.pad_layers: Tuple[str, ...] = tuple(sorted(pad_layers_set))

    def point_touching_nodes(
        self,
        px: float,
        py: float,
        pw: float,
        layer: str,
        excluded_track_ids: Set[int],
        pad_tol: float,
        via_tol: float,
        touch_tol: float,
    ) -> Set[Tuple[str, int]]:
        nodes: Set[Tuple[str, int]] = set()
        inv = self.inv
        r = max(pw * 0.5 + self.max_tol, self.max_tol)
        cx0 = math.floor((px - r) * inv)
        cy0 = math.floor((py - r) * inv)
        cx1 = math.floor((px + r) * inv)
        cy1 = math.floor((py + r) * inv)

        seen_t: Set[int] = set()
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                b = self.track_buckets.get((layer, cx, cy))
                if b:
                    for i in b:
                        if i in seen_t:
                            continue
                        seen_t.add(i)
                        t = self.tracks[i]
                        if id(t) in excluded_track_ids:
                            continue
                        if point_to_seg_dist(px, py, t.x1, t.y1, t.x2, t.y2) <= (pw + t.width) * 0.5 + touch_tol:
                            nodes.add(("t", i))
        for i in self.large_tracks.get(layer, ()):
            if i in seen_t:
                continue
            seen_t.add(i)
            t = self.tracks[i]
            if id(t) in excluded_track_ids:
                continue
            if point_to_seg_dist(px, py, t.x1, t.y1, t.x2, t.y2) <= (pw + t.width) * 0.5 + touch_tol:
                nodes.add(("t", i))

        seen_p: Set[int] = set()
        for lyr_key in (layer, "__ALL__"):
            for cx in range(cx0, cx1 + 1):
                for cy in range(cy0, cy1 + 1):
                    b = self.pad_buckets.get((lyr_key, cx, cy))
                    if b:
                        for k in b:
                            if k in seen_p:
                                continue
                            seen_p.add(k)
                            if self.pads[k].distance_to_point(px, py) <= pad_tol:
                                nodes.add(("p", k))
            for k in self.large_pads.get(lyr_key, ()):
                if k in seen_p:
                    continue
                seen_p.add(k)
                if self.pads[k].distance_to_point(px, py) <= pad_tol:
                    nodes.add(("p", k))

        seen_v: Set[int] = set()
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                b = self.via_buckets.get((cx, cy))
                if b:
                    for j in b:
                        if j in seen_v:
                            continue
                        seen_v.add(j)
                        v = self.vias[j]
                        if layers_overlap([layer], v.layers) and pt_dist(px, py, v.x, v.y) <= v.radius + via_tol:
                            nodes.add(("v", j))

        return nodes


def _remaining_copper_connected(
    net_tracks: Sequence[Track],
    net_pads: Sequence[Pad],
    net_vias: Sequence[Via],
    layer: str,
    pt_a: Tuple[float, float],
    pt_b: Tuple[float, float],
    w_a: float,
    w_b: float,
    excluded_track_ids: Set[int],
    snap_tol: float = ENDPOINT_SNAP_TOL,
    pad_tol: float = 0.005,
    via_tol: float = 0.005,
    touch_tol: float = TRACK_TOUCH_TOL,
    net_index: Optional[_NetCopperIndex] = None,
) -> bool:
    """Return True if `pt_a` and `pt_b` on `(net, layer)` remain connected in 3D copper
    after removing `excluded_track_ids` (using cached 2D spatial-bucketed BFS).
    """
    idx = net_index or _NetCopperIndex(
        net_tracks,
        net_pads,
        net_vias,
        snap_tol=snap_tol,
        pad_tol=pad_tol,
        via_tol=via_tol,
        touch_tol=touch_tol,
    )

    seeds = idx.point_touching_nodes(
        pt_a[0], pt_a[1], w_a, layer, excluded_track_ids, pad_tol, via_tol, touch_tol
    )
    if not seeds:
        return False
    targets = idx.point_touching_nodes(
        pt_b[0], pt_b[1], w_b, layer, excluded_track_ids, pad_tol, via_tol, touch_tol
    )
    if not targets:
        return False
    if seeds & targets:
        return True

    tracks = idx.tracks
    pads = idx.pads
    vias = idx.vias
    track_bboxes = idx.track_bboxes
    track_cells = idx.track_cells
    via_cells = idx.via_cells
    pad_cells = idx.pad_cells
    track_buckets = idx.track_buckets
    via_buckets = idx.via_buckets
    pad_buckets = idx.pad_buckets
    large_tracks = idx.large_tracks
    large_pads = idx.large_pads
    track_layers = idx.track_layers
    pad_layers = idx.pad_layers

    visited: Set[Tuple[str, int]] = set(seeds)
    q: deque[Tuple[str, int]] = deque(seeds)

    def _visit(node: Tuple[str, int]) -> bool:
        if node in targets:
            return True
        if node not in visited:
            visited.add(node)
            q.append(node)
        return False

    while q:
        kind, i = q.popleft()
        if kind == "t":
            ta = tracks[i]
            lyr = ta.layer
            ax0, ax1, ay0, ay1 = track_bboxes[i]
            cx0, cy0, cx1, cy1 = track_cells[i]

            checked_t: Set[int] = set()
            for cx in range(cx0, cx1 + 1):
                for cy in range(cy0, cy1 + 1):
                    b = track_buckets.get((lyr, cx, cy))
                    if not b:
                        continue
                    for ib in b:
                        if ib in checked_t or ("t", ib) in visited:
                            continue
                        checked_t.add(ib)
                        tb = tracks[ib]
                        if id(tb) in excluded_track_ids:
                            continue
                        thresh = (ta.width + tb.width) * 0.5 + touch_tol
                        if (
                            max(ta.x1, ta.x2) + thresh < min(tb.x1, tb.x2)
                            or max(tb.x1, tb.x2) + thresh < min(ta.x1, ta.x2)
                            or max(ta.y1, ta.y2) + thresh < min(tb.y1, tb.y2)
                            or max(tb.y1, tb.y2) + thresh < min(ta.y1, ta.y2)
                        ):
                            continue
                        if (
                            pt_dist(ta.x1, ta.y1, tb.x1, tb.y1) <= snap_tol
                            or pt_dist(ta.x1, ta.y1, tb.x2, tb.y2) <= snap_tol
                            or pt_dist(ta.x2, ta.y2, tb.x1, tb.y1) <= snap_tol
                            or pt_dist(ta.x2, ta.y2, tb.x2, tb.y2) <= snap_tol
                            or point_to_seg_dist(ta.x1, ta.y1, tb.x1, tb.y1, tb.x2, tb.y2) <= thresh
                            or point_to_seg_dist(ta.x2, ta.y2, tb.x1, tb.y1, tb.x2, tb.y2) <= thresh
                            or point_to_seg_dist(tb.x1, tb.y1, ta.x1, ta.y1, ta.x2, ta.y2) <= thresh
                            or point_to_seg_dist(tb.x2, tb.y2, ta.x1, ta.y1, ta.x2, ta.y2) <= thresh
                        ):
                            if _visit(("t", ib)):
                                return True
            for ib in large_tracks.get(lyr, ()):
                if ib in checked_t or ("t", ib) in visited:
                    continue
                tb = tracks[ib]
                if id(tb) in excluded_track_ids:
                    continue
                thresh = (ta.width + tb.width) * 0.5 + touch_tol
                if (
                    ax1 < min(tb.x1, tb.x2) - thresh
                    or max(tb.x1, tb.x2) + thresh < ax0
                    or ay1 < min(tb.y1, tb.y2) - thresh
                    or max(tb.y1, tb.y2) + thresh < ay0
                ):
                    continue
                if (
                    pt_dist(ta.x1, ta.y1, tb.x1, tb.y1) <= snap_tol
                    or pt_dist(ta.x1, ta.y1, tb.x2, tb.y2) <= snap_tol
                    or pt_dist(ta.x2, ta.y2, tb.x1, tb.y1) <= snap_tol
                    or pt_dist(ta.x2, ta.y2, tb.x2, tb.y2) <= snap_tol
                    or point_to_seg_dist(ta.x1, ta.y1, tb.x1, tb.y1, tb.x2, tb.y2) <= thresh
                    or point_to_seg_dist(ta.x2, ta.y2, tb.x1, tb.y1, tb.x2, tb.y2) <= thresh
                    or point_to_seg_dist(tb.x1, tb.y1, ta.x1, ta.y1, ta.x2, ta.y2) <= thresh
                    or point_to_seg_dist(tb.x2, tb.y2, ta.x1, ta.y1, ta.x2, ta.y2) <= thresh
                ):
                    if _visit(("t", ib)):
                        return True

            checked_p: Set[int] = set()
            for lyr_key in (lyr, "__ALL__"):
                for cx in range(cx0, cx1 + 1):
                    for cy in range(cy0, cy1 + 1):
                        b = pad_buckets.get((lyr_key, cx, cy))
                        if not b:
                            continue
                        for k in b:
                            if k in checked_p or ("p", k) in visited:
                                continue
                            checked_p.add(k)
                            p = pads[k]
                            if (
                                p.distance_to_point(ta.x1, ta.y1) <= pad_tol
                                or p.distance_to_point(ta.x2, ta.y2) <= pad_tol
                                or p.distance_to_segment(ta.x1, ta.y1, ta.x2, ta.y2) <= ta.width * 0.5 + touch_tol
                            ):
                                if _visit(("p", k)):
                                    return True
                for k in large_pads.get(lyr_key, ()):
                    if k in checked_p or ("p", k) in visited:
                        continue
                    checked_p.add(k)
                    p = pads[k]
                    if (
                        p.distance_to_point(ta.x1, ta.y1) <= pad_tol
                        or p.distance_to_point(ta.x2, ta.y2) <= pad_tol
                        or p.distance_to_segment(ta.x1, ta.y1, ta.x2, ta.y2) <= ta.width * 0.5 + touch_tol
                    ):
                        if _visit(("p", k)):
                            return True

            checked_v: Set[int] = set()
            for cx in range(cx0, cx1 + 1):
                for cy in range(cy0, cy1 + 1):
                    b = via_buckets.get((cx, cy))
                    if not b:
                        continue
                    for j in b:
                        if j in checked_v or ("v", j) in visited:
                            continue
                        checked_v.add(j)
                        v = vias[j]
                        if layers_overlap([lyr], v.layers) and (
                            point_to_seg_dist(v.x, v.y, ta.x1, ta.y1, ta.x2, ta.y2) <= v.radius + ta.width * 0.5 + touch_tol
                        ):
                            if _visit(("v", j)):
                                return True

        elif kind == "v":
            v = vias[i]
            cx0, cy0, cx1, cy1 = via_cells[i]

            checked_t = set()
            for lyr in track_layers:
                if not layers_overlap([lyr], v.layers):
                    continue
                for cx in range(cx0, cx1 + 1):
                    for cy in range(cy0, cy1 + 1):
                        b = track_buckets.get((lyr, cx, cy))
                        if not b:
                            continue
                        for ib in b:
                            if ib in checked_t or ("t", ib) in visited:
                                continue
                            checked_t.add(ib)
                            tb = tracks[ib]
                            if id(tb) in excluded_track_ids:
                                continue
                            if point_to_seg_dist(v.x, v.y, tb.x1, tb.y1, tb.x2, tb.y2) <= v.radius + tb.width * 0.5 + touch_tol:
                                if _visit(("t", ib)):
                                    return True
                for ib in large_tracks.get(lyr, ()):
                    if ib in checked_t or ("t", ib) in visited:
                        continue
                    checked_t.add(ib)
                    tb = tracks[ib]
                    if id(tb) in excluded_track_ids:
                        continue
                    if point_to_seg_dist(v.x, v.y, tb.x1, tb.y1, tb.x2, tb.y2) <= v.radius + tb.width * 0.5 + touch_tol:
                        if _visit(("t", ib)):
                            return True

            checked_p = set()
            for lyr_key in ("__ALL__",) + pad_layers:
                if lyr_key != "__ALL__" and not layers_overlap([lyr_key], v.layers):
                    continue
                for cx in range(cx0, cx1 + 1):
                    for cy in range(cy0, cy1 + 1):
                        b = pad_buckets.get((lyr_key, cx, cy))
                        if not b:
                            continue
                        for k in b:
                            if k in checked_p or ("p", k) in visited:
                                continue
                            checked_p.add(k)
                            if pads[k].distance_to_point(v.x, v.y) <= v.radius + via_tol:
                                if _visit(("p", k)):
                                    return True
                for k in large_pads.get(lyr_key, ()):
                    if k in checked_p or ("p", k) in visited:
                        continue
                    checked_p.add(k)
                    if pads[k].distance_to_point(v.x, v.y) <= v.radius + via_tol:
                        if _visit(("p", k)):
                            return True

        else:  # kind == "p"
            p = pads[i]
            cx0, cy0, cx1, cy1 = pad_cells[i]
            p_layers = track_layers if p.is_through_hole() else (p.layer,)

            checked_t = set()
            for lyr in p_layers:
                for cx in range(cx0, cx1 + 1):
                    for cy in range(cy0, cy1 + 1):
                        b = track_buckets.get((lyr, cx, cy))
                        if not b:
                            continue
                        for ib in b:
                            if ib in checked_t or ("t", ib) in visited:
                                continue
                            checked_t.add(ib)
                            tb = tracks[ib]
                            if id(tb) in excluded_track_ids:
                                continue
                            if (
                                p.distance_to_point(tb.x1, tb.y1) <= pad_tol
                                or p.distance_to_point(tb.x2, tb.y2) <= pad_tol
                                or p.distance_to_segment(tb.x1, tb.y1, tb.x2, tb.y2) <= tb.width * 0.5 + touch_tol
                            ):
                                if _visit(("t", ib)):
                                    return True
                for ib in large_tracks.get(lyr, ()):
                    if ib in checked_t or ("t", ib) in visited:
                        continue
                    checked_t.add(ib)
                    tb = tracks[ib]
                    if id(tb) in excluded_track_ids:
                        continue
                    if (
                        p.distance_to_point(tb.x1, tb.y1) <= pad_tol
                        or p.distance_to_point(tb.x2, tb.y2) <= pad_tol
                        or p.distance_to_segment(tb.x1, tb.y1, tb.x2, tb.y2) <= tb.width * 0.5 + touch_tol
                    ):
                        if _visit(("t", ib)):
                            return True

            checked_v = set()
            p_lyr_list = p.layers_list()
            for cx in range(cx0, cx1 + 1):
                for cy in range(cy0, cy1 + 1):
                    b = via_buckets.get((cx, cy))
                    if not b:
                        continue
                    for j in b:
                        if j in checked_v or ("v", j) in visited:
                            continue
                        checked_v.add(j)
                        v = vias[j]
                        if layers_overlap(p_lyr_list, v.layers) and p.distance_to_point(v.x, v.y) <= v.radius + via_tol:
                            if _visit(("v", j)):
                                return True

    return False


def run_stub_prune(
    board_or_tx: Union[BoardModel, Transaction],
    min_clearance: float = DEFAULT_MIN_CLEARANCE,
    max_rounds: int = 50,
    max_branch_segs: int = MAX_BRANCH_SEGS,
    max_branch_len: float = MAX_BRANCH_LEN,
) -> Dict[str, Any]:
    """Prune dangling stubs (Part A) and redundant parallel mini-branches (Part B)."""
    if isinstance(board_or_tx, Transaction):
        txn = board_or_tx
        board = txn.board
    else:
        board = board_or_tx
        txn = Transaction(board, min_clearance=min_clearance, pass_name="stub_prune")

    details: List[Dict[str, Any]] = []

    pads_by_net: Dict[str, List[Pad]] = defaultdict(list)
    for p in board.pads:
        pads_by_net[p.net].append(p)
    vias_by_net: Dict[str, List[Via]] = defaultdict(list)
    for v in board.vias:
        vias_by_net[v.net].append(v)

    # ------------------------------------------------------------------
    # Part A: Iterative Dangling Stub Pruning
    # ------------------------------------------------------------------
    for _round in range(max_rounds):
        grouped: Dict[Tuple[str, str], List[Track]] = defaultdict(list)
        for t in board.tracks:
            grouped[(t.net, t.layer)].append(t)

        removed_any = False
        for (net, layer), segs in sorted(grouped.items()):
            seg_clusters, cluster_eps, cluster_pos = _cluster_endpoints(segs, ENDPOINT_SNAP_TOL)
            net_pads = pads_by_net.get(net, ())
            net_vias = vias_by_net.get(net, ())

            to_remove: List[Track] = []
            seen_seg_ids: Set[int] = set()
            for cid, eps in cluster_eps.items():
                if len(eps) != 1:
                    continue
                seg_idx, _ei = eps[0]
                t = segs[seg_idx]
                if id(t) in seen_seg_ids:
                    continue
                px, py = cluster_pos[cid]
                if _is_anchored_to_pad_or_via(px, py, layer, net_pads, net_vias):
                    continue
                if _touches_other_track_interior(px, py, t.width, segs, {seg_idx}):
                    continue
                seen_seg_ids.add(id(t))
                to_remove.append(t)

            for t in to_remove:
                if _would_orphan_via_on_layer([t], layer, segs, net_vias):
                    continue
                ok, err, _ = txn.try_apply(
                    remove_tracks=[t],
                    reason=f"dangling_stub:{net}:{layer}",
                )
                details.append({
                    "kind": "dangling_stub",
                    "net": net,
                    "layer": layer,
                    "length": round(t.length(), 4),
                    "status": "committed" if ok else "rolled_back",
                    "error": err,
                })
                if ok:
                    removed_any = True

        if not removed_any:
            break

    # ------------------------------------------------------------------
    # Part B: Redundant Parallel Mini-Branch Pruning
    # ------------------------------------------------------------------
    net_index_cache: Dict[str, _NetCopperIndex] = {}
    initial_keys = sorted({(t.net, t.layer) for t in board.tracks})
    for net, layer in initial_keys:
        net_pads = pads_by_net.get(net, ())
        net_vias = vias_by_net.get(net, ())
        for _nl_round in range(20):
            segs = [t for t in board.tracks if t.net == net and t.layer == layer]
            if not segs:
                break
            net_index = net_index_cache.get(net)
            if net_index is None:
                net_tracks = [t for t in board.tracks if t.net == net]
                net_index = _NetCopperIndex(net_tracks, net_pads, net_vias)
                net_index_cache[net] = net_index
            net_tracks = net_index.tracks
            seg_clusters, cluster_eps, cluster_pos = _cluster_endpoints(segs, ENDPOINT_SNAP_TOL)

            def is_interior_cluster(cid: int) -> bool:
                eps = cluster_eps[cid]
                if len(eps) != 2:
                    return False
                px, py = cluster_pos[cid]
                if _is_anchored_to_pad_or_via(px, py, layer, net_pads, net_vias):
                    return False
                exclude = {eps[0][0], eps[1][0]}
                w_max = max(segs[eps[0][0]].width, segs[eps[1][0]].width)
                if _touches_other_track_interior(px, py, w_max, segs, exclude):
                    return False
                return True

            visited_segs: Set[int] = set()
            chains: List[Tuple[List[int], int, int]] = []

            for i in range(len(segs)):
                if i in visited_segs:
                    continue
                c1, c2 = seg_clusters[i]
                if c1 == c2:
                    continue
                # Walk backwards to chain start
                chain_back: List[int] = []
                cur_cid = c1
                cur_seg = i
                seen_local = {i}
                while is_interior_cluster(cur_cid):
                    eps = cluster_eps[cur_cid]
                    nxt_seg = eps[0][0] if eps[1][0] == cur_seg else eps[1][0]
                    if nxt_seg in seen_local:
                        break
                    seen_local.add(nxt_seg)
                    chain_back.append(nxt_seg)
                    nc1, nc2 = seg_clusters[nxt_seg]
                    cur_cid = nc2 if nc1 == cur_cid else nc1
                    cur_seg = nxt_seg
                start_cid = cur_cid

                # Walk forwards to chain end
                chain_fwd: List[int] = []
                cur_cid = c2
                cur_seg = i
                while is_interior_cluster(cur_cid):
                    eps = cluster_eps[cur_cid]
                    nxt_seg = eps[0][0] if eps[1][0] == cur_seg else eps[1][0]
                    if nxt_seg in seen_local:
                        break
                    seen_local.add(nxt_seg)
                    chain_fwd.append(nxt_seg)
                    nc1, nc2 = seg_clusters[nxt_seg]
                    cur_cid = nc2 if nc1 == cur_cid else nc1
                    cur_seg = nxt_seg
                end_cid = cur_cid

                chain_idxs = list(reversed(chain_back)) + [i] + chain_fwd
                for si in chain_idxs:
                    visited_segs.add(si)
                chains.append((chain_idxs, start_cid, end_cid))

            removed_any = False
            # Evaluate candidate redundant mini-branches
            for chain_idxs, start_cid, end_cid in chains:
                if not (1 <= len(chain_idxs) <= max_branch_segs):
                    continue
                chain_tracks = [segs[si] for si in chain_idxs]
                total_len = sum(t.length() for t in chain_tracks)
                if total_len > max_branch_len:
                    continue
                chain_idx_set = set(chain_idxs)
                pt_a = cluster_pos[start_cid]
                pt_b = cluster_pos[end_cid]
                w_a = segs[chain_idxs[0]].width
                w_b = segs[chain_idxs[-1]].width

                # Both endpoints must be junctions, pads/vias, or touching another track's copper
                end_a_ok = (
                    len(cluster_eps[start_cid]) >= 2
                    or _is_anchored_to_pad_or_via(pt_a[0], pt_a[1], layer, net_pads, net_vias)
                    or _touches_other_track_interior(pt_a[0], pt_a[1], w_a, segs, chain_idx_set)
                )
                end_b_ok = (
                    len(cluster_eps[end_cid]) >= 2
                    or _is_anchored_to_pad_or_via(pt_b[0], pt_b[1], layer, net_pads, net_vias)
                    or _touches_other_track_interior(pt_b[0], pt_b[1], w_b, segs, chain_idx_set)
                )
                if not (end_a_ok and end_b_ok):
                    continue

                if _would_orphan_via_on_layer(chain_tracks, layer, segs, net_vias):
                    continue

                excluded_ids = {id(t) for t in chain_tracks}

                # Both endpoints must touch at least one remaining same-net track on `layer`
                # (never allow a chain to be pruned solely because its endpoints sit near a pad/via).
                end_a_touches_track = _touches_other_track_interior(
                    pt_a[0], pt_a[1], w_a, segs, chain_idx_set, tol=0.01
                )
                end_b_touches_track = _touches_other_track_interior(
                    pt_b[0], pt_b[1], w_b, segs, chain_idx_set, tol=0.01
                )
                if not (end_a_touches_track and end_b_touches_track):
                    continue

                # Protect any same-net pad within 0.10 mm of the chain from losing all
                # actual copper-contact tracks (<= 0.02 mm) on `layer`.
                would_orphan_pad = False
                for p in net_pads:
                    if not p.covers_layer(layer):
                        continue
                    if not any(
                        p.distance_to_segment(t.x1, t.y1, t.x2, t.y2) <= 0.10
                        for t in chain_tracks
                    ):
                        continue
                    still_has_track = any(
                        id(o) not in excluded_ids
                        and p.distance_to_segment(o.x1, o.y1, o.x2, o.y2) <= 0.02
                        for o in segs
                    )
                    if not still_has_track:
                        would_orphan_pad = True
                        break
                if would_orphan_pad:
                    continue

                # Protect any same-net via within via.radius + 0.10 mm of the chain from
                # losing all actual copper-contact tracks (<= via.radius + 0.01 mm) on `layer`.
                would_orphan_via_strict = False
                for v in net_vias:
                    if not layers_overlap([layer], v.layers):
                        continue
                    if not any(
                        point_to_seg_dist(v.x, v.y, t.x1, t.y1, t.x2, t.y2) <= v.radius + 0.10
                        for t in chain_tracks
                    ):
                        continue
                    still_has_track = any(
                        id(o) not in excluded_ids
                        and point_to_seg_dist(v.x, v.y, o.x1, o.y1, o.x2, o.y2) <= v.radius + 0.01
                        for o in segs
                    )
                    if not still_has_track:
                        would_orphan_via_strict = True
                        break
                if would_orphan_via_strict:
                    continue

                # Never remove ALL tracks on the layer/net if it's not connected through remaining copper
                if not _remaining_copper_connected(
                    net_tracks, net_pads, net_vias, layer, pt_a, pt_b, w_a, w_b, excluded_ids,
                    pad_tol=0.005, via_tol=0.005, net_index=net_index,
                ):
                    continue

                ok, err, _ = txn.try_apply(
                    remove_tracks=chain_tracks,
                    reason=f"redundant_branch:{net}:{layer}",
                )
                details.append({
                    "kind": "redundant_branch",
                    "net": net,
                    "layer": layer,
                    "segments": len(chain_tracks),
                    "length": round(total_len, 4),
                    "status": "committed" if ok else "rolled_back",
                    "error": err,
                })
                if ok:
                    net_index_cache.pop(net, None)
                    removed_any = True
                    break  # Re-index this (net, layer) after mutation

            if not removed_any:
                break

    res = txn.stats()
    res["patches"] = txn.patches
    res["details"] = details
    return res
