"""Anti-pad cluster avoidance via local 8-direction (octilinear) A* routing.

Detects tracks crossing a merged anti-pad cluster:
  - 3+ other-net vias within 1.2 mm of each other (single-linkage cluster), OR
  - track passing within 0.45 mm of 2+ other-net vias in a cluster.
Routes locally on a 0.15 mm octilinear grid inside a +-4.0 mm bounding box
around the crossing, treating other-net copper and anti-pad zones as obstacles.
"""

from __future__ import annotations

import heapq
import math
from collections import deque
from typing import Any, Dict, List, Optional, Set, Tuple

from ..pcb_opt_core import (
    DEFAULT_MIN_CLEARANCE,
    BoardModel,
    SpatialGrid,
    Track,
    Transaction,
    Via,
    layers_overlap,
    point_to_seg_dist,
    pt_dist,
    snap_coord,
)

CLUSTER_VIA_DIST = 1.2
CROSSING_VIA_DIST = 0.45
MIN_CLUSTER_VIAS = 3
MIN_CROSSING_VIAS = 2
GRID_STEP = 0.15
WINDOW_HALF = 4.0

DIRS_8: List[Tuple[int, int, float]] = [
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, math.sqrt(2.0)),
    (1, -1, math.sqrt(2.0)),
    (-1, 1, math.sqrt(2.0)),
    (-1, -1, math.sqrt(2.0)),
]


def find_antipad_clusters(
    vias: List[Via],
    cluster_dist: float = CLUSTER_VIA_DIST,
    min_size: int = 2,
) -> List[List[Via]]:
    """Group vias within `cluster_dist` mm of each other using single-linkage BFS with spatial hashing."""
    n = len(vias)
    if n < min_size:
        return []
    inv = 1.0 / max(cluster_dist, 1e-6)
    dist_sq = cluster_dist * cluster_dist
    buckets: Dict[Tuple[int, int], List[int]] = {}
    for i, v in enumerate(vias):
        key = (math.floor(v.x * inv), math.floor(v.y * inv))
        b = buckets.get(key)
        if b is None:
            buckets[key] = [i]
        else:
            b.append(i)

    visited = [False] * n
    clusters: List[List[Via]] = []
    for i in range(n):
        if visited[i]:
            continue
        q = deque([i])
        visited[i] = True
        comp: List[Via] = []
        while q:
            u = q.popleft()
            vu = vias[u]
            comp.append(vu)
            cx = math.floor(vu.x * inv)
            cy = math.floor(vu.y * inv)
            vx, vy = vu.x, vu.y
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nbrs = buckets.get((cx + dx, cy + dy))
                    if not nbrs:
                        continue
                    for j in nbrs:
                        if visited[j]:
                            continue
                        vj = vias[j]
                        ddx = vx - vj.x
                        ddy = vy - vj.y
                        if ddx * ddx + ddy * ddy <= dist_sq:
                            visited[j] = True
                            q.append(j)
        if len(comp) >= min_size:
            clusters.append(comp)
    return clusters


def find_antipad_crossings(
    board: BoardModel,
    cluster_dist: float = CLUSTER_VIA_DIST,
    crossing_dist: float = CROSSING_VIA_DIST,
    grid: Optional[SpatialGrid] = None,
) -> List[Tuple[int, List[Via], Tuple[float, float]]]:
    """Return list of (track_idx, cluster_vias, crossing_center) using spatial indexing."""
    if not board.tracks or len(board.vias) < MIN_CROSSING_VIAS:
        return []
    if grid is None:
        grid = SpatialGrid(cell_size=1.0).build(board)

    # Group vias by layer they touch (handling *.Cu)
    all_layers = {t.layer for t in board.tracks}
    vias_by_layer: Dict[str, List[Via]] = {lyr: [] for lyr in all_layers}
    for v in board.vias:
        if "*.Cu" in v.layers:
            for lyr in all_layers:
                vias_by_layer[lyr].append(v)
        else:
            for lyr in v.layers:
                if lyr in vias_by_layer:
                    vias_by_layer[lyr].append(v)

    crossings_by_tid: Dict[int, Tuple[List[Via], Tuple[float, float]]] = {}
    for lyr in sorted(all_layers):
        lyr_vias = vias_by_layer[lyr]
        if len(lyr_vias) < MIN_CROSSING_VIAS:
            continue
        clusters = find_antipad_clusters(
            lyr_vias, cluster_dist=cluster_dist, min_size=MIN_CROSSING_VIAS
        )
        for cluster in clusters:
            cmin_x = min(v.x for v in cluster) - crossing_dist
            cmax_x = max(v.x for v in cluster) + crossing_dist
            cmin_y = min(v.y for v in cluster) - crossing_dist
            cmax_y = max(v.y for v in cluster) + crossing_dist
            cand_tids, _v, _p = grid.query_bbox(cmin_x, cmin_y, cmax_x, cmax_y)
            for tid in cand_tids:
                if tid in crossings_by_tid or tid >= len(board.tracks):
                    continue
                t = board.tracks[tid]
                if t.layer != lyr:
                    continue
                # Exclude same-net vias when checking this track
                other_cluster = [v for v in cluster if v.net != t.net]
                if len(other_cluster) < MIN_CROSSING_VIAS:
                    continue
                close_vias = [
                    v
                    for v in other_cluster
                    if point_to_seg_dist(v.x, v.y, t.x1, t.y1, t.x2, t.y2) <= crossing_dist
                ]
                if len(close_vias) >= MIN_CROSSING_VIAS or (
                    len(other_cluster) >= MIN_CLUSTER_VIAS and len(close_vias) >= 1
                ):
                    cx = sum(v.x for v in close_vias) / len(close_vias)
                    cy = sum(v.y for v in close_vias) / len(close_vias)
                    crossings_by_tid[tid] = (other_cluster, (cx, cy))

    return [
        (tid, data[0], data[1])
        for tid, data in sorted(crossings_by_tid.items(), key=lambda kv: kv[0])
    ]


def _octile_heuristic(ix: int, iy: int, gx: int, gy: int) -> float:
    dx = abs(gx - ix)
    dy = abs(gy - iy)
    return (dx + dy) + (math.sqrt(2.0) - 2.0) * min(dx, dy)


def _simplify_grid_path(
    pts: List[Tuple[float, float]], width: float, layer: str, net: str
) -> List[Track]:
    """Merge consecutive collinear points into clean track segments."""
    if len(pts) < 2:
        return []
    simplified: List[Tuple[float, float]] = [pts[0]]
    for i in range(1, len(pts) - 1):
        ax, ay = simplified[-1]
        bx, by = pts[i]
        cx, cy = pts[i + 1]
        dx1, dy1 = bx - ax, by - ay
        dx2, dy2 = cx - bx, cy - by
        cross = dx1 * dy2 - dy1 * dx2
        dot = dx1 * dx2 + dy1 * dy2
        if abs(cross) <= 1e-6 and dot >= 0.0:
            continue
        simplified.append((bx, by))
    simplified.append(pts[-1])

    segs: List[Track] = []
    for i in range(len(simplified) - 1):
        x1, y1 = simplified[i]
        x2, y2 = simplified[i + 1]
        if pt_dist(x1, y1, x2, y2) > 1e-4:
            segs.append(
                Track(
                    x1=snap_coord(x1),
                    y1=snap_coord(y1),
                    x2=snap_coord(x2),
                    y2=snap_coord(y2),
                    width=width,
                    layer=layer,
                    net=net,
                )
            )
    return segs


def _astar_route_around_cluster(
    board: BoardModel,
    track: Track,
    cluster_vias: List[Via],
    center: Tuple[float, float],
    min_clearance: float = DEFAULT_MIN_CLEARANCE,
    grid_step: float = GRID_STEP,
    window_half: float = WINDOW_HALF,
    crossing_dist: float = CROSSING_VIA_DIST,
    max_expansions: int = 1500,
    grid: Optional[SpatialGrid] = None,
    tracks_store: Optional[Dict[int, Track]] = None,
    vias_store: Optional[Dict[int, Via]] = None,
) -> Optional[List[Track]]:
    cx, cy = center
    # Clamp A* search box cleanly to local ROI around the crossing
    roi_pad = window_half
    min_x = cx - roi_pad
    max_x = cx + roi_pad
    min_y = cy - roi_pad
    max_y = cy + roi_pad

    # Fast-fail if track endpoints lie far outside the local ROI box
    ep_margin = grid_step * 2.0
    t_min_x = min(track.x1, track.x2) - ep_margin
    t_max_x = max(track.x1, track.x2) + ep_margin
    t_min_y = min(track.y1, track.y2) - ep_margin
    t_max_y = max(track.y1, track.y2) + ep_margin
    if t_min_x < min_x - 2.0 or t_max_x > max_x + 2.0 or t_min_y < min_y - 2.0 or t_max_y > max_y + 2.0:
        return None
    min_x = min(min_x, t_min_x)
    max_x = max(max_x, t_max_x)
    min_y = min(min_y, t_min_y)
    max_y = max(max_y, t_max_y)

    nx = int(math.ceil((max_x - min_x) / grid_step)) + 1
    ny = int(math.ceil((max_y - min_y) / grid_step)) + 1

    def to_grid(x: float, y: float) -> Tuple[int, int]:
        ix = max(0, min(nx - 1, int(round((x - min_x) / grid_step))))
        iy = max(0, min(ny - 1, int(round((y - min_y) / grid_step))))
        return ix, iy

    def to_world(ix: int, iy: int) -> Tuple[float, float]:
        return min_x + ix * grid_step, min_y + iy * grid_step

    start = to_grid(track.x1, track.y1)
    goal = to_grid(track.x2, track.y2)
    if start == goal:
        return None

    if grid is None:
        grid = SpatialGrid(cell_size=1.0).build(board)
    hw = track.width * 0.5
    zone_radius = max(crossing_dist + hw + 0.02, min_clearance + hw + 0.35)
    zone_r_sq = zone_radius * zone_radius
    edge_zone_r = zone_radius * 0.92
    cluster_pts = [(v.x, v.y) for v in cluster_vias]
    t_width = track.width
    t_layer = track.layer
    t_net = track.net

    blocked_cache: Dict[Tuple[int, int], bool] = {}

    probe_margin = min_clearance + t_width * 0.5 + 0.35

    def is_blocked(ix: int, iy: int) -> bool:
        if (ix, iy) == start or (ix, iy) == goal:
            return False
        if ix < 0 or ix >= nx or iy < 0 or iy >= ny:
            return True
        cached = blocked_cache.get((ix, iy))
        if cached is not None:
            return cached
        wx = min_x + ix * grid_step
        wy = min_y + iy * grid_step
        # Anti-pad cluster exclusion zone
        for vx, vy in cluster_pts:
            dx = wx - vx
            dy = wy - vy
            if dx * dx + dy * dy < zone_r_sq:
                blocked_cache[(ix, iy)] = True
                return True
        # Other-net track/pad/via clearance check
        probe = Track(wx, wy, wx, wy, t_width, t_layer, t_net)
        clr, _blk = grid.min_clearance_for_track(
            probe, board, search_margin=probe_margin,
            tracks_store=tracks_store, vias_store=vias_store,
        )
        blocked = (clr + 1e-6) < min_clearance
        blocked_cache[(ix, iy)] = blocked
        return blocked

    def edge_blocked(ux: int, uy: int, vx: int, vy: int) -> bool:
        wx1 = min_x + ux * grid_step
        wy1 = min_y + uy * grid_step
        wx2 = min_x + vx * grid_step
        wy2 = min_y + vy * grid_step
        for cvx, cvy in cluster_pts:
            if point_to_seg_dist(cvx, cvy, wx1, wy1, wx2, wy2) < edge_zone_r:
                return True
        seg = Track(wx1, wy1, wx2, wy2, t_width, t_layer, t_net)
        clr, _blk = grid.min_clearance_for_track(
            seg, board, search_margin=probe_margin,
            tracks_store=tracks_store, vias_store=vias_store,
        )
        return (clr + 1e-6) < min_clearance

    # Fast-fail if start or goal is completely boxed in
    sx0, sy0 = start
    gx, gy = goal
    if all(is_blocked(sx0 + dx, sy0 + dy) for dx, dy, _ in DIRS_8):
        return None
    if all(is_blocked(gx + dx, gy + dy) for dx, dy, _ in DIRS_8):
        return None

    # A* with slight turn penalty for cleaner octilinear routes
    open_heap: List[Tuple[float, float, int, int, Optional[Tuple[int, int]]]] = []
    start_h = _octile_heuristic(sx0, sy0, gx, gy)
    heapq.heappush(open_heap, (start_h, 0.0, sx0, sy0, None))
    g_score: Dict[Tuple[int, int], float] = {start: 0.0}
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    closed: Set[Tuple[int, int]] = set()
    expansions = 0

    while open_heap and expansions < max_expansions:
        _f, g, ux, uy, prev_dir = heapq.heappop(open_heap)
        if (ux, uy) in closed:
            continue
        if (ux, uy) == goal:
            path_nodes: List[Tuple[int, int]] = [(ux, uy)]
            cur = (ux, uy)
            while cur in came_from:
                cur = came_from[cur]
                path_nodes.append(cur)
            path_nodes.reverse()
            world_pts: List[Tuple[float, float]] = [to_world(ix, iy) for ix, iy in path_nodes]
            if len(world_pts) >= 2:
                # Re-attach exact start/end points via clean 0/45/90 doglegs if off-grid
                def _snap_dogleg(p_exact: Tuple[float, float], p_grid: Tuple[float, float]) -> List[Tuple[float, float]]:
                    dx = p_grid[0] - p_exact[0]
                    dy = p_grid[1] - p_exact[1]
                    if abs(dx) <= 1e-4 or abs(dy) <= 1e-4 or abs(abs(dx) - abs(dy)) <= 1e-4:
                        return [p_exact]
                    diag = min(abs(dx), abs(dy))
                    sx = 1.0 if dx >= 0 else -1.0
                    sy = 1.0 if dy >= 0 else -1.0
                    return [p_exact, (snap_coord(p_exact[0] + sx * diag), snap_coord(p_exact[1] + sy * diag))]

                start_pts = _snap_dogleg((track.x1, track.y1), world_pts[1])
                end_rev = _snap_dogleg((track.x2, track.y2), world_pts[-2])
                end_rev.reverse()
                if len(world_pts) == 2:
                    world_pts = start_pts + [(track.x2, track.y2)]
                else:
                    world_pts = start_pts + world_pts[1:-1] + end_rev
            else:
                world_pts = [(track.x1, track.y1), (track.x2, track.y2)]
            return _simplify_grid_path(world_pts, t_width, t_layer, t_net)
        closed.add((ux, uy))
        expansions += 1

        for dx, dy, step_cost in DIRS_8:
            vx, vy = ux + dx, uy + dy
            if (vx, vy) in closed or is_blocked(vx, vy):
                continue
            turn_pen = 0.05 if (prev_dir is not None and prev_dir != (dx, dy)) else 0.0
            ng = g + step_cost + turn_pen
            if ng < g_score.get((vx, vy), float("inf")):
                if edge_blocked(ux, uy, vx, vy):
                    continue
                g_score[(vx, vy)] = ng
                came_from[(vx, vy)] = (ux, uy)
                nf = ng + _octile_heuristic(vx, vy, gx, gy)
                heapq.heappush(open_heap, (nf, ng, vx, vy, (dx, dy)))

    return None


def run_antipad_astar(
    board: BoardModel,
    min_clearance: float = DEFAULT_MIN_CLEARANCE,
    grid_step: float = GRID_STEP,
    window_half: float = WINDOW_HALF,
    cluster_dist: float = CLUSTER_VIA_DIST,
    crossing_dist: float = CROSSING_VIA_DIST,
    max_expansions: int = 1500,
) -> Dict[str, Any]:
    """Detect and reroute tracks crossing merged anti-pad clusters."""
    txn = Transaction(board, min_clearance=min_clearance, pass_name="antipad_astar")
    details: List[Dict[str, Any]] = []

    crossings = find_antipad_crossings(
        board, cluster_dist=cluster_dist, crossing_dist=crossing_dist
    )
    # Process snapshot of crossing track objects so indices remain valid as edits commit
    crossing_items = [
        (board.tracks[idx], cluster, center)
        for idx, cluster, center in crossings
        if idx < len(board.tracks)
    ]

    for orig_track, cluster, center in crossing_items:
        new_segs = _astar_route_around_cluster(
            board,
            orig_track,
            cluster,
            center,
            min_clearance=min_clearance,
            grid_step=grid_step,
            window_half=window_half,
            crossing_dist=crossing_dist,
            max_expansions=max_expansions,
            grid=txn.grid,
            tracks_store=txn._id_to_track,
            vias_store=txn._id_to_via,
        )
        if not new_segs:
            txn.attempted += 1
            txn.rolled_back += 1
            details.append(
                {
                    "net": orig_track.net,
                    "layer": orig_track.layer,
                    "status": "no_path",
                }
            )
            continue

        ok, err, _patch = txn.try_apply(
            remove_tracks=[orig_track],
            add_tracks=new_segs,
            reason=f"antipad_avoid:{orig_track.net}",
        )
        details.append(
            {
                "net": orig_track.net,
                "layer": orig_track.layer,
                "status": "committed" if ok else "rolled_back",
                "error": err,
                "segments_added": len(new_segs) if ok else 0,
            }
        )

    res = txn.stats()
    res["patches"] = txn.patches
    res["details"] = details
    return res
