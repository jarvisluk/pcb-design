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
    """Group vias within `cluster_dist` mm of each other using single-linkage BFS."""
    n = len(vias)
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
            comp.append(vias[u])
            vu = vias[u]
            for j in range(n):
                if visited[j]:
                    continue
                if pt_dist(vu.x, vu.y, vias[j].x, vias[j].y) <= cluster_dist:
                    visited[j] = True
                    q.append(j)
        if len(comp) >= min_size:
            clusters.append(comp)
    return clusters


def find_antipad_crossings(
    board: BoardModel,
    cluster_dist: float = CLUSTER_VIA_DIST,
    crossing_dist: float = CROSSING_VIA_DIST,
) -> List[Tuple[int, List[Via], Tuple[float, float]]]:
    """Return list of (track_idx, cluster_vias, crossing_center)."""
    crossings: List[Tuple[int, List[Via], Tuple[float, float]]] = []
    for idx, t in enumerate(board.tracks):
        # Other-net vias on overlapping layers
        other_vias = [
            v
            for v in board.vias
            if v.net != t.net and layers_overlap([t.layer], v.layers)
        ]
        if len(other_vias) < MIN_CROSSING_VIAS:
            continue
        clusters = find_antipad_clusters(
            other_vias, cluster_dist=cluster_dist, min_size=MIN_CROSSING_VIAS
        )
        for cluster in clusters:
            close_vias = [
                v
                for v in cluster
                if point_to_seg_dist(v.x, v.y, t.x1, t.y1, t.x2, t.y2) <= crossing_dist
            ]
            # Trigger if track crosses a 3+ via cluster OR passes within 0.45 mm of 2+ vias
            if len(close_vias) >= MIN_CROSSING_VIAS or (
                len(cluster) >= MIN_CLUSTER_VIAS and len(close_vias) >= 1
            ):
                cx = sum(v.x for v in close_vias) / len(close_vias)
                cy = sum(v.y for v in close_vias) / len(close_vias)
                crossings.append((idx, cluster, (cx, cy)))
                break
    return crossings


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
    max_expansions: int = 25000,
) -> Optional[List[Track]]:
    cx, cy = center
    min_x = min(cx - window_half, min(track.x1, track.x2) - grid_step * 2)
    max_x = max(cx + window_half, max(track.x1, track.x2) + grid_step * 2)
    min_y = min(cy - window_half, min(track.y1, track.y2) - grid_step * 2)
    max_y = max(cy + window_half, max(track.y1, track.y2) + grid_step * 2)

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

    grid = SpatialGrid(cell_size=1.0).build(board)
    hw = track.width * 0.5
    zone_radius = max(crossing_dist + hw + 0.02, min_clearance + hw + 0.35)
    cluster_keys = {(round(v.x, 4), round(v.y, 4)) for v in cluster_vias}

    blocked_cache: Dict[Tuple[int, int], bool] = {}

    def is_blocked(ix: int, iy: int) -> bool:
        if (ix, iy) == start or (ix, iy) == goal:
            return False
        if ix < 0 or ix >= nx or iy < 0 or iy >= ny:
            return True
        if (ix, iy) in blocked_cache:
            return blocked_cache[(ix, iy)]
        wx, wy = to_world(ix, iy)
        # Anti-pad cluster exclusion zone
        for v in cluster_vias:
            if pt_dist(wx, wy, v.x, v.y) < zone_radius:
                blocked_cache[(ix, iy)] = True
                return True
        # Other-net track/pad/via clearance check
        probe = Track(wx, wy, wx, wy, track.width, track.layer, track.net)
        ok, _clr, _blk = grid.check_track_clearance(probe, board, min_clr=min_clearance)
        blocked_cache[(ix, iy)] = not ok
        return not ok

    def edge_blocked(ux: int, uy: int, vx: int, vy: int) -> bool:
        wx1, wy1 = to_world(ux, uy)
        wx2, wy2 = to_world(vx, vy)
        for v in cluster_vias:
            if (round(v.x, 4), round(v.y, 4)) in cluster_keys:
                if point_to_seg_dist(v.x, v.y, wx1, wy1, wx2, wy2) < zone_radius * 0.92:
                    return True
        seg = Track(wx1, wy1, wx2, wy2, track.width, track.layer, track.net)
        ok, _clr, _blk = grid.check_track_clearance(seg, board, min_clr=min_clearance)
        return not ok

    # A* with slight turn penalty for cleaner octilinear routes
    open_heap: List[Tuple[float, float, int, int, Optional[Tuple[int, int]]]] = []
    start_h = _octile_heuristic(start[0], start[1], goal[0], goal[1])
    heapq.heappush(open_heap, (start_h, 0.0, start[0], start[1], None))
    g_score: Dict[Tuple[int, int], float] = {start: 0.0}
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    closed: Set[Tuple[int, int]] = set()
    expansions = 0

    while open_heap and expansions < max_expansions:
        _f, g, ux, uy, prev_dir = heapq.heappop(open_heap)
        if (ux, uy) in closed:
            continue
        if (ux, uy) == goal:
            # Reconstruct path
            path_nodes: List[Tuple[int, int]] = [(ux, uy)]
            cur = (ux, uy)
            while cur in came_from:
                cur = came_from[cur]
                path_nodes.append(cur)
            path_nodes.reverse()
            world_pts: List[Tuple[float, float]] = [to_world(ix, iy) for ix, iy in path_nodes]
            # Anchor exact original endpoints
            world_pts[0] = (track.x1, track.y1)
            world_pts[-1] = (track.x2, track.y2)
            return _simplify_grid_path(world_pts, track.width, track.layer, track.net)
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
                nf = ng + _octile_heuristic(vx, vy, goal[0], goal[1])
                heapq.heappush(open_heap, (nf, ng, vx, vy, (dx, dy)))

    return None


def run_antipad_astar(
    board: BoardModel,
    min_clearance: float = DEFAULT_MIN_CLEARANCE,
    grid_step: float = GRID_STEP,
    window_half: float = WINDOW_HALF,
    cluster_dist: float = CLUSTER_VIA_DIST,
    crossing_dist: float = CROSSING_VIA_DIST,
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
