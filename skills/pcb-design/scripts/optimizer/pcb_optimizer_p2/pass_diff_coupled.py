"""Phase 2: Coupled Differential-Pair Uncoupling Audit & Virtual-Corridor Octilinear A* Router.

Pure Python 3 (standard library only). Units: millimeters (mm).
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

Point = Tuple[float, float]

# 8 octilinear directions: (dx, dy) indexed counter-clockwise (in math coords)
OCT_DIRS: List[Tuple[int, int]] = [
    (1, 0),    # 0: E
    (1, 1),    # 1: NE / SE depending on Y axis
    (0, 1),    # 2: S (KiCad Y-down)
    (-1, 1),   # 3: SW
    (-1, 0),   # 4: W
    (-1, -1),  # 5: NW
    (0, -1),   # 6: N
    (1, -1),   # 7: NE
]

SQRT2 = math.sqrt(2.0)
# Extra length per unit bump height for a 45-degree chamfered trombone:
# 2*sqrt(2)*h - 2*h = 2*(sqrt(2) - 1)*h
TROMBONE_FACTOR = 2.0 * (SQRT2 - 1.0)


@dataclass
class DeltaPatch:
    """DeltaPatch schema compatible with Phase 1."""

    remove_tracks: List[Dict[str, Any]] = field(default_factory=list)
    add_tracks: List[Dict[str, Any]] = field(default_factory=list)
    move_vias: List[Dict[str, Any]] = field(default_factory=list)
    add_vias: List[Dict[str, Any]] = field(default_factory=list)
    remove_vias: List[Dict[str, Any]] = field(default_factory=list)

    def merge(self, other: "DeltaPatch") -> "DeltaPatch":
        self.remove_tracks.extend(other.remove_tracks)
        self.add_tracks.extend(other.add_tracks)
        self.move_vias.extend(other.move_vias)
        self.add_vias.extend(other.add_vias)
        self.remove_vias.extend(other.remove_vias)
        return self

    def to_dict(self) -> Dict[str, List[Dict[str, Any]]]:
        return {
            "remove_tracks": self.remove_tracks,
            "add_tracks": self.add_tracks,
            "move_vias": self.move_vias,
            "add_vias": self.add_vias,
            "remove_vias": self.remove_vias,
        }


# ---------------------------------------------------------------------------
# Pure-Python 2D Geometry Helpers
# ---------------------------------------------------------------------------

def dist(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def point_to_segment_dist(p: Point, a: Point, b: Point) -> float:
    px, py = p
    ax, ay = a
    bx, by = b
    abx = bx - ax
    aby = by - ay
    len_sq = abx * abx + aby * aby
    if len_sq < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * abx + (py - ay) * aby) / len_sq
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    proj_x = ax + t * abx
    proj_y = ay + t * aby
    return math.hypot(px - proj_x, py - proj_y)


def _orient(a: Point, b: Point, c: Point) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _on_segment(a: Point, b: Point, p: Point, eps: float = 1e-9) -> bool:
    return (
        min(a[0], b[0]) - eps <= p[0] <= max(a[0], b[0]) + eps
        and min(a[1], b[1]) - eps <= p[1] <= max(a[1], b[1]) + eps
    )


def segments_intersect(a1: Point, a2: Point, b1: Point, b2: Point) -> bool:
    o1 = _orient(a1, a2, b1)
    o2 = _orient(a1, a2, b2)
    o3 = _orient(b1, b2, a1)
    o4 = _orient(b1, b2, a2)
    if (o1 > 0) != (o2 > 0) and (o3 > 0) != (o4 > 0):
        return True
    eps = 1e-9
    if abs(o1) < eps and _on_segment(a1, a2, b1, eps):
        return True
    if abs(o2) < eps and _on_segment(a1, a2, b2, eps):
        return True
    if abs(o3) < eps and _on_segment(b1, b2, a1, eps):
        return True
    if abs(o4) < eps and _on_segment(b1, b2, a2, eps):
        return True
    return False


def segment_to_segment_dist(a1: Point, a2: Point, b1: Point, b2: Point) -> float:
    if segments_intersect(a1, a2, b1, b2):
        return 0.0
    return min(
        point_to_segment_dist(a1, b1, b2),
        point_to_segment_dist(a2, b1, b2),
        point_to_segment_dist(b1, a1, a2),
        point_to_segment_dist(b2, a1, a2),
    )


def segment_to_aabb_dist(
    a: Point, b: Point, cx: float, cy: float, half_w: float, half_h: float
) -> float:
    """Minimum distance from segment (a, b) to axis-aligned rectangle."""
    min_x, max_x = cx - half_w, cx + half_w
    min_y, max_y = cy - half_h, cy + half_h

    # Check if either endpoint is inside the box
    for px, py in (a, b):
        if min_x <= px <= max_x and min_y <= py <= max_y:
            return 0.0

    # Check intersection / distance to each of the 4 edges
    corners = [
        (min_x, min_y),
        (max_x, min_y),
        (max_x, max_y),
        (min_x, max_y),
    ]
    best = float("inf")
    for i in range(4):
        d = segment_to_segment_dist(a, b, corners[i], corners[(i + 1) % 4])
        if d < best:
            best = d
            if best == 0.0:
                return 0.0
    return best


def polyline_length(pts: Sequence[Point]) -> float:
    return sum(dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def _simplify_collinear(pts: Sequence[Point], eps: float = 1e-6) -> List[Point]:
    if len(pts) <= 2:
        return list(pts)
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        ax, ay = out[-1]
        bx, by = pts[i]
        cx, cy = pts[i + 1]
        v1x, v1y = bx - ax, by - ay
        v2x, v2y = cx - bx, cy - by
        l1 = math.hypot(v1x, v1y)
        l2 = math.hypot(v2x, v2y)
        if l1 < eps:
            continue
        if l2 < eps:
            continue
        cross = abs(v1x * v2y - v1y * v2x) / (l1 * l2)
        dot = (v1x * v2x + v1y * v2y) / (l1 * l2)
        if cross < 1e-4 and dot > 0.0:
            # Collinear and same direction: skip redundant midpoint
            continue
        out.append((bx, by))
    if dist(out[-1], pts[-1]) > eps:
        out.append(pts[-1])
    elif len(out) == 1:
        out.append(pts[-1])
    return out


def _round_pt(p: Point, digits: int = 4) -> Point:
    return (round(p[0], digits), round(p[1], digits))


def _normalize(vx: float, vy: float) -> Point:
    mag = math.hypot(vx, vy)
    if mag < 1e-12:
        return (1.0, 0.0)
    return (vx / mag, vy / mag)


def _pad_on_layer(pad: Dict[str, Any], layer: str) -> bool:
    pad_layer = str(pad.get("layer", ""))
    drill = float(pad.get("drill", 0.0) or 0.0)
    if drill > 0.0:
        return True
    if pad_layer.lower() in ("*", "all", "multi", "*.cu"):
        return True
    return pad_layer == layer


def _via_on_layer(via: Dict[str, Any], layer: str) -> bool:
    layers = via.get("layers")
    if not layers:
        return True
    if isinstance(layers, (list, tuple)):
        if "*" in layers or "all" in layers or layer in layers:
            return True
        # Standard 2-layer through-via spans F.Cu .. B.Cu
        if "F.Cu" in layers and "B.Cu" in layers:
            return True
        return False
    return True


def _segment_clearance_to_obstacles(
    a: Point,
    b: Point,
    width: float,
    layer: str,
    ignore_nets: set,
    tracks: Sequence[Dict[str, Any]],
    pads: Sequence[Dict[str, Any]],
    vias: Sequence[Dict[str, Any]],
) -> float:
    """Return minimum edge-to-edge clearance from segment to all other-net obstacles."""
    half_w = width * 0.5
    min_clr = float("inf")

    for tr in tracks:
        if tr.get("net") in ignore_nets or tr.get("layer") != layer:
            continue
        ta = (float(tr["x1"]), float(tr["y1"]))
        tb = (float(tr["x2"]), float(tr["y2"]))
        tw = float(tr.get("width", 0.15))
        d = segment_to_segment_dist(a, b, ta, tb) - half_w - tw * 0.5
        if d < min_clr:
            min_clr = d

    for via in vias:
        if via.get("net") in ignore_nets or not _via_on_layer(via, layer):
            continue
        vp = (float(via["x"]), float(via["y"]))
        vr = float(via.get("diameter", 0.6)) * 0.5
        d = point_to_segment_dist(vp, a, b) - half_w - vr
        if d < min_clr:
            min_clr = d

    for pad in pads:
        if pad.get("net") in ignore_nets or not _pad_on_layer(pad, layer):
            continue
        px = float(pad["x"])
        py = float(pad["y"])
        pw = float(pad.get("width", 0.5)) * 0.5
        ph = float(pad.get("height", 0.5)) * 0.5
        d = segment_to_aabb_dist(a, b, px, py, pw, ph) - half_w
        if d < min_clr:
            min_clr = d

    return min_clr


def check_polyline_collisions(
    pts: Sequence[Point],
    width: float,
    layer: str,
    ignore_nets: set,
    tracks: Sequence[Dict[str, Any]],
    pads: Sequence[Dict[str, Any]],
    vias: Sequence[Dict[str, Any]],
    min_clr: float,
) -> bool:
    """Return True if polyline has 0 clearance collisions (all clearances >= min_clr)."""
    for i in range(len(pts) - 1):
        clr = _segment_clearance_to_obstacles(
            pts[i], pts[i + 1], width, layer, ignore_nets, tracks, pads, vias
        )
        if clr < min_clr - 1e-6:
            return False
    return True


# ---------------------------------------------------------------------------
# Uncoupled Differential-Pair Detection
# ---------------------------------------------------------------------------

def _pair_pad_positions(
    pads: Sequence[Dict[str, Any]], p_net: str, n_net: str
) -> List[Point]:
    out: List[Point] = []
    for pad in pads:
        if pad.get("net") in (p_net, n_net):
            out.append((float(pad["x"]), float(pad["y"])))
    return out


def _in_fanout_zone(pt: Point, pad_pts: Sequence[Point], radius: float = 2.0) -> bool:
    for pp in pad_pts:
        if dist(pt, pp) <= radius:
            return True
    return False


def audit_diff_pair_uncoupled(
    board: Dict[str, Any],
    nominal_gap: float = 0.2,
    fanout_radius: float = 2.0,
) -> List[Dict[str, Any]]:
    """Identify uncoupled differential-pair segments outside the pad fanout zone.

    Flags `diff_pair_uncoupled` where P and N are separated by more than
    `3 * nominal_gap` outside the `fanout_radius` (default 2.0 mm) zone around
    P/N pads.
    """
    tracks = board.get("tracks", [])
    pads = board.get("pads", [])
    diff_pairs = board.get("diffPairs", [])
    threshold = 3.0 * nominal_gap
    issues: List[Dict[str, Any]] = []

    for dp in diff_pairs:
        p_net = dp["p"]
        n_net = dp["n"]
        name = dp.get("name", f"{p_net}/{n_net}")
        p_tracks = [t for t in tracks if t.get("net") == p_net]
        n_tracks = [t for t in tracks if t.get("net") == n_net]
        pad_pts = _pair_pad_positions(pads, p_net, n_net)

        uncoupled_p: List[Dict[str, Any]] = []
        uncoupled_n: List[Dict[str, Any]] = []
        max_sep = 0.0

        for seg in p_tracks:
            layer = seg.get("layer", "F.Cu")
            a = (float(seg["x1"]), float(seg["y1"]))
            b = (float(seg["x2"]), float(seg["y2"]))
            seg_len = dist(a, b)
            samples = max(2, int(math.ceil(seg_len / 0.5)) + 1)
            partner_segs = [nt for nt in n_tracks if nt.get("layer") == layer]
            is_uncoupled = False
            for k in range(samples):
                t = k / (samples - 1) if samples > 1 else 0.5
                pt = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
                if _in_fanout_zone(pt, pad_pts, fanout_radius):
                    continue
                if not partner_segs:
                    d_min = float("inf")
                else:
                    d_min = min(
                        point_to_segment_dist(
                            pt,
                            (float(nt["x1"]), float(nt["y1"])),
                            (float(nt["x2"]), float(nt["y2"])),
                        )
                        for nt in partner_segs
                    )
                if d_min > threshold:
                    is_uncoupled = True
                    if math.isfinite(d_min) and d_min > max_sep:
                        max_sep = d_min
            if is_uncoupled:
                uncoupled_p.append(seg)

        for seg in n_tracks:
            layer = seg.get("layer", "F.Cu")
            a = (float(seg["x1"]), float(seg["y1"]))
            b = (float(seg["x2"]), float(seg["y2"]))
            seg_len = dist(a, b)
            samples = max(2, int(math.ceil(seg_len / 0.5)) + 1)
            partner_segs = [pt_s for pt_s in p_tracks if pt_s.get("layer") == layer]
            is_uncoupled = False
            for k in range(samples):
                t = k / (samples - 1) if samples > 1 else 0.5
                pt = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
                if _in_fanout_zone(pt, pad_pts, fanout_radius):
                    continue
                if not partner_segs:
                    d_min = float("inf")
                else:
                    d_min = min(
                        point_to_segment_dist(
                            pt,
                            (float(ps["x1"]), float(ps["y1"])),
                            (float(ps["x2"]), float(ps["y2"])),
                        )
                        for ps in partner_segs
                    )
                if d_min > threshold:
                    is_uncoupled = True
                    if math.isfinite(d_min) and d_min > max_sep:
                        max_sep = d_min
            if is_uncoupled:
                uncoupled_n.append(seg)

        if uncoupled_p or uncoupled_n:
            issues.append(
                {
                    "type": "diff_pair_uncoupled",
                    "pair": name,
                    "p": p_net,
                    "n": n_net,
                    "protocol": dp.get("protocol", ""),
                    "threshold_mm": threshold,
                    "max_separation_mm": round(max_sep, 4),
                    "p_segments": uncoupled_p,
                    "n_segments": uncoupled_n,
                }
            )

    return issues


# ---------------------------------------------------------------------------
# Coupled Virtual-Corridor Octilinear A* Router
# ---------------------------------------------------------------------------

def _extract_chain_endpoints(segments: Sequence[Dict[str, Any]]) -> Tuple[Point, Point]:
    """Extract start and end anchor points of a connected (or unordered) track set."""
    if not segments:
        raise ValueError("Cannot extract endpoints from empty segment list")
    degree: Dict[Tuple[float, float], int] = {}
    pts_map: Dict[Tuple[float, float], Point] = {}
    for seg in segments:
        a = _round_pt((float(seg["x1"]), float(seg["y1"])), 3)
        b = _round_pt((float(seg["x2"]), float(seg["y2"])), 3)
        degree[a] = degree.get(a, 0) + 1
        degree[b] = degree.get(b, 0) + 1
        pts_map[a] = a
        pts_map[b] = b
    endpoints = [pts_map[k] for k, v in degree.items() if v == 1]
    if len(endpoints) >= 2:
        # Pick the farthest pair of degree-1 vertices
        best_pair = (endpoints[0], endpoints[1])
        best_d = -1.0
        for i in range(len(endpoints)):
            for j in range(i + 1, len(endpoints)):
                d = dist(endpoints[i], endpoints[j])
                if d > best_d:
                    best_d = d
                    best_pair = (endpoints[i], endpoints[j])
        return best_pair
    # Fallback: farthest vertices overall
    all_pts = list(pts_map.values())
    best_pair = (all_pts[0], all_pts[-1])
    best_d = -1.0
    for i in range(len(all_pts)):
        for j in range(i + 1, len(all_pts)):
            d = dist(all_pts[i], all_pts[j])
            if d > best_d:
                best_d = d
                best_pair = (all_pts[i], all_pts[j])
    return best_pair


def _octile_dist(a: Tuple[int, int], b: Tuple[int, int]) -> float:
    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])
    return (dx + dy) + (SQRT2 - 2.0) * min(dx, dy)


def _point_blocked(
    pt: Point,
    inflated_radius: float,
    layer: str,
    ignore_nets: set,
    tracks: Sequence[Dict[str, Any]],
    pads: Sequence[Dict[str, Any]],
    vias: Sequence[Dict[str, Any]],
) -> bool:
    for tr in tracks:
        if tr.get("net") in ignore_nets or tr.get("layer") != layer:
            continue
        ta = (float(tr["x1"]), float(tr["y1"]))
        tb = (float(tr["x2"]), float(tr["y2"]))
        tw = float(tr.get("width", 0.15)) * 0.5
        if point_to_segment_dist(pt, ta, tb) < inflated_radius + tw:
            return True

    for via in vias:
        if via.get("net") in ignore_nets or not _via_on_layer(via, layer):
            continue
        vp = (float(via["x"]), float(via["y"]))
        vr = float(via.get("diameter", 0.6)) * 0.5
        if dist(pt, vp) < inflated_radius + vr:
            return True

    for pad in pads:
        if pad.get("net") in ignore_nets or not _pad_on_layer(pad, layer):
            continue
        px = float(pad["x"])
        py = float(pad["y"])
        pw = float(pad.get("width", 0.5)) * 0.5
        ph = float(pad.get("height", 0.5)) * 0.5
        dx = max(abs(pt[0] - px) - pw, 0.0)
        dy = max(abs(pt[1] - py) - ph, 0.0)
        if math.hypot(dx, dy) < inflated_radius:
            return True

    return False


def route_centerline_astar(
    start: Point,
    goal: Point,
    layer: str,
    ignore_nets: set,
    tracks: Sequence[Dict[str, Any]],
    pads: Sequence[Dict[str, Any]],
    vias: Sequence[Dict[str, Any]],
    track_width: float = 0.2,
    nominal_gap: float = 0.2,
    min_clr: float = 0.2,
    grid_step: float = 0.25,
    margin: float = 6.0,
    preferred_start_dir: Optional[Point] = None,
) -> Optional[List[Point]]:
    """Octilinear A* centerline router with inflated virtual-corridor clearance.

    Inflates obstacles by `(2 * w + s) / 2 + min_clr` so the coupled pair fits
    cleanly. Restricts heading changes to `<= 45°` per step to eliminate 90° bends.
    """
    inflated_radius = (2.0 * track_width + nominal_gap) * 0.5 + min_clr

    min_x = min(start[0], goal[0]) - margin
    max_x = max(start[0], goal[0]) + margin
    min_y = min(start[1], goal[1]) - margin
    max_y = max(start[1], goal[1]) + margin

    # Adapt grid step if bounding box is large so search stays fast in pure Python
    span = max(max_x - min_x, max_y - min_y)
    if span / grid_step > 140:
        grid_step = max(grid_step, span / 120.0)

    def to_grid(p: Point) -> Tuple[int, int]:
        return (int(round((p[0] - min_x) / grid_step)), int(round((p[1] - min_y) / grid_step)))

    def to_world(g: Tuple[int, int]) -> Point:
        return (min_x + g[0] * grid_step, min_y + g[1] * grid_step)

    gx_max = int(math.ceil((max_x - min_x) / grid_step))
    gy_max = int(math.ceil((max_y - min_y) / grid_step))

    start_g = to_grid(start)
    goal_g = to_grid(goal)

    blocked_cache: Dict[Tuple[int, int], bool] = {}

    def is_blocked(g: Tuple[int, int]) -> bool:
        if g == start_g or g == goal_g:
            return False
        if g[0] < 0 or g[0] > gx_max or g[1] < 0 or g[1] > gy_max:
            return True
        val = blocked_cache.get(g)
        if val is None:
            val = _point_blocked(
                to_world(g), inflated_radius, layer, ignore_nets, tracks, pads, vias
            )
            blocked_cache[g] = val
        return val

    # Pick initial direction index matching preferred_start_dir if provided
    pref_dir_idx: Optional[int] = None
    if preferred_start_dir is not None:
        pdx, pdy = _normalize(preferred_start_dir[0], preferred_start_dir[1])
        best_dot = -2.0
        for idx, (dx, dy) in enumerate(OCT_DIRS):
            ux, uy = _normalize(float(dx), float(dy))
            dot = ux * pdx + uy * pdy
            if dot > best_dot:
                best_dot = dot
                pref_dir_idx = idx

    # State: (gx, gy, dir_idx) where dir_idx = -1 at start
    start_state = (start_g[0], start_g[1], -1)
    open_heap: List[Tuple[float, float, Tuple[int, int, int]]] = [
        (_octile_dist(start_g, goal_g), 0.0, start_state)
    ]
    g_score: Dict[Tuple[int, int, int], float] = {start_state: 0.0}
    came_from: Dict[Tuple[int, int, int], Tuple[int, int, int]] = {}
    turn_penalty = 0.25

    best_goal_state: Optional[Tuple[int, int, int]] = None
    max_expansions = 40000
    expansions = 0

    while open_heap and expansions < max_expansions:
        _f, cur_g, state = heapq.heappop(open_heap)
        if cur_g > g_score.get(state, float("inf")) + 1e-9:
            continue
        expansions += 1
        cx, cy, cdir = state
        if (cx, cy) == goal_g:
            best_goal_state = state
            break

        if cdir == -1:
            allowed_dirs = (pref_dir_idx,) if pref_dir_idx is not None else range(8)
        else:
            # Restrict to straight or +/-45 degree turn: eliminates 90-degree bends!
            allowed_dirs = (cdir, (cdir + 1) % 8, (cdir - 1) % 8)

        for ndir in allowed_dirs:
            dx, dy = OCT_DIRS[ndir]
            nx, ny = cx + dx, cy + dy
            ng = (nx, ny)
            if is_blocked(ng):
                continue
            step_cost = SQRT2 if (dx != 0 and dy != 0) else 1.0
            t_pen = 0.0 if (cdir == -1 or ndir == cdir) else turn_penalty
            tentative = cur_g + step_cost + t_pen
            nstate = (nx, ny, ndir)
            if tentative < g_score.get(nstate, float("inf")):
                g_score[nstate] = tentative
                came_from[nstate] = state
                h = _octile_dist(ng, goal_g)
                heapq.heappush(open_heap, (tentative + h, tentative, nstate))

    if best_goal_state is None:
        return None

    # Reconstruct path
    path_g: List[Tuple[int, int]] = []
    cur: Optional[Tuple[int, int, int]] = best_goal_state
    while cur is not None:
        path_g.append((cur[0], cur[1]))
        cur = came_from.get(cur)
    path_g.reverse()

    world_pts = [to_world(g) for g in path_g]
    world_pts[0] = start
    world_pts[-1] = goal
    return _simplify_collinear(world_pts)


# ---------------------------------------------------------------------------
# Parallel Offset Expansion with Exact 45° Mitered Corners
# ---------------------------------------------------------------------------

def expand_centerline_mitered(
    centerline: Sequence[Point],
    offset: float,
) -> List[Point]:
    """Offset a polyline by signed `offset` (left of direction) using exact miter joins.

    For 45° octilinear turns, the miter factor is `1/cos(22.5°) ≈ 1.0824`,
    yielding crisp, overlap-free 45° parallel corners.
    """
    pts = _simplify_collinear(centerline)
    if len(pts) < 2:
        return list(pts)

    normals: List[Point] = []
    for i in range(len(pts) - 1):
        ux, uy = _normalize(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        normals.append((-uy, ux))

    result: List[Point] = []
    # Start vertex
    result.append((pts[0][0] + offset * normals[0][0], pts[0][1] + offset * normals[0][1]))

    # Interior vertices: exact bisector intersection
    for i in range(1, len(pts) - 1):
        n1 = normals[i - 1]
        n2 = normals[i]
        denom = 1.0 + (n1[0] * n2[0] + n1[1] * n2[1])
        if denom < 0.2:
            # Guard against extreme hairpin bends
            mx = (n1[0] + n2[0]) * 0.5
            my = (n1[1] + n2[1]) * 0.5
            result.append((pts[i][0] + offset * mx, pts[i][1] + offset * my))
        else:
            bx = (n1[0] + n2[0]) / denom
            by = (n1[1] + n2[1]) / denom
            result.append((pts[i][0] + offset * bx, pts[i][1] + offset * by))

    # End vertex
    result.append(
        (pts[-1][0] + offset * normals[-1][0], pts[-1][1] + offset * normals[-1][1])
    )
    return _simplify_collinear(result)


def octilinear_stub(a: Point, b: Point) -> List[Point]:
    """Connect two points `a` and `b` using a clean 45° + axial stub (no 90° bends)."""
    if dist(a, b) < 1e-4:
        return [a]
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    adx = abs(dx)
    ady = abs(dy)
    if adx < 1e-4 or ady < 1e-4 or abs(adx - ady) < 1e-4:
        return [a, b]
    diag = min(adx, ady)
    sx = 1.0 if dx > 0 else -1.0
    sy = 1.0 if dy > 0 else -1.0
    mid = (a[0] + sx * diag, a[1] + sy * diag)
    return _simplify_collinear([a, mid, b])


# ---------------------------------------------------------------------------
# Compliant >= 3W 45° Mini-Trombone Length Matching
# ---------------------------------------------------------------------------

def insert_mini_trombone(
    pts: List[Point],
    delta_l: float,
    track_width: float,
    outward_sign: float,
    layer: str,
    ignore_nets: set,
    tracks: Sequence[Dict[str, Any]],
    pads: Sequence[Dict[str, Any]],
    vias: Sequence[Dict[str, Any]],
    min_clr: float,
) -> Optional[List[Point]]:
    """Insert a compliant >= 3W 45° mini-trombone bump on the longest straight segment.

    Adds `delta_l` mm of length on the outward side (`outward_sign` is +1 or -1
    relative to segment left normal) so the pair remains coupled and never overlaps.
    """
    if delta_l <= 0.0:
        return list(pts)

    min_flat = max(3.0 * track_width, 0.3)
    # Candidate segments sorted longest first
    segs = sorted(
        [(i, dist(pts[i], pts[i + 1])) for i in range(len(pts) - 1)],
        key=lambda x: x[1],
        reverse=True,
    )

    h = delta_l / TROMBONE_FACTOR
    # Ensure bump height is compliant (>= 3W only if needed for multi-bump, otherwise exact h)
    # If required base span 2*h + min_flat doesn't fit in one bump, split into multiple bumps.
    for seg_idx, seg_len in segs:
        a = pts[seg_idx]
        b = pts[seg_idx + 1]
        if seg_len < min_flat + 0.4:
            continue

        # Try 1 bump, then 2, 3, ... if needed to fit height/length nicely
        for n_bumps in (1, 2, 3, 4):
            h_each = h / n_bumps
            span_each = 2.0 * h_each + min_flat
            gap_between = max(3.0 * track_width, 0.35)
            total_needed = n_bumps * span_each + (n_bumps - 1) * gap_between
            if total_needed > seg_len - 0.2:
                continue

            ux, uy = _normalize(b[0] - a[0], b[1] - a[1])
            nx, ny = -uy * outward_sign, ux * outward_sign

            margin_start = (seg_len - total_needed) * 0.5
            bump_pts: List[Point] = []
            cursor = margin_start
            for _ in range(n_bumps):
                p0 = (a[0] + ux * cursor, a[1] + uy * cursor)
                p1 = (p0[0] + ux * h_each + nx * h_each, p0[1] + uy * h_each + ny * h_each)
                p2 = (p1[0] + ux * min_flat, p1[1] + uy * min_flat)
                p3 = (p2[0] + ux * h_each - nx * h_each, p2[1] + uy * h_each - ny * h_each)
                bump_pts.extend([p0, p1, p2, p3])
                cursor += span_each + gap_between

            candidate = pts[: seg_idx + 1] + bump_pts + pts[seg_idx + 1 :]
            candidate = _simplify_collinear(candidate)
            if check_polyline_collisions(
                candidate, track_width, layer, ignore_nets, tracks, pads, vias, min_clr
            ):
                return candidate

        # Also try opposite side if outward side is blocked by an obstacle
        outward_flip = -outward_sign
        for n_bumps in (1, 2, 3, 4):
            h_each = h / n_bumps
            span_each = 2.0 * h_each + min_flat
            gap_between = max(3.0 * track_width, 0.35)
            total_needed = n_bumps * span_each + (n_bumps - 1) * gap_between
            if total_needed > seg_len - 0.2:
                continue
            ux, uy = _normalize(b[0] - a[0], b[1] - a[1])
            nx, ny = -uy * outward_flip, ux * outward_flip
            margin_start = (seg_len - total_needed) * 0.5
            bump_pts = []
            cursor = margin_start
            for _ in range(n_bumps):
                p0 = (a[0] + ux * cursor, a[1] + uy * cursor)
                p1 = (p0[0] + ux * h_each + nx * h_each, p0[1] + uy * h_each + ny * h_each)
                p2 = (p1[0] + ux * min_flat, p1[1] + uy * min_flat)
                p3 = (p2[0] + ux * h_each - nx * h_each, p2[1] + uy * h_each - ny * h_each)
                bump_pts.extend([p0, p1, p2, p3])
                cursor += span_each + gap_between
            candidate = pts[: seg_idx + 1] + bump_pts + pts[seg_idx + 1 :]
            candidate = _simplify_collinear(candidate)
            if check_polyline_collisions(
                candidate, track_width, layer, ignore_nets, tracks, pads, vias, min_clr
            ):
                return candidate

    return None


# ---------------------------------------------------------------------------
# High-Level Pass Entry Point
# ---------------------------------------------------------------------------

def _polyline_to_tracks(
    pts: Sequence[Point], width: float, layer: str, net: str
) -> List[Dict[str, Any]]:
    out: List[Dict[str, Any]] = []
    for i in range(len(pts) - 1):
        a = _round_pt(pts[i])
        b = _round_pt(pts[i + 1])
        if dist(a, b) < 1e-4:
            continue
        out.append(
            {
                "x1": a[0],
                "y1": a[1],
                "x2": b[0],
                "y2": b[1],
                "width": round(width, 4),
                "layer": layer,
                "net": net,
            }
        )
    return out


def run_diff_coupled_pass(
    board: Dict[str, Any],
    nominal_gap: float = 0.2,
    min_clr: float = 0.18,
    grid_step: float = 0.25,
    max_skew_mm: float = 0.08,
    fanout_radius: float = 2.0,
) -> Tuple[DeltaPatch, Dict[str, Any]]:
    """Audit uncoupled differential pairs and reroute via Coupled Virtual-Corridor A*.

    Returns `(delta_patch, report)`.
    """
    tracks = board.get("tracks", [])
    pads = board.get("pads", [])
    vias = board.get("vias", [])
    issues = audit_diff_pair_uncoupled(
        board, nominal_gap=nominal_gap, fanout_radius=fanout_radius
    )

    patch = DeltaPatch()
    routed_pairs: List[Dict[str, Any]] = []
    skipped_pairs: List[Dict[str, Any]] = []

    for issue in issues:
        p_net = issue["p"]
        n_net = issue["n"]
        p_all = [t for t in tracks if t.get("net") == p_net]
        n_all = [t for t in tracks if t.get("net") == n_net]
        if not p_all or not n_all:
            skipped_pairs.append({"pair": issue["pair"], "reason": "missing_leg_tracks"})
            continue

        # Operate on the dominant shared layer
        p_layers = {t.get("layer", "F.Cu") for t in p_all}
        n_layers = {t.get("layer", "F.Cu") for t in n_all}
        shared = sorted(p_layers & n_layers)
        if not shared:
            skipped_pairs.append({"pair": issue["pair"], "reason": "no_shared_layer"})
            continue
        layer = shared[0]
        p_segs = [t for t in p_all if t.get("layer", "F.Cu") == layer]
        n_segs = [t for t in n_all if t.get("layer", "F.Cu") == layer]

        track_width = float(p_segs[0].get("width", 0.2))
        offset = (track_width + nominal_gap) * 0.5

        p_a, p_b = _extract_chain_endpoints(p_segs)
        n_a, n_b = _extract_chain_endpoints(n_segs)

        # Pair up corresponding start/end anchors (minimize sum of distances)
        if dist(p_a, n_a) + dist(p_b, n_b) <= dist(p_a, n_b) + dist(p_b, n_a):
            p_start, p_end = p_a, p_b
            n_start, n_end = n_a, n_b
        else:
            p_start, p_end = p_a, p_b
            n_start, n_end = n_b, n_a

        mid_start = ((p_start[0] + n_start[0]) * 0.5, (p_start[1] + n_start[1]) * 0.5)
        mid_end = ((p_end[0] + n_end[0]) * 0.5, (p_end[1] + n_end[1]) * 0.5)

        # Compute preferred start direction perpendicular to the P-N entry axis
        pn_dx = p_start[0] - n_start[0]
        pn_dy = p_start[1] - n_start[1]
        perp = (-pn_dy, pn_dx)
        goal_vec = (mid_end[0] - mid_start[0], mid_end[1] - mid_start[1])
        if perp[0] * goal_vec[0] + perp[1] * goal_vec[1] < 0.0:
            perp = (-perp[0], -perp[1])
        pref_dir = perp if math.hypot(*perp) > 1e-6 else None

        ignore_nets = {p_net, n_net}
        centerline = route_centerline_astar(
            mid_start,
            mid_end,
            layer=layer,
            ignore_nets=ignore_nets,
            tracks=tracks,
            pads=pads,
            vias=vias,
            track_width=track_width,
            nominal_gap=nominal_gap,
            min_clr=min_clr,
            grid_step=grid_step,
            preferred_start_dir=pref_dir,
        )
        if centerline is None or len(centerline) < 2:
            # Fallback to unconstrained initial direction
            centerline = route_centerline_astar(
                mid_start,
                mid_end,
                layer=layer,
                ignore_nets=ignore_nets,
                tracks=tracks,
                pads=pads,
                vias=vias,
                track_width=track_width,
                nominal_gap=nominal_gap,
                min_clr=min_clr,
                grid_step=grid_step,
            )
        if centerline is None or len(centerline) < 2:
            skipped_pairs.append({"pair": issue["pair"], "reason": "astar_no_path"})
            continue

        # Determine which side (+offset left normal vs -offset) corresponds to P
        ux, uy = _normalize(
            centerline[1][0] - centerline[0][0], centerline[1][1] - centerline[0][1]
        )
        lnx, lny = -uy, ux
        p_side = (p_start[0] - mid_start[0]) * lnx + (p_start[1] - mid_start[1]) * lny
        p_sign = 1.0 if p_side >= 0.0 else -1.0
        n_sign = -p_sign

        p_corr = expand_centerline_mitered(centerline, p_sign * offset)
        n_corr = expand_centerline_mitered(centerline, n_sign * offset)

        def _trim_overshoot(corr: List[Point], anchor: Point, at_end: bool) -> List[Point]:
            if len(corr) < 2:
                return list(corr)
            out = list(corr)
            if at_end:
                a, b = out[-2], out[-1]
                abx, aby = b[0] - a[0], b[1] - a[1]
                l2 = abx * abx + aby * aby
                if l2 > 1e-12:
                    dot = (anchor[0] - b[0]) * abx + (anchor[1] - b[1]) * aby
                    if dot < 0.0:
                        t = ((anchor[0] - a[0]) * abx + (anchor[1] - a[1]) * aby) / l2
                        t = max(0.0, min(1.0, t))
                        out[-1] = (a[0] + t * abx, a[1] + t * aby)
            else:
                a, b = out[1], out[0]
                abx, aby = b[0] - a[0], b[1] - a[1]
                l2 = abx * abx + aby * aby
                if l2 > 1e-12:
                    dot = (anchor[0] - b[0]) * abx + (anchor[1] - b[1]) * aby
                    if dot < 0.0:
                        t = ((anchor[0] - a[0]) * abx + (anchor[1] - a[1]) * aby) / l2
                        t = max(0.0, min(1.0, t))
                        out[0] = (a[0] + t * abx, a[1] + t * aby)
            return _simplify_collinear(out)

        def _join_with_stubs(start: Point, corr: List[Point], end: Point) -> List[Point]:
            trimmed = _trim_overshoot(corr, start, at_end=False)
            trimmed = _trim_overshoot(trimmed, end, at_end=True)
            if len(trimmed) >= 2 and dist(start, trimmed[0]) <= 0.5:
                trimmed[0] = start
                head = []
            else:
                head = octilinear_stub(start, trimmed[0])
            if len(trimmed) >= 2 and dist(trimmed[-1], end) <= 0.5:
                trimmed[-1] = end
                tail = []
            else:
                tail = octilinear_stub(trimmed[-1], end)
            return _simplify_collinear(head + trimmed + tail)

        # Clean 45° entry/exit fan-in stubs (with overshoot trimming)
        p_full = _join_with_stubs(p_start, p_corr, p_end)
        n_full = _join_with_stubs(n_start, n_corr, n_end)

        # Verify 0 collisions on both P and N against other nets
        p_ok = check_polyline_collisions(
            p_full, track_width, layer, ignore_nets, tracks, pads, vias, min_clr
        )
        n_ok = check_polyline_collisions(
            n_full, track_width, layer, ignore_nets, tracks, pads, vias, min_clr
        )
        if not (p_ok and n_ok):
            skipped_pairs.append({"pair": issue["pair"], "reason": "collision_check_failed"})
            continue

        # Length matching: insert compliant >= 3W 45° mini-trombone if |Lp - Ln| > max_skew_mm
        l_p = polyline_length(p_full)
        l_n = polyline_length(n_full)
        skew = abs(l_p - l_n)
        trombone_inserted = False
        if skew > max_skew_mm:
            if l_p < l_n:
                bumped = insert_mini_trombone(
                    p_full,
                    l_n - l_p,
                    track_width=track_width,
                    outward_sign=p_sign,
                    layer=layer,
                    ignore_nets=ignore_nets,
                    tracks=tracks,
                    pads=pads,
                    vias=vias,
                    min_clr=min_clr,
                )
                if bumped is not None:
                    p_full = bumped
                    trombone_inserted = True
            else:
                bumped = insert_mini_trombone(
                    n_full,
                    l_p - l_n,
                    track_width=track_width,
                    outward_sign=n_sign,
                    layer=layer,
                    ignore_nets=ignore_nets,
                    tracks=tracks,
                    pads=pads,
                    vias=vias,
                    min_clr=min_clr,
                )
                if bumped is not None:
                    n_full = bumped
                    trombone_inserted = True

        l_p_final = polyline_length(p_full)
        l_n_final = polyline_length(n_full)
        skew_final = abs(l_p_final - l_n_final)

        # Emit DeltaPatch entries
        for seg in p_segs + n_segs:
            patch.remove_tracks.append(
                {
                    "x1": seg["x1"],
                    "y1": seg["y1"],
                    "x2": seg["x2"],
                    "y2": seg["y2"],
                    "layer": seg["layer"],
                    "net": seg["net"],
                }
            )

        patch.add_tracks.extend(_polyline_to_tracks(p_full, track_width, layer, p_net))
        patch.add_tracks.extend(_polyline_to_tracks(n_full, track_width, layer, n_net))

        routed_pairs.append(
            {
                "pair": issue["pair"],
                "layer": layer,
                "length_p_mm": round(l_p_final, 4),
                "length_n_mm": round(l_n_final, 4),
                "skew_before_mm": round(skew, 4),
                "skew_after_mm": round(skew_final, 4),
                "trombone_inserted": trombone_inserted,
                "collision_free": True,
            }
        )

    report = {
        "issues_found": len(issues),
        "issues": [
            {k: v for k, v in iss.items() if k not in ("p_segments", "n_segments")}
            for iss in issues
        ],
        "routed": routed_pairs,
        "skipped": skipped_pairs,
    }
    return patch, report
