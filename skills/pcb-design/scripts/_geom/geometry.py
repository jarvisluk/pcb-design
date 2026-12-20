"""Pure 2D geometry, spatial clustering, and pad/via/pour proximity helpers."""

from __future__ import annotations

import math
from collections import defaultdict

from .models import EPS, Pad, Pour, Segment, Via


def _pt_to_seg_dist_sq(px: float, py: float, s: Segment) -> tuple[float, float, float, float]:
    """Return (dist_sq, proj_x, proj_y, t_clamped)."""
    vx = s.ex - s.sx
    vy = s.ey - s.sy
    l2 = vx * vx + vy * vy
    if l2 <= 1e-12:
        dx = px - s.sx
        dy = py - s.sy
        return dx * dx + dy * dy, s.sx, s.sy, 0.0
    t = ((px - s.sx) * vx + (py - s.sy) * vy) / l2
    t_c = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    qx = s.sx + t_c * vx
    qy = s.sy + t_c * vy
    dx = px - qx
    dy = py - qy
    return dx * dx + dy * dy, qx, qy, t_c


def _seg_to_seg_dist(s1: Segment, s2: Segment) -> float:
    if _segments_intersect(s1, s2):
        return 0.0
    d2 = min(
        _pt_to_seg_dist_sq(s1.sx, s1.sy, s2)[0],
        _pt_to_seg_dist_sq(s1.ex, s1.ey, s2)[0],
        _pt_to_seg_dist_sq(s2.sx, s2.sy, s1)[0],
        _pt_to_seg_dist_sq(s2.ex, s2.ey, s1)[0],
    )
    return math.sqrt(d2)


def _orient(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> float:
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def _on_segment(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> bool:
    return (
        min(ax, bx) - EPS <= cx <= max(ax, bx) + EPS
        and min(ay, by) - EPS <= cy <= max(ay, by) + EPS
    )


def _segments_intersect(s1: Segment, s2: Segment) -> bool:
    o1 = _orient(s1.sx, s1.sy, s1.ex, s1.ey, s2.sx, s2.sy)
    o2 = _orient(s1.sx, s1.sy, s1.ex, s1.ey, s2.ex, s2.ey)
    o3 = _orient(s2.sx, s2.sy, s2.ex, s2.ey, s1.sx, s1.sy)
    o4 = _orient(s2.sx, s2.sy, s2.ex, s2.ey, s1.ex, s1.ey)
    if (o1 > EPS and o2 < -EPS or o1 < -EPS and o2 > EPS) and (
        o3 > EPS and o4 < -EPS or o3 < -EPS and o4 > EPS
    ):
        return True
    if abs(o1) <= EPS and _on_segment(s1.sx, s1.sy, s1.ex, s1.ey, s2.sx, s2.sy):
        return True
    if abs(o2) <= EPS and _on_segment(s1.sx, s1.sy, s1.ex, s1.ey, s2.ex, s2.ey):
        return True
    if abs(o3) <= EPS and _on_segment(s2.sx, s2.sy, s2.ex, s2.ey, s1.sx, s1.sy):
        return True
    if abs(o4) <= EPS and _on_segment(s2.sx, s2.sy, s2.ex, s2.ey, s1.ex, s1.ey):
        return True
    return False


def _pt_near_pad(x: float, y: float, layer: str | None, pads: list[Pad], margin: float) -> bool:
    for p in pads:
        if layer is not None and not p.is_through_hole and p.layer != layer:
            continue
        rx = max(p.width * 0.5, 0.15) + margin
        ry = max(p.height * 0.5, 0.15) + margin
        if abs(x - p.x) <= rx and abs(y - p.y) <= ry:
            if math.hypot(x - p.x, y - p.y) <= max(rx, ry):
                return True
    return False


def _round_pt(x: float, y: float) -> list[float]:
    return [round(x, 3), round(y, 3)]


def _split_t_junctions(segs: list[Segment], tol: float) -> list[Segment]:
    """Split segments where another same-layer segment endpoint lands on their interior."""
    if len(segs) <= 1:
        return segs
    tol2 = tol * tol
    split_params: dict[int, list[float]] = defaultdict(list)

    # Spatial grid for fast endpoint lookup
    cell = max(tol * 20.0, 1.0)
    pts: list[tuple[float, float]] = []
    for s in segs:
        pts.append((s.sx, s.sy))
        pts.append((s.ex, s.ey))

    grid: dict[tuple[int, int], list[int]] = defaultdict(list)
    for idx, s in enumerate(segs):
        x0 = int(math.floor((min(s.sx, s.ex) - tol) / cell))
        x1 = int(math.floor((max(s.sx, s.ex) + tol) / cell))
        y0 = int(math.floor((min(s.sy, s.ey) - tol) / cell))
        y1 = int(math.floor((max(s.sy, s.ey) + tol) / cell))
        for gx in range(x0, x1 + 1):
            for gy in range(y0, y1 + 1):
                grid[(gx, gy)].append(idx)

    for px, py in pts:
        key = (int(math.floor(px / cell)), int(math.floor(py / cell)))
        for s_idx in grid.get(key, ()):
            s = segs[s_idx]
            d2, _, _, t = _pt_to_seg_dist_sq(px, py, s)
            if d2 <= tol2 and 0.0 < t < 1.0:
                if t * s.length > tol and (1.0 - t) * s.length > tol:
                    split_params[s_idx].append(t)

    if not split_params:
        return segs

    out: list[Segment] = []
    for idx, s in enumerate(segs):
        ts = split_params.get(idx)
        if not ts:
            out.append(s)
            continue
        ts_sorted = sorted(ts)
        dedup_ts: list[float] = []
        for t in ts_sorted:
            if not dedup_ts or (t - dedup_ts[-1]) * s.length > tol:
                dedup_ts.append(t)
        prev_t = 0.0
        for sub_i, t in enumerate(dedup_ts + [1.0]):
            x1 = s.sx + prev_t * s.dx
            y1 = s.sy + prev_t * s.dy
            x2 = s.sx + t * s.dx
            y2 = s.sy + t * s.dy
            if math.hypot(x2 - x1, y2 - y1) > 1e-4:
                out.append(
                    Segment(
                        seg_id=f"{s.seg_id}_p{sub_i}",
                        net=s.net,
                        layer=s.layer,
                        sx=x1,
                        sy=y1,
                        ex=x2,
                        ey=y2,
                        width=s.width,
                    )
                )
            prev_t = t
    return out


def _weighted_median_width(segs: list[Segment]) -> float:
    pairs = sorted((s.width, s.length) for s in segs if s.width > 0 and s.length > 0)
    if not pairs:
        return 0.15
    total = sum(l for _, l in pairs)
    acc = 0.0
    for w, l in pairs:
        acc += l
        if acc >= total * 0.5:
            return w
    return pairs[-1][0]


def _group_connected_segments(segs: list[Segment], snap: float) -> list[list[Segment]]:
    if not segs:
        return []
    n = len(segs)
    visited = [False] * n
    groups: list[list[Segment]] = []
    for i in range(n):
        if visited[i]:
            continue
        comp = [segs[i]]
        visited[i] = True
        queue = [i]
        qi = 0
        while qi < len(queue):
            cur = segs[queue[qi]]
            qi += 1
            for j in range(n):
                if visited[j]:
                    continue
                nxt = segs[j]
                if (
                    math.hypot(cur.sx - nxt.sx, cur.sy - nxt.sy) <= snap
                    or math.hypot(cur.sx - nxt.ex, cur.sy - nxt.ey) <= snap
                    or math.hypot(cur.ex - nxt.sx, cur.ey - nxt.sy) <= snap
                    or math.hypot(cur.ex - nxt.ex, cur.ey - nxt.ey) <= snap
                ):
                    visited[j] = True
                    queue.append(j)
                    comp.append(nxt)
        groups.append(comp)
    return groups


def _pt_near_via(x: float, y: float, via: Via, snap: float) -> bool:
    tol = max(snap, (via.diameter / 2.0 if via.diameter > 0 else 0.0) + snap)
    return math.hypot(x - via.x, y - via.y) <= tol


def _quantize_pt(x: float, y: float, snap: float) -> tuple[int, int]:
    scale = max(snap, 1e-4)
    return (round(x / scale), round(y / scale))


def _run_terminal_endpoints(
    run_segs: list[Segment],
    snap: float,
) -> list[tuple[float, float]]:
    if not run_segs:
        return []
    counts: dict[tuple[int, int], list[tuple[float, float]]] = {}
    for s in run_segs:
        for pt in ((s.sx, s.sy), (s.ex, s.ey)):
            key = _quantize_pt(pt[0], pt[1], snap)
            counts.setdefault(key, []).append(pt)
    terminals = [pts[0] for pts in counts.values() if len(pts) == 1]
    if terminals:
        return terminals
    return [(run_segs[0].sx, run_segs[0].sy), (run_segs[-1].ex, run_segs[-1].ey)]


def _via_near_any_pad(via: Via, net_pads: list[Pad], pad_radius_mm: float) -> bool:
    if pad_radius_mm <= 0 or not net_pads:
        return False
    for p in net_pads:
        if math.hypot(via.x - p.x, via.y - p.y) <= pad_radius_mm:
            return True
    return False


def _via_connected_track_layers(
    via: Via,
    net_segs: list[Segment],
    snap: float,
) -> set[str]:
    """Return copper layers where same-net tracks touch or pass through via center."""
    tol = max(snap * 2.0, via.diameter * 0.5 + 0.05)
    tol2 = tol * tol
    layers: set[str] = set()
    for s in net_segs:
        d2, _, _, _ = _pt_to_seg_dist_sq(via.x, via.y, s)
        if d2 <= tol2:
            layers.add(s.layer)
    return layers


def _via_connected_pads(
    via: Via,
    net_pads: list[Pad],
    snap: float,
) -> list[Pad]:
    """Return same-net pads overlapping or touching via center."""
    margin = max(snap * 2.0, via.diameter * 0.5 + 0.05)
    matched: list[Pad] = []
    for p in net_pads:
        rx = max(p.width * 0.5, 0.15) + margin
        ry = max(p.height * 0.5, 0.15) + margin
        if abs(via.x - p.x) <= rx and abs(via.y - p.y) <= ry:
            matched.append(p)
    return matched


def _pt_near_any_via(x: float, y: float, vias: list[Via], margin: float) -> bool:
    for v in vias:
        if math.hypot(x - v.x, y - v.y) <= v.diameter * 0.5 + margin:
            return True
    return False


def _circle_to_rect_edge_dist(cx: float, cy: float, r: float, px: float, py: float, pw: float, ph: float) -> float:
    dx = max(abs(cx - px) - pw * 0.5, 0.0)
    dy = max(abs(cy - py) - ph * 0.5, 0.0)
    return math.hypot(dx, dy) - r


def _point_to_seg_dist(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _pt_in_polygon(x: float, y: float, poly: tuple[tuple[float, float], ...]) -> bool:
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > y) != (yj > y)) and (
            x < (xj - xi) * (y - yi) / ((yj - yi) if abs(yj - yi) > 1e-12 else 1e-12) + xi
        ):
            inside = not inside
        j = i
    return inside


def _pt_in_same_net_pour(
    x: float,
    y: float,
    layer: str,
    net_pours: list[Pour],
    tol: float,
) -> bool:
    for pr in net_pours:
        if pr.layer != layer:
            continue
        if pr.polygon is not None:
            if pr.bbox is not None:
                x0, y0, x1, y1 = pr.bbox
                if x < x0 - tol or x > x1 + tol or y < y0 - tol or y > y1 + tol:
                    continue
            if _pt_in_polygon(x, y, pr.polygon):
                return True
            # Also accept endpoints touching the polygon boundary within tol
            n = len(pr.polygon)
            for i in range(n):
                ax, ay = pr.polygon[i]
                bx, by = pr.polygon[(i + 1) % n]
                if _point_to_seg_dist(x, y, ax, ay, bx, by) <= tol:
                    return True
        elif pr.bbox is not None:
            x0, y0, x1, y1 = pr.bbox
            if x0 - tol <= x <= x1 + tol and y0 - tol <= y <= y1 + tol:
                return True
        else:
            # Whole-layer plane declaration without explicit geometry
            return True
    return False
