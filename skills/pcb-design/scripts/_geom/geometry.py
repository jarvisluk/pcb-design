"""Pure 2D geometry, spatial clustering, and pad/via/pour proximity helpers."""

from __future__ import annotations

import math
from collections import defaultdict

from _pcb_common import (
    on_segment as _on_segment,
    orient as _orient,
    point_in_polygon as _pt_in_polygon,
    point_to_segment_dist as _point_to_seg_dist,
    point_to_segment_dist_sq as _point_to_seg_dist_sq_coords,
    round_pt as _round_pt,
    segments_intersect_coords as _segments_intersect_coords,
)

from .models import EPS, Pad, Pour, Segment, Via


def _pt_to_seg_dist_sq(px: float, py: float, s: Segment) -> tuple[float, float, float, float]:
    """Return (dist_sq, proj_x, proj_y, t_clamped)."""
    return _point_to_seg_dist_sq_coords(px, py, s.sx, s.sy, s.ex, s.ey)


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


def _segments_intersect(s1: Segment, s2: Segment) -> bool:
    return _segments_intersect_coords(
        s1.sx, s1.sy, s1.ex, s1.ey, s2.sx, s2.sy, s2.ex, s2.ey, EPS
    )


def _pad_local_coords(x: float, y: float, p: Pad) -> tuple[float, float]:
    """Transform world point (x, y) into pad-local coordinates accounting for rotation."""
    dx = x - p.x
    dy = y - p.y
    if not p.rotation:
        return dx, dy
    rad = math.radians(-p.rotation)
    ca = math.cos(rad)
    sa = math.sin(rad)
    return dx * ca - dy * sa, dx * sa + dy * ca


def _pad_aabb_half_extents(p: Pad) -> tuple[float, float]:
    """Return axis-aligned bounding box half-extents (hx, hy) for a possibly rotated pad."""
    hw = p.width * 0.5
    hh = p.height * 0.5
    if not p.rotation:
        return hw, hh
    rad = math.radians(p.rotation)
    ca = abs(math.cos(rad))
    sa = abs(math.sin(rad))
    return hw * ca + hh * sa, hw * sa + hh * ca


def _pt_near_pad(x: float, y: float, layer: str | None, pads: list[Pad], margin: float) -> bool:
    for p in pads:
        if layer is not None and not p.is_through_hole and p.layer != layer:
            continue
        lx, ly = _pad_local_coords(x, y, p)
        rx = max(p.width * 0.5, 0.15) + margin
        ry = max(p.height * 0.5, 0.15) + margin
        if abs(lx) <= rx and abs(ly) <= ry:
            if math.hypot(lx, ly) <= max(rx, ry):
                return True
    return False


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
        lx, ly = _pad_local_coords(via.x, via.y, p)
        rx = max(p.width * 0.5, 0.15) + margin
        ry = max(p.height * 0.5, 0.15) + margin
        if abs(lx) <= rx and abs(ly) <= ry:
            matched.append(p)
    return matched


def _pt_near_any_via(x: float, y: float, vias: list[Via], margin: float) -> bool:
    for v in vias:
        if math.hypot(x - v.x, y - v.y) <= v.diameter * 0.5 + margin:
            return True
    return False


def _circle_to_rect_edge_dist(
    cx: float,
    cy: float,
    r: float,
    px: float,
    py: float,
    pw: float,
    ph: float,
    rotation: float = 0.0,
) -> float:
    dx_w = cx - px
    dy_w = cy - py
    if rotation:
        rad = math.radians(-rotation)
        ca = math.cos(rad)
        sa = math.sin(rad)
        lx = dx_w * ca - dy_w * sa
        ly = dx_w * sa + dy_w * ca
    else:
        lx, ly = dx_w, dy_w
    dx = max(abs(lx) - pw * 0.5, 0.0)
    dy = max(abs(ly) - ph * 0.5, 0.0)
    return math.hypot(dx, dy) - r


def _circle_to_pad_edge_dist(cx: float, cy: float, r: float, p: Pad) -> float:
    """Signed edge-to-edge distance from circle (cx, cy, r) to pad `p` (handles rotation & oval/ellipse)."""
    lx, ly = _pad_local_coords(cx, cy, p)
    shape = (p.shape or "").strip().lower()
    if shape in ("circle", "round", "ellipse") and abs(p.width - p.height) <= 1e-6:
        return math.hypot(lx, ly) - max(p.width, p.height) * 0.5 - r
    if shape in ("oval", "oblong", "stadium", "slot"):
        if p.width >= p.height:
            cap_r = p.height * 0.5
            seg_half = max(p.width * 0.5 - cap_r, 0.0)
            clamped_x = max(-seg_half, min(seg_half, lx))
            return math.hypot(lx - clamped_x, ly) - cap_r - r
        else:
            cap_r = p.width * 0.5
            seg_half = max(p.height * 0.5 - cap_r, 0.0)
            clamped_y = max(-seg_half, min(seg_half, ly))
            return math.hypot(lx, ly - clamped_y) - cap_r - r
    dx = max(abs(lx) - p.width * 0.5, 0.0)
    dy = max(abs(ly) - p.height * 0.5, 0.0)
    return math.hypot(dx, dy) - r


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
