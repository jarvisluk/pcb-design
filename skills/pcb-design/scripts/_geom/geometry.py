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


def _segs_share_endpoint(a: Segment, b: Segment, tol: float) -> bool:
    for ax, ay in ((a.sx, a.sy), (a.ex, a.ey)):
        for bx, by in ((b.sx, b.sy), (b.ex, b.ey)):
            if math.hypot(ax - bx, ay - by) <= tol:
                return True
    return False


def _proper_seg_crossing(
    a: Segment, b: Segment, eps: float = 0.001
) -> tuple[float, float, float, float] | None:
    """Return (t, u, ix, iy) for proper interior-to-interior crossing of non-collinear segments."""
    la = a.length
    lb = b.length
    if la < 1e-6 or lb < 1e-6:
        return None
    denom = a.dx * b.dy - a.dy * b.dx
    if abs(denom) < 1e-12 or abs(denom) / (la * lb) < 1e-6:
        return None
    qpx = b.sx - a.sx
    qpy = b.sy - a.sy
    t = (qpx * b.dy - qpy * b.dx) / denom
    u = (qpx * a.dy - qpy * a.dx) / denom
    if eps < t < 1.0 - eps and eps < u < 1.0 - eps:
        return (t, u, a.sx + t * a.dx, a.sy + t * a.dy)
    return None


def _split_t_junctions(segs: list[Segment], tol: float) -> list[Segment]:
    """Split segments at endpoint-on-interior T-junctions and proper interior X-crossings."""
    if len(segs) <= 1:
        return segs
    tol2 = tol * tol
    split_params: dict[int, list[float]] = defaultdict(list)

    # Spatial grid for fast endpoint & segment-pair lookup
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

    # Also detect proper interior-to-interior X-crossings between non-adjacent segments
    # and split BOTH segments so closed-loop detection sees the exact crossing node.
    checked_pairs: set[tuple[int, int]] = set()
    for idxs in grid.values():
        if len(idxs) < 2:
            continue
        for pos_a in range(len(idxs)):
            i = idxs[pos_a]
            for pos_b in range(pos_a + 1, len(idxs)):
                j = idxs[pos_b]
                if i == j:
                    continue
                pair = (i, j) if i < j else (j, i)
                if pair in checked_pairs:
                    continue
                checked_pairs.add(pair)
                sa, sb = segs[pair[0]], segs[pair[1]]
                if _segs_share_endpoint(sa, sb, tol):
                    continue
                hit = _proper_seg_crossing(sa, sb, eps=0.001)
                if hit is not None:
                    t, u, _, _ = hit
                    split_params[pair[0]].append(t)
                    split_params[pair[1]].append(u)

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


# ---------------------------------------------------------------------------
# OBB (oriented bounding box) & polygon geometry helpers for placement checks
# ---------------------------------------------------------------------------

OBB = tuple[float, float, float, float, float]  # (cx, cy, width, height, rotation_deg)


def _obb_axes(rotation_deg: float) -> tuple[tuple[float, float], tuple[float, float]]:
    if not rotation_deg:
        return (1.0, 0.0), (0.0, 1.0)
    rad = math.radians(rotation_deg)
    c = math.cos(rad)
    s = math.sin(rad)
    return (c, s), (-s, c)


def _obb_corners(
    cx: float, cy: float, w: float, h: float, rotation_deg: float = 0.0
) -> list[tuple[float, float]]:
    ux, uy = _obb_axes(rotation_deg)[0]
    vx, vy = _obb_axes(rotation_deg)[1]
    hw = w * 0.5
    hh = h * 0.5
    return [
        (cx - hw * ux - hh * vx, cy - hw * uy - hh * vy),
        (cx + hw * ux - hh * vx, cy + hw * uy - hh * vy),
        (cx + hw * ux + hh * vx, cy + hw * uy + hh * vy),
        (cx - hw * ux + hh * vx, cy - hw * uy + hh * vy),
    ]


def _obb_aabb(
    cx: float, cy: float, w: float, h: float, rotation_deg: float = 0.0
) -> tuple[float, float, float, float]:
    hw = w * 0.5
    hh = h * 0.5
    if not rotation_deg:
        return (cx - hw, cy - hh, cx + hw, cy + hh)
    rad = math.radians(rotation_deg)
    ca = abs(math.cos(rad))
    sa = abs(math.sin(rad))
    hx = hw * ca + hh * sa
    hy = hw * sa + hh * ca
    return (cx - hx, cy - hy, cx + hx, cy + hy)


def _point_to_obb_dist(
    px: float, py: float, cx: float, cy: float, w: float, h: float, rotation_deg: float = 0.0
) -> float:
    """Signed distance from point (px, py) to OBB: <0 inside, 0 on edge, >0 outside."""
    dx = px - cx
    dy = py - cy
    if rotation_deg:
        rad = math.radians(-rotation_deg)
        ca = math.cos(rad)
        sa = math.sin(rad)
        lx = dx * ca - dy * sa
        ly = dx * sa + dy * ca
    else:
        lx, ly = dx, dy
    qx = abs(lx) - w * 0.5
    qy = abs(ly) - h * 0.5
    if qx <= 0.0 and qy <= 0.0:
        return max(qx, qy)
    return math.hypot(max(qx, 0.0), max(qy, 0.0))


def _obbs_intersect(a: OBB, b: OBB, eps: float = EPS) -> bool:
    """SAT intersection test between two 2D oriented bounding boxes."""
    acx, acy, aw, ah, arot = a
    bcx, bcy, bw, bh, brot = b
    au, av = _obb_axes(arot)
    bu, bv = _obb_axes(brot)
    tx = bcx - acx
    ty = bcy - acy
    ahw, ahh = aw * 0.5, ah * 0.5
    bhw, bhh = bw * 0.5, bh * 0.5
    for ax, ay in (au, av, bu, bv):
        dist = abs(tx * ax + ty * ay)
        ra = ahw * abs(au[0] * ax + au[1] * ay) + ahh * abs(av[0] * ax + av[1] * ay)
        rb = bhw * abs(bu[0] * ax + bu[1] * ay) + bhh * abs(bv[0] * ax + bv[1] * ay)
        if dist > ra + rb - eps:
            return False
    return True


def _obb_to_obb_gap(a: OBB, b: OBB, eps: float = EPS) -> float:
    """Signed distance between two 2D OBBs: negative penetration if overlapping, >0 exact gap if separated."""
    acx, acy, aw, ah, arot = a
    bcx, bcy, bw, bh, brot = b
    au, av = _obb_axes(arot)
    bu, bv = _obb_axes(brot)
    tx = bcx - acx
    ty = bcy - acy
    ahw, ahh = aw * 0.5, ah * 0.5
    bhw, bhh = bw * 0.5, bh * 0.5
    min_overlap = float("inf")
    separated = False
    for ax, ay in (au, av, bu, bv):
        dist = abs(tx * ax + ty * ay)
        ra = ahw * abs(au[0] * ax + au[1] * ay) + ahh * abs(av[0] * ax + av[1] * ay)
        rb = bhw * abs(bu[0] * ax + bu[1] * ay) + bhh * abs(bv[0] * ax + bv[1] * ay)
        overlap = (ra + rb) - dist
        if overlap <= eps:
            separated = True
            break
        if overlap < min_overlap:
            min_overlap = overlap
    if not separated:
        return -min_overlap
    # Exact Euclidean distance between two separated convex quads
    corners_a = _obb_corners(*a)
    corners_b = _obb_corners(*b)
    best = float("inf")
    for px, py in corners_a:
        d = _point_to_obb_dist(px, py, *b)
        if d < best:
            best = d
    for px, py in corners_b:
        d = _point_to_obb_dist(px, py, *a)
        if d < best:
            best = d
    # Edge-to-edge fallback (already covered by vertex-to-edge for convex polygons, but keep safe)
    return max(best, 0.0)


def _obb_contains_obb(outer: OBB, inner: OBB, tol: float = 0.05) -> bool:
    """Return True if all 4 corners of `inner` lie inside `outer` within `tol`."""
    for px, py in _obb_corners(*inner):
        if _point_to_obb_dist(px, py, *outer) > tol:
            return False
    return True


def _point_to_polygon_edge_dist(
    px: float, py: float, poly: tuple[tuple[float, float], ...] | list[tuple[float, float]]
) -> float:
    n = len(poly)
    if n < 2:
        return float("inf")
    best = float("inf")
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        d = _point_to_seg_dist(px, py, ax, ay, bx, by)
        if d < best:
            best = d
    return best


def _poly_contains_point(
    px: float,
    py: float,
    poly: tuple[tuple[float, float], ...] | list[tuple[float, float]],
    tol: float = EPS,
) -> bool:
    if len(poly) < 3:
        return False
    if _pt_in_polygon(px, py, poly):
        return True
    return _point_to_polygon_edge_dist(px, py, poly) <= tol


def _segment_intersects_polygon_edge(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    poly: tuple[tuple[float, float], ...] | list[tuple[float, float]],
    eps: float = EPS,
) -> bool:
    n = len(poly)
    for i in range(n):
        px, py = poly[i]
        qx, qy = poly[(i + 1) % n]
        if _segments_intersect_coords(ax, ay, bx, by, px, py, qx, qy, eps):
            return True
    return False


def _segment_overlaps_polygon(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    poly: tuple[tuple[float, float], ...] | list[tuple[float, float]],
    tol: float = EPS,
) -> bool:
    """Return True if segment intersects, enters, or touches polygon."""
    if _poly_contains_point(ax, ay, poly, tol) or _poly_contains_point(bx, by, poly, tol):
        return True
    return _segment_intersects_polygon_edge(ax, ay, bx, by, poly, tol)


def _polygon_overlaps_polygon(
    poly_a: tuple[tuple[float, float], ...] | list[tuple[float, float]],
    poly_b: tuple[tuple[float, float], ...] | list[tuple[float, float]],
    tol: float = EPS,
) -> bool:
    if not poly_a or not poly_b:
        return False
    for px, py in poly_a:
        if _poly_contains_point(px, py, poly_b, tol):
            return True
    for px, py in poly_b:
        if _poly_contains_point(px, py, poly_a, tol):
            return True
    n = len(poly_a)
    for i in range(n):
        ax, ay = poly_a[i]
        bx, by = poly_a[(i + 1) % n]
        if _segment_intersects_polygon_edge(ax, ay, bx, by, poly_b, tol):
            return True
    return False


def _obb_to_poly_edge_min_dist(
    obb: OBB,
    poly: tuple[tuple[float, float], ...] | list[tuple[float, float]],
) -> float:
    """Minimum unsigned distance from OBB boundary to polygon boundary (0 if crossing)."""
    corners = _obb_corners(*obb)
    for i in range(4):
        ax, ay = corners[i]
        bx, by = corners[(i + 1) % 4]
        if _segment_intersects_polygon_edge(ax, ay, bx, by, poly, EPS):
            return 0.0
    best = float("inf")
    for px, py in corners:
        d = _point_to_polygon_edge_dist(px, py, poly)
        if d < best:
            best = d
    for px, py in poly:
        d = abs(_point_to_obb_dist(px, py, *obb))
        if d < best:
            best = d
    return best


def _circle_overlaps_pour(cx: float, cy: float, r: float, pr: Pour) -> bool:
    """Return True if circle (cx, cy, r) overlaps a copper pour polygon or bbox."""
    if pr.polygon is not None and len(pr.polygon) >= 3:
        if pr.bbox is not None:
            x0, y0, x1, y1 = pr.bbox
            if cx < x0 - r - EPS or cx > x1 + r + EPS or cy < y0 - r - EPS or cy > y1 + r + EPS:
                return False
        if _pt_in_polygon(cx, cy, pr.polygon):
            return True
        if _point_to_polygon_edge_dist(cx, cy, pr.polygon) <= r + EPS:
            return True
        return False
    if pr.bbox is not None:
        x0, y0, x1, y1 = pr.bbox
        nx = max(x0, min(x1, cx))
        ny = max(y0, min(y1, cy))
        return math.hypot(cx - nx, cy - ny) <= r + EPS
    return True  # whole-layer plane without explicit geometry
