"""2D polygon, segment, pour, and cutout geometry helpers for pcb_si_check."""

from __future__ import annotations

import math
from typing import Iterable, List, Optional, Sequence, Tuple

from _pcb_common import (
    orient as _common_orient,
    point_in_polygon as _common_point_in_polygon,
    point_to_segment_dist as _common_point_to_segment_dist,
)

from .models import Cutout, EPS, Point, Polygon, Pour, canonical_layer_name


def bbox_to_polygon(bbox: Sequence[float]) -> Polygon:
    x1, y1, x2, y2 = float(bbox[0]), float(bbox[1]), float(bbox[2]), float(bbox[3])
    if x1 > x2:
        x1, x2 = x2, x1
    if y1 > y2:
        y1, y2 = y2, y1
    return [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]


def polygon_bbox(poly: Polygon) -> Tuple[float, float, float, float]:
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    return (min(xs), min(ys), max(xs), max(ys))


def polygon_area(poly: Polygon) -> float:
    n = len(poly)
    if n < 3:
        return 0.0
    total = 0.0
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        total += x1 * y2 - x2 * y1
    return abs(total) * 0.5


def point_to_point_distance(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def point_to_segment_distance(pt: Point, a: Point, b: Point) -> float:
    return _common_point_to_segment_dist(pt[0], pt[1], a[0], a[1], b[0], b[1])


def point_on_segment(pt: Point, a: Point, b: Point, tol: float = 1e-7) -> bool:
    return point_to_segment_distance(pt, a, b) <= tol


def _orient(a: Point, b: Point, c: Point) -> float:
    return _common_orient(a[0], a[1], b[0], b[1], c[0], c[1])


def segments_intersect(a1: Point, a2: Point, b1: Point, b2: Point) -> bool:
    o1 = _orient(a1, a2, b1)
    o2 = _orient(a1, a2, b2)
    o3 = _orient(b1, b2, a1)
    o4 = _orient(b1, b2, a2)

    if ((o1 > EPS and o2 < -EPS) or (o1 < -EPS and o2 > EPS)) and (
        (o3 > EPS and o4 < -EPS) or (o3 < -EPS and o4 > EPS)
    ):
        return True

    if abs(o1) <= EPS and point_on_segment(b1, a1, a2):
        return True
    if abs(o2) <= EPS and point_on_segment(b2, a1, a2):
        return True
    if abs(o3) <= EPS and point_on_segment(a1, b1, b2):
        return True
    if abs(o4) <= EPS and point_on_segment(a2, b1, b2):
        return True
    return False


def point_in_polygon(pt: Point, poly: Polygon, include_boundary: bool = True) -> bool:
    n = len(poly)
    if n < 3:
        return False
    x, y = pt
    inside = False
    for i in range(n):
        a = poly[i]
        b = poly[(i + 1) % n]
        if point_on_segment(pt, a, b):
            return include_boundary
        x1, y1 = a
        x2, y2 = b
        if (y1 > y) != (y2 > y):
            x_int = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_int:
                inside = not inside
    return inside


def point_to_polygon_edge_distance(pt: Point, poly: Polygon) -> float:
    n = len(poly)
    if n == 0:
        return math.inf
    if n == 1:
        return point_to_point_distance(pt, poly[0])
    min_d = math.inf
    for i in range(n):
        d = point_to_segment_distance(pt, poly[i], poly[(i + 1) % n])
        if d < min_d:
            min_d = d
    return min_d


def segment_intersects_polygon(a: Point, b: Point, poly: Polygon) -> bool:
    n = len(poly)
    if n < 3:
        return False
    if point_in_polygon(a, poly) or point_in_polygon(b, poly):
        return True
    for i in range(n):
        if segments_intersect(a, b, poly[i], poly[(i + 1) % n]):
            return True
    return False


def segment_to_polygon_edge_distance(a: Point, b: Point, poly: Polygon) -> float:
    """Minimum distance from segment [a, b] to the boundary edges of poly."""
    n = len(poly)
    if n == 0:
        return math.inf
    if n == 1:
        return point_to_segment_distance(poly[0], a, b)
    min_d = math.inf
    for i in range(n):
        p1 = poly[i]
        p2 = poly[(i + 1) % n]
        if segments_intersect(a, b, p1, p2):
            return 0.0
        min_d = min(
            min_d,
            point_to_segment_distance(a, p1, p2),
            point_to_segment_distance(b, p1, p2),
            point_to_segment_distance(p1, a, b),
            point_to_segment_distance(p2, a, b),
        )
    return min_d


def segment_to_polygon_distance(a: Point, b: Point, poly: Polygon) -> float:
    if segment_intersects_polygon(a, b, poly):
        return 0.0
    return segment_to_polygon_edge_distance(a, b, poly)


def sample_segment(a: Point, b: Point, step_mm: float) -> List[Point]:
    length = point_to_point_distance(a, b)
    if length <= EPS:
        return [a]
    step = max(step_mm, 1e-4)
    n_steps = max(1, int(math.ceil(length / step)))
    pts: List[Point] = []
    for i in range(n_steps + 1):
        t = i / n_steps
        pts.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return pts


def point_in_pour(pt: Point, pour: Pour) -> bool:
    if not any(point_in_polygon(pt, ring) for ring in pour.polygons):
        return False
    for void in pour.voids:
        if point_in_polygon(pt, void, include_boundary=False):
            return False
    return True


def point_in_cutouts(pt: Point, cutouts: Sequence[Cutout], layer: str) -> bool:
    canon = canonical_layer_name(layer)
    for c in cutouts:
        if c.layer is not None and canonical_layer_name(c.layer) != canon:
            continue
        if point_in_polygon(pt, c.polygon, include_boundary=False):
            return True
    return False
