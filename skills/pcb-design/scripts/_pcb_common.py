"""Shared zero-dependency primitives for PCB audit scripts.

Provides pure scalar/dict parsing and 2D Euclidean geometry helpers reused across
`_geom`, `_si`, and sibling PCB audit scripts without third-party dependencies.
"""

from __future__ import annotations

import math
from typing import Any, Sequence

MIL_TO_MM = 0.0254
EPS = 1e-6


def to_float(val: Any, default: float = 0.0) -> float:
    if val is None:
        return default
    try:
        num = float(val)
        return num if math.isfinite(num) else default
    except (TypeError, ValueError):
        return default


def first_present(obj: dict[str, Any], keys: Sequence[str], default: Any = None) -> Any:
    for k in keys:
        if k in obj and obj[k] is not None:
            return obj[k]
    return default


def round_pt(x: float, y: float, ndigits: int = 3) -> list[float]:
    return [round(x, ndigits), round(y, ndigits)]


def orient(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> float:
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def on_segment(
    ax: float, ay: float, bx: float, by: float, cx: float, cy: float, eps: float = EPS
) -> bool:
    return (
        min(ax, bx) - eps <= cx <= max(ax, bx) + eps
        and min(ay, by) - eps <= cy <= max(ay, by) + eps
    )


def point_to_segment_dist_sq(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> tuple[float, float, float, float]:
    """Return (dist_sq, proj_x, proj_y, t_clamped)."""
    vx = bx - ax
    vy = by - ay
    l2 = vx * vx + vy * vy
    if l2 <= 1e-12:
        dx = px - ax
        dy = py - ay
        return dx * dx + dy * dy, ax, ay, 0.0
    t = ((px - ax) * vx + (py - ay) * vy) / l2
    t_c = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    qx = ax + t_c * vx
    qy = ay + t_c * vy
    dx = px - qx
    dy = py - qy
    return dx * dx + dy * dy, qx, qy, t_c


def point_to_segment_dist(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> float:
    return math.sqrt(point_to_segment_dist_sq(px, py, ax, ay, bx, by)[0])


def segments_intersect_coords(
    a1x: float,
    a1y: float,
    a2x: float,
    a2y: float,
    b1x: float,
    b1y: float,
    b2x: float,
    b2y: float,
    eps: float = EPS,
) -> bool:
    o1 = orient(a1x, a1y, a2x, a2y, b1x, b1y)
    o2 = orient(a1x, a1y, a2x, a2y, b2x, b2y)
    o3 = orient(b1x, b1y, b2x, b2y, a1x, a1y)
    o4 = orient(b1x, b1y, b2x, b2y, a2x, a2y)
    if (o1 > eps and o2 < -eps or o1 < -eps and o2 > eps) and (
        o3 > eps and o4 < -eps or o3 < -eps and o4 > eps
    ):
        return True
    if abs(o1) <= eps and on_segment(a1x, a1y, a2x, a2y, b1x, b1y, eps):
        return True
    if abs(o2) <= eps and on_segment(a1x, a1y, a2x, a2y, b2x, b2y, eps):
        return True
    if abs(o3) <= eps and on_segment(b1x, b1y, b2x, b2y, a1x, a1y, eps):
        return True
    if abs(o4) <= eps and on_segment(b1x, b1y, b2x, b2y, a2x, a2y, eps):
        return True
    return False


def point_in_polygon(
    x: float, y: float, poly: Sequence[tuple[float, float]]
) -> bool:
    inside = False
    n = len(poly)
    if n < 3:
        return False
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
