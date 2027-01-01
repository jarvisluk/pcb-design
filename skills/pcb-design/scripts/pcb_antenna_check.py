#!/usr/bin/env python3
"""Deterministic onboard antenna keepout & RF feedline checker.

Zero third-party dependencies (Python 3 standard library only).
EDA-agnostic: accepts normalized board JSON exports with common layer aliases.

Standards / design references:
  - Espressif ESP32-S3 PCB Layout Guide (edge placement, no inner-layer/via RF
    feed, uniform trace width, GND via shielding, aggressor clearance)
  - TI SWRA640 & AN043 / AN058 (matching network proximity, solid GND plane
    under RF trace, zero copper beneath radiating element)
  - Onboard antenna guidelines (all-layer copper clearance vs physical PCB
    cutout, numbered-pad orientation vector toward nearest board edge)
"""

from __future__ import annotations

import argparse
import json
import math
import re
import statistics
import sys
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import _audit_output

Point = Tuple[float, float]
Polygon = List[Point]
BBox = Tuple[float, float, float, float]
Segment = Tuple[Point, Point]

ALL_CHECKS: Tuple[str, ...] = (
    "antenna_copper_pour_intrusion",
    "antenna_trace_intrusion",
    "antenna_via_pad_intrusion",
    "antenna_component_intrusion",
    "antenna_edge_placement",
    "antenna_cutout_vs_keepout",
    "antenna_orientation_check",
    "rf_feed_via_and_trace_check",
    "rf_matching_stub_and_ipex_void",
)

MIL_TO_MM = 0.0254
EPS = 1e-9

# Layer alias normalization (strictly EDA-agnostic)
_TOP_ALIASES = {
    "top", "f.cu", "1", "l1", "layer1", "layer_top", "top_layer",
    "signal_top", "front", "component", "comp",
}
_BOTTOM_ALIASES = {
    "bottom", "bot", "b.cu", "2", "l_bot", "layer_bottom", "bottom_layer",
    "signal_bottom", "back", "solder",
}
_OUTLINE_ALIASES = {
    "edge.cuts", "boardoutline", "board_outline", "outline", "profile",
    "mechanical", "dimension", "board",
}
_GND_NET_NAMES = {
    "gnd", "agnd", "dgnd", "pgnd", "gnd_rf", "rf_gnd", "ground", "vss", "gnda", "gndd",
}
_AGGRESSOR_NAME_TOKENS = (
    "xtal", "crystal", "osc", "oscillator", "usb", "uart", "dcdc", "dc-dc",
    "pmic", "buck", "boost", "smps", "ind", "inductor", "choke", "clock",
    "clk", "ddr", "sdram", "ethernet", "phy", "can", "rs485", "rs232",
)
_AGGRESSOR_REF_RE = re.compile(r"^(?:Y|X|L)\d+", re.IGNORECASE)
_AGGRESSOR_CAT_TOKENS = (
    "crystal", "xtal", "oscillator", "inductor", "power", "dcdc", "dc-dc",
    "pmic", "regulator", "usb", "uart", "clock", "connector_usb", "switch",
)


def _infer_layer_count(data: Dict[str, Any]) -> Optional[int]:
    """Infer PCB copper layer count from optional board metadata."""
    for key in ("layer_count", "num_layers", "layers_count"):
        val = data.get(key)
        if val is not None:
            try:
                n = int(val)
                if n > 0:
                    return n
            except (TypeError, ValueError):
                pass
    cl = data.get("copper_layers")
    if isinstance(cl, int) and cl > 0:
        return cl
    if isinstance(cl, list) and cl:
        return len(cl)
    stackup = data.get("stackup")
    if isinstance(stackup, dict):
        for key in ("layer_count", "num_layers"):
            val = stackup.get(key)
            if isinstance(val, int) and val > 0:
                return val
        sc = stackup.get("copper_layers") or stackup.get("layers")
        if isinstance(sc, int) and sc > 0:
            return sc
        if isinstance(sc, list) and sc:
            return len(sc)
    elif isinstance(stackup, list) and stackup:
        return len(stackup)
    return None


def normalize_layer(raw: Any, layer_count: Optional[int] = None) -> str:
    """Normalize a copper or mechanical layer name to a canonical token."""
    if raw is None:
        return "ALL"
    s = str(raw).strip()
    if not s:
        return "ALL"
    low = s.lower()
    if low in ("all", "*", "any", "all_layers", "all-layers"):
        return "ALL"
    if low in _TOP_ALIASES:
        return "Top"
    if low in _BOTTOM_ALIASES:
        return "Bottom"
    if low in _OUTLINE_ALIASES:
        return "Edge.Cuts"
    m = re.match(r"^(?:in|inner|mid|internal|layer)[_\-\s]*(\d+)(?:\.cu)?$", low)
    if m:
        return f"In{int(m.group(1))}.Cu"
    m2 = re.match(r"^l(\d+)$", low)
    if m2:
        idx = int(m2.group(1))
        if idx == 1:
            return "Top"
        if layer_count is not None and idx == layer_count and idx >= 2:
            return "Bottom"
        return f"In{idx - 1}.Cu"
    return s


def is_outer_layer(layer: str, layer_count: Optional[int] = None) -> bool:
    return normalize_layer(layer, layer_count=layer_count) in ("Top", "Bottom")


def is_gnd_net(net: Any) -> bool:
    if not net:
        return False
    s = str(net).strip().lower()
    if s in _GND_NET_NAMES:
        return True
    return s.startswith("gnd") or s.endswith("_gnd") or s.endswith("gnd")


def norm_net_set(nets: Optional[Iterable[Any]]) -> set:
    if not nets:
        return set()
    return {str(n).strip().lower() for n in nets if str(n).strip()}


def layer_matches_zone(
    item_layer: str,
    zone_layers: Sequence[str],
    layer_count: Optional[int] = None,
) -> bool:
    """Return True if item_layer falls under any restricted zone layer."""
    if not zone_layers:
        return True
    norm_zone = {normalize_layer(l, layer_count=layer_count) for l in zone_layers}
    if "ALL" in norm_zone:
        return True
    norm_item = normalize_layer(item_layer, layer_count=layer_count)
    if norm_item == "ALL":
        return True
    return norm_item in norm_zone


def _to_float(val: Any, default: float = 0.0) -> float:
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def _pt_from_any(obj: Any, factor: float) -> Optional[Point]:
    if isinstance(obj, (list, tuple)) and len(obj) >= 2:
        return (_to_float(obj[0]) * factor, _to_float(obj[1]) * factor)
    if isinstance(obj, dict):
        if "x" in obj and "y" in obj:
            return (_to_float(obj["x"]) * factor, _to_float(obj["y"]) * factor)
    return None


def _bbox_to_poly(x1: float, y1: float, x2: float, y2: float) -> Polygon:
    min_x, max_x = (x1, x2) if x1 <= x2 else (x2, x1)
    min_y, max_y = (y1, y2) if y1 <= y2 else (y2, y1)
    return [(min_x, min_y), (max_x, min_y), (max_x, max_y), (min_x, max_y)]


def _extract_segments_list(raw: Any, factor: float) -> List[Segment]:
    segs: List[Segment] = []
    if not isinstance(raw, list):
        return segs
    for s in raw:
        if not isinstance(s, dict):
            continue
        if "start" in s and "end" in s:
            p1 = _pt_from_any(s["start"], factor)
            p2 = _pt_from_any(s["end"], factor)
        elif all(k in s for k in ("x1", "y1", "x2", "y2")):
            p1 = (_to_float(s["x1"]) * factor, _to_float(s["y1"]) * factor)
            p2 = (_to_float(s["x2"]) * factor, _to_float(s["y2"]) * factor)
        else:
            p1, p2 = None, None
        if p1 and p2:
            segs.append((p1, p2))
    return segs


def parse_polygon(
    obj: Any,
    factor: float,
    stitch_warnings: Optional[List[str]] = None,
    label: str = "polygon",
) -> Optional[Polygon]:
    """Parse polygon from list of points, segment list, or dict with polygon/points/bbox/xywh."""
    if obj is None:
        return None
    if isinstance(obj, list):
        if obj and isinstance(obj[0], dict) and (
            ("x1" in obj[0] and "y1" in obj[0] and "x2" in obj[0] and "y2" in obj[0])
            or ("start" in obj[0] and "end" in obj[0])
        ):
            segs = _extract_segments_list(obj, factor)
            if segs:
                poly, fell_back = _stitch_segments_with_status(segs)
                if fell_back and stitch_warnings is not None:
                    stitch_warnings.append(f"{label} segment chain failed to close; fell back to AABB")
                return poly
        pts: Polygon = []
        for item in obj:
            p = _pt_from_any(item, factor)
            if p is not None:
                pts.append(p)
        return pts if len(pts) >= 3 else None
    if isinstance(obj, dict):
        if "segments" in obj and obj["segments"]:
            segs = _extract_segments_list(obj["segments"], factor)
            if segs:
                poly, fell_back = _stitch_segments_with_status(segs)
                if fell_back and stitch_warnings is not None:
                    stitch_warnings.append(f"{label} segment chain failed to close; fell back to AABB")
                return poly
        for key in ("polygon", "points", "courtyard", "outline", "vertices"):
            if key in obj and obj[key]:
                poly = parse_polygon(obj[key], factor, stitch_warnings=stitch_warnings, label=label)
                if poly:
                    return poly
        if "bbox" in obj and obj["bbox"] is not None:
            bb = obj["bbox"]
            if isinstance(bb, (list, tuple)) and len(bb) >= 4:
                return _bbox_to_poly(
                    _to_float(bb[0]) * factor,
                    _to_float(bb[1]) * factor,
                    _to_float(bb[2]) * factor,
                    _to_float(bb[3]) * factor,
                )
            if isinstance(bb, dict):
                if all(k in bb for k in ("x1", "y1", "x2", "y2")):
                    return _bbox_to_poly(
                        _to_float(bb["x1"]) * factor,
                        _to_float(bb["y1"]) * factor,
                        _to_float(bb["x2"]) * factor,
                        _to_float(bb["y2"]) * factor,
                    )
                if all(k in bb for k in ("min_x", "min_y", "max_x", "max_y")):
                    return _bbox_to_poly(
                        _to_float(bb["min_x"]) * factor,
                        _to_float(bb["min_y"]) * factor,
                        _to_float(bb["max_x"]) * factor,
                        _to_float(bb["max_y"]) * factor,
                    )
        if all(k in obj for k in ("x", "y", "w", "h")):
            x = _to_float(obj["x"]) * factor
            y = _to_float(obj["y"]) * factor
            w = _to_float(obj["w"]) * factor
            h = _to_float(obj["h"]) * factor
            return _bbox_to_poly(x, y, x + w, y + h)
        if all(k in obj for k in ("x", "y", "width", "height")):
            x = _to_float(obj["x"]) * factor
            y = _to_float(obj["y"]) * factor
            w = _to_float(obj["width"]) * factor
            h = _to_float(obj["height"]) * factor
            return _bbox_to_poly(x, y, x + w, y + h)
        if all(k in obj for k in ("x1", "y1", "x2", "y2")):
            return _bbox_to_poly(
                _to_float(obj["x1"]) * factor,
                _to_float(obj["y1"]) * factor,
                _to_float(obj["x2"]) * factor,
                _to_float(obj["y2"]) * factor,
            )
    return None


def parse_board_outline(
    raw: Any,
    factor: float,
    stitch_warnings: Optional[List[str]] = None,
) -> Optional[Polygon]:
    """Parse board outline as a single outer polygon."""
    if raw is None:
        return None
    if isinstance(raw, list) and raw:
        first = raw[0]
        if isinstance(first, dict) and (
            ("x1" in first and "y1" in first and "x2" in first and "y2" in first)
            or ("start" in first and "end" in first)
        ):
            segs = _extract_segments_list(raw, factor)
            if segs:
                poly, fell_back = _stitch_segments_with_status(segs)
                if fell_back and stitch_warnings is not None:
                    stitch_warnings.append("board_outline segment chain failed to close; fell back to AABB")
                return poly
        if isinstance(first, list) and first and isinstance(first[0], (list, tuple, dict)):
            best: Optional[Polygon] = None
            best_area = -1.0
            for item in raw:
                p = parse_polygon(item, factor, stitch_warnings=stitch_warnings, label="board_outline")
                if p:
                    a = abs(signed_polygon_area(p))
                    if a > best_area:
                        best_area = a
                        best = p
            return best
    return parse_polygon(raw, factor, stitch_warnings=stitch_warnings, label="board_outline")


def _stitch_segments_with_status(segs: List[Segment], tol: float = 1e-3) -> Tuple[Optional[Polygon], bool]:
    """Chain outline segments into a closed polygon.

    Returns (polygon, fell_back_to_aabb).
    """
    remaining = list(segs)
    if not remaining:
        return None, False
    chain: List[Point] = [remaining[0][0], remaining[0][1]]
    remaining.pop(0)
    while remaining:
        cur = chain[-1]
        found = -1
        reverse = False
        for i, (a, b) in enumerate(remaining):
            if math.hypot(a[0] - cur[0], a[1] - cur[1]) <= tol:
                found = i
                reverse = False
                break
            if math.hypot(b[0] - cur[0], b[1] - cur[1]) <= tol:
                found = i
                reverse = True
                break
        if found < 0:
            break
        a, b = remaining.pop(found)
        chain.append(a if reverse else b)
    closed = (
        len(chain) >= 4
        and math.hypot(chain[0][0] - chain[-1][0], chain[0][1] - chain[-1][1]) <= tol
    )
    if closed:
        chain.pop()
    if closed and not remaining and len(chain) >= 3:
        return chain, False
    xs = [p[0] for seg in segs for p in seg]
    ys = [p[1] for seg in segs for p in seg]
    return _bbox_to_poly(min(xs), min(ys), max(xs), max(ys)), True


def _stitch_segments(segs: List[Segment], tol: float = 1e-3) -> Optional[Polygon]:
    """Attempt to chain outline segments into a closed polygon; fallback to AABB."""
    poly, _ = _stitch_segments_with_status(segs, tol=tol)
    return poly


# ---------------------------------------------------------------------------
# Pure-Python 2D computational geometry
# ---------------------------------------------------------------------------

def poly_aabb(poly: Polygon) -> BBox:
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    return (min(xs), min(ys), max(xs), max(ys))


def aabb_intersects(a: BBox, b: BBox, margin: float = 0.0) -> bool:
    return not (
        a[2] + margin < b[0]
        or b[2] + margin < a[0]
        or a[3] + margin < b[1]
        or b[3] + margin < a[1]
    )


def poly_edges(poly: Polygon) -> List[Segment]:
    n = len(poly)
    if n < 2:
        return []
    return [(poly[i], poly[(i + 1) % n]) for i in range(n)]


def signed_polygon_area(poly: Polygon) -> float:
    n = len(poly)
    if n < 3:
        return 0.0
    acc = 0.0
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        acc += x1 * y2 - x2 * y1
    return 0.5 * acc


def ensure_ccw(poly: Polygon) -> Polygon:
    return list(poly) if signed_polygon_area(poly) >= 0 else list(reversed(poly))


def polygon_centroid(poly: Polygon) -> Point:
    area = signed_polygon_area(poly)
    if abs(area) < EPS:
        return (
            sum(p[0] for p in poly) / len(poly),
            sum(p[1] for p in poly) / len(poly),
        )
    cx = 0.0
    cy = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        cross = x1 * y2 - x2 * y1
        cx += (x1 + x2) * cross
        cy += (y1 + y2) * cross
    inv = 1.0 / (6.0 * area)
    return (cx * inv, cy * inv)


def _cross(o: Point, a: Point, b: Point) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def point_on_segment(p: Point, a: Point, b: Point, eps: float = 1e-9) -> bool:
    if abs(_cross(a, b, p)) > eps:
        return False
    return (
        min(a[0], b[0]) - eps <= p[0] <= max(a[0], b[0]) + eps
        and min(a[1], b[1]) - eps <= p[1] <= max(a[1], b[1]) + eps
    )


def segments_intersect(a: Point, b: Point, c: Point, d: Point) -> bool:
    o1 = _cross(a, b, c)
    o2 = _cross(a, b, d)
    o3 = _cross(c, d, a)
    o4 = _cross(c, d, b)
    if (o1 > EPS and o2 < -EPS or o1 < -EPS and o2 > EPS) and (
        o3 > EPS and o4 < -EPS or o3 < -EPS and o4 > EPS
    ):
        return True
    if abs(o1) <= EPS and point_on_segment(c, a, b):
        return True
    if abs(o2) <= EPS and point_on_segment(d, a, b):
        return True
    if abs(o3) <= EPS and point_on_segment(a, c, d):
        return True
    if abs(o4) <= EPS and point_on_segment(b, c, d):
        return True
    return False


def point_to_segment_dist(p: Point, a: Point, b: Point) -> float:
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    l2 = dx * dx + dy * dy
    if l2 <= EPS:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    proj_x = a[0] + t * dx
    proj_y = a[1] + t * dy
    return math.hypot(p[0] - proj_x, p[1] - proj_y)


def segment_to_segment_dist(a: Point, b: Point, c: Point, d: Point) -> float:
    if segments_intersect(a, b, c, d):
        return 0.0
    return min(
        point_to_segment_dist(a, c, d),
        point_to_segment_dist(b, c, d),
        point_to_segment_dist(c, a, b),
        point_to_segment_dist(d, a, b),
    )


def point_in_polygon(p: Point, poly: Polygon, include_boundary: bool = True) -> bool:
    n = len(poly)
    if n < 3:
        return False
    x, y = p
    inside = False
    for i in range(n):
        a = poly[i]
        b = poly[(i + 1) % n]
        if point_on_segment(p, a, b):
            return include_boundary
        x1, y1 = a
        x2, y2 = b
        if (y1 > y) != (y2 > y):
            x_int = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_int:
                inside = not inside
    return inside


def point_in_polygon_with_holes(
    p: Point, outer: Polygon, holes: Optional[Sequence[Polygon]] = None
) -> bool:
    if not point_in_polygon(p, outer, include_boundary=True):
        return False
    if holes:
        for h in holes:
            if point_in_polygon(p, h, include_boundary=False):
                return False
    return True


def _polygon_fully_inside_hole(zone: Polygon, hole: Polygon) -> bool:
    """Return True if zone lies completely inside a pour's cutout hole."""
    if not aabb_intersects(poly_aabb(zone), poly_aabb(hole)):
        return False
    for p in zone:
        if not point_in_polygon(p, hole, include_boundary=True):
            return False
    return True


def polygons_intersect(
    poly_a: Polygon,
    poly_b: Polygon,
    holes_a: Optional[Sequence[Polygon]] = None,
) -> bool:
    """Return True if polygon A (with optional void holes) overlaps polygon B."""
    bb_a = poly_aabb(poly_a)
    bb_b = poly_aabb(poly_b)
    if not aabb_intersects(bb_a, bb_b):
        return False

    if holes_a:
        for h in holes_a:
            if _polygon_fully_inside_hole(poly_b, h):
                return False

    for p in poly_b:
        if point_in_polygon_with_holes(p, poly_a, holes_a):
            return True

    c_b = polygon_centroid(poly_b)
    if point_in_polygon_with_holes(c_b, poly_a, holes_a):
        return True

    for p in poly_a:
        if point_in_polygon(p, poly_b, include_boundary=True):
            return True

    edges_a = poly_edges(poly_a)
    edges_b = poly_edges(poly_b)
    for ea in edges_a:
        for eb in edges_b:
            if segments_intersect(ea[0], ea[1], eb[0], eb[1]):
                return True

    return False


def segment_to_polygon_dist(a: Point, b: Point, poly: Polygon) -> float:
    if point_in_polygon(a, poly) or point_in_polygon(b, poly):
        return 0.0
    mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)
    if point_in_polygon(mid, poly):
        return 0.0
    edges = poly_edges(poly)
    return min(segment_to_segment_dist(a, b, e[0], e[1]) for e in edges)


def circle_hits_polygon(center: Point, radius: float, poly: Polygon) -> bool:
    bb = poly_aabb(poly)
    if not aabb_intersects(bb, (center[0] - radius, center[1] - radius, center[0] + radius, center[1] + radius)):
        return False
    if point_in_polygon(center, poly, include_boundary=True):
        return True
    r_eff = max(0.0, radius)
    for e in poly_edges(poly):
        if point_to_segment_dist(center, e[0], e[1]) <= r_eff + EPS:
            return True
    return False


def point_to_polygon_edges_min_dist(p: Point, poly: Polygon) -> float:
    return min(point_to_segment_dist(p, e[0], e[1]) for e in poly_edges(poly))


def polygon_to_polygon_min_dist(poly_a: Polygon, poly_b: Polygon) -> float:
    if polygons_intersect(poly_a, poly_b):
        return 0.0
    edges_a = poly_edges(poly_a)
    edges_b = poly_edges(poly_b)
    best = float("inf")
    for ea in edges_a:
        for eb in edges_b:
            d = segment_to_segment_dist(ea[0], ea[1], eb[0], eb[1])
            if d < best:
                best = d
    return best


def nearest_edge_outward_normal(p: Point, board_poly: Polygon) -> Tuple[Point, float, Segment]:
    """Return (unit_outward_normal, distance, edge) for the nearest edge of board_poly."""
    ccw = ensure_ccw(board_poly)
    best_dist = float("inf")
    best_normal: Point = (0.0, 1.0)
    best_edge: Segment = (ccw[0], ccw[1])
    for a, b in poly_edges(ccw):
        d = point_to_segment_dist(p, a, b)
        if d < best_dist:
            best_dist = d
            best_edge = (a, b)
            dx = b[0] - a[0]
            dy = b[1] - a[1]
            length = math.hypot(dx, dy)
            if length > EPS:
                best_normal = (dy / length, -dx / length)
    return best_normal, best_dist, best_edge


def estimate_cutout_coverage(
    zone_poly: Polygon,
    cutouts: Sequence[Polygon],
    board_outline: Optional[Polygon] = None,
    grid_n: int = 36,
) -> float:
    """Estimate fraction of zone_poly covered by physical cutouts or board overhang."""
    x0, y0, x1, y1 = poly_aabb(zone_poly)
    w = x1 - x0
    h = y1 - y0
    if w <= EPS or h <= EPS:
        return 0.0
    total = 0
    covered = 0
    for ix in range(grid_n):
        x = x0 + (ix + 0.5) * w / grid_n
        for iy in range(grid_n):
            y = y0 + (iy + 0.5) * h / grid_n
            pt = (x, y)
            if not point_in_polygon(pt, zone_poly, include_boundary=True):
                continue
            total += 1
            is_cov = False
            if board_outline is not None and not point_in_polygon(pt, board_outline, include_boundary=True):
                is_cov = True
            else:
                for co in cutouts:
                    if point_in_polygon(pt, co, include_boundary=True):
                        is_cov = True
                        break
            if is_cov:
                covered += 1
    if total == 0:
        return 0.0
    return covered / total


def zone_edge_inset_mm(zone_poly: Polygon, board_outline: Polygon) -> float:
    """Compute minimum inset distance of zone_poly inside board_outline.

    Returns 0.0 if the zone touches, crosses, or overhangs outside the board outline.
    """
    for p in zone_poly:
        if not point_in_polygon(p, board_outline, include_boundary=False):
            return 0.0
    z_edges = poly_edges(zone_poly)
    b_edges = poly_edges(board_outline)
    best = float("inf")
    for ez in z_edges:
        for eb in b_edges:
            if segments_intersect(ez[0], ez[1], eb[0], eb[1]):
                return 0.0
            d = segment_to_segment_dist(ez[0], ez[1], eb[0], eb[1])
            if d < best:
                best = d
    return best if best != float("inf") else 0.0


# ---------------------------------------------------------------------------
# Classification helpers
# ---------------------------------------------------------------------------

def is_aggressor_component(comp: Dict[str, Any]) -> Tuple[bool, str]:
    """Identify high-noise aggressor components (crystal, inductor, USB/UART, DC-DC)."""
    ref = str(comp.get("ref") or comp.get("designator") or "").strip()
    name = str(comp.get("name") or comp.get("value") or "").strip()
    cat = str(comp.get("category") or comp.get("type") or "").strip()
    low_name = name.lower()
    low_cat = cat.lower()

    if _AGGRESSOR_REF_RE.match(ref):
        return True, f"ref={ref}"
    for tok in _AGGRESSOR_CAT_TOKENS:
        if tok in low_cat:
            return True, f"category={cat}"
    for tok in _AGGRESSOR_NAME_TOKENS:
        if tok in low_name:
            return True, f"name={name}"
    return False, ""


def _resolve_units(data: Dict[str, Any], cli_units: str) -> Tuple[str, float]:
    if cli_units in ("mm", "mil"):
        return cli_units, (MIL_TO_MM if cli_units == "mil" else 1.0)
    raw = str(data.get("units") or data.get("unit") or "").strip().lower()
    if raw in ("mm", "millimeter", "millimeters"):
        return "mm", 1.0
    if raw in ("mil", "mils", "thou"):
        return "mil", MIL_TO_MM

    tracks = list(data.get("tracks") or []) + list(data.get("lines") or [])
    widths: List[float] = []
    for t in tracks[:500]:
        if isinstance(t, dict):
            w = _to_float(t.get("w", t.get("width", t.get("lineWidth", t.get("line_width", 0.0)))), 0.0)
            if w > 0:
                widths.append(w)

    vias = list(data.get("vias") or [])
    via_ds: List[float] = []
    for v in vias[:200]:
        if isinstance(v, dict):
            d = _to_float(v.get("od", v.get("d", v.get("diameter", v.get("outer_diameter", v.get("outerDiameter", 0.0))))), 0.0)
            if d > 0:
                via_ds.append(d)

    if widths:
        med_w = statistics.median(widths)
        if med_w >= 2.5:
            return "mil", MIL_TO_MM
        if via_ds and statistics.median(via_ds) >= 8.0:
            return "mil", MIL_TO_MM
        return "mm", 1.0
    if via_ds:
        return ("mil", MIL_TO_MM) if statistics.median(via_ds) >= 8.0 else ("mm", 1.0)

    # Coordinate magnitude fallback when neither track widths nor via diameters are present
    coords: List[float] = []
    for src in (data.get("board_outline"),):
        if isinstance(src, list):
            for item in src[:200]:
                if isinstance(item, (list, tuple)) and len(item) >= 2:
                    coords.extend((abs(_to_float(item[0])), abs(_to_float(item[1]))))
                elif isinstance(item, dict):
                    for k in ("x", "y", "x1", "y1", "x2", "y2"):
                        if k in item:
                            coords.append(abs(_to_float(item[k])))
    for z in (data.get("antenna_zones") or [])[:50]:
        if isinstance(z, dict):
            for k in ("x", "y", "w", "h", "x1", "y1", "x2", "y2"):
                if k in z:
                    coords.append(abs(_to_float(z[k])))
    if coords and max(coords) >= 500.0:
        return "mil", MIL_TO_MM
    return "mm", 1.0


def _round_pt(p: Point) -> List[float]:
    return [round(p[0], 3), round(p[1], 3)]


def _make_finding(
    check: str,
    severity: str,
    zone_id: str,
    net: Optional[str],
    layer: Optional[str],
    message: str,
    coords_mm: Optional[List[float]],
    details: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    return {
        "check": check,
        "severity": severity,
        "zone_id": zone_id,
        "net": net or "",
        "layer": layer or "",
        "message": message,
        "coords_mm": coords_mm if coords_mm is not None else [],
        "details": details or {},
    }


def _extract_track_segments(track: Dict[str, Any], factor: float) -> List[Segment]:
    segs: List[Segment] = []
    if "start" in track and "end" in track:
        p1 = _pt_from_any(track["start"], factor)
        p2 = _pt_from_any(track["end"], factor)
        if p1 and p2:
            segs.append((p1, p2))
    elif all(k in track for k in ("x1", "y1", "x2", "y2")):
        segs.append((
            (_to_float(track["x1"]) * factor, _to_float(track["y1"]) * factor),
            (_to_float(track["x2"]) * factor, _to_float(track["y2"]) * factor),
        ))
    elif "points" in track and isinstance(track["points"], list):
        pts = [_pt_from_any(pt, factor) for pt in track["points"]]
        pts_valid = [p for p in pts if p is not None]
        for i in range(len(pts_valid) - 1):
            segs.append((pts_valid[i], pts_valid[i + 1]))
    return segs


def _extract_direction_vector(zone: Dict[str, Any], factor: float) -> Tuple[Optional[Point], str]:
    dv = zone.get("direction_vector")
    if dv is not None:
        if isinstance(dv, (list, tuple)) and len(dv) >= 2:
            vx, vy = _to_float(dv[0]), _to_float(dv[1])
            if math.hypot(vx, vy) > EPS:
                return (vx, vy), "direction_vector"
        elif isinstance(dv, dict):
            vx = _to_float(dv.get("dx", dv.get("x", 0.0)))
            vy = _to_float(dv.get("dy", dv.get("y", 0.0)))
            if math.hypot(vx, vy) > EPS:
                return (vx, vy), "direction_vector"

    ant_pads = zone.get("antenna_side_pads")
    ctrl_pads = zone.get("control_side_pads")
    if ant_pads and ctrl_pads:
        a_pts = [p for p in (_pt_from_any(x, factor) for x in ant_pads) if p is not None]
        c_pts = [p for p in (_pt_from_any(x, factor) for x in ctrl_pads) if p is not None]
        if a_pts and c_pts:
            ax = sum(p[0] for p in a_pts) / len(a_pts)
            ay = sum(p[1] for p in a_pts) / len(a_pts)
            cx = sum(p[0] for p in c_pts) / len(c_pts)
            cy = sum(p[1] for p in c_pts) / len(c_pts)
            vx, vy = ax - cx, ay - cy
            if math.hypot(vx, vy) > EPS:
                return (vx, vy), "pads_centroid_vector"
    return None, ""


# ---------------------------------------------------------------------------
# Main check engine
# ---------------------------------------------------------------------------

def run_checks(
    data: Dict[str, Any],
    *,
    units: str = "auto",
    only: Optional[Sequence[str]] = None,
    max_per_check: int = 0,
    strict: bool = False,
    aggressor_clearance_mm: float = 5.0,
    edge_max_inset_mm: float = 1.0,
    center_buried_mm: float = 5.0,
    cutout_min_coverage: float = 0.80,
    rf_width_tol_mm: float = 0.02,
    rf_gnd_via_max_dist_mm: float = 3.0,
    orientation_warn_deg: float = 45.0,
    orientation_error_deg: float = 90.0,
) -> Dict[str, Any]:
    """Run deterministic antenna keepout & RF feedline checks on board JSON."""
    resolved_units, factor = _resolve_units(data, units)
    layer_count = _infer_layer_count(data)
    enabled = set(ALL_CHECKS) if not only else {c.strip() for c in only if c.strip()}
    unknown = enabled - set(ALL_CHECKS)
    if unknown:
        raise ValueError(f"Unknown check(s): {', '.join(sorted(unknown))}")

    all_findings: List[Dict[str, Any]] = []
    stitch_warnings: List[str] = []

    raw_zones = data.get("antenna_zones") or []
    pours = list(data.get("pours") or []) + list(data.get("planes") or [])
    tracks = list(data.get("tracks") or []) + list(data.get("lines") or [])
    vias = list(data.get("vias") or [])
    pads = list(data.get("pads") or [])
    holes = list(data.get("holes") or [])
    components = list(data.get("components") or []) + list(data.get("footprints") or [])
    board_outline = parse_board_outline(data.get("board_outline"), factor, stitch_warnings=stitch_warnings)
    for sw_msg in stitch_warnings:
        all_findings.append(_make_finding(
            check="antenna_edge_placement",
            severity="WARN",
            zone_id="BOARD",
            net="",
            layer="Edge.Cuts",
            message=f"Polygon stitching fallback: {sw_msg}.",
            coords_mm=[],
            details={"reason": "polygon_stitch_aabb_fallback", "target": "board_outline"},
        ))

    cutout_polys: List[Polygon] = []
    for co_idx, co in enumerate(data.get("cutouts") or []):
        co_warnings: List[str] = []
        cp = parse_polygon(co, factor, stitch_warnings=co_warnings, label=f"cutout_{co_idx + 1}")
        for sw_msg in co_warnings:
            all_findings.append(_make_finding(
                check="antenna_cutout_vs_keepout",
                severity="WARN",
                zone_id=f"cutout_{co_idx + 1}",
                net="",
                layer="Edge.Cuts",
                message=f"Polygon stitching fallback: {sw_msg}.",
                coords_mm=[],
                details={"reason": "polygon_stitch_aabb_fallback", "target": f"cutout_{co_idx + 1}"},
            ))
        if cp:
            cutout_polys.append(cp)

    gnd_via_pts: List[Point] = []
    for v in vias:
        if is_gnd_net(v.get("net")):
            pt = _pt_from_any(v.get("pos") or v.get("center") or v, factor)
            if pt:
                gnd_via_pts.append(pt)

    stats: Dict[str, Any] = {
        "exempted_rf_tracks": 0,
        "exempted_pads": 0,
    }
    zones_checked = 0

    for idx, z_raw in enumerate(raw_zones):
        z_label = str(z_raw.get("id") or z_raw.get("name") or f"zone_{idx + 1}")
        z_warnings: List[str] = []
        zone_poly = parse_polygon(z_raw, factor, stitch_warnings=z_warnings, label=z_label)
        for sw_msg in z_warnings:
            all_findings.append(_make_finding(
                check="antenna_edge_placement",
                severity="WARN",
                zone_id=z_label,
                net="",
                layer="ALL",
                message=f"Polygon stitching fallback: {sw_msg}.",
                coords_mm=[],
                details={"reason": "polygon_stitch_aabb_fallback", "target": z_label},
            ))
        if not zone_poly:
            continue
        zones_checked += 1
        zone_id = z_label
        zone_name = str(z_raw.get("name") or zone_id)
        owner_ref = str(z_raw.get("owner_ref") or "").strip()
        raw_layers = z_raw.get("layers", "ALL")
        if isinstance(raw_layers, str):
            zone_layers = [raw_layers]
        else:
            zone_layers = [str(l) for l in raw_layers] if raw_layers else ["ALL"]
        requires_cutout = bool(z_raw.get("requires_cutout", False))
        rf_feed_nets = norm_net_set(z_raw.get("rf_feed_nets"))
        exempt_nets = norm_net_set(z_raw.get("exempt_nets"))
        exempt_all_nets = rf_feed_nets | exempt_nets
        zone_centroid = polygon_centroid(zone_poly)

        # 1. antenna_copper_pour_intrusion (ERROR)
        if "antenna_copper_pour_intrusion" in enabled:
            for p_idx, pour in enumerate(pours):
                p_layer = normalize_layer(pour.get("layer", "ALL"), layer_count=layer_count)
                if not layer_matches_zone(p_layer, zone_layers, layer_count=layer_count):
                    continue
                p_poly = parse_polygon(pour, factor)
                if not p_poly:
                    continue
                p_holes: List[Polygon] = []
                for h_raw in pour.get("holes") or []:
                    hp = parse_polygon(h_raw, factor)
                    if hp:
                        p_holes.append(hp)
                if polygons_intersect(p_poly, zone_poly, holes_a=p_holes or None):
                    p_net = str(pour.get("net") or "")
                    p_id = str(pour.get("id") or pour.get("name") or f"pour_{p_idx + 1}")
                    all_findings.append(_make_finding(
                        check="antenna_copper_pour_intrusion",
                        severity="ERROR",
                        zone_id=zone_id,
                        net=p_net,
                        layer=p_layer,
                        message=f"Copper pour '{p_id}' (net='{p_net}', layer={p_layer}) intrudes into antenna keepout '{zone_name}'.",
                        coords_mm=_round_pt(zone_centroid),
                        details={"pour_id": p_id, "owner_ref": owner_ref},
                    ))

        # 2. antenna_trace_intrusion (ERROR)
        if "antenna_trace_intrusion" in enabled:
            for t_idx, tr in enumerate(tracks):
                t_layer = normalize_layer(tr.get("layer", "ALL"), layer_count=layer_count)
                if not layer_matches_zone(t_layer, zone_layers, layer_count=layer_count):
                    continue
                t_net = str(tr.get("net") or "")
                t_net_low = t_net.strip().lower()
                if t_net_low and t_net_low in exempt_all_nets:
                    stats["exempted_rf_tracks"] += 1
                    continue
                width_mm = _to_float(tr.get("width", 0.0)) * factor
                half_w = width_mm * 0.5
                for seg in _extract_track_segments(tr, factor):
                    dist = segment_to_polygon_dist(seg[0], seg[1], zone_poly)
                    if dist <= half_w + EPS:
                        mid = ((seg[0][0] + seg[1][0]) * 0.5, (seg[0][1] + seg[1][1]) * 0.5)
                        all_findings.append(_make_finding(
                            check="antenna_trace_intrusion",
                            severity="ERROR",
                            zone_id=zone_id,
                            net=t_net,
                            layer=t_layer,
                            message=f"Trace on net '{t_net}' (width={width_mm:.3f}mm, layer={t_layer}) intrudes into antenna keepout '{zone_name}'.",
                            coords_mm=_round_pt(mid),
                            details={"track_index": t_idx, "width_mm": round(width_mm, 4), "dist_mm": round(dist, 4)},
                        ))
                        break

        # 3. antenna_via_pad_intrusion (ERROR)
        if "antenna_via_pad_intrusion" in enabled:
            for v_idx, v in enumerate(vias):
                pt = _pt_from_any(v.get("pos") or v.get("center") or v, factor)
                if not pt:
                    continue
                v_layers = v.get("layers")
                if v_layers and isinstance(v_layers, list):
                    if not any(layer_matches_zone(normalize_layer(l, layer_count=layer_count), zone_layers, layer_count=layer_count) for l in v_layers):
                        continue
                od_mm = _to_float(v.get("od", v.get("diameter", v.get("outer_diameter", 0.0)))) * factor
                v_net = str(v.get("net") or "")
                if circle_hits_polygon(pt, od_mm * 0.5, zone_poly):
                    all_findings.append(_make_finding(
                        check="antenna_via_pad_intrusion",
                        severity="ERROR",
                        zone_id=zone_id,
                        net=v_net,
                        layer="ALL",
                        message=f"Via (od={od_mm:.3f}mm, net='{v_net}') intrudes into antenna keepout '{zone_name}'.",
                        coords_mm=_round_pt(pt),
                        details={"kind": "via", "via_index": v_idx, "od_mm": round(od_mm, 4)},
                    ))

            for p_idx, pad in enumerate(pads):
                p_ref = str(pad.get("ref") or pad.get("owner_ref") or pad.get("component") or pad.get("footprint") or "").strip()
                p_net = str(pad.get("net") or "")
                if owner_ref and p_ref and p_ref.lower() == owner_ref.lower():
                    stats["exempted_pads"] += 1
                    continue
                if p_net and p_net.strip().lower() in exempt_all_nets:
                    stats["exempted_pads"] += 1
                    continue
                p_layer = normalize_layer(pad.get("layer", "ALL"), layer_count=layer_count)
                if not layer_matches_zone(p_layer, zone_layers, layer_count=layer_count):
                    continue
                pt = _pt_from_any(pad.get("pos") or pad.get("center") or pad, factor)
                if not pt:
                    continue
                pw = _to_float(pad.get("w", pad.get("width", pad.get("diameter", 0.0)))) * factor
                ph = _to_float(pad.get("h", pad.get("height", pad.get("diameter", 0.0)))) * factor
                r_pad = max(pw, ph) * 0.5
                if circle_hits_polygon(pt, r_pad, zone_poly):
                    all_findings.append(_make_finding(
                        check="antenna_via_pad_intrusion",
                        severity="ERROR",
                        zone_id=zone_id,
                        net=p_net,
                        layer=p_layer,
                        message=f"Pad '{p_ref or p_idx + 1}' (net='{p_net}', layer={p_layer}) intrudes into antenna keepout '{zone_name}'.",
                        coords_mm=_round_pt(pt),
                        details={"kind": "pad", "pad_index": p_idx, "ref": p_ref},
                    ))

            for h_idx, hole in enumerate(holes):
                pt = _pt_from_any(hole.get("pos") or hole.get("center") or hole, factor)
                if not pt:
                    continue
                dia_mm = _to_float(hole.get("diameter", hole.get("drill", 0.0))) * factor
                h_ref = str(hole.get("ref") or "")
                h_net = str(hole.get("net") or "")
                h_type = str(hole.get("type") or ("PTH" if hole.get("plated") else "NPTH"))
                if circle_hits_polygon(pt, dia_mm * 0.5, zone_poly):
                    all_findings.append(_make_finding(
                        check="antenna_via_pad_intrusion",
                        severity="ERROR",
                        zone_id=zone_id,
                        net=h_net,
                        layer="ALL",
                        message=f"Hole '{h_ref or h_idx + 1}' ({h_type}, d={dia_mm:.3f}mm) intrudes into antenna keepout '{zone_name}'.",
                        coords_mm=_round_pt(pt),
                        details={"kind": "hole", "hole_type": h_type, "diameter_mm": round(dia_mm, 4)},
                    ))

        # 4. antenna_component_intrusion (ERROR + WARN)
        if "antenna_component_intrusion" in enabled:
            for c_idx, comp in enumerate(components):
                c_ref = str(comp.get("ref") or comp.get("designator") or f"COMP_{c_idx + 1}").strip()
                if owner_ref and c_ref.lower() == owner_ref.lower():
                    continue
                c_layer = normalize_layer(comp.get("layer", "ALL"), layer_count=layer_count)
                c_poly = parse_polygon(comp, factor)
                c_pt = _pt_from_any(comp.get("pos") or comp.get("center") or comp, factor)
                if c_poly:
                    dist_mm = polygon_to_polygon_min_dist(c_poly, zone_poly)
                    ref_pt = polygon_centroid(c_poly)
                elif c_pt:
                    dist_mm = 0.0 if point_in_polygon(c_pt, zone_poly) else point_to_polygon_edges_min_dist(c_pt, zone_poly)
                    ref_pt = c_pt
                else:
                    continue

                if dist_mm <= EPS:
                    all_findings.append(_make_finding(
                        check="antenna_component_intrusion",
                        severity="ERROR",
                        zone_id=zone_id,
                        net="",
                        layer=c_layer,
                        message=f"Component '{c_ref}' ({comp.get('name', '')}) intrudes into antenna keepout '{zone_name}'.",
                        coords_mm=_round_pt(ref_pt),
                        details={"ref": c_ref, "name": comp.get("name", ""), "dist_mm": 0.0},
                    ))
                else:
                    is_agg, reason = is_aggressor_component(comp)
                    if is_agg and dist_mm < aggressor_clearance_mm - EPS:
                        sev = "ERROR" if strict else "WARN"
                        all_findings.append(_make_finding(
                            check="antenna_component_intrusion",
                            severity=sev,
                            zone_id=zone_id,
                            net="",
                            layer=c_layer,
                            message=(
                                f"Aggressor component '{c_ref}' ({reason}) is {dist_mm:.2f}mm from "
                                f"antenna keepout '{zone_name}' (recommended >= {aggressor_clearance_mm:.2f}mm)."
                            ),
                            coords_mm=_round_pt(ref_pt),
                            details={
                                "ref": c_ref,
                                "aggressor_reason": reason,
                                "dist_mm": round(dist_mm, 4),
                                "min_clearance_mm": aggressor_clearance_mm,
                            },
                        ))

        # 5. antenna_edge_placement (ERROR / WARN)
        if "antenna_edge_placement" in enabled and board_outline is not None:
            inset_mm = zone_edge_inset_mm(zone_poly, board_outline)
            if inset_mm > center_buried_mm:
                all_findings.append(_make_finding(
                    check="antenna_edge_placement",
                    severity="ERROR",
                    zone_id=zone_id,
                    net="",
                    layer="Edge.Cuts",
                    message=(
                        f"Antenna keepout '{zone_name}' is buried in board interior "
                        f"(min edge inset={inset_mm:.2f}mm > {center_buried_mm:.2f}mm). Place antenna at board edge."
                    ),
                    coords_mm=_round_pt(zone_centroid),
                    details={"min_edge_inset_mm": round(inset_mm, 4), "center_buried_mm": center_buried_mm},
                ))
            elif inset_mm > edge_max_inset_mm:
                cov = estimate_cutout_coverage(zone_poly, cutout_polys, board_outline) if cutout_polys else 0.0
                if cov < cutout_min_coverage:
                    sev = "ERROR" if strict else "WARN"
                    all_findings.append(_make_finding(
                        check="antenna_edge_placement",
                        severity=sev,
                        zone_id=zone_id,
                        net="",
                        layer="Edge.Cuts",
                        message=(
                            f"Antenna keepout '{zone_name}' is inset {inset_mm:.2f}mm from nearest board edge "
                            f"(recommended <= {edge_max_inset_mm:.2f}mm) without a physical cutout."
                        ),
                        coords_mm=_round_pt(zone_centroid),
                        details={
                            "min_edge_inset_mm": round(inset_mm, 4),
                            "edge_max_inset_mm": edge_max_inset_mm,
                            "cutout_coverage": round(cov, 3),
                        },
                    ))

        # 6. antenna_cutout_vs_keepout (ERROR / WARN)
        if "antenna_cutout_vs_keepout" in enabled and requires_cutout:
            cov = estimate_cutout_coverage(zone_poly, cutout_polys, board_outline)
            if cov < cutout_min_coverage - EPS:
                all_findings.append(_make_finding(
                    check="antenna_cutout_vs_keepout",
                    severity="ERROR",
                    zone_id=zone_id,
                    net="",
                    layer="Edge.Cuts",
                    message=(
                        f"Antenna keepout '{zone_name}' requires a physical PCB cutout, "
                        f"but cutout/overhang coverage is {cov * 100:.1f}% (required >= {cutout_min_coverage * 100:.0f}%)."
                    ),
                    coords_mm=_round_pt(zone_centroid),
                    details={
                        "requires_cutout": True,
                        "coverage": round(cov, 4),
                        "min_coverage": cutout_min_coverage,
                    },
                ))

        # 7. antenna_orientation_check (ERROR / WARN)
        if "antenna_orientation_check" in enabled and board_outline is not None:
            dv, dv_source = _extract_direction_vector(z_raw, factor)
            if dv is not None:
                dlen = math.hypot(dv[0], dv[1])
                u_dir = (dv[0] / dlen, dv[1] / dlen)
                out_norm, edge_dist, _ = nearest_edge_outward_normal(zone_centroid, board_outline)
                dot = max(-1.0, min(1.0, u_dir[0] * out_norm[0] + u_dir[1] * out_norm[1]))
                angle_deg = math.degrees(math.acos(dot))
                if dot < -EPS or angle_deg > orientation_error_deg + EPS:
                    all_findings.append(_make_finding(
                        check="antenna_orientation_check",
                        severity="ERROR",
                        zone_id=zone_id,
                        net="",
                        layer="Edge.Cuts",
                        message=(
                            f"ORIENTATION_VIOLATION: Antenna '{zone_name}' faces inward "
                            f"(angle={angle_deg:.1f}° from outward normal, dot={dot:.3f})."
                        ),
                        coords_mm=_round_pt(zone_centroid),
                        details={
                            "code": "ORIENTATION_VIOLATION",
                            "vector_source": dv_source,
                            "direction_unit": [round(u_dir[0], 4), round(u_dir[1], 4)],
                            "outward_normal": [round(out_norm[0], 4), round(out_norm[1], 4)],
                            "dot": round(dot, 4),
                            "angle_deg": round(angle_deg, 2),
                            "nearest_edge_dist_mm": round(edge_dist, 4),
                        },
                    ))
                elif angle_deg > orientation_warn_deg + EPS:
                    sev = "ERROR" if strict else "WARN"
                    all_findings.append(_make_finding(
                        check="antenna_orientation_check",
                        severity=sev,
                        zone_id=zone_id,
                        net="",
                        layer="Edge.Cuts",
                        message=(
                            f"Antenna '{zone_name}' orientation is skewed "
                            f"{angle_deg:.1f}° from nearest board edge outward normal (recommended <= {orientation_warn_deg:.0f}°)."
                        ),
                        coords_mm=_round_pt(zone_centroid),
                        details={
                            "vector_source": dv_source,
                            "direction_unit": [round(u_dir[0], 4), round(u_dir[1], 4)],
                            "outward_normal": [round(out_norm[0], 4), round(out_norm[1], 4)],
                            "dot": round(dot, 4),
                            "angle_deg": round(angle_deg, 2),
                        },
                    ))

        # 8. rf_feed_via_and_trace_check (ERROR / WARN)
        if "rf_feed_via_and_trace_check" in enabled and rf_feed_nets:
            for rf_net in sorted(rf_feed_nets):
                for v_idx, v in enumerate(vias):
                    if str(v.get("net") or "").strip().lower() == rf_net:
                        pt = _pt_from_any(v.get("pos") or v.get("center") or v, factor) or zone_centroid
                        all_findings.append(_make_finding(
                            check="rf_feed_via_and_trace_check",
                            severity="ERROR",
                            zone_id=zone_id,
                            net=rf_net,
                            layer="ALL",
                            message=f"RF feed net '{rf_net}' contains a layer-transition via. Keep RF feedline on a single outer layer.",
                            coords_mm=_round_pt(pt),
                            details={"reason": "rf_feed_via", "via_index": v_idx},
                        ))

                rf_tracks = [
                    tr for tr in tracks
                    if str(tr.get("net") or "").strip().lower() == rf_net
                ]
                widths: List[float] = []
                for tr in rf_tracks:
                    t_layer = normalize_layer(tr.get("layer", "Top"), layer_count=layer_count)
                    w_mm = _to_float(tr.get("width", 0.0)) * factor
                    if w_mm > 0:
                        widths.append(w_mm)
                    segs = _extract_track_segments(tr, factor)
                    ref_pt = segs[0][0] if segs else zone_centroid

                    if not is_outer_layer(t_layer, layer_count=layer_count):
                        all_findings.append(_make_finding(
                            check="rf_feed_via_and_trace_check",
                            severity="ERROR",
                            zone_id=zone_id,
                            net=rf_net,
                            layer=t_layer,
                            message=f"RF feed net '{rf_net}' is routed on inner layer '{t_layer}'. Route RF traces on Top/Bottom outer layers.",
                            coords_mm=_round_pt(ref_pt),
                            details={"reason": "rf_feed_inner_layer", "layer": t_layer},
                        ))

                    if gnd_via_pts and segs:
                        min_gnd_dist = float("inf")
                        far_pt = segs[0][0]
                        for seg in segs:
                            for gp in gnd_via_pts:
                                d = point_to_segment_dist(gp, seg[0], seg[1])
                                if d < min_gnd_dist:
                                    min_gnd_dist = d
                                    far_pt = ((seg[0][0] + seg[1][0]) * 0.5, (seg[0][1] + seg[1][1]) * 0.5)
                        if min_gnd_dist > rf_gnd_via_max_dist_mm + EPS:
                            all_findings.append(_make_finding(
                                check="rf_feed_via_and_trace_check",
                                severity="WARN",
                                zone_id=zone_id,
                                net=rf_net,
                                layer=t_layer,
                                message=(
                                    f"RF feed net '{rf_net}' lacks nearby GND shielding vias "
                                    f"(nearest GND via={min_gnd_dist:.2f}mm > {rf_gnd_via_max_dist_mm:.2f}mm)."
                                ),
                                coords_mm=_round_pt(far_pt),
                                details={
                                    "reason": "rf_gnd_via_shielding",
                                    "nearest_gnd_via_mm": round(min_gnd_dist, 4),
                                    "max_dist_mm": rf_gnd_via_max_dist_mm,
                                },
                            ))

                        # Bilateral CPWG GND via fence symmetry check (rf_feed_mode == "cpwg", seg >= 3.0 mm)
                        feed_mode = str(z_raw.get("rf_feed_mode") or data.get("rf_feed_mode") or "").strip().lower()
                        if feed_mode == "cpwg":
                            for seg in segs:
                                a, b = seg
                                seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
                                if seg_len < 3.0 - EPS:
                                    continue
                                has_left = False
                                has_right = False
                                for gp in gnd_via_pts:
                                    if point_to_segment_dist(gp, a, b) <= rf_gnd_via_max_dist_mm + EPS:
                                        cr = _cross(a, b, gp)
                                        if cr > EPS:
                                            has_left = True
                                        elif cr < -EPS:
                                            has_right = True
                                if has_left != has_right:
                                    mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)
                                    side = "left" if has_left else "right"
                                    all_findings.append(_make_finding(
                                        check="rf_feed_via_and_trace_check",
                                        severity="WARN",
                                        zone_id=zone_id,
                                        net=rf_net,
                                        layer=t_layer,
                                        message=(
                                            f"CPWG RF feed net '{rf_net}' (len={seg_len:.2f}mm) has GND stitching "
                                            f"vias on only the {side} side (bilateral symmetry required)."
                                        ),
                                        coords_mm=_round_pt(mid),
                                        details={
                                            "reason": "cpwg_one_sided_gnd_fence",
                                            "seg_len_mm": round(seg_len, 4),
                                            "populated_side": side,
                                        },
                                    ))

                if len(widths) >= 2:
                    min_w, max_w = min(widths), max(widths)
                    if (max_w - min_w) > rf_width_tol_mm + EPS:
                        all_findings.append(_make_finding(
                            check="rf_feed_via_and_trace_check",
                            severity="ERROR",
                            zone_id=zone_id,
                            net=rf_net,
                            layer="",
                            message=(
                                f"RF feed net '{rf_net}' has trace width discontinuity "
                                f"(min={min_w:.3f}mm, max={max_w:.3f}mm, delta={max_w - min_w:.3f}mm > tol={rf_width_tol_mm:.3f}mm)."
                            ),
                            coords_mm=_round_pt(zone_centroid),
                            details={
                                "reason": "rf_width_discontinuity",
                                "min_width_mm": round(min_w, 4),
                                "max_width_mm": round(max_w, 4),
                                "delta_mm": round(max_w - min_w, 4),
                                "width_tol_mm": rf_width_tol_mm,
                            },
                        ))

    # 9. rf_matching_stub_and_ipex_void (P1)
    if "rf_matching_stub_and_ipex_void" in enabled:
        all_rf_nets: set = norm_net_set(data.get("rf_feed_nets"))
        for z_raw in raw_zones:
            all_rf_nets |= norm_net_set(z_raw.get("rf_feed_nets"))

        # (a) 0201 shunt matching cap on rf_feed_net (>= 0402 exempt)
        if all_rf_nets:
            l2_gnd_pours: List[Tuple[str, Polygon, List[Polygon]]] = []
            for pour in pours:
                p_layer = normalize_layer(pour.get("layer", ""), layer_count=layer_count)
                if p_layer in ("In1.Cu", "Bottom") and is_gnd_net(pour.get("net")):
                    p_poly = parse_polygon(pour, factor)
                    if p_poly:
                        p_holes = [hp for h_raw in (pour.get("holes") or pour.get("voids") or []) if (hp := parse_polygon(h_raw, factor))]
                        l2_gnd_pours.append((p_layer, p_poly, p_holes))

            for comp in components:
                c_ref = str(comp.get("ref") or comp.get("designator") or "").strip()
                c_type = str(comp.get("type") or comp.get("category") or "").strip().lower()
                is_cap = c_type in ("capacitor", "cap", "c") or (len(c_ref) >= 2 and c_ref[0].upper() == "C" and c_ref[1].isdigit())
                if not is_cap:
                    continue
                pkg_text = f"{comp.get('package', '')} {comp.get('footprint', '')} {comp.get('value', '')}"
                if not re.search(r"\b0201\b", pkg_text):
                    continue
                c_nets = [str(n) for n in (comp.get("nets") or []) if n]
                comp_pads = [p for p in pads if str(p.get("ref") or p.get("comp") or p.get("component") or "").strip() == c_ref]
                for p in comp_pads:
                    pn = str(p.get("net") or "")
                    if pn and pn not in c_nets:
                        c_nets.append(pn)
                on_rf = any(n.strip().lower() in all_rf_nets for n in c_nets)
                on_gnd = any(is_gnd_net(n) for n in c_nets)
                if not (on_rf and on_gnd):
                    continue
                c_pt = _pt_from_any(comp.get("pos") or comp.get("center") or comp, factor) or (0.0, 0.0)
                rf_net_hit = next(n for n in c_nets if n.strip().lower() in all_rf_nets)
                unvoided_l2 = [
                    pl for pl, pp, ph in l2_gnd_pours
                    if point_in_polygon_with_holes(c_pt, pp, ph or None)
                ]
                if unvoided_l2:
                    all_findings.append(_make_finding(
                        check="rf_matching_stub_and_ipex_void",
                        severity="WARN",
                        zone_id="RF_MATCH",
                        net=rf_net_hit,
                        layer=unvoided_l2[0],
                        message=(
                            f"0201 shunt matching cap '{c_ref}' on RF feed '{rf_net_hit}' sits over "
                            f"unvoided GND plane on {unvoided_l2[0]}; evaluate L2 pad clearance to control shunt stub/parasitics."
                        ),
                        coords_mm=_round_pt(c_pt),
                        details={"reason": "rf_0201_shunt_l2_clearance", "comp_ref": c_ref, "package": "0201", "plane_layer": unvoided_l2[0]},
                    ))
                else:
                    all_findings.append(_make_finding(
                        check="rf_matching_stub_and_ipex_void",
                        severity="INFO",
                        zone_id="RF_MATCH",
                        net=rf_net_hit,
                        layer=normalize_layer(comp.get("layer", "Top"), layer_count=layer_count),
                        message=(
                            f"0201 shunt matching cap '{c_ref}' on RF feed '{rf_net_hit}': verify L2 clearance/harmonic-stub tuning."
                        ),
                        coords_mm=_round_pt(c_pt),
                        details={"reason": "rf_0201_shunt_note", "comp_ref": c_ref, "package": "0201"},
                    ))

        # (b) IPEX/U.FL connector inner/bottom non-GND copper check beneath RF signal pad
        ipex_re = re.compile(r"\b(?:IPEX|U\.?FL|UFL)\b", re.IGNORECASE)
        rf_conn_refs = {str(r).strip() for r in (data.get("rf_connectors") or []) if r}
        for comp in components:
            c_ref = str(comp.get("ref") or comp.get("designator") or "").strip()
            meta_text = f"{comp.get('package', '')} {comp.get('footprint', '')} {comp.get('value', '')} {comp.get('name', '')}"
            if c_ref not in rf_conn_refs and not ipex_re.search(meta_text):
                continue
            comp_pads = [
                p for p in pads
                if str(p.get("ref") or p.get("comp") or p.get("component") or "").strip() == c_ref
                and not is_gnd_net(p.get("net"))
            ]
            if not comp_pads:
                continue
            for rf_pad in comp_pads:
                p_pt = _pt_from_any(rf_pad.get("pos") or rf_pad.get("center") or rf_pad, factor)
                if not p_pt:
                    continue
                p_net = str(rf_pad.get("net") or "")
                pad_layer = normalize_layer(rf_pad.get("layer", "Top"), layer_count=layer_count)
                # Check non-GND pours on inner/bottom layers beneath RF signal pad
                for p_idx, pour in enumerate(pours):
                    pl = normalize_layer(pour.get("layer", ""), layer_count=layer_count)
                    if pl == pad_layer or is_gnd_net(pour.get("net")):
                        continue
                    p_poly = parse_polygon(pour, factor)
                    if not p_poly:
                        continue
                    p_holes = [hp for h_raw in (pour.get("holes") or pour.get("voids") or []) if (hp := parse_polygon(h_raw, factor))]
                    if point_in_polygon_with_holes(p_pt, p_poly, p_holes or None):
                        p_id = str(pour.get("id") or f"pour_{p_idx + 1}")
                        all_findings.append(_make_finding(
                            check="rf_matching_stub_and_ipex_void",
                            severity="ERROR",
                            zone_id=c_ref,
                            net=str(pour.get("net") or ""),
                            layer=pl,
                            message=(
                                f"Non-GND copper pour '{p_id}' ({pour.get('net', '')}) on {pl} sits directly "
                                f"beneath IPEX/U.FL connector '{c_ref}' RF pad ({p_net})."
                            ),
                            coords_mm=_round_pt(p_pt),
                            details={"reason": "ipex_pad_underneath_pour", "connector_ref": c_ref, "pour_id": p_id, "rf_net": p_net},
                        ))
                # Check non-GND traces on inner/bottom layers beneath RF signal pad
                for t_idx, tr in enumerate(tracks):
                    tl = normalize_layer(tr.get("layer", ""), layer_count=layer_count)
                    if tl == pad_layer or is_gnd_net(tr.get("net")):
                        continue
                    w_mm = _to_float(tr.get("width", 0.0)) * factor
                    for seg in _extract_track_segments(tr, factor):
                        if point_to_segment_dist(p_pt, seg[0], seg[1]) <= max(0.5, w_mm * 0.5 + 0.25):
                            all_findings.append(_make_finding(
                                check="rf_matching_stub_and_ipex_void",
                                severity="ERROR",
                                zone_id=c_ref,
                                net=str(tr.get("net") or ""),
                                layer=tl,
                                message=(
                                    f"Non-GND trace ({tr.get('net', '')}) on {tl} routes directly "
                                    f"beneath IPEX/U.FL connector '{c_ref}' RF pad ({p_net})."
                                ),
                                coords_mm=_round_pt(p_pt),
                                details={"reason": "ipex_pad_underneath_trace", "connector_ref": c_ref, "track_index": t_idx, "rf_net": p_net},
                            ))
                            break

    by_check_total: Dict[str, int] = {}
    sev_counts = {"ERROR": 0, "WARN": 0, "INFO": 0}
    for f in all_findings:
        c = f["check"]
        by_check_total[c] = by_check_total.get(c, 0) + 1
        s = f["severity"]
        if s in sev_counts:
            sev_counts[s] += 1

    if max_per_check and max_per_check > 0:
        kept: List[Dict[str, Any]] = []
        seen_per_check: Dict[str, int] = {}
        for f in all_findings:
            c = f["check"]
            cnt = seen_per_check.get(c, 0)
            if cnt < max_per_check:
                kept.append(f)
                seen_per_check[c] = cnt + 1
        emitted_findings = kept
    else:
        emitted_findings = all_findings

    return {
        "summary": {
            "total_findings": len(all_findings),
            "ERROR": sev_counts["ERROR"],
            "WARN": sev_counts["WARN"],
            "INFO": sev_counts["INFO"],
            "totals": dict(sev_counts),
            "passed": sev_counts["ERROR"] == 0,
            "by_check": by_check_total,
            "units": resolved_units,
            "antenna_zones_checked": zones_checked,
            "strict": strict,
            "stats": stats,
        },
        "findings": emitted_findings,
    }


def _format_text_report(
    report: Dict[str, Any],
    *,
    max_per_check: int = 0,
    max_print: int = 0,
    summary_only: bool = False,
    min_severity: str = "",
    net_patterns: tuple[str, ...] = (),
    layer_patterns: tuple[str, ...] = (),
    out_json_path: str | None = None,
) -> str:
    s = report["summary"]
    totals = s.get("totals") or {"ERROR": s["ERROR"], "WARN": s["WARN"], "INFO": s["INFO"]}
    lines = [
        f"Antenna Check Summary: {s['total_findings']} findings "
        f"(ERROR={s['ERROR']}, WARN={s['WARN']}, INFO={s['INFO']}) "
        f"| zones={s['antenna_zones_checked']} | units={s['units']}"
    ]
    if s.get("by_check"):
        lines.append("By check:")
        for cname, cnt in s["by_check"].items():
            lines.append(f"  - {cname:<30} count={cnt}")

    all_findings = report["findings"]
    if out_json_path:
        lines.append("")
        lines.append(f"Full untruncated JSON written to: {out_json_path}")

    if all_findings and (summary_only or len(all_findings) >= 10):
        lines.append("")
        lines.extend(_audit_output.format_root_cause_groups(all_findings, top_k=10, primary_key="zone_id"))

    findings, active_filters = _audit_output.filter_findings_for_display(
        all_findings,
        min_severity=min_severity,
        net_patterns=net_patterns,
        layer_patterns=layer_patterns,
    )
    if active_filters:
        lines.append("")
        lines.append(
            _audit_output.format_display_filter_banner(
                len(findings), len(all_findings), active_filters, totals
            )
        )

    if summary_only:
        return "\n".join(lines)

    sev_key = lambda f: (_audit_output.SEVERITY_RANK.get(f.get("severity", ""), 3), f.get("check", ""), f.get("zone_id", ""))
    ordered = sorted(findings, key=sev_key)

    if max_print > 0:
        shown = ordered[:max_print]
        for f in shown:
            coords = f" @ {f['coords_mm']}" if f.get("coords_mm") else ""
            lines.append(f"[{f['severity']}] {f['check']} ({f['zone_id']}): {f['message']}{coords}")
        if len(ordered) > max_print:
            lines.append(f"... ({len(ordered) - max_print} more findings; pass --max-print 0 or --out-json <path>)")
    elif max_per_check > 0:
        seen_per_check: Dict[str, int] = {}
        omitted_per_check: Dict[str, int] = {}
        for f in ordered:
            c = f["check"]
            cnt = seen_per_check.get(c, 0)
            if cnt < max_per_check:
                coords = f" @ {f['coords_mm']}" if f.get("coords_mm") else ""
                lines.append(f"[{f['severity']}] {f['check']} ({f['zone_id']}): {f['message']}{coords}")
                seen_per_check[c] = cnt + 1
            else:
                omitted_per_check[c] = omitted_per_check.get(c, 0) + 1
        for c, om in omitted_per_check.items():
            lines.append(f"... ({om} more in {c}; pass --max-per-check 0 or --out-json <path>)")
    else:
        for f in ordered:
            coords = f" @ {f['coords_mm']}" if f.get("coords_mm") else ""
            lines.append(f"[{f['severity']}] {f['check']} ({f['zone_id']}): {f['message']}{coords}")
    return "\n".join(lines)


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="EDA-agnostic onboard antenna keepout & RF feedline checker (stdlib only)."
    )
    p.add_argument("input_json", help="Path to normalized PCB board JSON file (or '-' for stdin).")
    p.add_argument("--units", choices=("auto", "mm", "mil"), default="auto",
                   help="Coordinate units (default: auto).")
    p.add_argument("--json", action="store_true", dest="as_json",
                   help="Emit full untruncated JSON report to stdout.")
    p.add_argument("--out-json", default=None,
                   help="Write full untruncated JSON report to the specified file path.")
    p.add_argument("--only", default=None,
                   help=f"Comma-separated subset of checks: {','.join(ALL_CHECKS)}")
    p.add_argument("--max-per-check", type=_audit_output.non_negative_int, default=0,
                   help="Maximum findings printed per check in text mode (0 = unlimited, default: 0; never truncates JSON).")
    p.add_argument("--max-print", type=_audit_output.non_negative_int, default=0,
                   help="Legacy flat global cap in text mode (0 = unlimited, default: 0; never truncates JSON).")
    p.add_argument("--fail-on-warn", action="store_true",
                   help="Exit non-zero on WARN as well as ERROR.")
    p.add_argument("--strict", action="store_true",
                   help="Upgrade key WARN findings to ERROR.")
    p.add_argument("--aggressor-clearance-mm", type=float, default=5.0,
                   help="Clearance moat in mm for high-noise aggressor components (default: 5.0).")
    p.add_argument("--edge-max-inset-mm", type=float, default=1.0,
                   help="Maximum acceptable inset from board edge in mm (default: 1.0).")
    p.add_argument("--center-buried-mm", type=float, default=5.0,
                   help="Inset threshold beyond which antenna is considered buried in board center (default: 5.0).")
    p.add_argument("--cutout-min-coverage", type=float, default=0.80,
                   help="Minimum cutout/overhang coverage fraction when requires_cutout=true (default: 0.80).")
    p.add_argument("--rf-width-tol-mm", type=float, default=0.02,
                   help="Allowed RF feedline trace width variation in mm (default: 0.02).")
    p.add_argument("--rf-gnd-via-max-dist-mm", type=float, default=3.0,
                   help="Max distance in mm from RF feedline to nearest GND shielding via (default: 3.0).")
    p.add_argument("--orientation-warn-deg", type=float, default=45.0,
                   help="Angle threshold in degrees for skewed orientation warning (default: 45.0).")
    p.add_argument("--orientation-error-deg", type=float, default=90.0,
                   help="Angle threshold in degrees for inward orientation error (default: 90.0).")
    _audit_output.add_output_filter_args(p)
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if args.input_json == "-":
        data = json.load(sys.stdin)
    else:
        input_path = Path(args.input_json)
        with input_path.open("r", encoding="utf-8") as fh:
            data = json.load(fh)

    only_checks = [c.strip() for c in args.only.split(",") if c.strip()] if args.only else None
    if only_checks is not None:
        unknown = [c for c in only_checks if c not in ALL_CHECKS]
        if unknown:
            print(f"Unknown check(s): {', '.join(unknown)}", file=sys.stderr)
            return 2
    # Always collect 100% untruncated findings for JSON / --out-json; display capping applies only to text mode.
    report = run_checks(
        data,
        units=args.units,
        only=only_checks,
        max_per_check=0,
        strict=args.strict,
        aggressor_clearance_mm=args.aggressor_clearance_mm,
        edge_max_inset_mm=args.edge_max_inset_mm,
        center_buried_mm=args.center_buried_mm,
        cutout_min_coverage=args.cutout_min_coverage,
        rf_width_tol_mm=args.rf_width_tol_mm,
        rf_gnd_via_max_dist_mm=args.rf_gnd_via_max_dist_mm,
        orientation_warn_deg=args.orientation_warn_deg,
        orientation_error_deg=args.orientation_error_deg,
    )

    triage_rc = _audit_output.handle_triage_output(
        report,
        args,
        script_name="pcb_antenna_check",
        format_fn=_format_text_report,
        max_print=args.max_print,
        max_per_check=args.max_per_check,
        as_json=args.as_json,
    )
    if triage_rc is not None:
        return triage_rc

    if args.out_json:
        _audit_output.write_out_json(report, args.out_json)

    if args.as_json:
        print(json.dumps(report, indent=2, ensure_ascii=False))
    else:
        print(
            _audit_output.render_adaptive_text_report(
                report,
                script_name="pcb_antenna_check",
                format_fn=_format_text_report,
                max_per_check=args.max_per_check,
                max_print=args.max_print,
                summary_only=args.summary_only,
                min_severity=args.min_severity,
                net_patterns=_audit_output.parse_csv_patterns(args.net),
                layer_patterns=_audit_output.parse_csv_patterns(args.layer),
                out_json_path=args.out_json,
                spillover_threshold=args.spillover_threshold,
            )
        )

    if report["summary"]["ERROR"] > 0:
        return 1
    if args.fail_on_warn and report["summary"]["WARN"] > 0:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
