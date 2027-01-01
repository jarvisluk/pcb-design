"""Core data structures, geometry, spatial grid, net graph, and transactions.

Pure Python 3 standard library only. All units are millimeters (mm).
"""

from __future__ import annotations

import copy
import fnmatch
import json
import math
import os
import re
from collections import defaultdict, deque
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple

EPS = 1e-6
COORD_MATCH_TOL = 0.02
NODE_SNAP_TOL = 0.01
LOOP_SNAP_TOL = 0.05
MIN_CLEARANCE_FLOOR = 0.135
CLEARANCE_SAFETY_MARGIN = 0.005
PAD_VIA_SAFETY_MARGIN = 0.015
DEFAULT_MIN_CLEARANCE = 0.16
BAD_ANGLE_TOL_DEG = 2.0
BAD_ANGLE_MIN_LEN = 0.05
VERTEX_SNAP_TOL = 0.02
VERTEX_ANCHOR_TOL = 0.05

_POWER_NET_RE = re.compile(
    r"^(?:VBUS|PWR|VCC|VDD|AGND|DGND|PGND|GND|\+\d+V\d*|-\d+V\d*)",
    re.IGNORECASE,
)

PROTOCOL_SKEW_LIMITS: Dict[str, float] = {
    "USB3": 0.127,
    "USB2": 1.27,
    "PCIE": 0.127,
    "HDMI": 0.127,
    "ETH": 1.27,
}


def is_power_net(net: str) -> bool:
    """Return True if `net` matches common power/ground naming conventions."""
    if not net:
        return False
    return _POWER_NET_RE.match(net.strip()) is not None


def segment_angle_error_45(
    x1: float, y1: float, x2: float, y2: float
) -> float:
    """Return deviation in degrees [0, 22.5] from the nearest multiple of 45 deg."""
    dx = x2 - x1
    dy = y2 - y1
    if dx * dx + dy * dy <= EPS * EPS:
        return 0.0
    ang = math.degrees(math.atan2(dy, dx)) % 45.0
    return min(ang, 45.0 - ang)


def is_bad_angle_segment(
    track: "Track",
    angle_tol_deg: float = BAD_ANGLE_TOL_DEG,
    min_len: float = BAD_ANGLE_MIN_LEN,
) -> bool:
    """Return True if track length >= min_len and angle deviates > angle_tol_deg from 45 deg."""
    if track.length() < min_len:
        return False
    return segment_angle_error_45(track.x1, track.y1, track.x2, track.y2) > angle_tol_deg


def count_bad_angle_segments(
    tracks: Iterable["Track"],
    angle_tol_deg: float = BAD_ANGLE_TOL_DEG,
    min_len: float = BAD_ANGLE_MIN_LEN,
) -> int:
    return sum(
        1 for t in tracks if is_bad_angle_segment(t, angle_tol_deg=angle_tol_deg, min_len=min_len)
    )


def count_bad_vertex_angles(
    board: "BoardModel",
    affected_nets: Optional[Iterable[str]] = None,
    tracks: Optional[Sequence["Track"]] = None,
    pads: Optional[Sequence["Pad"]] = None,
    vias: Optional[Sequence["Via"]] = None,
    snap_tol: float = VERTEX_SNAP_TOL,
    min_len: float = BAD_ANGLE_MIN_LEN,
    angle_tol_deg: float = BAD_ANGLE_TOL_DEG,
    anchor_tol: float = VERTEX_ANCHOR_TOL,
) -> int:
    """Count bad vertex turn angles between adjacent same-net, same-layer segments.

    At every shared vertex (snapped within `snap_tol`), checks each pair of
    incident segments (both with length >= `min_len`). Flags a pair if the
    interior angle between the two outgoing vectors from the vertex is:
      - acute (< 90 - angle_tol_deg, i.e. < 88°),
      - a sharp 90° corner (88°..92°) NOT located on a same-net pad or via, OR
      - off-45° (deviation from nearest multiple of 45° > angle_tol_deg, i.e. > 2°).
    """
    net_set: Optional[Set[str]] = set(affected_nets) if affected_nets is not None else None
    src_tracks = tracks if tracks is not None else board.tracks
    src_pads = pads if pads is not None else board.pads
    src_vias = vias if vias is not None else board.vias

    # Group eligible segments by (net, layer)
    grouped: Dict[Tuple[str, str], List["Track"]] = defaultdict(list)
    for t in src_tracks:
        if net_set is not None and t.net not in net_set:
            continue
        if t.length() < min_len:
            continue
        grouped[(t.net, t.layer)].append(t)

    if not grouped:
        return 0

    pads_by_net: Dict[str, List["Pad"]] = defaultdict(list)
    for p in src_pads:
        if net_set is None or p.net in net_set:
            pads_by_net[p.net].append(p)
    vias_by_net: Dict[str, List["Via"]] = defaultdict(list)
    for v in src_vias:
        if net_set is None or v.net in net_set:
            vias_by_net[v.net].append(v)

    bad_count = 0
    inv = 1.0 / max(snap_tol, 1e-6)
    tol_sq = snap_tol * snap_tol
    acute_thresh = 90.0 - angle_tol_deg
    ninety_hi = 90.0 + angle_tol_deg

    for (net, lyr), segs in grouped.items():
        if len(segs) < 2:
            continue
        # Union-find to cluster endpoints within Euclidean `snap_tol`
        n_ep = 2 * len(segs)
        parent = list(range(n_ep))

        def find(a: int) -> int:
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        buckets: Dict[Tuple[int, int], List[Tuple[float, float, int]]] = {}
        ep_coords: List[Tuple[float, float]] = []
        ep_dirs: List[Tuple[float, float]] = []  # unit vector pointing FROM vertex along segment
        for k, t in enumerate(segs):
            dx = t.x2 - t.x1
            dy = t.y2 - t.y1
            length = math.hypot(dx, dy)
            ux, uy = dx / length, dy / length
            ep_coords.append((t.x1, t.y1))
            ep_dirs.append((ux, uy))
            ep_coords.append((t.x2, t.y2))
            ep_dirs.append((-ux, -uy))

            for ep_idx, (px, py) in ((2 * k, (t.x1, t.y1)), (2 * k + 1, (t.x2, t.y2))):
                cx = math.floor(px * inv)
                cy = math.floor(py * inv)
                for ox_c in (-1, 0, 1):
                    for oy_c in (-1, 0, 1):
                        nbrs = buckets.get((cx + ox_c, cy + oy_c))
                        if not nbrs:
                            continue
                        for ox, oy, oid in nbrs:
                            ddx = px - ox
                            ddy = py - oy
                            if ddx * ddx + ddy * ddy <= tol_sq:
                                ra, rb = find(ep_idx), find(oid)
                                if ra != rb:
                                    parent[ra] = rb
                b = buckets.get((cx, cy))
                if b is None:
                    buckets[(cx, cy)] = [(px, py, ep_idx)]
                else:
                    b.append((px, py, ep_idx))

        clusters: Dict[int, List[int]] = defaultdict(list)
        for ep_idx in range(n_ep):
            clusters[find(ep_idx)].append(ep_idx)

        p_list = pads_by_net.get(net, ())
        v_list = vias_by_net.get(net, ())

        for ep_list in clusters.values():
            m = len(ep_list)
            if m < 2:
                continue
            # Vertex representative position
            vx = sum(ep_coords[i][0] for i in ep_list) / m
            vy = sum(ep_coords[i][1] for i in ep_list) / m
            anchored: Optional[bool] = None

            for a in range(m):
                ia = ep_list[a]
                seg_a = ia >> 1
                uax, uay = ep_dirs[ia]
                for b in range(a + 1, m):
                    ib = ep_list[b]
                    if (ib >> 1) == seg_a:
                        continue
                    ubx, uby = ep_dirs[ib]
                    dot = uax * ubx + uay * uby
                    if dot > 1.0:
                        dot = 1.0
                    elif dot < -1.0:
                        dot = -1.0
                    ang = math.degrees(math.acos(dot))
                    if ang < acute_thresh:
                        bad_count += 1
                    elif ang <= ninety_hi:
                        if anchored is None:
                            anchored = False
                            for p in p_list:
                                if p.covers_layer(lyr) and p.distance_to_point(vx, vy) <= anchor_tol:
                                    anchored = True
                                    break
                            if not anchored:
                                for v in v_list:
                                    if layers_overlap([lyr], v.layers) and pt_dist(vx, vy, v.x, v.y) <= v.radius + anchor_tol:
                                        anchored = True
                                        break
                        if not anchored:
                            bad_count += 1
                    else:
                        rem = ang % 45.0
                        if angle_tol_deg < rem < (45.0 - angle_tol_deg):
                            bad_count += 1

    return bad_count


def parse_kicad_pro_clearances(pro_path: str) -> Tuple[float, Dict[str, float]]:
    """Parse KiCad `.kicad_pro` net_settings into (default_clearance, {net: clearance})."""
    with open(pro_path, "r", encoding="utf-8") as fh:
        data = json.load(fh)
    net_settings = data.get("net_settings", {}) or {}
    classes_raw = net_settings.get("classes", []) or []
    class_clr: Dict[str, float] = {}
    default_clr = MIN_CLEARANCE_FLOOR
    for cls_entry in classes_raw:
        if not isinstance(cls_entry, dict):
            continue
        name = str(cls_entry.get("name", ""))
        clr_val = cls_entry.get("clearance")
        if clr_val is None:
            continue
        clr = float(clr_val)
        if name:
            class_clr[name] = clr
        if name.lower() == "default":
            default_clr = max(default_clr, clr)

    net_clr: Dict[str, float] = {}
    assignments = net_settings.get("netclass_assignments", {}) or {}
    if isinstance(assignments, dict):
        for net_name, assigned in assignments.items():
            if isinstance(assigned, str):
                cls_names = [assigned]
            elif isinstance(assigned, list):
                cls_names = [str(c) for c in assigned]
            else:
                cls_names = []
            max_c = default_clr
            for cname in cls_names:
                if cname in class_clr:
                    max_c = max(max_c, class_clr[cname])
            if max_c > 0.0:
                net_clr[str(net_name)] = max(net_clr.get(str(net_name), 0.0), max_c)

    return default_clr, net_clr


def parse_kicad_pro_patterns(pro_path: str) -> List[Tuple[str, float]]:
    """Parse KiCad `.kicad_pro` netclass_patterns into [(glob_pattern, clearance)]."""
    with open(pro_path, "r", encoding="utf-8") as fh:
        data = json.load(fh)
    net_settings = data.get("net_settings", {}) or {}
    classes_raw = net_settings.get("classes", []) or []
    class_clr: Dict[str, float] = {}
    for cls_entry in classes_raw:
        if isinstance(cls_entry, dict) and cls_entry.get("clearance") is not None:
            class_clr[str(cls_entry.get("name", ""))] = float(cls_entry["clearance"])
    out: List[Tuple[str, float]] = []
    for entry in net_settings.get("netclass_patterns", []) or []:
        if not isinstance(entry, dict):
            continue
        pat = str(entry.get("pattern", "")).strip()
        raw_cls = entry.get("netclass", "")
        if isinstance(raw_cls, list):
            cls_names = [str(c).strip() for c in raw_cls]
        else:
            cls_names = [str(raw_cls).strip()]
        if not pat:
            continue
        for cname in cls_names:
            if cname in class_clr:
                out.append((pat, class_clr[cname]))
    return out


def discover_kicad_pro(search_path: str) -> Optional[str]:
    """Auto-discover a `.kicad_pro` file next to `search_path`."""
    if not search_path:
        return None
    directory = os.path.dirname(os.path.abspath(search_path))
    if not os.path.isdir(directory):
        return None
    stem = os.path.splitext(os.path.basename(search_path))[0]
    exact = os.path.join(directory, f"{stem}.kicad_pro")
    if os.path.isfile(exact):
        return exact
    pro_files = sorted(
        f for f in os.listdir(directory) if f.lower().endswith(".kicad_pro")
    )
    if len(pro_files) == 1:
        return os.path.join(directory, pro_files[0])
    return None


# ---------------------------------------------------------------------------
# 2D Exact Geometry Primitives
# ---------------------------------------------------------------------------

def snap_coord(value: float, precision: int = 4) -> float:
    return round(float(value), precision)


def node_key(x: float, y: float, tol: float = NODE_SNAP_TOL) -> Tuple[int, int]:
    """Quantize a 2D coordinate for topological vertex snapping."""
    inv = 1.0 / tol
    return (int(round(x * inv)), int(round(y * inv)))


def pt_dist(x1: float, y1: float, x2: float, y2: float) -> float:
    return math.hypot(x2 - x1, y2 - y1)


def point_to_seg_dist(
    px: float, py: float, x1: float, y1: float, x2: float, y2: float
) -> float:
    dx = x2 - x1
    dy = y2 - y1
    len_sq = dx * dx + dy * dy
    if len_sq <= EPS * EPS:
        return math.hypot(px - x1, py - y1)
    t = ((px - x1) * dx + (py - y1) * dy) / len_sq
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    proj_x = x1 + t * dx
    proj_y = y1 + t * dy
    return math.hypot(px - proj_x, py - proj_y)


def _orient(
    ax: float, ay: float, bx: float, by: float, cx: float, cy: float
) -> float:
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def _on_segment(
    ax: float, ay: float, bx: float, by: float, px: float, py: float
) -> bool:
    return (
        min(ax, bx) - EPS <= px <= max(ax, bx) + EPS
        and min(ay, by) - EPS <= py <= max(ay, by) + EPS
    )


def segments_intersect(
    ax1: float,
    ay1: float,
    ax2: float,
    ay2: float,
    bx1: float,
    by1: float,
    bx2: float,
    by2: float,
) -> bool:
    o1 = _orient(ax1, ay1, ax2, ay2, bx1, by1)
    o2 = _orient(ax1, ay1, ax2, ay2, bx2, by2)
    o3 = _orient(bx1, by1, bx2, by2, ax1, ay1)
    o4 = _orient(bx1, by1, bx2, by2, ax2, ay2)

    if ((o1 > EPS and o2 < -EPS) or (o1 < -EPS and o2 > EPS)) and (
        (o3 > EPS and o4 < -EPS) or (o3 < -EPS and o4 > EPS)
    ):
        return True

    if abs(o1) <= EPS and _on_segment(ax1, ay1, ax2, ay2, bx1, by1):
        return True
    if abs(o2) <= EPS and _on_segment(ax1, ay1, ax2, ay2, bx2, by2):
        return True
    if abs(o3) <= EPS and _on_segment(bx1, by1, bx2, by2, ax1, ay1):
        return True
    if abs(o4) <= EPS and _on_segment(bx1, by1, bx2, by2, ax2, ay2):
        return True
    return False


def seg_to_seg_dist(
    ax1: float,
    ay1: float,
    ax2: float,
    ay2: float,
    bx1: float,
    by1: float,
    bx2: float,
    by2: float,
) -> float:
    if segments_intersect(ax1, ay1, ax2, ay2, bx1, by1, bx2, by2):
        return 0.0
    d1 = point_to_seg_dist(ax1, ay1, bx1, by1, bx2, by2)
    d2 = point_to_seg_dist(ax2, ay2, bx1, by1, bx2, by2)
    d3 = point_to_seg_dist(bx1, by1, ax1, ay1, ax2, ay2)
    d4 = point_to_seg_dist(bx2, by2, ax1, ay1, ax2, ay2)
    return min(d1, d2, d3, d4)


def point_to_rect_dist(
    px: float, py: float, cx: float, cy: float, half_w: float, half_h: float
) -> float:
    dx = max(abs(px - cx) - half_w, 0.0)
    dy = max(abs(py - cy) - half_h, 0.0)
    return math.hypot(dx, dy)


def seg_to_rect_dist(
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    cx: float,
    cy: float,
    half_w: float,
    half_h: float,
) -> float:
    min_x = cx - half_w
    max_x = cx + half_w
    min_y = cy - half_h
    max_y = cy + half_h

    # Endpoint inside rect
    if (min_x <= x1 <= max_x and min_y <= y1 <= max_y) or (
        min_x <= x2 <= max_x and min_y <= y2 <= max_y
    ):
        return 0.0

    # Segment intersects any rect edge
    edges = (
        (min_x, min_y, max_x, min_y),
        (max_x, min_y, max_x, max_y),
        (max_x, max_y, min_x, max_y),
        (min_x, max_y, min_x, min_y),
    )
    for ex1, ey1, ex2, ey2 in edges:
        if segments_intersect(x1, y1, x2, y2, ex1, ey1, ex2, ey2):
            return 0.0

    # Min distance from segment to the 4 rect edges
    d = min(
        seg_to_seg_dist(x1, y1, x2, y2, ex1, ey1, ex2, ey2)
        for ex1, ey1, ex2, ey2 in edges
    )
    return d


def _point_to_obb_dist(
    px: float,
    py: float,
    cx: float,
    cy: float,
    half_w: float,
    half_h: float,
    rotation_deg: float = 0.0,
) -> float:
    """Exact Euclidean distance from point (px, py) to an oriented rectangle (0 inside)."""
    dx = px - cx
    dy = py - cy
    if abs(rotation_deg) > EPS:
        rad = math.radians(-rotation_deg)
        c = math.cos(rad)
        s = math.sin(rad)
        lx = dx * c - dy * s
        ly = dx * s + dy * c
    else:
        lx, ly = dx, dy
    rx = max(abs(lx) - half_w, 0.0)
    ry = max(abs(ly) - half_h, 0.0)
    return math.hypot(rx, ry)


def _seg_to_obb_dist(
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    cx: float,
    cy: float,
    half_w: float,
    half_h: float,
    rotation_deg: float = 0.0,
) -> float:
    """Exact Euclidean distance from segment (x1,y1)-(x2,y2) to an oriented rectangle."""
    if abs(rotation_deg) > EPS:
        rad = math.radians(-rotation_deg)
        c = math.cos(rad)
        s = math.sin(rad)
        dx1, dy1 = x1 - cx, y1 - cy
        dx2, dy2 = x2 - cx, y2 - cy
        lx1 = dx1 * c - dy1 * s
        ly1 = dx1 * s + dy1 * c
        lx2 = dx2 * c - dy2 * s
        ly2 = dx2 * s + dy2 * c
        return seg_to_rect_dist(lx1, ly1, lx2, ly2, 0.0, 0.0, half_w, half_h)
    return seg_to_rect_dist(x1, y1, x2, y2, cx, cy, half_w, half_h)


def collinear_overlap_length(
    a: "Track", b: "Track", angle_tol_deg: float = 2.0, perp_tol: float = 0.015
) -> float:
    """Return overlap length if tracks a and b are collinear/nearly-collinear and overlapping."""
    adx, ady = a.x2 - a.x1, a.y2 - a.y1
    bdx, bdy = b.x2 - b.x1, b.y2 - b.y1
    alen = math.hypot(adx, ady)
    blen = math.hypot(bdx, bdy)
    if alen <= EPS or blen <= EPS:
        return 0.0

    ux, uy = adx / alen, ady / alen
    cos_a = abs((ux * bdx + uy * bdy) / blen)
    cos_thresh = math.cos(math.radians(angle_tol_deg))
    if cos_a < cos_thresh:
        return 0.0

    # Perpendicular distance of b's endpoints from line of a
    perp1 = abs((b.x1 - a.x1) * (-uy) + (b.y1 - a.y1) * ux)
    perp2 = abs((b.x2 - a.x1) * (-uy) + (b.y2 - a.y1) * ux)
    max_perp = max(perp_tol, 0.25 * min(a.width, b.width))
    if max(perp1, perp2) > max_perp:
        return 0.0

    # Project onto a's axis
    p1 = (b.x1 - a.x1) * ux + (b.y1 - a.y1) * uy
    p2 = (b.x2 - a.x1) * ux + (b.y2 - a.y1) * uy
    b_min, b_max = (p1, p2) if p1 <= p2 else (p2, p1)
    ov_start = max(0.0, b_min)
    ov_end = min(alen, b_max)
    return max(0.0, ov_end - ov_start)


def layers_overlap(layers_a: Sequence[str], layers_b: Sequence[str]) -> bool:
    if (
        "*.Cu" in layers_a
        or "*.Cu" in layers_b
        or "All" in layers_a
        or "All" in layers_b
        or "" in layers_a
        or "" in layers_b
    ):
        return True
    return any(la in layers_b for la in layers_a)


# ---------------------------------------------------------------------------
# Data Models
# ---------------------------------------------------------------------------

@dataclass
class Track:
    x1: float
    y1: float
    x2: float
    y2: float
    width: float
    layer: str
    net: str

    def length(self) -> float:
        return math.hypot(self.x2 - self.x1, self.y2 - self.y1)

    def bbox(self, pad: float = 0.0) -> Tuple[float, float, float, float]:
        r = self.width * 0.5 + pad
        return (
            min(self.x1, self.x2) - r,
            min(self.y1, self.y2) - r,
            max(self.x1, self.x2) + r,
            max(self.y1, self.y2) + r,
        )

    def matches(self, other: "Track", tol: float = COORD_MATCH_TOL) -> bool:
        if self.net != other.net or self.layer != other.layer:
            return False
        fwd = (
            abs(self.x1 - other.x1) <= tol
            and abs(self.y1 - other.y1) <= tol
            and abs(self.x2 - other.x2) <= tol
            and abs(self.y2 - other.y2) <= tol
        )
        rev = (
            abs(self.x1 - other.x2) <= tol
            and abs(self.y1 - other.y2) <= tol
            and abs(self.x2 - other.x1) <= tol
            and abs(self.y2 - other.y1) <= tol
        )
        return fwd or rev

    def to_dict(self) -> Dict[str, Any]:
        return {
            "x1": snap_coord(self.x1),
            "y1": snap_coord(self.y1),
            "x2": snap_coord(self.x2),
            "y2": snap_coord(self.y2),
            "width": snap_coord(self.width),
            "layer": self.layer,
            "net": self.net,
        }

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "Track":
        return cls(
            x1=float(d["x1"]),
            y1=float(d["y1"]),
            x2=float(d["x2"]),
            y2=float(d["y2"]),
            width=float(d["width"]),
            layer=str(d["layer"]),
            net=str(d["net"]),
        )


@dataclass
class Via:
    x: float
    y: float
    diameter: float
    drill: float
    net: str
    layers: List[str] = field(default_factory=lambda: ["F.Cu", "B.Cu"])

    @property
    def radius(self) -> float:
        return self.diameter * 0.5

    def layer_span(self) -> Tuple[str, ...]:
        return tuple(sorted(self.layers))

    def bbox(self, pad: float = 0.0) -> Tuple[float, float, float, float]:
        r = self.radius + pad
        return (self.x - r, self.y - r, self.x + r, self.y + r)

    def matches(self, other: "Via", tol: float = COORD_MATCH_TOL) -> bool:
        return (
            self.net == other.net
            and abs(self.x - other.x) <= tol
            and abs(self.y - other.y) <= tol
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "x": snap_coord(self.x),
            "y": snap_coord(self.y),
            "diameter": snap_coord(self.diameter),
            "drill": snap_coord(self.drill),
            "net": self.net,
            "layers": list(self.layers),
        }

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "Via":
        return cls(
            x=float(d["x"]),
            y=float(d["y"]),
            diameter=float(d["diameter"]),
            drill=float(d["drill"]),
            net=str(d["net"]),
            layers=list(d.get("layers", ["F.Cu", "B.Cu"])),
        )


@dataclass
class Pad:
    ref: str
    pin: str
    x: float
    y: float
    width: float
    height: float
    drill: float
    net: str
    layer: str
    rotation: float = 0.0

    def is_through_hole(self) -> bool:
        return self.layer in ("All", "*.Cu", "") or self.drill > EPS

    def is_smd(self) -> bool:
        return not self.is_through_hole()

    def radius(self) -> float:
        return max(self.width, self.height) * 0.5

    def covers_layer(self, layer: str) -> bool:
        return self.is_through_hole() or self.layer == layer

    def layers_list(self) -> List[str]:
        if self.is_through_hole():
            return ["*.Cu"]
        return [self.layer]

    def bbox(self, pad: float = 0.0) -> Tuple[float, float, float, float]:
        if abs(self.rotation) <= EPS:
            hw = self.width * 0.5 + pad
            hh = self.height * 0.5 + pad
        else:
            rad = math.radians(self.rotation)
            ca = abs(math.cos(rad))
            sa = abs(math.sin(rad))
            hw = (self.width * ca + self.height * sa) * 0.5 + pad
            hh = (self.width * sa + self.height * ca) * 0.5 + pad
        return (self.x - hw, self.y - hh, self.x + hw, self.y + hh)

    def distance_to_point(self, px: float, py: float) -> float:
        if abs(self.width - self.height) <= EPS and self.drill > EPS:
            return max(0.0, pt_dist(px, py, self.x, self.y) - self.width * 0.5)
        return _point_to_obb_dist(
            px, py, self.x, self.y, self.width * 0.5, self.height * 0.5, self.rotation
        )

    def distance_to_segment(
        self, x1: float, y1: float, x2: float, y2: float
    ) -> float:
        if abs(self.width - self.height) <= EPS and self.drill > EPS:
            return max(
                0.0,
                point_to_seg_dist(self.x, self.y, x1, y1, x2, y2) - self.width * 0.5,
            )
        return _seg_to_obb_dist(
            x1, y1, x2, y2, self.x, self.y, self.width * 0.5, self.height * 0.5, self.rotation
        )

    def to_dict(self) -> Dict[str, Any]:
        d: Dict[str, Any] = {
            "ref": self.ref,
            "pin": self.pin,
            "x": snap_coord(self.x),
            "y": snap_coord(self.y),
            "width": snap_coord(self.width),
            "height": snap_coord(self.height),
            "drill": snap_coord(self.drill),
            "net": self.net,
            "layer": self.layer,
        }
        if abs(self.rotation) > EPS:
            d["rotation"] = snap_coord(self.rotation)
        return d

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "Pad":
        raw_w = d.get("width", d.get("w", d.get("sx")))
        raw_h = d.get("height", d.get("h", d.get("sy")))
        if raw_w is None or raw_h is None:
            raise KeyError("Pad dict must specify width/w/sx and height/h/sy")
        raw_rot = d.get("rotation", d.get("rot", d.get("angle", 0.0)))
        return cls(
            ref=str(d.get("ref", "")),
            pin=str(d.get("pin", "")),
            x=float(d["x"]),
            y=float(d["y"]),
            width=float(raw_w),
            height=float(raw_h),
            drill=float(d.get("drill", 0.0)),
            net=str(d.get("net", "")),
            layer=str(d.get("layer", "F.Cu")),
            rotation=float(raw_rot),
        )


# ---------------------------------------------------------------------------
# DeltaPatch
# ---------------------------------------------------------------------------

@dataclass
class DeltaPatch:
    remove_tracks: List[Dict[str, Any]] = field(default_factory=list)
    add_tracks: List[Dict[str, Any]] = field(default_factory=list)
    move_vias: List[Dict[str, Any]] = field(default_factory=list)
    remove_vias: List[Dict[str, Any]] = field(default_factory=list)
    add_vias: List[Dict[str, Any]] = field(default_factory=list)
    modify_widths: List[Dict[str, Any]] = field(default_factory=list)
    metadata: Dict[str, Any] = field(default_factory=dict)

    def is_empty(self) -> bool:
        return not (
            self.remove_tracks
            or self.add_tracks
            or self.move_vias
            or self.remove_vias
            or self.add_vias
            or self.modify_widths
        )

    def merge(self, other: "DeltaPatch") -> "DeltaPatch":
        return DeltaPatch(
            remove_tracks=self.remove_tracks + other.remove_tracks,
            add_tracks=self.add_tracks + other.add_tracks,
            move_vias=self.move_vias + other.move_vias,
            remove_vias=self.remove_vias + other.remove_vias,
            add_vias=self.add_vias + other.add_vias,
            modify_widths=self.modify_widths + other.modify_widths,
            metadata={
                "merged_from": [
                    self.metadata.get("pass", ""),
                    other.metadata.get("pass", ""),
                ]
            },
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "remove_tracks": self.remove_tracks,
            "add_tracks": self.add_tracks,
            "move_vias": self.move_vias,
            "remove_vias": self.remove_vias,
            "add_vias": self.add_vias,
            "modify_widths": self.modify_widths,
            "metadata": self.metadata,
        }

    def to_json(self, indent: int = 2) -> str:
        return json.dumps(self.to_dict(), indent=indent)

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "DeltaPatch":
        return cls(
            remove_tracks=list(d.get("remove_tracks", [])),
            add_tracks=list(d.get("add_tracks", [])),
            move_vias=list(d.get("move_vias", [])),
            remove_vias=list(d.get("remove_vias", [])),
            add_vias=list(d.get("add_vias", [])),
            modify_widths=list(d.get("modify_widths", [])),
            metadata=dict(d.get("metadata", {})),
        )


# ---------------------------------------------------------------------------
# BoardModel
# ---------------------------------------------------------------------------

class BoardModel:
    """In-memory PCB model loaded from audit_board.json."""

    def __init__(
        self,
        tracks: Optional[List[Track]] = None,
        vias: Optional[List[Via]] = None,
        pads: Optional[List[Pad]] = None,
        diff_pairs: Optional[List[Dict[str, Any]]] = None,
        board_outline: Any = None,
        netclass_clearances: Optional[Dict[str, float]] = None,
        netclass_patterns: Optional[List[Tuple[str, float]]] = None,
        default_clearance: float = MIN_CLEARANCE_FLOOR,
    ) -> None:
        self.tracks: List[Track] = list(tracks or [])
        self.vias: List[Via] = list(vias or [])
        self.pads: List[Pad] = list(pads or [])
        self.diff_pair_list: List[Dict[str, Any]] = list(diff_pairs or [])
        self.diff_pairs: Dict[str, Dict[str, Any]] = {}
        for pair in self.diff_pair_list:
            p_net = pair.get("p", "")
            n_net = pair.get("n", "")
            if p_net:
                info = dict(pair)
                info["role"] = "p"
                self.diff_pairs[p_net] = info
            if n_net:
                info = dict(pair)
                info["role"] = "n"
                self.diff_pairs[n_net] = info
        self.board_outline = board_outline
        self.default_clearance: float = max(float(default_clearance), MIN_CLEARANCE_FLOOR)
        self.netclass_clearances: Dict[str, float] = dict(netclass_clearances or {})
        self.netclass_patterns: List[Tuple[str, float]] = list(netclass_patterns or [])
        self._net_clearance_cache: Dict[str, float] = {}
        self.bbox: Tuple[float, float, float, float] = self._compute_bbox()

    def copper_layers(self) -> List[str]:
        layers = {"F.Cu", "In1.Cu", "In2.Cu", "B.Cu"}
        for t in self.tracks:
            if t.layer and t.layer not in ("All", "*.Cu"):
                layers.add(t.layer)
        return sorted(layers)

    def load_kicad_pro(self, pro_path: str) -> None:
        """Load netclass clearance rules from a KiCad `.kicad_pro` file."""
        default_clr, net_clr = parse_kicad_pro_clearances(pro_path)
        patterns = parse_kicad_pro_patterns(pro_path)
        self.default_clearance = max(self.default_clearance, default_clr, MIN_CLEARANCE_FLOOR)
        for net_name, clr in net_clr.items():
            self.netclass_clearances[net_name] = max(
                self.netclass_clearances.get(net_name, 0.0), clr
            )
        self.netclass_patterns.extend(patterns)
        self._net_clearance_cache.clear()

    def get_net_clearance(self, net: str, default: float = MIN_CLEARANCE_FLOOR) -> float:
        """Return effective netclass clearance (without safety margin) for `net`."""
        base = max(default, self.default_clearance, MIN_CLEARANCE_FLOOR)
        cached = self._net_clearance_cache.get(net)
        if cached is not None:
            return cached if cached >= base else base
        clr = self.netclass_clearances.get(net, 0.0)
        for pat, pclr in self.netclass_patterns:
            if fnmatch.fnmatchcase(net, pat) and pclr > clr:
                clr = pclr
        if is_power_net(net) and clr < MIN_CLEARANCE_FLOOR:
            clr = MIN_CLEARANCE_FLOOR
        self._net_clearance_cache[net] = clr
        return clr if clr >= base else base

    def required_clearance(
        self,
        net_a: str,
        net_b: str,
        base_min_clr: float = DEFAULT_MIN_CLEARANCE,
        safety_margin: float = CLEARANCE_SAFETY_MARGIN,
    ) -> float:
        """Return pairwise required clearance: max(class_a, class_b) + safety_margin."""
        base = max(float(base_min_clr), self.default_clearance, MIN_CLEARANCE_FLOOR)
        ca = self.get_net_clearance(net_a, default=base)
        cb = self.get_net_clearance(net_b, default=base)
        return max(ca, cb) + safety_margin

    def _compute_bbox(self, margin: float = 1.0) -> Tuple[float, float, float, float]:
        if isinstance(self.board_outline, dict):
            if all(k in self.board_outline for k in ("min_x", "min_y", "max_x", "max_y")):
                return (
                    float(self.board_outline["min_x"]),
                    float(self.board_outline["min_y"]),
                    float(self.board_outline["max_x"]),
                    float(self.board_outline["max_y"]),
                )
            if all(k in self.board_outline for k in ("x1", "y1", "x2", "y2")):
                return (
                    min(float(self.board_outline["x1"]), float(self.board_outline["x2"])),
                    min(float(self.board_outline["y1"]), float(self.board_outline["y2"])),
                    max(float(self.board_outline["x1"]), float(self.board_outline["x2"])),
                    max(float(self.board_outline["y1"]), float(self.board_outline["y2"])),
                )
        elif isinstance(self.board_outline, list) and self.board_outline:
            xs = [float(p[0] if isinstance(p, (list, tuple)) else p["x"]) for p in self.board_outline]
            ys = [float(p[1] if isinstance(p, (list, tuple)) else p["y"]) for p in self.board_outline]
            return (min(xs), min(ys), max(xs), max(ys))

        xs: List[float] = []
        ys: List[float] = []
        for t in self.tracks:
            xs.extend((t.x1, t.x2))
            ys.extend((t.y1, t.y2))
        for v in self.vias:
            xs.extend((v.x - v.radius, v.x + v.radius))
            ys.extend((v.y - v.radius, v.y + v.radius))
        for p in self.pads:
            xs.extend((p.x - p.width * 0.5, p.x + p.width * 0.5))
            ys.extend((p.y - p.height * 0.5, p.y + p.height * 0.5))
        if not xs:
            return (0.0, 0.0, 10.0, 10.0)
        return (min(xs) - margin, min(ys) - margin, max(xs) + margin, max(ys) + margin)

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "BoardModel":
        tracks = [Track.from_dict(t) for t in data.get("tracks", [])]
        vias = [Via.from_dict(v) for v in data.get("vias", [])]
        pads = [Pad.from_dict(p) for p in data.get("pads", [])]
        diff_pairs = data.get("diffPairs", data.get("diff_pairs", []))
        outline = data.get("board_outline")
        return cls(tracks=tracks, vias=vias, pads=pads, diff_pairs=diff_pairs, board_outline=outline)

    @classmethod
    def from_json(cls, path: str) -> "BoardModel":
        with open(path, "r", encoding="utf-8") as fh:
            return cls.from_dict(json.load(fh))

    def to_dict(self) -> Dict[str, Any]:
        return {
            "tracks": [t.to_dict() for t in self.tracks],
            "vias": [v.to_dict() for v in self.vias],
            "pads": [p.to_dict() for p in self.pads],
            "diffPairs": copy.deepcopy(self.diff_pair_list),
            "board_outline": copy.deepcopy(self.board_outline),
        }

    def copy(self) -> "BoardModel":
        return BoardModel.from_dict(self.to_dict())

    def net_lengths(self) -> Dict[str, float]:
        lengths: Dict[str, float] = defaultdict(float)
        for t in self.tracks:
            lengths[t.net] += t.length()
        return dict(lengths)

    def diff_pair_skews(self) -> Dict[str, Dict[str, Any]]:
        lengths = self.net_lengths()
        result: Dict[str, Dict[str, Any]] = {}
        for pair in self.diff_pair_list:
            name = str(pair.get("name", f"{pair.get('p')}_{pair.get('n')}"))
            p_net = str(pair.get("p", ""))
            n_net = str(pair.get("n", ""))
            proto = str(pair.get("protocol", "")).upper()
            len_p = lengths.get(p_net, 0.0)
            len_n = lengths.get(n_net, 0.0)
            skew = abs(len_p - len_n)
            limit = PROTOCOL_SKEW_LIMITS.get(proto)
            result[name] = {
                "name": name,
                "p": p_net,
                "n": n_net,
                "protocol": proto,
                "len_p": len_p,
                "len_n": len_n,
                "skew": skew,
                "limit": limit,
            }
        return result


# ---------------------------------------------------------------------------
# SpatialGrid (2D grid hash, cell_size = 1.0 mm)
# ---------------------------------------------------------------------------

class SpatialGrid:
    """Fast 2D uniform grid hash for incremental clearance queries."""

    def __init__(self, cell_size: float = 1.0) -> None:
        self.cell_size = float(cell_size)
        self._inv_cell = 1.0 / self.cell_size
        self._tracks: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        self._vias: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        self._pads: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        self._track_cells: Dict[int, List[Tuple[int, int]]] = {}
        self._via_cells: Dict[int, List[Tuple[int, int]]] = {}
        self._pad_cells: Dict[int, List[Tuple[int, int]]] = {}

    def clear(self) -> None:
        self._tracks.clear()
        self._vias.clear()
        self._pads.clear()
        self._track_cells.clear()
        self._via_cells.clear()
        self._pad_cells.clear()

    def _cell_range(
        self, min_x: float, min_y: float, max_x: float, max_y: float
    ) -> Tuple[int, int, int, int]:
        inv = self._inv_cell
        return (
            math.floor(min_x * inv),
            math.floor(min_y * inv),
            math.floor(max_x * inv),
            math.floor(max_y * inv),
        )

    def add_track(self, idx: int, track: Track) -> None:
        if idx in self._track_cells:
            self.remove_track(idx)
        x0, y0, x1, y1 = self._cell_range(*track.bbox())
        cells: List[Tuple[int, int]] = []
        tracks_map = self._tracks
        for cx in range(x0, x1 + 1):
            for cy in range(y0, y1 + 1):
                cell = (cx, cy)
                tracks_map[cell].append(idx)
                cells.append(cell)
        self._track_cells[idx] = cells

    def remove_track(self, idx: int) -> None:
        cells = self._track_cells.pop(idx, None)
        if not cells:
            return
        tracks_map = self._tracks
        for cell in cells:
            bucket = tracks_map.get(cell)
            if bucket is not None:
                try:
                    bucket.remove(idx)
                except ValueError:
                    pass
                if not bucket:
                    del tracks_map[cell]

    def update_track(self, idx: int, track: Track) -> None:
        self.remove_track(idx)
        self.add_track(idx, track)

    def add_via(self, idx: int, via: Via) -> None:
        if idx in self._via_cells:
            self.remove_via(idx)
        x0, y0, x1, y1 = self._cell_range(*via.bbox())
        cells: List[Tuple[int, int]] = []
        vias_map = self._vias
        for cx in range(x0, x1 + 1):
            for cy in range(y0, y1 + 1):
                cell = (cx, cy)
                vias_map[cell].append(idx)
                cells.append(cell)
        self._via_cells[idx] = cells

    def remove_via(self, idx: int) -> None:
        cells = self._via_cells.pop(idx, None)
        if not cells:
            return
        vias_map = self._vias
        for cell in cells:
            bucket = vias_map.get(cell)
            if bucket is not None:
                try:
                    bucket.remove(idx)
                except ValueError:
                    pass
                if not bucket:
                    del vias_map[cell]

    def update_via(self, idx: int, via: Via) -> None:
        self.remove_via(idx)
        self.add_via(idx, via)

    def add_pad(self, idx: int, pad: Pad) -> None:
        if idx in self._pad_cells:
            self.remove_pad(idx)
        x0, y0, x1, y1 = self._cell_range(*pad.bbox())
        cells: List[Tuple[int, int]] = []
        pads_map = self._pads
        for cx in range(x0, x1 + 1):
            for cy in range(y0, y1 + 1):
                cell = (cx, cy)
                pads_map[cell].append(idx)
                cells.append(cell)
        self._pad_cells[idx] = cells

    def remove_pad(self, idx: int) -> None:
        cells = self._pad_cells.pop(idx, None)
        if not cells:
            return
        pads_map = self._pads
        for cell in cells:
            bucket = pads_map.get(cell)
            if bucket is not None:
                try:
                    bucket.remove(idx)
                except ValueError:
                    pass
                if not bucket:
                    del pads_map[cell]

    def build(self, board: BoardModel) -> "SpatialGrid":
        self.clear()
        for i, t in enumerate(board.tracks):
            self.add_track(i, t)
        for i, v in enumerate(board.vias):
            self.add_via(i, v)
        for i, p in enumerate(board.pads):
            self.add_pad(i, p)
        return self

    def query_bbox(
        self, min_x: float, min_y: float, max_x: float, max_y: float
    ) -> Tuple[Set[int], Set[int], Set[int]]:
        x0, y0, x1, y1 = self._cell_range(min_x, min_y, max_x, max_y)
        t_idxs: Set[int] = set()
        v_idxs: Set[int] = set()
        p_idxs: Set[int] = set()
        tracks_map = self._tracks
        vias_map = self._vias
        pads_map = self._pads
        for cx in range(x0, x1 + 1):
            for cy in range(y0, y1 + 1):
                cell = (cx, cy)
                bt = tracks_map.get(cell)
                if bt is not None:
                    t_idxs.update(bt)
                bv = vias_map.get(cell)
                if bv is not None:
                    v_idxs.update(bv)
                bp = pads_map.get(cell)
                if bp is not None:
                    p_idxs.update(bp)
        return t_idxs, v_idxs, p_idxs

    def min_clearance_for_track(
        self,
        track: Track,
        board: BoardModel,
        search_margin: float = 1.0,
        ignore_track_idxs: Optional[Set[int]] = None,
        ignore_via_idxs: Optional[Set[int]] = None,
        tracks_store: Optional[Dict[int, Track]] = None,
        vias_store: Optional[Dict[int, Via]] = None,
    ) -> Tuple[float, Optional[str]]:
        t_idxs, v_idxs, p_idxs = self.query_bbox(*track.bbox(pad=search_margin))
        best = float("inf")
        blocker: Optional[str] = None
        ignore_t = ignore_track_idxs
        ignore_v = ignore_via_idxs
        hw = track.width * 0.5
        t_net = track.net
        t_layer = track.layer
        tx1, ty1, tx2, ty2 = track.x1, track.y1, track.x2, track.y2
        b_tracks = board.tracks
        b_vias = board.vias
        b_pads = board.pads
        n_tracks = len(b_tracks)
        n_vias = len(b_vias)
        n_pads = len(b_pads)

        t_min_x = (tx1 if tx1 < tx2 else tx2) - hw
        t_max_x = (tx1 if tx1 > tx2 else tx2) + hw
        t_min_y = (ty1 if ty1 < ty2 else ty2) - hw
        t_max_y = (ty1 if ty1 > ty2 else ty2) + hw

        for idx in t_idxs:
            if ignore_t is not None and idx in ignore_t:
                continue
            if tracks_store is not None:
                other = tracks_store.get(idx)
                if other is None:
                    continue
            else:
                if idx >= n_tracks:
                    continue
                other = b_tracks[idx]
            if other.net == t_net or other.layer != t_layer:
                continue
            ohw = other.width * 0.5
            pad_limit = search_margin if best == float("inf") else (best if best < search_margin else search_margin)
            if (
                (other.x1 if other.x1 > other.x2 else other.x2) + ohw + pad_limit < t_min_x
                or (other.x1 if other.x1 < other.x2 else other.x2) - ohw - pad_limit > t_max_x
                or (other.y1 if other.y1 > other.y2 else other.y2) + ohw + pad_limit < t_min_y
                or (other.y1 if other.y1 < other.y2 else other.y2) - ohw - pad_limit > t_max_y
            ):
                continue
            d = seg_to_seg_dist(
                tx1, ty1, tx2, ty2,
                other.x1, other.y1, other.x2, other.y2,
            ) - (hw + ohw)
            if d < best:
                best = d
                blocker = f"track:{other.net}:{other.layer}"

        for idx in v_idxs:
            if ignore_v is not None and idx in ignore_v:
                continue
            if vias_store is not None:
                via = vias_store.get(idx)
                if via is None:
                    continue
            else:
                if idx >= n_vias:
                    continue
                via = b_vias[idx]
            if via.net == t_net or not layers_overlap([t_layer], via.layers):
                continue
            d = point_to_seg_dist(via.x, via.y, tx1, ty1, tx2, ty2) - (hw + via.radius)
            if d < best:
                best = d
                blocker = f"via:{via.net}"

        for idx in p_idxs:
            if idx >= n_pads:
                continue
            pad = b_pads[idx]
            if (pad.net and pad.net == t_net) or not pad.covers_layer(t_layer):
                continue
            d = pad.distance_to_segment(tx1, ty1, tx2, ty2) - hw
            if d < best:
                best = d
                blocker = f"pad:{pad.ref}.{pad.pin}:{pad.net}"
            if pad.drill > EPS:
                d_hole = point_to_seg_dist(pad.x, pad.y, tx1, ty1, tx2, ty2) - hw - pad.drill * 0.5
                if d_hole < best:
                    best = d_hole
                    blocker = f"pad_hole:{pad.ref}.{pad.pin}:{pad.net}"

        return best, blocker

    def min_clearance_for_via(
        self,
        via: Via,
        board: BoardModel,
        search_margin: float = 1.0,
        ignore_track_idxs: Optional[Set[int]] = None,
        ignore_via_idxs: Optional[Set[int]] = None,
        tracks_store: Optional[Dict[int, Track]] = None,
        vias_store: Optional[Dict[int, Via]] = None,
    ) -> Tuple[float, Optional[str]]:
        t_idxs, v_idxs, p_idxs = self.query_bbox(*via.bbox(pad=search_margin))
        best = float("inf")
        blocker: Optional[str] = None
        ignore_t = ignore_track_idxs
        ignore_v = ignore_via_idxs
        v_net = via.net
        v_layers = via.layers
        vx, vy, vr = via.x, via.y, via.radius
        b_tracks = board.tracks
        b_vias = board.vias
        b_pads = board.pads
        n_tracks = len(b_tracks)
        n_vias = len(b_vias)
        n_pads = len(b_pads)

        for idx in t_idxs:
            if ignore_t is not None and idx in ignore_t:
                continue
            if tracks_store is not None:
                t = tracks_store.get(idx)
                if t is None:
                    continue
            else:
                if idx >= n_tracks:
                    continue
                t = b_tracks[idx]
            if t.net == v_net or not layers_overlap([t.layer], v_layers):
                continue
            d = point_to_seg_dist(vx, vy, t.x1, t.y1, t.x2, t.y2) - (vr + t.width * 0.5)
            if d < best:
                best = d
                blocker = f"track:{t.net}:{t.layer}"

        for idx in v_idxs:
            if ignore_v is not None and idx in ignore_v:
                continue
            if vias_store is not None:
                other = vias_store.get(idx)
                if other is None:
                    continue
            else:
                if idx >= n_vias:
                    continue
                other = b_vias[idx]
            if other.net == v_net or not layers_overlap(v_layers, other.layers):
                continue
            d = pt_dist(vx, vy, other.x, other.y) - (vr + other.radius)
            if d < best:
                best = d
                blocker = f"via:{other.net}"

        for idx in p_idxs:
            if idx >= n_pads:
                continue
            pad = b_pads[idx]
            if (pad.net and pad.net == v_net) or not layers_overlap(pad.layers_list(), v_layers):
                continue
            d = pad.distance_to_point(vx, vy) - vr
            if d < best:
                best = d
                blocker = f"pad:{pad.ref}.{pad.pin}:{pad.net}"
            if pad.drill > EPS:
                d_hole = pt_dist(pad.x, pad.y, vx, vy) - vr - pad.drill * 0.5
                if d_hole < best:
                    best = d_hole
                    blocker = f"pad_hole:{pad.ref}.{pad.pin}:{pad.net}"

        return best, blocker

    def check_track_clearance(
        self,
        track: Track,
        board: BoardModel,
        min_clr: float = DEFAULT_MIN_CLEARANCE,
        ignore_track_idxs: Optional[Set[int]] = None,
        ignore_via_idxs: Optional[Set[int]] = None,
        tracks_store: Optional[Dict[int, Track]] = None,
        vias_store: Optional[Dict[int, Via]] = None,
    ) -> Tuple[bool, float, Optional[str]]:
        margin = max(1.0, min_clr + track.width + 0.5)
        t_idxs, v_idxs, p_idxs = self.query_bbox(*track.bbox(pad=margin))
        hw = track.width * 0.5
        t_net = track.net
        t_layer = track.layer
        tx1, ty1, tx2, ty2 = track.x1, track.y1, track.x2, track.y2
        b_tracks = board.tracks
        b_vias = board.vias
        b_pads = board.pads
        n_tracks = len(b_tracks)
        n_vias = len(b_vias)
        n_pads = len(b_pads)
        t_min_x = (tx1 if tx1 < tx2 else tx2) - hw
        t_max_x = (tx1 if tx1 > tx2 else tx2) + hw
        t_min_y = (ty1 if ty1 < ty2 else ty2) - hw
        t_max_y = (ty1 if ty1 > ty2 else ty2) + hw

        best = float("inf")
        blocker: Optional[str] = None
        for idx in t_idxs:
            if ignore_track_idxs is not None and idx in ignore_track_idxs:
                continue
            other = tracks_store.get(idx) if tracks_store is not None else (b_tracks[idx] if idx < n_tracks else None)
            if other is None or other.net == t_net or other.layer != t_layer:
                continue
            ohw = other.width * 0.5
            if (
                (other.x1 if other.x1 > other.x2 else other.x2) + ohw + margin < t_min_x
                or (other.x1 if other.x1 < other.x2 else other.x2) - ohw - margin > t_max_x
                or (other.y1 if other.y1 > other.y2 else other.y2) + ohw + margin < t_min_y
                or (other.y1 if other.y1 < other.y2 else other.y2) - ohw - margin > t_max_y
            ):
                continue
            d = seg_to_seg_dist(tx1, ty1, tx2, ty2, other.x1, other.y1, other.x2, other.y2) - (hw + ohw)
            req = board.required_clearance(t_net, other.net, base_min_clr=min_clr)
            if d + EPS < req:
                return False, d, f"track:{other.net}:{other.layer}"
            if d < best:
                best = d
                blocker = f"track:{other.net}:{other.layer}"

        for idx in v_idxs:
            if ignore_via_idxs is not None and idx in ignore_via_idxs:
                continue
            via = vias_store.get(idx) if vias_store is not None else (b_vias[idx] if idx < n_vias else None)
            if via is None or via.net == t_net or not layers_overlap([t_layer], via.layers):
                continue
            d = point_to_seg_dist(via.x, via.y, tx1, ty1, tx2, ty2) - (hw + via.radius)
            req = board.required_clearance(t_net, via.net, base_min_clr=min_clr)
            if d + EPS < req:
                return False, d, f"via:{via.net}"
            if d < best:
                best = d
                blocker = f"via:{via.net}"

        for idx in p_idxs:
            if idx >= n_pads:
                continue
            pad = b_pads[idx]
            if (pad.net and pad.net == t_net) or not pad.covers_layer(t_layer):
                continue
            d = pad.distance_to_segment(tx1, ty1, tx2, ty2) - hw
            req = max(
                board.required_clearance(t_net, pad.net, base_min_clr=min_clr),
                DEFAULT_MIN_CLEARANCE,
            )
            if d + EPS < req:
                return False, d, f"pad:{pad.ref}.{pad.pin}:{pad.net}"
            if pad.drill > EPS:
                d_hole = point_to_seg_dist(pad.x, pad.y, tx1, ty1, tx2, ty2) - hw - pad.drill * 0.5
                req_hole = max(0.20, req) + 0.02
                if d_hole + EPS < req_hole:
                    return False, d_hole, f"pad_hole:{pad.ref}.{pad.pin}:{pad.net}"
                if d_hole < best:
                    best = d_hole
                    blocker = f"pad_hole:{pad.ref}.{pad.pin}:{pad.net}"
            if d < best:
                best = d
                blocker = f"pad:{pad.ref}.{pad.pin}:{pad.net}"

        return True, best, blocker

    def check_via_clearance(
        self,
        via: Via,
        board: BoardModel,
        min_clr: float = DEFAULT_MIN_CLEARANCE,
        ignore_track_idxs: Optional[Set[int]] = None,
        ignore_via_idxs: Optional[Set[int]] = None,
        tracks_store: Optional[Dict[int, Track]] = None,
        vias_store: Optional[Dict[int, Via]] = None,
    ) -> Tuple[bool, float, Optional[str]]:
        margin = max(1.0, min_clr + via.diameter + 0.5)
        t_idxs, v_idxs, p_idxs = self.query_bbox(*via.bbox(pad=margin))
        v_net = via.net
        v_layers = via.layers
        vx, vy, vr = via.x, via.y, via.radius
        b_tracks = board.tracks
        b_vias = board.vias
        b_pads = board.pads
        n_tracks = len(b_tracks)
        n_vias = len(b_vias)
        n_pads = len(b_pads)

        best = float("inf")
        blocker: Optional[str] = None
        for idx in t_idxs:
            if ignore_track_idxs is not None and idx in ignore_track_idxs:
                continue
            t = tracks_store.get(idx) if tracks_store is not None else (b_tracks[idx] if idx < n_tracks else None)
            if t is None or t.net == v_net or not layers_overlap([t.layer], v_layers):
                continue
            d = point_to_seg_dist(vx, vy, t.x1, t.y1, t.x2, t.y2) - (vr + t.width * 0.5)
            req = board.required_clearance(v_net, t.net, base_min_clr=min_clr)
            if d + EPS < req:
                return False, d, f"track:{t.net}:{t.layer}"
            if d < best:
                best = d
                blocker = f"track:{t.net}:{t.layer}"

        for idx in v_idxs:
            if ignore_via_idxs is not None and idx in ignore_via_idxs:
                continue
            other = vias_store.get(idx) if vias_store is not None else (b_vias[idx] if idx < n_vias else None)
            if other is None or other.net == v_net or not layers_overlap(v_layers, other.layers):
                continue
            d = pt_dist(vx, vy, other.x, other.y) - (vr + other.radius)
            req = board.required_clearance(v_net, other.net, base_min_clr=min_clr)
            if d + EPS < req:
                return False, d, f"via:{other.net}"
            if d < best:
                best = d
                blocker = f"via:{other.net}"

        for idx in p_idxs:
            if idx >= n_pads:
                continue
            pad = b_pads[idx]
            if (pad.net and pad.net == v_net) or not layers_overlap(pad.layers_list(), v_layers):
                continue
            d = pad.distance_to_point(vx, vy) - vr
            pad_margin = PAD_VIA_SAFETY_MARGIN if pad.is_smd() else 0.0
            req = max(
                board.required_clearance(v_net, pad.net, base_min_clr=min_clr) + pad_margin,
                DEFAULT_MIN_CLEARANCE,
            )
            if d + EPS < req:
                return False, d, f"pad:{pad.ref}.{pad.pin}:{pad.net}"
            if pad.drill > EPS:
                d_hole = pt_dist(pad.x, pad.y, vx, vy) - vr - pad.drill * 0.5
                req_hole = max(0.20, req) + 0.02
                if d_hole + EPS < req_hole:
                    return False, d_hole, f"pad_hole:{pad.ref}.{pad.pin}:{pad.net}"
                if d_hole < best:
                    best = d_hole
                    blocker = f"pad_hole:{pad.ref}.{pad.pin}:{pad.net}"
            if d < best:
                best = d
                blocker = f"pad:{pad.ref}.{pad.pin}:{pad.net}"

        return True, best, blocker


# ---------------------------------------------------------------------------
# NetGraph (per-(net, layer) topology, loop, overlap, dangling detection)
# ---------------------------------------------------------------------------

class NetGraph:
    """Connectivity graph per (net, layer) plus 3D pad-connectivity check."""

    @staticmethod
    def build_adjacency(
        board: BoardModel,
        net: Optional[str] = None,
        layer: Optional[str] = None,
        tol: float = NODE_SNAP_TOL,
        nets: Optional[Iterable[str]] = None,
        tracks: Optional[Sequence[Track]] = None,
    ) -> Dict[Tuple[str, str], Dict[Tuple[int, int], List[Tuple[Tuple[int, int], int]]]]:
        """Return adj[(net, layer)][u] = [(v, track_idx), ...]."""
        adj: Dict[Tuple[str, str], Dict[Tuple[int, int], List[Tuple[Tuple[int, int], int]]]] = defaultdict(
            lambda: defaultdict(list)
        )
        net_set = set(nets) if nets is not None else None
        src_tracks = tracks if tracks is not None else board.tracks
        for i, t in enumerate(src_tracks):
            if net is not None and t.net != net:
                continue
            if net_set is not None and t.net not in net_set:
                continue
            if layer is not None and t.layer != layer:
                continue
            if t.length() <= EPS:
                continue
            u = node_key(t.x1, t.y1, tol)
            v = node_key(t.x2, t.y2, tol)
            if u == v:
                continue
            key = (t.net, t.layer)
            adj[key][u].append((v, i))
            adj[key][v].append((u, i))
        return adj

    @staticmethod
    def _build_snapped_adjacency(
        board: BoardModel,
        net: Optional[str] = None,
        layer: Optional[str] = None,
        tol: float = LOOP_SNAP_TOL,
        nets: Optional[Iterable[str]] = None,
        tracks: Optional[Sequence[Track]] = None,
    ) -> Dict[Tuple[str, str], Dict[int, List[Tuple[int, int]]]]:
        """Build adjacency per (net, layer) with exact Euclidean `<= tol` vertex snapping."""
        net_set = set(nets) if nets is not None else None
        src_tracks = tracks if tracks is not None else board.tracks
        grouped: Dict[Tuple[str, str], List[Tuple[int, Track]]] = defaultdict(list)
        for i, t in enumerate(src_tracks):
            if net is not None and t.net != net:
                continue
            if net_set is not None and t.net not in net_set:
                continue
            if layer is not None and t.layer != layer:
                continue
            if t.length() <= EPS:
                continue
            grouped[(t.net, t.layer)].append((i, t))

        adj_map: Dict[Tuple[str, str], Dict[int, List[Tuple[int, int]]]] = {}
        inv = 1.0 / max(tol, 1e-6)
        tol_sq = tol * tol
        for key, items in grouped.items():
            # Assign raw endpoint IDs: 2*k, 2*k+1
            parent = list(range(2 * len(items)))

            def find(a: int) -> int:
                while parent[a] != a:
                    parent[a] = parent[parent[a]]
                    a = parent[a]
                return a

            buckets: Dict[Tuple[int, int], List[Tuple[float, float, int]]] = {}
            for k, (_tid, t) in enumerate(items):
                for ep_idx, (px, py) in ((2 * k, (t.x1, t.y1)), (2 * k + 1, (t.x2, t.y2))):
                    cx = math.floor(px * inv)
                    cy = math.floor(py * inv)
                    for dx in (-1, 0, 1):
                        for dy in (-1, 0, 1):
                            nbrs = buckets.get((cx + dx, cy + dy))
                            if not nbrs:
                                continue
                            for ox, oy, oid in nbrs:
                                ddx = px - ox
                                ddy = py - oy
                                if ddx * ddx + ddy * ddy <= tol_sq:
                                    ra, rb = find(ep_idx), find(oid)
                                    if ra != rb:
                                        parent[ra] = rb
                    b = buckets.get((cx, cy))
                    if b is None:
                        buckets[(cx, cy)] = [(px, py, ep_idx)]
                    else:
                        b.append((px, py, ep_idx))

            adj: Dict[int, List[Tuple[int, int]]] = defaultdict(list)
            for k, (tid, _t) in enumerate(items):
                u = find(2 * k)
                v = find(2 * k + 1)
                if u == v:
                    continue
                adj[u].append((v, tid))
                adj[v].append((u, tid))
            if adj:
                adj_map[key] = adj
        return adj_map

    @classmethod
    def count_loops(
        cls,
        board: BoardModel,
        nets: Optional[Iterable[str]] = None,
        tol: float = LOOP_SNAP_TOL,
        tracks: Optional[Sequence[Track]] = None,
    ) -> int:
        """Count independent fundamental cycles (cyclomatic number) per (net, layer)."""
        net_set = set(nets) if nets is not None else None
        adj_map = cls._build_snapped_adjacency(board, tol=tol, nets=net_set, tracks=tracks)
        total_cycles = 0
        for (n, _layer), adj in adj_map.items():
            if net_set is not None and n not in net_set:
                continue
            visited: Set[int] = set()
            for start in adj:
                if start in visited:
                    continue
                queue = deque([start])
                visited.add(start)
                nodes = 0
                edge_ids: Set[int] = set()
                while queue:
                    u = queue.popleft()
                    nodes += 1
                    for v, tid in adj[u]:
                        edge_ids.add(tid)
                        if v not in visited:
                            visited.add(v)
                            queue.append(v)
                edges = len(edge_ids)
                if edges >= nodes:
                    total_cycles += edges - nodes + 1
        return total_cycles

    @classmethod
    def detect_loops(
        cls,
        board: BoardModel,
        net: Optional[str] = None,
        layer: Optional[str] = None,
        tol: float = LOOP_SNAP_TOL,
    ) -> List[Dict[str, Any]]:
        """Return list of cycle summaries per (net, layer)."""
        adj_map = cls._build_snapped_adjacency(board, net=net, layer=layer, tol=tol)
        loops: List[Dict[str, Any]] = []
        for (n, lyr), adj in adj_map.items():
            visited: Set[int] = set()
            for start in adj:
                if start in visited:
                    continue
                queue = deque([start])
                visited.add(start)
                edge_ids: Set[int] = set()
                comp_nodes: List[int] = []
                while queue:
                    u = queue.popleft()
                    comp_nodes.append(u)
                    for v, tid in adj[u]:
                        edge_ids.add(tid)
                        if v not in visited:
                            visited.add(v)
                            queue.append(v)
                cyclomatic = len(edge_ids) - len(comp_nodes) + 1
                if cyclomatic > 0:
                    loops.append(
                        {
                            "net": n,
                            "layer": lyr,
                            "cyclomatic": cyclomatic,
                            "track_indices": sorted(edge_ids),
                        }
                    )
        return loops

    @classmethod
    def detect_same_net_overlaps(
        cls,
        board: BoardModel,
        nets: Optional[Iterable[str]] = None,
        layer: Optional[str] = None,
        min_overlap: float = 0.02,
        roi_bbox: Optional[Tuple[float, float, float, float]] = None,
        tracks: Optional[Sequence[Track]] = None,
    ) -> List[Dict[str, Any]]:
        """Detect collinear overlapping same-net tracks on the same layer."""
        net_set = set(nets) if nets is not None else None
        src_tracks = tracks if tracks is not None else board.tracks
        groups: Dict[Tuple[str, str], List[Tuple[int, Track, float, float, float, float]]] = defaultdict(list)
        if roi_bbox is not None:
            rx0, ry0, rx1, ry1 = roi_bbox
        for i, t in enumerate(src_tracks):
            if net_set is not None and t.net not in net_set:
                continue
            if layer is not None and t.layer != layer:
                continue
            pad = max(0.02, 0.25 * t.width)
            bx0, by0, bx1, by1 = t.bbox(pad=pad)
            if roi_bbox is not None and (bx1 < rx0 or bx0 > rx1 or by1 < ry0 or by0 > ry1):
                continue
            groups[(t.net, t.layer)].append((i, t, bx0, by0, bx1, by1))

        overlaps: List[Dict[str, Any]] = []
        for (n, lyr), items in groups.items():
            m = len(items)
            for a_pos in range(m):
                ia, ta, ax0, ay0, ax1, ay1 = items[a_pos]
                for b_pos in range(a_pos + 1, m):
                    ib, tb, bx0, by0, bx1, by1 = items[b_pos]
                    if ax1 < bx0 or ax0 > bx1 or ay1 < by0 or ay0 > by1:
                        continue
                    ov = collinear_overlap_length(ta, tb)
                    if ov > min_overlap:
                        kind = "same_net_overlap"
                        if abs(ta.width - tb.width) > 0.01:
                            narrow_len = min(ta.length(), tb.length())
                            if ov >= 0.8 * narrow_len:
                                kind = "subsumed_narrow_under_wide"
                        overlaps.append(
                            {
                                "net": n,
                                "layer": lyr,
                                "track_a": ia,
                                "track_b": ib,
                                "overlap_mm": snap_coord(ov),
                                "kind": kind,
                            }
                        )
        return overlaps

    @classmethod
    def count_overlaps(
        cls,
        board: BoardModel,
        nets: Optional[Iterable[str]] = None,
        roi_bbox: Optional[Tuple[float, float, float, float]] = None,
        tracks: Optional[Sequence[Track]] = None,
    ) -> int:
        return len(
            cls.detect_same_net_overlaps(
                board, nets=nets, roi_bbox=roi_bbox, tracks=tracks
            )
        )

    @classmethod
    def detect_dangling_endpoints(
        cls,
        board: BoardModel,
        net: Optional[str] = None,
        layer: Optional[str] = None,
        tol: float = NODE_SNAP_TOL,
        anchor_tol: float = 0.03,
        nets: Optional[Iterable[str]] = None,
        tracks: Optional[Sequence[Track]] = None,
        pads: Optional[Sequence[Pad]] = None,
        vias: Optional[Sequence[Via]] = None,
    ) -> List[Dict[str, Any]]:
        """Detect degree-1 endpoints not anchored to a same-net pad or via."""
        adj_map = cls.build_adjacency(
            board, net=net, layer=layer, tol=tol, nets=nets, tracks=tracks
        )
        net_set = set(nets) if nets is not None else ({net} if net is not None else None)
        dangling: List[Dict[str, Any]] = []

        src_pads = pads if pads is not None else board.pads
        src_vias = vias if vias is not None else board.vias
        pads_by_net: Dict[str, List[Pad]] = defaultdict(list)
        for p in src_pads:
            if net_set is None or p.net in net_set:
                pads_by_net[p.net].append(p)
        vias_by_net: Dict[str, List[Via]] = defaultdict(list)
        for v in src_vias:
            if net_set is None or v.net in net_set:
                vias_by_net[v.net].append(v)

        for (n, lyr), adj in adj_map.items():
            p_list = pads_by_net.get(n, ())
            v_list = vias_by_net.get(n, ())
            for nk, nbrs in adj.items():
                if len(nbrs) != 1:
                    continue
                x = nk[0] * tol
                y = nk[1] * tol
                anchored = False
                for p in p_list:
                    if p.covers_layer(lyr) and p.distance_to_point(x, y) <= anchor_tol:
                        anchored = True
                        break
                if not anchored:
                    for v in v_list:
                        if layers_overlap([lyr], v.layers) and pt_dist(x, y, v.x, v.y) <= v.radius + anchor_tol:
                            anchored = True
                            break
                if not anchored:
                    dangling.append(
                        {
                            "net": n,
                            "layer": lyr,
                            "x": snap_coord(x),
                            "y": snap_coord(y),
                            "track_idx": nbrs[0][1],
                        }
                    )
        return dangling

    @classmethod
    def count_dangling_endpoints(
        cls,
        board: BoardModel,
        nets: Optional[Iterable[str]] = None,
        tol: float = NODE_SNAP_TOL,
        anchor_tol: float = 0.03,
        tracks: Optional[Sequence[Track]] = None,
        pads: Optional[Sequence[Pad]] = None,
        vias: Optional[Sequence[Via]] = None,
    ) -> int:
        return len(
            cls.detect_dangling_endpoints(
                board,
                nets=nets,
                tol=tol,
                anchor_tol=anchor_tol,
                tracks=tracks,
                pads=pads,
                vias=vias,
            )
        )

    @classmethod
    def pad_components(
        cls,
        board: BoardModel,
        net: str,
        tol: float = 0.05,
        tracks: Optional[Sequence[Track]] = None,
        vias: Optional[Sequence[Via]] = None,
        pads: Optional[Sequence[Pad]] = None,
    ) -> List[Set[str]]:
        """Return connected components of pads (by ref.pin) on `net` in 3D."""
        src_pads = pads if pads is not None else board.pads
        p_list = [p for p in src_pads if p.net == net]
        if not p_list:
            return []
        src_tracks = tracks if tracks is not None else board.tracks
        t_list = [t for t in src_tracks if t.net == net]
        src_vias = vias if vias is not None else board.vias
        v_list = [v for v in src_vias if v.net == net]
        pads = p_list
        tracks = t_list
        vias = v_list

        # Build union-find over nodes: track endpoints, vias, pads
        parent: Dict[Any, Any] = {}

        def find(a: Any) -> Any:
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def union(a: Any, b: Any) -> None:
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb

        layer_nodes: Dict[str, List[Tuple[float, float, Any]]] = defaultdict(list)

        for i, t in enumerate(tracks):
            n1 = ("t", i, 1)
            n2 = ("t", i, 2)
            parent[n1] = n1
            parent[n2] = n2
            union(n1, n2)
            layer_nodes[t.layer].append((t.x1, t.y1, n1))
            layer_nodes[t.layer].append((t.x2, t.y2, n2))

        for i, v in enumerate(vias):
            vn = ("v", i)
            parent[vn] = vn
            for lyr in v.layers:
                if lyr == "*.Cu":
                    for known_lyr in list(layer_nodes.keys()):
                        layer_nodes[known_lyr].append((v.x, v.y, vn))
                else:
                    layer_nodes[lyr].append((v.x, v.y, vn))

        pad_nodes: List[Tuple[str, Any]] = []
        for i, p in enumerate(pads):
            pn = ("p", i)
            parent[pn] = pn
            pad_nodes.append((f"{p.ref}.{p.pin}", pn))
            if p.is_through_hole():
                for lyr in set(t.layer for t in tracks) | set(
                    l for v in vias for l in v.layers
                ) | {"F.Cu", "In1.Cu", "In2.Cu", "B.Cu"}:
                    layer_nodes[lyr].append((p.x, p.y, pn))
            else:
                layer_nodes[p.layer].append((p.x, p.y, pn))

        # Connect geometrically coincident points on same layer
        for lyr, pts in layer_nodes.items():
            # Bucket by grid for speed
            buckets: Dict[Tuple[int, int], List[Tuple[float, float, Any]]] = defaultdict(list)
            for x, y, nid in pts:
                bx, by = node_key(x, y, tol)
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for ox, oy, onid in buckets.get((bx + dx, by + dy), ()):
                            if pt_dist(x, y, ox, oy) <= tol:
                                union(nid, onid)
                buckets[(bx, by)].append((x, y, nid))

            # Connect tracks touching pads (pad area)
            for i, p in enumerate(pads):
                if not p.covers_layer(lyr):
                    continue
                pn = ("p", i)
                for j, t in enumerate(tracks):
                    if t.layer != lyr:
                        continue
                    if p.distance_to_point(t.x1, t.y1) <= tol:
                        union(pn, ("t", j, 1))
                    if p.distance_to_point(t.x2, t.y2) <= tol:
                        union(pn, ("t", j, 2))
                for j, v in enumerate(vias):
                    if layers_overlap(p.layers_list(), v.layers):
                        if p.distance_to_point(v.x, v.y) <= v.radius + tol:
                            union(pn, ("v", j))

            # Connect vias to track endpoints within via radius
            for j, v in enumerate(vias):
                if not layers_overlap([lyr], v.layers):
                    continue
                vn = ("v", j)
                for k, t in enumerate(tracks):
                    if t.layer != lyr:
                        continue
                    if pt_dist(v.x, v.y, t.x1, t.y1) <= v.radius + tol:
                        union(vn, ("t", k, 1))
                    if pt_dist(v.x, v.y, t.x2, t.y2) <= v.radius + tol:
                        union(vn, ("t", k, 2))

        comps: Dict[Any, Set[str]] = defaultdict(set)
        for label, pn in pad_nodes:
            comps[find(pn)].add(label)
        return list(comps.values())


# ---------------------------------------------------------------------------
# Transaction
# ---------------------------------------------------------------------------

class Transaction:
    """Atomically validates and applies geometric edits, rolling back on failure.

    Uses a persistent incremental SpatialGrid with stable monotonic IDs and
    surgical rollback (no full-board deepcopy), scoping clearance, loop, overlap,
    and diff-pair skew validation strictly to the affected net(s) and local ROI.
    """

    def __init__(
        self,
        board: BoardModel,
        min_clearance: float = DEFAULT_MIN_CLEARANCE,
        skew_eps: float = 1e-4,
        pass_name: str = "",
    ) -> None:
        self.board = board
        self.min_clearance = float(min_clearance)
        self.skew_eps = float(skew_eps)
        self.pass_name = pass_name
        self.attempted = 0
        self.committed = 0
        self.rolled_back = 0
        self.last_error: Optional[str] = None
        self.patches: List[DeltaPatch] = []

        # Persistent incremental SpatialGrid keyed by stable monotonic IDs
        self.grid = SpatialGrid(cell_size=1.0)
        self._id_to_track: Dict[int, Track] = {}
        self._track_obj_to_id: Dict[int, int] = {}
        self._tracks_by_net: Dict[str, Set[int]] = defaultdict(set)
        self._id_to_via: Dict[int, Via] = {}
        self._via_obj_to_id: Dict[int, int] = {}
        self._vias_by_net: Dict[str, Set[int]] = defaultdict(set)
        self._pads_by_net: Dict[str, List[Pad]] = defaultdict(list)
        self._next_tid = 0
        self._next_vid = 0
        self._init_indices()

    def _init_indices(self) -> None:
        self.grid.clear()
        self._id_to_track.clear()
        self._track_obj_to_id.clear()
        self._tracks_by_net.clear()
        self._id_to_via.clear()
        self._via_obj_to_id.clear()
        self._vias_by_net.clear()
        self._pads_by_net.clear()
        self._next_tid = 0
        self._next_vid = 0

        for t in self.board.tracks:
            gid = self._next_tid
            self._next_tid += 1
            self._id_to_track[gid] = t
            self._track_obj_to_id[id(t)] = gid
            self._tracks_by_net[t.net].add(gid)
            self.grid.add_track(gid, t)

        for v in self.board.vias:
            gid = self._next_vid
            self._next_vid += 1
            self._id_to_via[gid] = v
            self._via_obj_to_id[id(v)] = gid
            self._vias_by_net[v.net].add(gid)
            self.grid.add_via(gid, v)

        for i, p in enumerate(self.board.pads):
            self._pads_by_net[p.net].append(p)
            self.grid.add_pad(i, p)

    def _affected_tracks_snapshot(self, nets: Set[str]) -> List[Track]:
        out: List[Track] = []
        id_to_track = self._id_to_track
        by_net = self._tracks_by_net
        for n in nets:
            gids = by_net.get(n)
            if gids:
                for gid in gids:
                    t = id_to_track.get(gid)
                    if t is not None:
                        out.append(t)
        return out

    def _affected_vias_snapshot(self, nets: Set[str]) -> List[Via]:
        out: List[Via] = []
        id_to_via = self._id_to_via
        by_net = self._vias_by_net
        for n in nets:
            gids = by_net.get(n)
            if gids:
                for gid in gids:
                    v = id_to_via.get(gid)
                    if v is not None:
                        out.append(v)
        return out

    def _affected_pads_snapshot(self, nets: Set[str]) -> List[Pad]:
        out: List[Pad] = []
        by_net = self._pads_by_net
        for n in nets:
            plist = by_net.get(n)
            if plist:
                out.extend(plist)
        return out

    def _compute_affected_skews(self, affected_nets: Set[str]) -> Dict[str, Dict[str, Any]]:
        """Compute skews ONLY for diff pairs touching `affected_nets`."""
        dp_map = self.board.diff_pairs
        if not dp_map:
            return {}
        seen_names: Set[str] = set()
        target_pairs: List[Dict[str, Any]] = []
        for n in affected_nets:
            info = dp_map.get(n)
            if info is not None:
                name = str(info.get("name", f"{info.get('p')}_{info.get('n')}"))
                if name not in seen_names:
                    seen_names.add(name)
                    target_pairs.append(info)
        if not target_pairs:
            return {}

        id_to_track = self._id_to_track
        by_net = self._tracks_by_net
        net_lens: Dict[str, float] = {}
        for pair in target_pairs:
            for key in ("p", "n"):
                nn = str(pair.get(key, ""))
                if nn and nn not in net_lens:
                    total = 0.0
                    gids = by_net.get(nn)
                    if gids:
                        for gid in gids:
                            t = id_to_track.get(gid)
                            if t is not None:
                                total += t.length()
                    net_lens[nn] = total

        result: Dict[str, Dict[str, Any]] = {}
        for pair in target_pairs:
            name = str(pair.get("name", f"{pair.get('p')}_{pair.get('n')}"))
            p_net = str(pair.get("p", ""))
            n_net = str(pair.get("n", ""))
            proto = str(pair.get("protocol", "")).upper()
            len_p = net_lens.get(p_net, 0.0)
            len_n = net_lens.get(n_net, 0.0)
            result[name] = {
                "name": name,
                "p": p_net,
                "n": n_net,
                "protocol": proto,
                "len_p": len_p,
                "len_n": len_n,
                "skew": abs(len_p - len_n),
                "limit": PROTOCOL_SKEW_LIMITS.get(proto),
            }
        return result

    def _resolve_track_index(self, ref: Any) -> Optional[int]:
        tracks = self.board.tracks
        if isinstance(ref, int):
            return ref if 0 <= ref < len(tracks) else None
        if isinstance(ref, dict):
            ref = Track.from_dict(ref)
        if isinstance(ref, Track):
            # Fast O(1) exact object identity check
            if id(ref) in self._track_obj_to_id:
                for i, t in enumerate(tracks):
                    if t is ref:
                        return i
            # Fallback: geometric match limited to ref's net
            for i, t in enumerate(tracks):
                if t.net == ref.net and t.matches(ref):
                    return i
        return None

    def _resolve_via_index(self, ref: Any) -> Optional[int]:
        vias = self.board.vias
        if isinstance(ref, int):
            return ref if 0 <= ref < len(vias) else None
        if isinstance(ref, dict):
            ref = Via.from_dict(ref)
        if isinstance(ref, Via):
            if id(ref) in self._via_obj_to_id:
                for i, v in enumerate(vias):
                    if v is ref:
                        return i
            for i, v in enumerate(vias):
                if v.net == ref.net and v.matches(ref):
                    return i
        return None

    def _register_track(self, t: Track) -> int:
        gid = self._next_tid
        self._next_tid += 1
        self._id_to_track[gid] = t
        self._track_obj_to_id[id(t)] = gid
        self._tracks_by_net[t.net].add(gid)
        self.grid.add_track(gid, t)
        return gid

    def _unregister_track(self, t: Track) -> Optional[int]:
        gid = self._track_obj_to_id.pop(id(t), None)
        if gid is not None:
            self._id_to_track.pop(gid, None)
            s = self._tracks_by_net.get(t.net)
            if s is not None:
                s.discard(gid)
            self.grid.remove_track(gid)
        return gid

    def _register_via(self, v: Via) -> int:
        gid = self._next_vid
        self._next_vid += 1
        self._id_to_via[gid] = v
        self._via_obj_to_id[id(v)] = gid
        self._vias_by_net[v.net].add(gid)
        self.grid.add_via(gid, v)
        return gid

    def _unregister_via(self, v: Via) -> Optional[int]:
        gid = self._via_obj_to_id.pop(id(v), None)
        if gid is not None:
            self._id_to_via.pop(gid, None)
            s = self._vias_by_net.get(v.net)
            if s is not None:
                s.discard(gid)
            self.grid.remove_via(gid)
        return gid

    @staticmethod
    def _compute_roi_bbox(
        tracks: Sequence[Track],
        vias: Sequence[Via],
        pad: float = 0.25,
    ) -> Optional[Tuple[float, float, float, float]]:
        min_x = float("inf")
        min_y = float("inf")
        max_x = float("-inf")
        max_y = float("-inf")
        for t in tracks:
            bx0, by0, bx1, by1 = t.bbox(pad=pad)
            if bx0 < min_x:
                min_x = bx0
            if by0 < min_y:
                min_y = by0
            if bx1 > max_x:
                max_x = bx1
            if by1 > max_y:
                max_y = by1
        for v in vias:
            bx0, by0, bx1, by1 = v.bbox(pad=pad)
            if bx0 < min_x:
                min_x = bx0
            if by0 < min_y:
                min_y = by0
            if bx1 > max_x:
                max_x = bx1
            if by1 > max_y:
                max_y = by1
        if min_x > max_x:
            return None
        return (min_x, min_y, max_x, max_y)

    def try_apply(
        self,
        remove_tracks: Optional[Sequence[Any]] = None,
        add_tracks: Optional[Sequence[Any]] = None,
        move_vias: Optional[Sequence[Tuple[Any, Any]]] = None,
        modify_widths: Optional[Sequence[Tuple[Any, float]]] = None,
        remove_vias: Optional[Sequence[Any]] = None,
        add_vias: Optional[Sequence[Any]] = None,
        require_connectivity: bool = False,
        reason: str = "",
    ) -> Tuple[bool, Optional[str], Optional[DeltaPatch]]:
        """Atomically apply changes and validate clearance, loops, overlaps, skew."""
        self.attempted += 1
        self.last_error = None

        remove_tracks = list(remove_tracks or [])
        add_tracks = list(add_tracks or [])
        move_vias = list(move_vias or [])
        modify_widths = list(modify_widths or [])
        remove_vias = list(remove_vias or [])
        add_vias = list(add_vias or [])

        # Resolve indices before mutating
        rem_t_idxs: List[int] = []
        rem_t_seen: Set[int] = set()
        for r in remove_tracks:
            idx = self._resolve_track_index(r)
            if idx is None:
                self.rolled_back += 1
                self.last_error = f"track_not_found:{r}"
                return False, self.last_error, None
            if idx not in rem_t_seen:
                rem_t_seen.add(idx)
                rem_t_idxs.append(idx)

        new_tracks: List[Track] = [
            Track.from_dict(t) if isinstance(t, dict) else Track(
                t.x1, t.y1, t.x2, t.y2, t.width, t.layer, t.net
            )
            for t in add_tracks
        ]

        mod_w_items: List[Tuple[int, float]] = []
        for ref, new_w in modify_widths:
            idx = self._resolve_track_index(ref)
            if idx is None:
                self.rolled_back += 1
                self.last_error = f"width_track_not_found:{ref}"
                return False, self.last_error, None
            mod_w_items.append((idx, float(new_w)))

        move_v_items: List[Tuple[int, Via]] = []
        for ref, target in move_vias:
            idx = self._resolve_via_index(ref)
            if idx is None:
                self.rolled_back += 1
                self.last_error = f"via_not_found:{ref}"
                return False, self.last_error, None
            to_via = Via.from_dict(target) if isinstance(target, dict) else Via(
                target.x, target.y, target.diameter, target.drill, target.net, list(target.layers)
            )
            move_v_items.append((idx, to_via))

        rem_v_idxs: List[int] = []
        rem_v_seen: Set[int] = set()
        for ref in remove_vias:
            idx = self._resolve_via_index(ref)
            if idx is None:
                self.rolled_back += 1
                self.last_error = f"remove_via_not_found:{ref}"
                return False, self.last_error, None
            if idx not in rem_v_seen:
                rem_v_seen.add(idx)
                rem_v_idxs.append(idx)

        new_vias: List[Via] = [
            Via.from_dict(v) if isinstance(v, dict) else Via(
                v.x, v.y, v.diameter, v.drill, v.net, list(v.layers)
            )
            for v in add_vias
        ]

        affected_nets: Set[str] = set()
        roi_tracks: List[Track] = []
        roi_vias: List[Via] = []
        for idx in rem_t_idxs:
            t = self.board.tracks[idx]
            affected_nets.add(t.net)
            roi_tracks.append(t)
        for t in new_tracks:
            affected_nets.add(t.net)
            roi_tracks.append(t)
        for idx, _ in mod_w_items:
            t = self.board.tracks[idx]
            affected_nets.add(t.net)
            roi_tracks.append(t)
        for idx, to_v in move_v_items:
            v = self.board.vias[idx]
            affected_nets.add(v.net)
            affected_nets.add(to_v.net)
            roi_vias.append(v)
            roi_vias.append(to_v)
        for idx in rem_v_idxs:
            v = self.board.vias[idx]
            affected_nets.add(v.net)
            roi_vias.append(v)
        for v in new_vias:
            affected_nets.add(v.net)
            roi_vias.append(v)

        roi_bbox = self._compute_roi_bbox(roi_tracks, roi_vias, pad=0.25)

        # Pre-mutation metrics strictly scoped to affected nets + local ROI
        pre_aff_tracks = self._affected_tracks_snapshot(affected_nets)
        pre_aff_vias = self._affected_vias_snapshot(affected_nets)
        pre_aff_pads = self._affected_pads_snapshot(affected_nets)
        pre_loops = NetGraph.count_loops(
            self.board, nets=affected_nets, tol=LOOP_SNAP_TOL, tracks=pre_aff_tracks
        )
        pre_overlaps = NetGraph.count_overlaps(
            self.board, nets=affected_nets, roi_bbox=roi_bbox, tracks=pre_aff_tracks
        )
        pre_skews = self._compute_affected_skews(affected_nets)
        check_conn = bool(require_connectivity or rem_t_idxs or move_v_items or rem_v_idxs)
        pre_dangling = (
            NetGraph.count_dangling_endpoints(
                self.board,
                nets=affected_nets,
                tracks=pre_aff_tracks,
                pads=pre_aff_pads,
                vias=pre_aff_vias,
            )
            if check_conn
            else 0
        )
        pre_pad_comps = (
            {
                n: len(
                    NetGraph.pad_components(
                        self.board,
                        n,
                        tracks=pre_aff_tracks,
                        vias=pre_aff_vias,
                        pads=pre_aff_pads,
                    )
                )
                for n in affected_nets
            }
            if check_conn
            else {}
        )
        pre_bad_angles = count_bad_angle_segments(
            self.board.tracks[idx] for idx in rem_t_idxs
        )
        pre_bad_vertex = count_bad_vertex_angles(
            self.board,
            affected_nets=affected_nets,
            tracks=pre_aff_tracks,
            pads=pre_aff_pads,
            vias=pre_aff_vias,
        )

        # Surgical undo state (no deepcopy of full board!)
        saved_widths: List[Tuple[Track, float]] = [
            (self.board.tracks[idx], self.board.tracks[idx].width)
            for idx, _nw in mod_w_items
            if idx not in rem_t_seen
        ]
        saved_rem_tracks: List[Tuple[int, Track]] = sorted(
            ((idx, self.board.tracks[idx]) for idx in rem_t_idxs),
            key=lambda p: p[0],
        )
        saved_moved_vias: List[Tuple[int, Via, Via]] = [
            (idx, self.board.vias[idx], to_v)
            for idx, to_v in move_v_items
            if idx not in rem_v_seen
        ]
        saved_rem_vias: List[Tuple[int, Via]] = sorted(
            ((idx, self.board.vias[idx]) for idx in rem_v_idxs),
            key=lambda p: p[0],
        )

        # Record patch payload before mutating
        patch = DeltaPatch(
            remove_tracks=[t.to_dict() for _, t in saved_rem_tracks],
            add_tracks=[t.to_dict() for t in new_tracks],
            move_vias=[
                {"from": old_v.to_dict(), "to": to_v.to_dict()}
                for _, old_v, to_v in saved_moved_vias
            ],
            remove_vias=[v.to_dict() for _, v in saved_rem_vias],
            add_vias=[v.to_dict() for v in new_vias],
            modify_widths=[
                {
                    "track": self.board.tracks[i].to_dict(),
                    "old_width": snap_coord(self.board.tracks[i].width),
                    "new_width": snap_coord(nw),
                }
                for i, nw in mod_w_items
            ],
            metadata={"pass": self.pass_name, "reason": reason},
        )

        # Apply modifications tentatively + incremental SpatialGrid updates
        mod_t_check: List[Track] = []
        for idx, nw in mod_w_items:
            if idx not in rem_t_seen:
                t = self.board.tracks[idx]
                t.width = nw
                mod_t_check.append(t)
                gid = self._track_obj_to_id.get(id(t))
                if gid is not None:
                    self.grid.update_track(gid, t)

        for _idx, t in reversed(saved_rem_tracks):
            self._unregister_track(t)
        if rem_t_seen:
            self.board.tracks = [
                t for i, t in enumerate(self.board.tracks) if i not in rem_t_seen
            ]
        for t in new_tracks:
            self._register_track(t)
        self.board.tracks.extend(new_tracks)

        moved_v_objs: List[Via] = []
        for idx, old_v, to_v in saved_moved_vias:
            self._unregister_via(old_v)
            self._register_via(to_v)
            self.board.vias[idx] = to_v
            moved_v_objs.append(to_v)

        for _idx, v in reversed(saved_rem_vias):
            self._unregister_via(v)
        if rem_v_seen:
            self.board.vias = [
                v for i, v in enumerate(self.board.vias) if i not in rem_v_seen
            ]
        for v in new_vias:
            self._register_via(v)
        self.board.vias.extend(new_vias)

        def rollback(err: str) -> Tuple[bool, Optional[str], Optional[DeltaPatch]]:
            # Remove newly added tracks
            if new_tracks:
                del self.board.tracks[-len(new_tracks):]
                for t in new_tracks:
                    self._unregister_track(t)
            # Restore removed tracks at exact original indices
            for idx, t in saved_rem_tracks:
                self.board.tracks.insert(idx, t)
                self._register_track(t)
            # Restore modified widths
            for t, old_w in saved_widths:
                t.width = old_w
                gid = self._track_obj_to_id.get(id(t))
                if gid is not None:
                    self.grid.update_track(gid, t)
            # Remove newly added vias
            if new_vias:
                del self.board.vias[-len(new_vias):]
                for v in new_vias:
                    self._unregister_via(v)
            # Restore removed vias at exact original indices
            for idx, v in saved_rem_vias:
                self.board.vias.insert(idx, v)
                self._register_via(v)
            # Restore moved vias
            for idx, old_v, to_v in saved_moved_vias:
                self._unregister_via(to_v)
                self._register_via(old_v)
                self.board.vias[idx] = old_v
            self.rolled_back += 1
            self.last_error = err
            return False, err, None

        # (a) Clearance validation using incremental SpatialGrid (no rebuild!)
        grid = self.grid
        t_store = self._id_to_track
        v_store = self._id_to_via
        for t in new_tracks:
            ok, clr, blocker = grid.check_track_clearance(
                t, self.board, min_clr=self.min_clearance,
                tracks_store=t_store, vias_store=v_store,
            )
            if not ok:
                return rollback(
                    f"clearance_violation:track:{t.net}:{clr:.4f}<{self.min_clearance:.4f}:{blocker}"
                )
        for t in mod_t_check:
            ok, clr, blocker = grid.check_track_clearance(
                t, self.board, min_clr=self.min_clearance,
                tracks_store=t_store, vias_store=v_store,
            )
            if not ok:
                return rollback(
                    f"clearance_violation:width:{t.net}:{clr:.4f}<{self.min_clearance:.4f}:{blocker}"
                )
        for v in moved_v_objs:
            ok, clr, blocker = grid.check_via_clearance(
                v, self.board, min_clr=self.min_clearance,
                tracks_store=t_store, vias_store=v_store,
            )
            if not ok:
                return rollback(
                    f"clearance_violation:via:{v.net}:{clr:.4f}<{self.min_clearance:.4f}:{blocker}"
                )
        for v in new_vias:
            ok, clr, blocker = grid.check_via_clearance(
                v, self.board, min_clr=self.min_clearance,
                tracks_store=t_store, vias_store=v_store,
            )
            if not ok:
                return rollback(
                    f"clearance_violation:add_via:{v.net}:{clr:.4f}<{self.min_clearance:.4f}:{blocker}"
                )

        # (b) Zero new closed loops (affected nets only, 0.05 mm Euclidean snap)
        post_aff_tracks = self._affected_tracks_snapshot(affected_nets)
        post_loops = NetGraph.count_loops(
            self.board, nets=affected_nets, tol=LOOP_SNAP_TOL, tracks=post_aff_tracks
        )
        if post_loops > pre_loops:
            return rollback(f"new_closed_loop:{pre_loops}->{post_loops}")

        # (c) Zero new same-net overlaps (affected nets + local ROI bbox)
        post_overlaps = NetGraph.count_overlaps(
            self.board, nets=affected_nets, roi_bbox=roi_bbox, tracks=post_aff_tracks
        )
        if post_overlaps > pre_overlaps:
            return rollback(f"new_same_net_overlap:{pre_overlaps}->{post_overlaps}")

        # (d) Diff-pair skew check (affected diff pairs only)
        if pre_skews:
            post_skews = self._compute_affected_skews(affected_nets)
            for name, post in post_skews.items():
                pre = pre_skews.get(name, post)
                pre_s = pre["skew"]
                post_s = post["skew"]
                limit = post["limit"]
                if limit is not None:
                    if post_s > limit + self.skew_eps and post_s > pre_s + self.skew_eps:
                        return rollback(
                            f"diff_skew_exceeded:{name}:{post_s:.4f}>{limit:.4f}"
                        )
                    if pre_s <= limit + self.skew_eps and post_s > pre_s + self.skew_eps:
                        return rollback(
                            f"diff_skew_increased:{name}:{pre_s:.4f}->{post_s:.4f}"
                        )
                else:
                    if post_s > pre_s + self.skew_eps:
                        return rollback(
                            f"diff_skew_increased:{name}:{pre_s:.4f}->{post_s:.4f}"
                        )

        # (e) Zero new non-45° bad_angle segments (length >= 0.05 mm, outside 2° tol)
        post_bad_angles = count_bad_angle_segments(new_tracks)
        if post_bad_angles > pre_bad_angles:
            return rollback(f"new_bad_angle:{pre_bad_angles}->{post_bad_angles}")

        # (e2) Zero new bad vertex turn angles at shared same-net/same-layer vertices
        post_aff_vias = (
            self._affected_vias_snapshot(affected_nets)
            if (moved_v_objs or saved_rem_vias or new_vias)
            else pre_aff_vias
        )
        post_bad_vertex = count_bad_vertex_angles(
            self.board,
            affected_nets=affected_nets,
            tracks=post_aff_tracks,
            pads=pre_aff_pads,
            vias=post_aff_vias,
        )
        if post_bad_vertex > pre_bad_vertex:
            return rollback(f"new_bad_vertex_angle:{pre_bad_vertex}->{post_bad_vertex}")

        # (f) Strict post-commit connectivity & dangling-endpoint invariant
        if check_conn:
            post_dangling = NetGraph.count_dangling_endpoints(
                self.board,
                nets=affected_nets,
                tracks=post_aff_tracks,
                pads=pre_aff_pads,
                vias=post_aff_vias,
            )
            if post_dangling > pre_dangling:
                return rollback(f"new_dangling_endpoint:{pre_dangling}->{post_dangling}")
            for n in affected_nets:
                post_c = len(
                    NetGraph.pad_components(
                        self.board,
                        n,
                        tracks=post_aff_tracks,
                        vias=post_aff_vias,
                        pads=pre_aff_pads,
                    )
                )
                if post_c > pre_pad_comps.get(n, post_c):
                    return rollback(
                        f"connectivity_split:{n}:{pre_pad_comps[n]}->{post_c}"
                    )

        self.committed += 1
        self.patches.append(patch)
        return True, None, patch

    def combined_patch(self) -> DeltaPatch:
        merged = DeltaPatch(metadata={"pass": self.pass_name})
        for p in self.patches:
            merged.remove_tracks.extend(p.remove_tracks)
            merged.add_tracks.extend(p.add_tracks)
            merged.move_vias.extend(p.move_vias)
            merged.remove_vias.extend(p.remove_vias)
            merged.add_vias.extend(p.add_vias)
            merged.modify_widths.extend(p.modify_widths)
        return merged

    def stats(self) -> Dict[str, Any]:
        return {
            "pass": self.pass_name,
            "attempted": self.attempted,
            "committed": self.committed,
            "rolled_back": self.rolled_back,
        }
