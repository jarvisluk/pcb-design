#!/usr/bin/env python3
"""Zero-dependency, EDA-agnostic PCB signal-integrity and return-path audit gate.

Reads an exported PCB geometry JSON snapshot (tracks, vias, pads, diffPairs,
optional stackup, pours/planes with polygons, board_outline, cutouts/slots,
components) and runs 11 deterministic SI, return-path, ESD, isolation & EMC checks:

  1. reference_plane_split_crossing -- Split-plane / void / cutout crossing on adjacent ref plane
  2. ref_plane_transition_return    -- Layer-transition ref-plane change (stitching cap) & symmetric diff return vias
  3. plane_edge_clearance           -- High-speed / diff / clock clearance to ref-plane edge & board outline (3H / 20H)
  4. antipad_slot_crossing          -- High-speed / diff trace crossing merged via anti-pad slot ("Swiss cheese")
  5. inter_net_crosstalk_spacing    -- Inter-net parallel spacing (5W/30 mil diff, 50 mil to clocks, 3W single-ended)
  6. via_stub_length                -- Stackup-based through-hole via stub length (> 15 mil WARN, > 30 mil ERROR)
  7. diff_pair_local_skew           -- Intra-pair local phase/skew along the route (catches late serpentine compensation)

Python 3.9+ standard library only. Zero vendor or EDA tool lock-in.
"""

from __future__ import annotations

import argparse
from collections import defaultdict
from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
import re
import sys
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple

Point = Tuple[float, float]
Polygon = List[Point]

MIL_TO_MM = 0.0254
EPS = 1e-9

# High-speed / clock / RF net detection pattern
HS_NET_RE = re.compile(
    r"(?:^|[_\-./\s+])"
    r"(USB|DP|DM|TX|RX|CLK|SCK|SCLK|MCLK|DQS|DQ|MDIO|ETH|HDMI|MIPI|PCIE|SATA|RF|ANT|SWD|QSPI|SDIO)"
    r"(?:[0-9A-Za-z]*|[_\-./\s+\-]|$)",
    re.IGNORECASE,
)

# More targeted token check to avoid false positives like "ADDR" or "PORT"
_HS_TOKEN_RE = re.compile(
    r"(?:^|[_\-./\s])"
    r"(USB[0-9]*|DP[0-9]*|DM[0-9]*|TX[0-9DNPM]*|RX[0-9DNPM]*|CLK[0-9PN]*|"
    r"SCK[0-9]*|SCLK[0-9]*|MCLK[0-9]*|DQS[0-9PN]*|DQ[0-9]*|MDIO[0-9]*|"
    r"ETH[0-9]*|HDMI[0-9]*|MIPI[0-9]*|PCIE[0-9]*|SATA[0-9]*|RF[0-9]*|"
    r"ANT[0-9]*|SWD[A-Z0-9]*|QSPI[0-9]*|SDIO[0-9]*)"
    r"(?:$|[_\-./\s+\-])",
    re.IGNORECASE,
)

_GND_RE = re.compile(
    r"^(?:[A-Z]?GND|VSS|0V|EARTH)(?:[_\-0-9]|$)",
    re.IGNORECASE,
)

_PWR_RE = re.compile(
    r"^(?:\+?[0-9]+(?:\.[0-9]+)?V[0-9]*|\+?[0-9]+V[0-9]+|VCC|VDD|VBUS|VBAT|VIN|AVDD|DVDD|PWR|PVDD|VSYS)(?:[_\-0-9A-Z]|$)",
    re.IGNORECASE,
)

# Standard layer name canonicalization
_LAYER_CANON = {
    "top": "Top",
    "f.cu": "Top",
    "l1": "Top",
    "layer1": "Top",
    "in1": "In1.Cu",
    "in1.cu": "In1.Cu",
    "inner1": "In1.Cu",
    "l2": "In1.Cu",
    "layer2": "In1.Cu",
    "gnd": "In1.Cu",
    "in2": "In2.Cu",
    "in2.cu": "In2.Cu",
    "inner2": "In2.Cu",
    "l3": "In2.Cu",
    "layer3": "In2.Cu",
    "in3": "In3.Cu",
    "in3.cu": "In3.Cu",
    "inner3": "In3.Cu",
    "in4": "In4.Cu",
    "in4.cu": "In4.Cu",
    "inner4": "In4.Cu",
    "bottom": "Bottom",
    "b.cu": "Bottom",
    "bot": "Bottom",
}


# ---------------------------------------------------------------------------
# Dataclasses
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class StackupLayer:
    name: str
    layer_type: str  # "signal" | "plane" | "mixed"
    index: int
    z_mm: Optional[float] = None
    dielectric_below_mm: Optional[float] = None
    dielectric_above_mm: Optional[float] = None
    er: float = 4.2
    net: Optional[str] = None


@dataclass(frozen=True)
class Track:
    id: str
    net: str
    layer: str
    sx: float
    sy: float
    ex: float
    ey: float
    width: float

    @property
    def start(self) -> Point:
        return (self.sx, self.sy)

    @property
    def end(self) -> Point:
        return (self.ex, self.ey)

    @property
    def midpoint(self) -> Point:
        return ((self.sx + self.ex) * 0.5, (self.sy + self.ey) * 0.5)

    @property
    def length(self) -> float:
        return math.hypot(self.ex - self.sx, self.ey - self.sy)


@dataclass(frozen=True)
class Via:
    id: str
    net: str
    x: float
    y: float
    diameter: float
    drill: float
    antipad_mm: float
    start_layer: Optional[str] = None
    end_layer: Optional[str] = None

    @property
    def center(self) -> Point:
        return (self.x, self.y)

    @property
    def antipad_radius(self) -> float:
        return self.antipad_mm * 0.5


@dataclass(frozen=True)
class Pad:
    id: str
    net: str
    layer: str
    x: float
    y: float
    width: float
    height: float
    is_through_hole: bool = False
    comp: Optional[str] = None

    @property
    def center(self) -> Point:
        return (self.x, self.y)


@dataclass(frozen=True)
class DiffPair:
    name: str
    pos_net: str
    neg_net: str
    width_mm: Optional[float] = None
    spacing_mm: Optional[float] = None


@dataclass(frozen=True)
class Pour:
    id: str
    net: str
    layer: str
    polygons: List[Polygon]
    voids: List[Polygon] = field(default_factory=list)


@dataclass(frozen=True)
class Cutout:
    id: str
    polygon: Polygon
    layer: Optional[str] = None


@dataclass(frozen=True)
class Component:
    ref: str
    x: float
    y: float
    layer: str
    comp_type: Optional[str] = None
    value: Optional[str] = None
    nets: Tuple[str, ...] = ()

    @property
    def center(self) -> Point:
        return (self.x, self.y)


@dataclass(frozen=True)
class _P1Finding:
    rule: str
    severity: str  # "ERROR" | "WARN" | "INFO"
    message: str
    net: Optional[str] = None
    layer: Optional[str] = None
    location: Optional[Tuple[float, float]] = None
    details: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        loc = (
            [round(self.location[0], 4), round(self.location[1], 4)]
            if self.location is not None
            else None
        )
        return {
            "rule": self.rule,
            "severity": self.severity,
            "net": self.net,
            "layer": self.layer,
            "location": loc,
            "message": self.message,
            "details": self.details,
        }


@dataclass(frozen=True)
class _P1Config:
    sample_step_mm: float = 0.25
    stitching_cap_radius_mm: float = 2.54
    return_via_warn_mm: float = 2.54
    return_via_error_mm: float = 5.08
    diff_via_pair_max_mm: float = 2.5
    void_gap_width_mult: float = 1.5
    edge_clearance_mm: float = 0.5
    edge_h_mult: float = 3.0
    edge_error_mm: float = 0.25
    default_h_mm: float = 0.18
    antipad_cluster_gap_mm: float = 0.05
    antipad_trace_proximity_mm: float = 0.15
    antipad_cluster_warn_count: int = 3
    antipad_cluster_error_count: int = 4
    report_info: bool = False
    twenty_h_mult: float = 20.0
    twenty_h_max_inset_mm: float = 1.0


@dataclass
class BoardData:
    units_input: str
    unit_scale: float
    stackup: List[StackupLayer]
    tracks: List[Track]
    vias: List[Via]
    pads: List[Pad]
    diff_pairs: List[DiffPair]
    pours: List[Pour]
    board_outline: Optional[Polygon]
    cutouts: List[Cutout]
    components: List[Component]

    def diff_net_set(self) -> Set[str]:
        nets: Set[str] = set()
        for dp in self.diff_pairs:
            if dp.pos_net:
                nets.add(dp.pos_net)
            if dp.neg_net:
                nets.add(dp.neg_net)
        return nets

    def layer_by_name(self) -> Dict[str, StackupLayer]:
        out: Dict[str, StackupLayer] = {}
        for lyr in self.stackup:
            out[lyr.name] = lyr
            out[canonical_layer_name(lyr.name)] = lyr
        return out


# ---------------------------------------------------------------------------
# Net & layer helpers
# ---------------------------------------------------------------------------

def canonical_layer_name(name: Optional[str]) -> str:
    if not name:
        return ""
    low = name.strip().lower()
    if low in _LAYER_CANON:
        return _LAYER_CANON[low]
    return name.strip()


def is_ground_net(net: Optional[str]) -> bool:
    if not net:
        return False
    return bool(_GND_RE.match(net.strip()))


def is_power_net(net: Optional[str]) -> bool:
    if not net:
        return False
    n = net.strip()
    if is_ground_net(n):
        return False
    return bool(_PWR_RE.match(n))


def is_high_speed_net(net: Optional[str], diff_nets: Optional[Set[str]] = None) -> bool:
    if not net:
        return False
    if diff_nets and net in diff_nets:
        return True
    if is_ground_net(net):
        return False
    return bool(_HS_TOKEN_RE.search(net))


def is_capacitor(comp: Component) -> bool:
    if comp.comp_type and comp.comp_type.strip().lower() in ("capacitor", "cap", "c"):
        return True
    ref = comp.ref.strip()
    return len(ref) >= 2 and ref[0].upper() == "C" and ref[1].isdigit()


def _nets_match(a: Optional[str], b: Optional[str]) -> bool:
    if not a or not b:
        return False
    return a.strip().upper() == b.strip().upper()


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------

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
    px, py = pt
    ax, ay = a
    bx, by = b
    dx = bx - ax
    dy = by - ay
    len_sq = dx * dx + dy * dy
    if len_sq <= EPS:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / len_sq
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    cx = ax + t * dx
    cy = ay + t * dy
    return math.hypot(px - cx, py - cy)


def point_on_segment(pt: Point, a: Point, b: Point, tol: float = 1e-7) -> bool:
    return point_to_segment_distance(pt, a, b) <= tol


def _orient(a: Point, b: Point, c: Point) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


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


# ---------------------------------------------------------------------------
# Parsing & unit normalization
# ---------------------------------------------------------------------------

def _as_point(val: Any, scale: float) -> Point:
    if isinstance(val, dict):
        return (float(val["x"]) * scale, float(val["y"]) * scale)
    return (float(val[0]) * scale, float(val[1]) * scale)


def _as_polygon(raw: Any, scale: float) -> Polygon:
    pts = [_as_point(p, scale) for p in raw]
    # Remove duplicate closing vertex if identical to first
    if len(pts) > 2 and point_to_point_distance(pts[0], pts[-1]) <= 1e-9:
        pts = pts[:-1]
    return pts


def _detect_unit_scale(raw: Dict[str, Any]) -> Tuple[str, float]:
    units_raw = str(raw.get("units", "auto")).strip().lower()
    if units_raw == "mm":
        return ("mm", 1.0)
    if units_raw == "mil":
        return ("mil", MIL_TO_MM)

    # Auto-detect: if max absolute coordinate > 1000, assume mil
    max_coord = 0.0

    def _scan_num(v: Any) -> None:
        nonlocal max_coord
        if isinstance(v, (int, float)) and math.isfinite(v):
            max_coord = max(max_coord, abs(float(v)))

    for key in ("tracks", "lines"):
        for item in raw.get(key) or []:
            for k in ("sx", "sy", "ex", "ey", "x1", "y1", "x2", "y2"):
                _scan_num(item.get(k))
            for k in ("start", "end"):
                p = item.get(k)
                if isinstance(p, (list, tuple)) and len(p) >= 2:
                    _scan_num(p[0])
                    _scan_num(p[1])
                elif isinstance(p, dict):
                    _scan_num(p.get("x"))
                    _scan_num(p.get("y"))

    for item in raw.get("vias") or []:
        _scan_num(item.get("x"))
        _scan_num(item.get("y"))

    for item in raw.get("pads") or []:
        _scan_num(item.get("x"))
        _scan_num(item.get("y"))

    bo = raw.get("board_outline")
    if isinstance(bo, dict) and "bbox" in bo:
        for v in bo["bbox"]:
            _scan_num(v)
    elif isinstance(bo, list) and len(bo) == 4 and all(isinstance(v, (int, float)) for v in bo):
        for v in bo:
            _scan_num(v)
    elif isinstance(bo, list):
        for p in bo:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                _scan_num(p[0])
                _scan_num(p[1])

    for key in ("pours", "planes"):
        for item in raw.get(key) or []:
            if "bbox" in item and isinstance(item["bbox"], (list, tuple)):
                for v in item["bbox"]:
                    _scan_num(v)
            if "polygon" in item and isinstance(item["polygon"], list):
                for p in item["polygon"]:
                    if isinstance(p, (list, tuple)) and len(p) >= 2:
                        _scan_num(p[0])
                        _scan_num(p[1])

    if max_coord > 1000.0:
        return ("auto->mil", MIL_TO_MM)
    return ("auto->mm", 1.0)


def _infer_stackup(raw: Dict[str, Any], pours: Sequence[Pour], tracks: Sequence[Track]) -> List[StackupLayer]:
    raw_stackup = raw.get("stackup")
    if raw_stackup:
        layers: List[StackupLayer] = []
        # Pre-pass for z_mm and dielectric_below_mm
        raw_list = list(raw_stackup)
        n = len(raw_list)
        z_cursor = 0.0
        below_list: List[Optional[float]] = []
        z_list: List[Optional[float]] = []
        for idx, item in enumerate(raw_list):
            d_below = item.get("dielectric_below_mm")
            if d_below is None:
                d_below = item.get("thickness_mm")
            if d_below is None:
                d_below = item.get("height_mm")
            d_below_f = float(d_below) if d_below is not None else None
            below_list.append(d_below_f)

            z_val = item.get("z_mm")
            if z_val is not None:
                z_f = float(z_val)
                z_cursor = z_f
            else:
                z_f = z_cursor
            z_list.append(z_f)
            if d_below_f is not None:
                z_cursor += d_below_f

        # Fill missing dielectric_below_mm from adjacent z_mm if available
        for idx in range(n):
            if below_list[idx] is None and idx + 1 < n and z_list[idx] is not None and z_list[idx + 1] is not None:
                diff = abs(z_list[idx + 1] - z_list[idx])  # type: ignore[operator]
                if diff > 0:
                    below_list[idx] = diff

        for idx, item in enumerate(raw_list):
            name = canonical_layer_name(item.get("name", f"L{idx + 1}"))
            ltype = str(item.get("type", "signal")).strip().lower()
            if ltype not in ("signal", "plane", "mixed"):
                ltype = "plane" if ("plane" in ltype or "gnd" in ltype or "pwr" in ltype) else "signal"
            er_raw = item.get("er", 4.2)
            above = below_list[idx - 1] if idx > 0 else None
            net = item.get("net")
            layers.append(
                StackupLayer(
                    name=name,
                    layer_type=ltype,
                    index=idx,
                    z_mm=z_list[idx],
                    dielectric_below_mm=below_list[idx],
                    dielectric_above_mm=above,
                    er=float(er_raw) if er_raw is not None else 4.2,
                    net=str(net) if net else None,
                )
            )
        return layers

    # No explicit stackup: infer 2-layer or 4-layer stackup from observed layer names
    seen_layers: Set[str] = set()
    for t in tracks:
        if t.layer:
            seen_layers.add(canonical_layer_name(t.layer))
    for p in pours:
        if p.layer:
            seen_layers.add(canonical_layer_name(p.layer))

    has_inner = any(l in seen_layers for l in ("In1.Cu", "In2.Cu", "In3.Cu", "In4.Cu"))
    if has_inner:
        return [
            StackupLayer(name="Top", layer_type="signal", index=0, z_mm=0.0, dielectric_below_mm=0.18, dielectric_above_mm=None),
            StackupLayer(name="In1.Cu", layer_type="plane", index=1, z_mm=0.18, dielectric_below_mm=1.20, dielectric_above_mm=0.18),
            StackupLayer(name="In2.Cu", layer_type="plane", index=2, z_mm=1.38, dielectric_below_mm=0.18, dielectric_above_mm=1.20),
            StackupLayer(name="Bottom", layer_type="signal", index=3, z_mm=1.56, dielectric_below_mm=None, dielectric_above_mm=0.18),
        ]
    return [
        StackupLayer(name="Top", layer_type="signal", index=0, z_mm=0.0, dielectric_below_mm=1.50, dielectric_above_mm=None),
        StackupLayer(name="Bottom", layer_type="plane", index=1, z_mm=1.50, dielectric_below_mm=None, dielectric_above_mm=1.50),
    ]


def parse_board(raw: Dict[str, Any]) -> BoardData:
    units_input, scale = _detect_unit_scale(raw)

    # Tracks / lines
    tracks: List[Track] = []
    raw_tracks = list(raw.get("tracks") or []) + list(raw.get("lines") or [])
    for idx, item in enumerate(raw_tracks):
        if "start" in item and "end" in item:
            sx, sy = _as_point(item["start"], scale)
            ex, ey = _as_point(item["end"], scale)
        elif "sx" in item and "ex" in item:
            sx = float(item["sx"]) * scale
            sy = float(item["sy"]) * scale
            ex = float(item["ex"]) * scale
            ey = float(item["ey"]) * scale
        else:
            sx = float(item.get("x1", 0.0)) * scale
            sy = float(item.get("y1", 0.0)) * scale
            ex = float(item.get("x2", 0.0)) * scale
            ey = float(item.get("y2", 0.0)) * scale
        w_val = item.get("w")
        if w_val is None:
            w_val = item.get("width", 0.15)
        tracks.append(
            Track(
                id=str(item.get("id", f"T{idx}")),
                net=str(item.get("net", "")),
                layer=canonical_layer_name(str(item.get("layer", "Top"))),
                sx=sx,
                sy=sy,
                ex=ex,
                ey=ey,
                width=float(w_val) * scale,
            )
        )

    # Vias
    vias: List[Via] = []
    for idx, item in enumerate(raw.get("vias") or []):
        d_raw = item.get("d")
        if d_raw is None:
            d_raw = item.get("diameter", 0.45)
        d_mm = float(d_raw) * scale

        hole_raw = item.get("hole")
        if hole_raw is None:
            hole_raw = item.get("drill", d_mm * 0.5 / scale)
        hole_mm = float(hole_raw) * scale

        antipad_raw = item.get("antipad_mm")
        if antipad_raw is not None:
            antipad_mm = float(antipad_raw)
        elif item.get("antipad") is not None:
            antipad_mm = float(item["antipad"]) * scale
        else:
            antipad_mm = max(d_mm + 0.30, hole_mm + 0.50)

        start_l = item.get("start_layer")
        end_l = item.get("end_layer")
        span = item.get("layer_span")
        if (not start_l or not end_l) and isinstance(span, (list, tuple)) and len(span) >= 2:
            start_l, end_l = str(span[0]), str(span[1])

        vias.append(
            Via(
                id=str(item.get("id", f"V{idx}")),
                net=str(item.get("net", "")),
                x=float(item.get("x", 0.0)) * scale,
                y=float(item.get("y", 0.0)) * scale,
                diameter=d_mm,
                drill=hole_mm,
                antipad_mm=antipad_mm,
                start_layer=canonical_layer_name(start_l) if start_l else None,
                end_layer=canonical_layer_name(end_l) if end_l else None,
            )
        )

    # Pads
    pads: List[Pad] = []
    for idx, item in enumerate(raw.get("pads") or []):
        w_raw = item.get("w")
        if w_raw is None:
            w_raw = item.get("width", 0.5)
        h_raw = item.get("h")
        if h_raw is None:
            h_raw = item.get("height", w_raw)
        th_raw = item.get("th")
        if th_raw is None:
            th_raw = item.get("is_through_hole", False)
        comp = item.get("comp") or item.get("ref")
        pads.append(
            Pad(
                id=str(item.get("id", f"P{idx}")),
                net=str(item.get("net", "")),
                layer=canonical_layer_name(str(item.get("layer", "Top"))),
                x=float(item.get("x", 0.0)) * scale,
                y=float(item.get("y", 0.0)) * scale,
                width=float(w_raw) * scale,
                height=float(h_raw) * scale,
                is_through_hole=bool(th_raw),
                comp=str(comp) if comp else None,
            )
        )

    # Diff pairs
    diff_pairs: List[DiffPair] = []
    raw_dps = list(raw.get("diffPairs") or []) + list(raw.get("diff_pairs") or [])
    for idx, item in enumerate(raw_dps):
        pos = item.get("pos") or item.get("pos_net") or item.get("p") or ""
        neg = item.get("neg") or item.get("neg_net") or item.get("n") or ""
        diff_pairs.append(
            DiffPair(
                name=str(item.get("name", f"DP{idx}")),
                pos_net=str(pos),
                neg_net=str(neg),
                width_mm=float(item["width_mm"]) if item.get("width_mm") is not None else None,
                spacing_mm=float(item["spacing_mm"]) if item.get("spacing_mm") is not None else None,
            )
        )

    # Pours / planes
    pours: List[Pour] = []
    raw_pours = list(raw.get("pours") or []) + list(raw.get("planes") or [])
    for idx, item in enumerate(raw_pours):
        polys: List[Polygon] = []
        if item.get("polygons"):
            for ring in item["polygons"]:
                polys.append(_as_polygon(ring, scale))
        elif item.get("polygon"):
            polys.append(_as_polygon(item["polygon"], scale))
        elif item.get("bbox"):
            b = item["bbox"]
            polys.append(bbox_to_polygon([float(v) * scale for v in b]))

        voids: List[Polygon] = []
        for raw_void in list(item.get("voids") or []) + list(item.get("holes") or []):
            if isinstance(raw_void, dict) and "bbox" in raw_void:
                voids.append(bbox_to_polygon([float(v) * scale for v in raw_void["bbox"]]))
            elif isinstance(raw_void, list) and len(raw_void) == 4 and all(isinstance(v, (int, float)) for v in raw_void):
                voids.append(bbox_to_polygon([float(v) * scale for v in raw_void]))
            else:
                voids.append(_as_polygon(raw_void, scale))

        if polys:
            pours.append(
                Pour(
                    id=str(item.get("id", f"POUR{idx}")),
                    net=str(item.get("net", "")),
                    layer=canonical_layer_name(str(item.get("layer", "In1.Cu"))),
                    polygons=polys,
                    voids=voids,
                )
            )

    # Board outline
    board_outline: Optional[Polygon] = None
    raw_bo = raw.get("board_outline")
    if isinstance(raw_bo, dict):
        if "bbox" in raw_bo:
            board_outline = bbox_to_polygon([float(v) * scale for v in raw_bo["bbox"]])
        elif "polygon" in raw_bo:
            board_outline = _as_polygon(raw_bo["polygon"], scale)
    elif isinstance(raw_bo, list) and raw_bo:
        if len(raw_bo) == 4 and all(isinstance(v, (int, float)) for v in raw_bo):
            board_outline = bbox_to_polygon([float(v) * scale for v in raw_bo])
        else:
            board_outline = _as_polygon(raw_bo, scale)

    # Cutouts / slots
    cutouts: List[Cutout] = []
    raw_cutouts = list(raw.get("cutouts") or []) + list(raw.get("slots") or [])
    for idx, item in enumerate(raw_cutouts):
        layer_opt: Optional[str] = None
        if isinstance(item, dict):
            layer_opt = canonical_layer_name(item["layer"]) if item.get("layer") else None
            if "bbox" in item:
                poly = bbox_to_polygon([float(v) * scale for v in item["bbox"]])
            else:
                poly = _as_polygon(item["polygon"], scale)
            cid = str(item.get("id", f"CUT{idx}"))
        elif isinstance(item, list) and len(item) == 4 and all(isinstance(v, (int, float)) for v in item):
            poly = bbox_to_polygon([float(v) * scale for v in item])
            cid = f"CUT{idx}"
        else:
            poly = _as_polygon(item, scale)
            cid = f"CUT{idx}"
        if poly:
            cutouts.append(Cutout(id=cid, polygon=poly, layer=layer_opt))

    # Components / footprints
    components: List[Component] = []
    raw_comps = list(raw.get("components") or []) + list(raw.get("footprints") or [])
    # Build ref -> pad nets map so components without explicit nets can inherit from pads
    pad_nets_by_comp: Dict[str, Set[str]] = {}
    for pad in pads:
        if pad.comp and pad.net:
            pad_nets_by_comp.setdefault(pad.comp, set()).add(pad.net)

    for idx, item in enumerate(raw_comps):
        ref = str(item.get("ref") or item.get("id") or f"U{idx}")
        nets_set: Set[str] = set()
        if item.get("nets"):
            for n in item["nets"]:
                if n:
                    nets_set.add(str(n))
        if ref in pad_nets_by_comp:
            nets_set.update(pad_nets_by_comp[ref])
        components.append(
            Component(
                ref=ref,
                x=float(item.get("x", 0.0)) * scale,
                y=float(item.get("y", 0.0)) * scale,
                layer=canonical_layer_name(str(item.get("layer", "Top"))),
                comp_type=str(item["type"]) if item.get("type") else None,
                value=str(item["value"]) if item.get("value") else None,
                nets=tuple(sorted(nets_set)),
            )
        )

    stackup = _infer_stackup(raw, pours, tracks)

    return BoardData(
        units_input=units_input,
        unit_scale=scale,
        stackup=stackup,
        tracks=tracks,
        vias=vias,
        pads=pads,
        diff_pairs=diff_pairs,
        pours=pours,
        board_outline=board_outline,
        cutouts=cutouts,
        components=components,
    )


def load_board_json(path: str) -> BoardData:
    with open(path, "r", encoding="utf-8") as fh:
        raw = json.load(fh)
    return parse_board(raw)


# ---------------------------------------------------------------------------
# Stackup & plane lookup helpers
# ---------------------------------------------------------------------------

def _dielectric_between(a: StackupLayer, b: StackupLayer, stackup: Sequence[StackupLayer]) -> Optional[float]:
    if a.z_mm is not None and b.z_mm is not None:
        return abs(b.z_mm - a.z_mm)
    lo, hi = sorted((a.index, b.index))
    total = 0.0
    found_any = False
    for idx in range(lo, hi):
        d = stackup[idx].dielectric_below_mm
        if d is not None:
            total += d
            found_any = True
    return total if found_any else None


def adjacent_reference_layers(
    signal_layer: str,
    board: BoardData,
) -> List[Tuple[StackupLayer, Optional[float]]]:
    """Return adjacent reference plane layers sorted by dielectric distance (closest first)."""
    canon = canonical_layer_name(signal_layer)
    by_name = board.layer_by_name()
    if canon not in by_name:
        return []
    sig = by_name[canon]

    # Layers that have pours or are typed "plane"
    pour_layers = {canonical_layer_name(p.layer) for p in board.pours}
    candidates: List[Tuple[StackupLayer, Optional[float]]] = []
    for direction in (-1, 1):
        idx = sig.index + direction
        while 0 <= idx < len(board.stackup):
            lyr = board.stackup[idx]
            if lyr.layer_type == "plane" or canonical_layer_name(lyr.name) in pour_layers:
                h = _dielectric_between(sig, lyr, board.stackup)
                candidates.append((lyr, h))
                break
            idx += direction

    candidates.sort(key=lambda pair: (pair[1] if pair[1] is not None else math.inf, pair[0].index))
    return candidates


def _pours_on_layer(board: BoardData, layer: str) -> List[Pour]:
    canon = canonical_layer_name(layer)
    return [p for p in board.pours if canonical_layer_name(p.layer) == canon]


def _pour_at_point(pt: Point, pours_on_layer: Sequence[Pour], cutouts: Sequence[Cutout], layer: str) -> Optional[Pour]:
    if point_in_cutouts(pt, cutouts, layer):
        return None
    for pour in pours_on_layer:
        if point_in_pour(pt, pour):
            return pour
    return None


def _find_stitching_cap(
    pt: Point,
    net_a: str,
    net_b: str,
    components: Sequence[Component],
    radius_mm: float,
) -> Optional[Component]:
    best: Optional[Tuple[float, Component]] = None
    for comp in components:
        if not is_capacitor(comp):
            continue
        has_a = any(_nets_match(n, net_a) for n in comp.nets)
        has_b = any(_nets_match(n, net_b) for n in comp.nets)
        if not (has_a and has_b):
            continue
        d = point_to_point_distance(pt, comp.center)
        if d <= radius_mm + EPS:
            if best is None or d < best[0]:
                best = (d, comp)
    return best[1] if best is not None else None


# ---------------------------------------------------------------------------
# Check 1: reference_plane_split_crossing
# ---------------------------------------------------------------------------

def check_reference_plane_split_crossing(
    board: BoardData,
    config: _P1Config = _P1Config(),
) -> List[_P1Finding]:
    """Detect HS/clock/RF/diff-pair traces crossing plane splits, voids, or cutouts."""
    has_pour_geom = any(bool(p.polygons) for p in board.pours)
    if not has_pour_geom and not board.cutouts:
        return []

    diff_nets = board.diff_net_set()
    findings: List[_P1Finding] = []

    for track in sorted(board.tracks, key=lambda t: (t.net, t.layer, t.id)):
        critical = is_high_speed_net(track.net, diff_nets)
        if not critical:
            continue

        adj_layers = adjacent_reference_layers(track.layer, board)
        if not adj_layers:
            continue

        # Select primary reference layer: prefer closest layer that has pours; else closest layer
        ref_layer: Optional[StackupLayer] = None
        for lyr, _h in adj_layers:
            if _pours_on_layer(board, lyr.name):
                ref_layer = lyr
                break
        if ref_layer is None:
            ref_layer = adj_layers[0][0]

        pours_on_ref = _pours_on_layer(board, ref_layer.name)
        samples = sample_segment(track.start, track.end, config.sample_step_mm)
        if not samples:
            continue

        # Map each sample to matching Pour (or None if void/cutout/unpoured)
        matched: List[Optional[Pour]] = [
            _pour_at_point(pt, pours_on_ref, board.cutouts, ref_layer.name)
            for pt in samples
        ]

        # If there are no pours on the reference layer at all, only check cutout crossings
        if not pours_on_ref:
            cutout_flags = [point_in_cutouts(pt, board.cutouts, ref_layer.name) for pt in samples]
            step_len = track.length / max(1, len(samples) - 1)
            i = 0
            while i < len(cutout_flags):
                if cutout_flags[i]:
                    j = i
                    while j + 1 < len(cutout_flags) and cutout_flags[j + 1]:
                        j += 1
                    gap_len = (j - i) * step_len
                    if gap_len > config.void_gap_width_mult * track.width + EPS:
                        mid_pt = samples[(i + j) // 2]
                        findings.append(
                            _P1Finding(
                                rule="reference_plane_split_crossing",
                                severity="ERROR",
                                net=track.net,
                                layer=track.layer,
                                location=mid_pt,
                                message=(
                                    f"Track {track.id} ({track.net}) on {track.layer} crosses "
                                    f"cutout/slot gap of {gap_len:.2f} mm on {ref_layer.name}"
                                ),
                                details={
                                    "kind": "void_or_cutout_crossing",
                                    "track_id": track.id,
                                    "ref_layer": ref_layer.name,
                                    "gap_length_mm": round(gap_len, 4),
                                    "threshold_mm": round(config.void_gap_width_mult * track.width, 4),
                                },
                            )
                        )
                    i = j + 1
                else:
                    i += 1
            continue

        step_len = track.length / max(1, len(samples) - 1)

        # (a) Detect split-plane crossings between consecutive non-None pour regions
        prev_pour: Optional[Pour] = None
        prev_idx: int = -1
        for idx, pour in enumerate(matched):
            if pour is None:
                continue
            if prev_pour is not None and (pour.net != prev_pour.net or pour.id != prev_pour.id):
                cross_pt = (
                    (samples[prev_idx][0] + samples[idx][0]) * 0.5,
                    (samples[prev_idx][1] + samples[idx][1]) * 0.5,
                )
                cap = None
                if not _nets_match(prev_pour.net, pour.net):
                    cap = _find_stitching_cap(
                        cross_pt,
                        prev_pour.net,
                        pour.net,
                        board.components,
                        config.stitching_cap_radius_mm,
                    )
                if cap is not None:
                    severity = "WARN"
                    msg = (
                        f"Track {track.id} ({track.net}) crosses split plane "
                        f"{prev_pour.net}->{pour.net} on {ref_layer.name} "
                        f"(stitching cap {cap.ref} within {config.stitching_cap_radius_mm:.2f} mm)"
                    )
                    details: Dict[str, Any] = {
                        "kind": "split_plane_crossing",
                        "track_id": track.id,
                        "ref_layer": ref_layer.name,
                        "from_net": prev_pour.net,
                        "to_net": pour.net,
                        "from_pour_id": prev_pour.id,
                        "to_pour_id": pour.id,
                        "stitching_cap_ref": cap.ref,
                    }
                else:
                    severity = "ERROR" if critical else "WARN"
                    msg = (
                        f"Track {track.id} ({track.net}) crosses split plane "
                        f"{prev_pour.net}({prev_pour.id})->{pour.net}({pour.id}) on {ref_layer.name} "
                        f"with no stitching capacitor within {config.stitching_cap_radius_mm:.2f} mm"
                    )
                    details = {
                        "kind": "split_plane_crossing",
                        "track_id": track.id,
                        "ref_layer": ref_layer.name,
                        "from_net": prev_pour.net,
                        "to_net": pour.net,
                        "from_pour_id": prev_pour.id,
                        "to_pour_id": pour.id,
                        "stitching_cap_ref": None,
                    }
                findings.append(
                    _P1Finding(
                        rule="reference_plane_split_crossing",
                        severity=severity,
                        net=track.net,
                        layer=track.layer,
                        location=cross_pt,
                        message=msg,
                        details=details,
                    )
                )
            prev_pour = pour
            prev_idx = idx

        # (b) Detect void / cutout / unpoured gap crossings > 1.5 * trace_width
        i = 0
        while i < len(matched):
            if matched[i] is None:
                j = i
                while j + 1 < len(matched) and matched[j + 1] is None:
                    j += 1
                gap_len = (j - i) * step_len
                # Account for single isolated sample gap when step_len > 1.5 * width
                if i == j and i > 0 and j < len(matched) - 1:
                    gap_len = step_len
                if gap_len > config.void_gap_width_mult * track.width + EPS:
                    mid_pt = samples[(i + j) // 2]
                    is_cut = point_in_cutouts(mid_pt, board.cutouts, ref_layer.name)
                    findings.append(
                        _P1Finding(
                            rule="reference_plane_split_crossing",
                            severity="ERROR" if critical else "WARN",
                            net=track.net,
                            layer=track.layer,
                            location=mid_pt,
                            message=(
                                f"Track {track.id} ({track.net}) on {track.layer} crosses "
                                f"{'cutout' if is_cut else 'void/gap'} of {gap_len:.2f} mm on {ref_layer.name} "
                                f"(limit {config.void_gap_width_mult * track.width:.2f} mm)"
                            ),
                            details={
                                "kind": "void_or_cutout_crossing",
                                "track_id": track.id,
                                "ref_layer": ref_layer.name,
                                "gap_length_mm": round(gap_len, 4),
                                "threshold_mm": round(config.void_gap_width_mult * track.width, 4),
                                "in_cutout": is_cut,
                            },
                        )
                    )
                i = j + 1
            else:
                i += 1

    return findings


# ---------------------------------------------------------------------------
# Check 2: ref_plane_transition_return
# ---------------------------------------------------------------------------

def _via_connected_layers(via: Via, board: BoardData) -> List[str]:
    layers: Set[str] = set()
    tol = max(via.diameter * 0.5, 0.2) + 0.05
    for t in board.tracks:
        if not _nets_match(t.net, via.net):
            continue
        if (
            point_to_point_distance(via.center, t.start) <= tol
            or point_to_point_distance(via.center, t.end) <= tol
            or point_to_segment_distance(via.center, t.start, t.end) <= tol
        ):
            layers.add(canonical_layer_name(t.layer))
    if len(layers) < 2 and via.start_layer and via.end_layer:
        s = canonical_layer_name(via.start_layer)
        e = canonical_layer_name(via.end_layer)
        if s and e and s != e:
            layers.add(s)
            layers.add(e)
    by_name = board.layer_by_name()
    return sorted(
        layers,
        key=lambda ln: (by_name[ln].index if ln in by_name else 999, ln),
    )


def _ref_plane_net_for_layer(pt: Point, signal_layer: str, board: BoardData) -> Optional[str]:
    adj = adjacent_reference_layers(signal_layer, board)
    if not adj:
        return None
    for lyr, _h in adj:
        pours_on_ref = _pours_on_layer(board, lyr.name)
        if pours_on_ref:
            pour = _pour_at_point(pt, pours_on_ref, board.cutouts, lyr.name)
            if pour is not None and pour.net:
                return pour.net
        if lyr.net:
            return lyr.net
    return None


def _is_symmetric_return_pair(
    p_via: Via,
    n_via: Via,
    ret_vias: Sequence[Via],
) -> bool:
    if len(ret_vias) < 2:
        return False
    mx = (p_via.x + n_via.x) * 0.5
    my = (p_via.y + n_via.y) * 0.5
    vx = n_via.x - p_via.x
    vy = n_via.y - p_via.y
    vlen = math.hypot(vx, vy)
    if vlen <= EPS:
        return len(ret_vias) >= 2

    # Check opposite sides along the P-N axis (dot product) OR perpendicular axis (cross product)
    dots = [(rv.x - mx) * vx + (rv.y - my) * vy for rv in ret_vias]
    crosses = [(rv.x - mx) * vy - (rv.y - my) * vx for rv in ret_vias]
    has_pos_dot = any(d > EPS for d in dots)
    has_neg_dot = any(d < -EPS for d in dots)
    if has_pos_dot and has_neg_dot:
        return True
    has_pos_cross = any(c > EPS for c in crosses)
    has_neg_cross = any(c < -EPS for c in crosses)
    if has_pos_cross and has_neg_cross:
        return True
    return False


def check_ref_plane_transition_return(
    board: BoardData,
    config: _P1Config = _P1Config(),
) -> List[_P1Finding]:
    """Check return-path continuity for HS and diff-pair vias transitioning layers."""
    diff_nets = board.diff_net_set()
    dp_partner: Dict[str, Tuple[DiffPair, str]] = {}
    for dp in board.diff_pairs:
        dp_partner[dp.pos_net] = (dp, dp.neg_net)
        dp_partner[dp.neg_net] = (dp, dp.pos_net)

    hs_vias: List[Tuple[Via, List[str]]] = []
    for via in sorted(board.vias, key=lambda v: (v.net, v.id)):
        if not is_high_speed_net(via.net, diff_nets):
            continue
        conn = _via_connected_layers(via, board)
        if len(conn) >= 2:
            hs_vias.append((via, conn))

    findings: List[_P1Finding] = []
    handled_ids: Set[str] = set()

    # First pass: handle matched differential pair via pairs
    for via, conn in hs_vias:
        if via.id in handled_ids or via.net not in dp_partner:
            continue
        dp, partner_net = dp_partner[via.net]
        best_partner: Optional[Tuple[float, Via, List[str]]] = None
        for other, other_conn in hs_vias:
            if other.id in handled_ids or other.id == via.id:
                continue
            if not _nets_match(other.net, partner_net):
                continue
            d = point_to_point_distance(via.center, other.center)
            if d <= config.diff_via_pair_max_mm + EPS:
                if best_partner is None or d < best_partner[0]:
                    best_partner = (d, other, other_conn)

        if best_partner is None:
            continue

        partner = best_partner[1]
        handled_ids.add(via.id)
        handled_ids.add(partner.id)

        mid: Point = ((via.x + partner.x) * 0.5, (via.y + partner.y) * 0.5)
        ref_before = _ref_plane_net_for_layer(mid, conn[0], board)
        ref_after = _ref_plane_net_for_layer(mid, conn[-1], board)

        if ref_before and ref_after and not _nets_match(ref_before, ref_after):
            # Case B: Different-potential reference planes
            cap = _find_stitching_cap(mid, ref_before, ref_after, board.components, config.stitching_cap_radius_mm)
            if cap is None:
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="ERROR",
                        net=dp.name,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=mid,
                        message=(
                            f"Diff pair {dp.name} vias ({via.id}, {partner.id}) change reference "
                            f"plane {ref_before}->{ref_after} with no stitching cap within "
                            f"{config.stitching_cap_radius_mm:.2f} mm"
                        ),
                        details={
                            "kind": "missing_plane_stitching_cap",
                            "diff_pair": dp.name,
                            "via_ids": [via.id, partner.id],
                            "ref_before": ref_before,
                            "ref_after": ref_after,
                        },
                    )
                )
        else:
            # Case A: Same-potential reference plane (default to GND if unknown)
            ref_net = ref_before or ref_after or "GND"
            ret_vias = [
                rv
                for rv in board.vias
                if rv.id not in (via.id, partner.id)
                and (_nets_match(rv.net, ref_net) or (is_ground_net(ref_net) and is_ground_net(rv.net)))
                and point_to_point_distance(mid, rv.center) <= config.return_via_warn_mm + EPS
            ]
            if not ret_vias:
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="ERROR",
                        net=dp.name,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=mid,
                        message=(
                            f"Diff pair {dp.name} vias ({via.id}, {partner.id}) have 0 {ref_net} "
                            f"return vias within {config.return_via_warn_mm:.2f} mm"
                        ),
                        details={
                            "kind": "missing_return_via",
                            "diff_pair": dp.name,
                            "via_ids": [via.id, partner.id],
                            "ref_net": ref_net,
                            "return_via_count": 0,
                        },
                    )
                )
            elif not _is_symmetric_return_pair(via, partner, ret_vias):
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="WARN",
                        net=dp.name,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=mid,
                        message=(
                            f"Diff pair {dp.name} vias ({via.id}, {partner.id}) lack symmetric "
                            f"dual {ref_net} return vias within {config.return_via_warn_mm:.2f} mm "
                            f"(found {len(ret_vias)})"
                        ),
                        details={
                            "kind": "asymmetric_diff_return_vias",
                            "diff_pair": dp.name,
                            "via_ids": [via.id, partner.id],
                            "ref_net": ref_net,
                            "return_via_count": len(ret_vias),
                            "return_via_ids": sorted(rv.id for rv in ret_vias),
                        },
                    )
                )

    # Second pass: single-ended HS vias
    for via, conn in hs_vias:
        if via.id in handled_ids:
            continue
        ref_before = _ref_plane_net_for_layer(via.center, conn[0], board)
        ref_after = _ref_plane_net_for_layer(via.center, conn[-1], board)

        if ref_before and ref_after and not _nets_match(ref_before, ref_after):
            cap = _find_stitching_cap(
                via.center,
                ref_before,
                ref_after,
                board.components,
                config.stitching_cap_radius_mm,
            )
            if cap is None:
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="ERROR",
                        net=via.net,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=via.center,
                        message=(
                            f"Via {via.id} ({via.net}) changes reference plane "
                            f"{ref_before}->{ref_after} with no stitching cap within "
                            f"{config.stitching_cap_radius_mm:.2f} mm"
                        ),
                        details={
                            "kind": "missing_plane_stitching_cap",
                            "via_id": via.id,
                            "ref_before": ref_before,
                            "ref_after": ref_after,
                        },
                    )
                )
        else:
            ref_net = ref_before or ref_after or "GND"
            nearest_d = math.inf
            nearest_id: Optional[str] = None
            for rv in board.vias:
                if rv.id == via.id:
                    continue
                if not (_nets_match(rv.net, ref_net) or (is_ground_net(ref_net) and is_ground_net(rv.net))):
                    continue
                d = point_to_point_distance(via.center, rv.center)
                if d < nearest_d:
                    nearest_d = d
                    nearest_id = rv.id
            if nearest_d > config.return_via_error_mm + EPS:
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="ERROR",
                        net=via.net,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=via.center,
                        message=(
                            f"Via {via.id} ({via.net}) has no {ref_net} return via within "
                            f"{config.return_via_error_mm:.2f} mm"
                            + (f" (nearest {nearest_d:.2f} mm)" if math.isfinite(nearest_d) else "")
                        ),
                        details={
                            "kind": "missing_return_via",
                            "via_id": via.id,
                            "ref_net": ref_net,
                            "nearest_return_via_id": nearest_id,
                            "nearest_return_via_mm": round(nearest_d, 4) if math.isfinite(nearest_d) else None,
                        },
                    )
                )
            elif nearest_d > config.return_via_warn_mm + EPS:
                findings.append(
                    _P1Finding(
                        rule="ref_plane_transition_return",
                        severity="WARN",
                        net=via.net,
                        layer=f"{conn[0]}->{conn[-1]}",
                        location=via.center,
                        message=(
                            f"Via {via.id} ({via.net}) nearest {ref_net} return via ({nearest_id}) "
                            f"is {nearest_d:.2f} mm away (recommended <= {config.return_via_warn_mm:.2f} mm)"
                        ),
                        details={
                            "kind": "distant_return_via",
                            "via_id": via.id,
                            "ref_net": ref_net,
                            "nearest_return_via_id": nearest_id,
                            "nearest_return_via_mm": round(nearest_d, 4),
                        },
                    )
                )

    return findings


# ---------------------------------------------------------------------------
# Check 3: plane_edge_clearance (with optional 20H INFO check)
# ---------------------------------------------------------------------------

def check_plane_edge_clearance(
    board: BoardData,
    config: _P1Config = _P1Config(),
) -> List[_P1Finding]:
    """Check HS/clock/diff-pair trace clearance to reference plane edges and board outline."""
    diff_nets = board.diff_net_set()
    findings: List[_P1Finding] = []

    for track in sorted(board.tracks, key=lambda t: (t.net, t.layer, t.id)):
        if not is_high_speed_net(track.net, diff_nets):
            continue

        adj = adjacent_reference_layers(track.layer, board)
        h_mm = config.default_h_mm
        ref_layer: Optional[StackupLayer] = None
        if adj:
            for lyr, h in adj:
                if _pours_on_layer(board, lyr.name):
                    ref_layer = lyr
                    if h is not None and h > 0:
                        h_mm = h
                    break
            if ref_layer is None:
                ref_layer = adj[0][0]
                if adj[0][1] is not None and adj[0][1] > 0:
                    h_mm = adj[0][1]

        warn_mm = max(config.edge_h_mult * h_mm, config.edge_clearance_mm)
        err_mm = config.edge_error_mm

        # (a) Reference plane polygon edge clearance
        if ref_layer is not None:
            pours_on_ref = _pours_on_layer(board, ref_layer.name)
            if pours_on_ref:
                samples = sample_segment(track.start, track.end, config.sample_step_mm)
                outside_pt: Optional[Point] = None
                for pt in samples:
                    if not any(point_in_pour(pt, p) for p in pours_on_ref):
                        outside_pt = pt
                        break
                if outside_pt is not None:
                    findings.append(
                        _P1Finding(
                            rule="plane_edge_clearance",
                            severity="ERROR",
                            net=track.net,
                            layer=track.layer,
                            location=outside_pt,
                            message=(
                                f"Track {track.id} ({track.net}) extends outside reference plane "
                                f"on {ref_layer.name}"
                            ),
                            details={
                                "kind": "outside_reference_plane",
                                "track_id": track.id,
                                "ref_layer": ref_layer.name,
                                "h_mm": round(h_mm, 4),
                                "warn_threshold_mm": round(warn_mm, 4),
                            },
                        )
                    )
                else:
                    min_edge_d = math.inf
                    for pour in pours_on_ref:
                        for ring in pour.polygons:
                            d = segment_to_polygon_edge_distance(track.start, track.end, ring)
                            if d < min_edge_d:
                                min_edge_d = d
                    if min_edge_d < err_mm - EPS:
                        findings.append(
                            _P1Finding(
                                rule="plane_edge_clearance",
                                severity="ERROR",
                                net=track.net,
                                layer=track.layer,
                                location=track.midpoint,
                                message=(
                                    f"Track {track.id} ({track.net}) is {min_edge_d:.3f} mm from "
                                    f"{ref_layer.name} plane edge (< {err_mm:.2f} mm)"
                                ),
                                details={
                                    "kind": "reference_plane_edge",
                                    "track_id": track.id,
                                    "ref_layer": ref_layer.name,
                                    "clearance_mm": round(min_edge_d, 4),
                                    "h_mm": round(h_mm, 4),
                                    "warn_threshold_mm": round(warn_mm, 4),
                                },
                            )
                        )
                    elif min_edge_d < warn_mm - EPS:
                        findings.append(
                            _P1Finding(
                                rule="plane_edge_clearance",
                                severity="WARN",
                                net=track.net,
                                layer=track.layer,
                                location=track.midpoint,
                                message=(
                                    f"Track {track.id} ({track.net}) is {min_edge_d:.3f} mm from "
                                    f"{ref_layer.name} plane edge (recommended >= {warn_mm:.2f} mm, 3H)"
                                ),
                                details={
                                    "kind": "reference_plane_edge",
                                    "track_id": track.id,
                                    "ref_layer": ref_layer.name,
                                    "clearance_mm": round(min_edge_d, 4),
                                    "h_mm": round(h_mm, 4),
                                    "warn_threshold_mm": round(warn_mm, 4),
                                },
                            )
                        )

        # (b) Board outline clearance
        if board.board_outline is not None and len(board.board_outline) >= 3:
            outside_bo = (
                not point_in_polygon(track.start, board.board_outline)
                or not point_in_polygon(track.end, board.board_outline)
            )
            bo_d = segment_to_polygon_edge_distance(track.start, track.end, board.board_outline)
            if outside_bo or bo_d < err_mm - EPS:
                findings.append(
                    _P1Finding(
                        rule="plane_edge_clearance",
                        severity="ERROR",
                        net=track.net,
                        layer=track.layer,
                        location=track.midpoint,
                        message=(
                            f"Track {track.id} ({track.net}) "
                            + ("extends outside board outline" if outside_bo else f"is {bo_d:.3f} mm from board outline (< {err_mm:.2f} mm)")
                        ),
                        details={
                            "kind": "board_outline_edge",
                            "track_id": track.id,
                            "clearance_mm": 0.0 if outside_bo else round(bo_d, 4),
                            "h_mm": round(h_mm, 4),
                            "warn_threshold_mm": round(warn_mm, 4),
                        },
                    )
                )
            elif bo_d < warn_mm - EPS:
                findings.append(
                    _P1Finding(
                        rule="plane_edge_clearance",
                        severity="WARN",
                        net=track.net,
                        layer=track.layer,
                        location=track.midpoint,
                        message=(
                            f"Track {track.id} ({track.net}) is {bo_d:.3f} mm from board outline "
                            f"(recommended >= {warn_mm:.2f} mm, 3H)"
                        ),
                        details={
                            "kind": "board_outline_edge",
                            "track_id": track.id,
                            "clearance_mm": round(bo_d, 4),
                            "h_mm": round(h_mm, 4),
                            "warn_threshold_mm": round(warn_mm, 4),
                        },
                    )
                )

    # Optional 20H check (INFO only when report_info=True)
    if config.report_info:
        findings.extend(_check_twenty_h_rule(board, config))

    return findings


def _check_twenty_h_rule(board: BoardData, config: _P1Config) -> List[_P1Finding]:
    findings: List[_P1Finding] = []
    by_name = board.layer_by_name()
    gnd_pours = [p for p in board.pours if is_ground_net(p.net) and p.polygons]
    pwr_pours = [p for p in board.pours if is_power_net(p.net) and p.polygons]

    for gnd in sorted(gnd_pours, key=lambda p: (p.layer, p.id)):
        g_lyr = by_name.get(canonical_layer_name(gnd.layer))
        if g_lyr is None:
            continue
        for pwr in sorted(pwr_pours, key=lambda p: (p.layer, p.id)):
            p_lyr = by_name.get(canonical_layer_name(pwr.layer))
            if p_lyr is None or p_lyr.index == g_lyr.index:
                continue
            if abs(p_lyr.index - g_lyr.index) != 1:
                continue
            h_pg = _dielectric_between(g_lyr, p_lyr, board.stackup)
            if h_pg is None or h_pg <= 0:
                continue
            target_inset = min(config.twenty_h_mult * h_pg, config.twenty_h_max_inset_mm)
            g_ring = gnd.polygons[0]
            p_ring = pwr.polygons[0]
            extends_outside = any(not point_in_polygon(v, g_ring) for v in p_ring)
            if extends_outside:
                min_inset = -1.0
            else:
                min_inset = min(point_to_polygon_edge_distance(v, g_ring) for v in p_ring)
            if extends_outside or min_inset < target_inset - EPS:
                findings.append(
                    _P1Finding(
                        rule="plane_edge_clearance",
                        severity="INFO",
                        net=pwr.net,
                        layer=pwr.layer,
                        location=p_ring[0] if p_ring else None,
                        message=(
                            f"20H rule: PWR plane {pwr.net} ({pwr.layer}) "
                            + (
                                f"extends outside GND plane ({gnd.layer})"
                                if extends_outside
                                else f"inset is {min_inset:.3f} mm (< target {target_inset:.2f} mm)"
                            )
                        ),
                        details={
                            "kind": "twenty_h_rule",
                            "pwr_pour_id": pwr.id,
                            "gnd_pour_id": gnd.id,
                            "h_pwr_gnd_mm": round(h_pg, 4),
                            "target_inset_mm": round(target_inset, 4),
                            "actual_inset_mm": None if extends_outside else round(min_inset, 4),
                        },
                    )
                )
    return findings


# ---------------------------------------------------------------------------
# Check 4: antipad_slot_crossing
# ---------------------------------------------------------------------------

def _via_passes_through_layer(via: Via, layer_name: str, board: BoardData) -> bool:
    if not via.start_layer or not via.end_layer:
        return True  # assume through-hole via
    by_name = board.layer_by_name()
    s_lyr = by_name.get(canonical_layer_name(via.start_layer))
    e_lyr = by_name.get(canonical_layer_name(via.end_layer))
    t_lyr = by_name.get(canonical_layer_name(layer_name))
    if s_lyr is None or e_lyr is None or t_lyr is None:
        return True
    lo, hi = sorted((s_lyr.index, e_lyr.index))
    return lo <= t_lyr.index <= hi


def _cluster_antipads(vias: Sequence[Via], gap_mm: float) -> Tuple[List[List[Via]], List[Tuple[Via, Via]]]:
    n = len(vias)
    parent = list(range(n))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    spine_edges: List[Tuple[Via, Via]] = []
    for i in range(n):
        vi = vias[i]
        ri = vi.antipad_radius
        for j in range(i + 1, n):
            vj = vias[j]
            rj = vj.antipad_radius
            d = point_to_point_distance(vi.center, vj.center)
            if d <= ri + rj + gap_mm + EPS:
                union(i, j)
                spine_edges.append((vi, vj))

    groups: Dict[int, List[Via]] = {}
    for i in range(n):
        root = find(i)
        groups.setdefault(root, []).append(vias[i])

    clusters = [
        sorted(members, key=lambda v: v.id)
        for members in groups.values()
    ]
    clusters.sort(key=lambda grp: grp[0].id)
    return clusters, spine_edges


def check_antipad_slot_crossing(
    board: BoardData,
    config: _P1Config = _P1Config(),
) -> List[_P1Finding]:
    """Detect HS/diff-pair traces crossing merged anti-pad slots (>= 3 clustered vias)."""
    diff_nets = board.diff_net_set()
    findings: List[_P1Finding] = []

    # Group HS tracks by their primary adjacent reference layer
    tracks_by_ref_layer: Dict[str, List[Track]] = {}
    for track in sorted(board.tracks, key=lambda t: (t.net, t.layer, t.id)):
        if not is_high_speed_net(track.net, diff_nets):
            continue
        adj = adjacent_reference_layers(track.layer, board)
        if not adj:
            continue
        ref_layer = adj[0][0]
        tracks_by_ref_layer.setdefault(ref_layer.name, []).append(track)

    by_name = board.layer_by_name()
    for ref_layer_name in sorted(tracks_by_ref_layer.keys()):
        lyr = by_name.get(canonical_layer_name(ref_layer_name))
        pours_on_ref = _pours_on_layer(board, ref_layer_name)
        ref_nets: Set[str] = set()
        if lyr and lyr.net:
            ref_nets.add(lyr.net.upper())
        for p in pours_on_ref:
            if p.net:
                ref_nets.add(p.net.upper())

        # Collect all non-reference-net vias passing through this layer
        slot_vias = [
            v
            for v in board.vias
            if _via_passes_through_layer(v, ref_layer_name, board)
            and (
                (v.net.upper() not in ref_nets)
                if ref_nets
                else (not is_ground_net(v.net))
            )
        ]
        if len(slot_vias) < config.antipad_cluster_warn_count:
            continue

        clusters, spine_edges = _cluster_antipads(slot_vias, config.antipad_cluster_gap_mm)
        for cluster in clusters:
            if len(cluster) < config.antipad_cluster_warn_count:
                continue
            cluster_ids = {v.id for v in cluster}
            cluster_edges = [
                (a, b) for (a, b) in spine_edges if a.id in cluster_ids and b.id in cluster_ids
            ]

            for track in tracks_by_ref_layer[ref_layer_name]:
                hit_vias = [
                    v
                    for v in cluster
                    if point_to_segment_distance(v.center, track.start, track.end)
                    <= v.antipad_radius + config.antipad_trace_proximity_mm + EPS
                ]
                near_spine = any(
                    segments_intersect(track.start, track.end, a.center, b.center)
                    or point_to_segment_distance(a.center, track.start, track.end) <= a.antipad_radius + config.antipad_trace_proximity_mm
                    for a, b in cluster_edges
                )
                if len(hit_vias) >= 2 and near_spine:
                    severity = (
                        "ERROR"
                        if len(cluster) >= config.antipad_cluster_error_count
                        else "WARN"
                    )
                    cx = sum(v.x for v in hit_vias) / len(hit_vias)
                    cy = sum(v.y for v in hit_vias) / len(hit_vias)
                    findings.append(
                        _P1Finding(
                            rule="antipad_slot_crossing",
                            severity=severity,
                            net=track.net,
                            layer=track.layer,
                            location=(cx, cy),
                            message=(
                                f"Track {track.id} ({track.net}) crosses merged anti-pad slot "
                                f"of {len(cluster)} vias on {ref_layer_name} "
                                f"(intersects {len(hit_vias)} anti-pads)"
                            ),
                            details={
                                "track_id": track.id,
                                "ref_layer": ref_layer_name,
                                "cluster_size": len(cluster),
                                "cluster_via_ids": [v.id for v in cluster],
                                "crossed_via_ids": sorted(v.id for v in hit_vias),
                            },
                        )
                    )

    return findings


# ---------------------------------------------------------------------------
# Unified runner
# ---------------------------------------------------------------------------

def run_si_part1_checks(
    board: BoardData,
    config: _P1Config = _P1Config(),
) -> List[_P1Finding]:
    """Run all four SI Part 1 checks and return deterministically sorted findings."""
    findings: List[_P1Finding] = []
    findings.extend(check_reference_plane_split_crossing(board, config))
    findings.extend(check_ref_plane_transition_return(board, config))
    findings.extend(check_plane_edge_clearance(board, config))
    findings.extend(check_antipad_slot_crossing(board, config))

    if "esd_tvs_path_via_and_stub" in enabled:
        findings.extend(_check_esd_tvs_path_via_and_stub(board1, raw, cfg))
    if "isolation_barrier_and_hv_clearance" in enabled:
        findings.extend(_check_isolation_barrier_and_hv_clearance(board1, raw, cfg))
    if "kelvin_sense_noise_crossing" in enabled:
        findings.extend(_check_kelvin_sense_noise_crossing(board1, cfg))
    if "fiber_weave_skew_risk" in enabled:
        findings.extend(_check_fiber_weave_skew_risk(board1, cfg))

    sev_rank = {"ERROR": 0, "WARN": 1, "INFO": 2}
    findings.sort(
        key=lambda f: (
            sev_rank.get(f.severity, 9),
            f.rule,
            f.net or "",
            f.layer or "",
            round(f.location[0], 4) if f.location else 0.0,
            round(f.location[1], 4) if f.location else 0.0,
            f.message,
        )
    )
    return findings

# ---------------------------------------------------------------------------
# Constants & Patterns
# ---------------------------------------------------------------------------

SPEED_OF_LIGHT_MM_GHZ = 299.792458  # mm * GHz (i.e. c in m/s * 1e3 / 1e9)
MM_PER_MIL = 0.0254

CLOCK_PERIODIC_RE = re.compile(
    r"(?:CLK|SCK|SCLK|MCLK|XTAL|OSC|SW|PWM)",
    re.IGNORECASE,
)

HIGH_SPEED_NET_RE = re.compile(
    r"(?:DDR|DQS|USB|PCIE|HDMI|SATA|MIPI|ETH|SDIO|QSPI|RGMII|SGMII|SERDES|RF|ANT|"
    r"TX[PN_\d]|RX[PN_\d]|CLK|SCK|SCLK|MCLK|XTAL|OSC|PWM|SW)",
    re.IGNORECASE,
)

STRICT_SKEW_RE = re.compile(
    r"(?:USB3|USB_3|USB-3|SS[TXRX]|PCIE|HDMI|SATA|MIPI|DDR)",
    re.IGNORECASE,
)

POWER_GND_RE = re.compile(
    r"^(?:GND|AGND|DGND|PGND|SGND|VSS|VCC|VDD|VBAT|VBUS|PWR|POWER|"
    r"\+?\d+V\d*|\+?\d+\.\d+V|AVDD|DVDD|AVCC|DVCC|VPP|VEE|VREF|VIN|VOUT)"
    r"(?:$|[_A-Z0-9])",
    re.IGNORECASE,
)

SEVERITY_RANK = {"ERROR": 0, "WARN": 1, "INFO": 2}


# ---------------------------------------------------------------------------
# Data Models
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class _P2TrackSegment:
    x1: float
    y1: float
    x2: float
    y2: float
    width_mm: float
    layer: str
    net: str

    @property
    def length_mm(self) -> float:
        return math.hypot(self.x2 - self.x1, self.y2 - self.y1)


@dataclass(frozen=True)
class _P2Pad:
    x: float
    y: float
    layer: str
    net: str
    layers: Tuple[str, ...] = ()

    def on_layer(self, layer: str) -> bool:
        if self.layers:
            return layer in self.layers or "ALL" in self.layers or "*" in self.layers
        return self.layer == layer or self.layer.upper() in ("ALL", "MULTI", "*")


@dataclass(frozen=True)
class _P2Via:
    x: float
    y: float
    net: str
    drill_mm: float = 0.2
    diameter_mm: float = 0.45
    layer_span: str = "through"
    start_layer: str = ""
    end_layer: str = ""


@dataclass(frozen=True)
class _P2DiffPair:
    pos_net: str
    neg_net: str
    name: str = ""
    interface: str = ""


@dataclass(frozen=True)
class _P2StackupLayer:
    name: str
    z_mm: Optional[float] = None
    thickness_mm: float = 0.0
    dielectric_below_mm: float = 0.0
    er: Optional[float] = None
    layer_type: str = "copper"


@dataclass
class _P2BoardData:
    tracks: List[_P2TrackSegment] = field(default_factory=list)
    pads: List[_P2Pad] = field(default_factory=list)
    vias: List[_P2Via] = field(default_factory=list)
    diff_pairs: List[_P2DiffPair] = field(default_factory=list)
    stackup: List[_P2StackupLayer] = field(default_factory=list)
    pours_nets: Set[str] = field(default_factory=set)
    clock_nets: Set[str] = field(default_factory=set)
    hs_nets: Set[str] = field(default_factory=set)
    rf_nets: Set[str] = field(default_factory=set)


@dataclass
class _P2SIConfig:
    # Check 1: inter_net_crosstalk_spacing
    min_parallel_len_mm: float = 3.0
    pad_fanout_excl_mm: float = 1.5
    parallel_angle_deg: float = 15.0
    grid_cell_mm: float = 2.0
    diff_vs_clock_min_mm: float = 1.27       # 50 mil (TI SLLA414 §4.1)
    diff_vs_clock_error_mm: float = 0.762    # 30 mil
    diff_vs_clock_w_mult: float = 5.0        # 5W
    diff_vs_other_min_mm: float = 0.762      # 30 mil
    diff_vs_other_w_mult: float = 5.0        # 5W
    diff_vs_other_error_w_mult: float = 3.0  # 3W
    se_hs_3w_mult: float = 3.0               # 3W center-to-center => gap >= 2W

    # Check 2: via_stub_length
    stub_warn_mm: float = 0.381              # 15 mil (TI SLLA414 §4.5-4.6)
    stub_error_mm: float = 0.762             # 30 mil
    default_er_eff: float = 4.2
    via_connect_tol_mm: float = 0.05

    # Check 3: diff_pair_local_skew
    local_skew_max_mm: Optional[float] = None
    local_skew_hs_mm: float = 0.50           # USB3/PCIe/HDMI/SATA/MIPI/DDR
    local_skew_generic_mm: float = 2.50      # USB2/generic
    local_skew_sample_step_mm: float = 2.0
    endpoint_snap_mm: float = 0.05

    # Reporting
    report_info: bool = False


@dataclass(frozen=True)
class _P2Finding:
    check: str
    severity: str
    message: str
    nets: Tuple[str, ...] = ()
    layer: str = ""
    coord_mm: Optional[Tuple[float, float]] = None
    metrics: Dict[str, Any] = field(default_factory=dict)
    recommendation: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return {
            "check": self.check,
            "severity": self.severity,
            "message": self.message,
            "nets": list(self.nets),
            "layer": self.layer,
            "coord_mm": (
                [round(self.coord_mm[0], 4), round(self.coord_mm[1], 4)]
                if self.coord_mm is not None
                else None
            ),
            "metrics": self.metrics,
            "recommendation": self.recommendation,
        }


@dataclass
class _P2SIReport:
    findings: List[_P2Finding]
    checks_run: List[str]

    @property
    def summary(self) -> Dict[str, int]:
        counts = {"ERROR": 0, "WARN": 0, "INFO": 0}
        for f in self.findings:
            if f.severity in counts:
                counts[f.severity] += 1
        counts["TOTAL"] = len(self.findings)
        return counts

    def to_dict(self) -> Dict[str, Any]:
        return {
            "checks_run": list(self.checks_run),
            "summary": self.summary,
            "findings": [f.to_dict() for f in self.findings],
        }


# ---------------------------------------------------------------------------
# Net Classification Helpers
# ---------------------------------------------------------------------------

def _is_power_or_gnd_net(net: str, board: _P2BoardData) -> bool:
    if not net:
        return True
    if net in board.pours_nets:
        return True
    return bool(POWER_GND_RE.match(net.strip()))


def _is_clock_or_periodic_net(net: str, board: _P2BoardData) -> bool:
    if net in board.clock_nets:
        return True
    return bool(CLOCK_PERIODIC_RE.search(net))


def _diff_pair_map(board: _P2BoardData) -> Dict[str, int]:
    mapping: Dict[str, int] = {}
    for idx, dp in enumerate(board.diff_pairs):
        mapping[dp.pos_net] = idx
        mapping[dp.neg_net] = idx
    return mapping


def _is_hs_or_rf_or_clock_net(net: str, board: _P2BoardData, dp_map: Dict[str, int]) -> bool:
    if net in dp_map:
        return True
    if net in board.clock_nets or net in board.hs_nets or net in board.rf_nets:
        return True
    return bool(HIGH_SPEED_NET_RE.search(net))


# ---------------------------------------------------------------------------
# Check 1: inter_net_crosstalk_spacing
# ---------------------------------------------------------------------------

def _point_near_same_net_pad(
    x: float,
    y: float,
    layer: str,
    net: str,
    pads_by_net_layer: Dict[Tuple[str, str], List[Tuple[float, float]]],
    pads_by_net_all: Dict[str, List[Tuple[float, float]]],
    radius_mm: float,
) -> bool:
    r2 = radius_mm * radius_mm
    for px, py in pads_by_net_layer.get((net, layer), ()):
        if (x - px) ** 2 + (y - py) ** 2 <= r2:
            return True
    for px, py in pads_by_net_all.get(net, ()):
        if (x - px) ** 2 + (y - py) ** 2 <= r2:
            return True
    return False


def _segment_pair_overlap(
    s1: _P2TrackSegment,
    s2: _P2TrackSegment,
    angle_tol_deg: float,
) -> Optional[Tuple[float, float, Tuple[float, float]]]:
    """Return (L_par, d_cc, overlap_midpoint) if near-parallel and overlapping."""
    dx1, dy1 = s1.x2 - s1.x1, s1.y2 - s1.y1
    dx2, dy2 = s2.x2 - s2.x1, s2.y2 - s2.y1
    l1 = math.hypot(dx1, dy1)
    l2 = math.hypot(dx2, dy2)
    if l1 <= 1e-9 or l2 <= 1e-9:
        return None

    ux1, uy1 = dx1 / l1, dy1 / l1
    ux2, uy2 = dx2 / l2, dy2 / l2
    cos_a = max(0.0, min(1.0, abs(ux1 * ux2 + uy1 * uy2)))
    angle_deg = math.degrees(math.acos(cos_a))
    if angle_deg > angle_tol_deg:
        return None

    # Project s2 endpoints onto s1's local frame (origin at s1 start)
    rx1, ry1 = s2.x1 - s1.x1, s2.y1 - s1.y1
    rx2, ry2 = s2.x2 - s1.x1, s2.y2 - s1.y1
    t2a = rx1 * ux1 + ry1 * uy1
    t2b = rx2 * ux1 + ry2 * uy1
    n2a = -rx1 * uy1 + ry1 * ux1
    n2b = -rx2 * uy1 + ry2 * ux1

    t_lo = max(0.0, min(t2a, t2b))
    t_hi = min(l1, max(t2a, t2b))
    l_par = t_hi - t_lo
    if l_par <= 0.0:
        return None

    t_mid = 0.5 * (t_lo + t_hi)
    # Interpolate s2's signed perpendicular offset at t_mid
    dt = t2b - t2a
    if abs(dt) > 1e-9:
        frac = (t_mid - t2a) / dt
        frac = max(0.0, min(1.0, frac))
        n_mid = n2a + frac * (n2b - n2a)
    else:
        n_mid = 0.5 * (n2a + n2b)

    d_cc = abs(n_mid)
    mx1 = s1.x1 + t_mid * ux1
    my1 = s1.y1 + t_mid * uy1
    mx2 = mx1 - n_mid * uy1
    my2 = my1 + n_mid * ux1
    midpoint = (0.5 * (mx1 + mx2), 0.5 * (my1 + my2))
    return l_par, d_cc, midpoint


def inter_net_crosstalk_spacing(
    board: _P2BoardData,
    config: Optional[_P2SIConfig] = None,
) -> List[_P2Finding]:
    """Check same-layer parallel inter-net trace clearance (TI SLLA414 §4.1, 3W/5W)."""
    cfg = config or _P2SIConfig()
    dp_map = _diff_pair_map(board)

    # Index pads for fast fanout exclusion
    pads_by_net_layer: Dict[Tuple[str, str], List[Tuple[float, float]]] = defaultdict(list)
    pads_by_net_all: Dict[str, List[Tuple[float, float]]] = defaultdict(list)
    for p in board.pads:
        if p.layers or p.layer.upper() in ("ALL", "MULTI", "*"):
            if p.layers:
                for ly in p.layers:
                    if ly.upper() in ("ALL", "*"):
                        pads_by_net_all[p.net].append((p.x, p.y))
                    else:
                        pads_by_net_layer[(p.net, ly)].append((p.x, p.y))
            else:
                pads_by_net_all[p.net].append((p.x, p.y))
        else:
            pads_by_net_layer[(p.net, p.layer)].append((p.x, p.y))

    # Group eligible signal segments by layer
    segs_by_layer: Dict[str, List[_P2TrackSegment]] = defaultdict(list)
    for seg in board.tracks:
        if seg.length_mm <= 1e-6:
            continue
        if _is_power_or_gnd_net(seg.net, board):
            continue
        segs_by_layer[seg.layer].append(seg)

    findings: List[_P2Finding] = []
    cell = max(0.5, cfg.grid_cell_mm)

    for layer in sorted(segs_by_layer.keys()):
        segs = segs_by_layer[layer]
        if len(segs) < 2:
            continue

        # Determine conservative search expansion margin for spatial grid
        max_w = max(s.width_mm for s in segs)
        margin = max(
            cfg.diff_vs_clock_min_mm,
            cfg.diff_vs_other_min_mm,
            cfg.diff_vs_clock_w_mult * max_w,
            cfg.se_hs_3w_mult * max_w,
        ) + max_w

        grid: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        for idx, s in enumerate(segs):
            gx_min = int(math.floor((min(s.x1, s.x2) - margin) / cell))
            gx_max = int(math.floor((max(s.x1, s.x2) + margin) / cell))
            gy_min = int(math.floor((min(s.y1, s.y2) - margin) / cell))
            gy_max = int(math.floor((max(s.y1, s.y2) + margin) / cell))
            for gx in range(gx_min, gx_max + 1):
                for gy in range(gy_min, gy_max + 1):
                    grid[(gx, gy)].append(idx)

        seen_pairs: Set[Tuple[int, int]] = set()
        for bucket in grid.values():
            n_b = len(bucket)
            if n_b < 2:
                continue
            for bi in range(n_b):
                i = bucket[bi]
                s1 = segs[i]
                for bj in range(bi + 1, n_b):
                    j = bucket[bj]
                    pair_key = (i, j) if i < j else (j, i)
                    if pair_key in seen_pairs:
                        continue
                    seen_pairs.add(pair_key)

                    s2 = segs[j]
                    if s1.net == s2.net:
                        continue

                    # Skip P/N of the same differential pair
                    dp1 = dp_map.get(s1.net)
                    dp2 = dp_map.get(s2.net)
                    if dp1 is not None and dp1 == dp2:
                        continue

                    overlap = _segment_pair_overlap(s1, s2, cfg.parallel_angle_deg)
                    if overlap is None:
                        continue
                    l_par, d_cc, mid = overlap
                    if l_par < cfg.min_parallel_len_mm:
                        continue

                    # _P2Pad-fanout exclusion zone around same-net pads
                    if cfg.pad_fanout_excl_mm > 0.0:
                        if _point_near_same_net_pad(
                            mid[0], mid[1], layer, s1.net,
                            pads_by_net_layer, pads_by_net_all, cfg.pad_fanout_excl_mm,
                        ) or _point_near_same_net_pad(
                            mid[0], mid[1], layer, s2.net,
                            pads_by_net_layer, pads_by_net_all, cfg.pad_fanout_excl_mm,
                        ):
                            continue

                    w_max = max(s1.width_mm, s2.width_mm)
                    gap = d_cc - 0.5 * (s1.width_mm + s2.width_mm)

                    is_dp1 = dp1 is not None
                    is_dp2 = dp2 is not None
                    is_clk1 = _is_clock_or_periodic_net(s1.net, board)
                    is_clk2 = _is_clock_or_periodic_net(s2.net, board)
                    is_hs1 = _is_hs_or_rf_or_clock_net(s1.net, board, dp_map)
                    is_hs2 = _is_hs_or_rf_or_clock_net(s2.net, board, dp_map)

                    severity: Optional[str] = None
                    rule_name = ""
                    req_gap = 0.0

                    if (is_dp1 and is_clk2) or (is_dp2 and is_clk1):
                        rule_name = "diff_vs_clock_5W_50mil"
                        req_gap = max(cfg.diff_vs_clock_w_mult * w_max, cfg.diff_vs_clock_min_mm)
                        if gap < req_gap:
                            severity = "ERROR" if gap < cfg.diff_vs_clock_error_mm else "WARN"
                    elif is_dp1 or is_dp2:
                        rule_name = "diff_vs_signal_5W_30mil"
                        req_gap = max(cfg.diff_vs_other_w_mult * w_max, cfg.diff_vs_other_min_mm)
                        if gap < req_gap:
                            severity = "ERROR" if gap < cfg.diff_vs_other_error_w_mult * w_max else "WARN"
                    elif is_hs1 or is_hs2:
                        rule_name = "se_hs_3W"
                        req_gap = (cfg.se_hs_3w_mult - 1.0) * w_max  # d_cc >= 3W => gap >= 2W
                        if gap < req_gap:
                            severity = "WARN"

                    if severity is None:
                        continue

                    nets_sorted = tuple(sorted((s1.net, s2.net)))
                    findings.append(
                        _P2Finding(
                            check="inter_net_crosstalk_spacing",
                            severity=severity,
                            message=(
                                f"{nets_sorted[0]} vs {nets_sorted[1]} on {layer}: "
                                f"gap {gap:.3f} mm < {req_gap:.3f} mm ({rule_name}) "
                                f"over {l_par:.2f} mm parallel run"
                            ),
                            nets=nets_sorted,
                            layer=layer,
                            coord_mm=mid,
                            metrics={
                                "rule": rule_name,
                                "gap_mm": round(gap, 4),
                                "required_gap_mm": round(req_gap, 4),
                                "center_to_center_mm": round(d_cc, 4),
                                "parallel_len_mm": round(l_par, 4),
                                "w_max_mm": round(w_max, 4),
                            },
                            recommendation=(
                                f"Increase edge-to-edge clearance between {nets_sorted[0]} and "
                                f"{nets_sorted[1]} to >= {req_gap:.3f} mm or reduce parallel overlap "
                                f"below {cfg.min_parallel_len_mm:.1f} mm."
                            ),
                        )
                    )

    findings.sort(
        key=lambda f: (
            SEVERITY_RANK.get(f.severity, 9),
            f.layer,
            f.nets,
            f.metrics.get("gap_mm", 0.0),
            f.coord_mm or (0.0, 0.0),
        )
    )
    return findings


# ---------------------------------------------------------------------------
# Check 2: via_stub_length
# ---------------------------------------------------------------------------

def _resolve_stackup_z(
    stackup: Sequence[_P2StackupLayer],
    default_er_eff: float,
) -> Tuple[Dict[str, float], float, float, float]:
    """Return (layer_z_mm, z_top, z_bottom, er_eff) or empty dict if insufficient data."""
    if not stackup:
        return {}, 0.0, 0.0, default_er_eff

    er_values = [ly.er for ly in stackup if ly.er is not None and ly.er > 0]
    er_eff = sum(er_values) / len(er_values) if er_values else default_er_eff

    has_explicit_z = any(ly.z_mm is not None for ly in stackup)
    layer_z: Dict[str, float] = {}

    if has_explicit_z:
        for ly in stackup:
            if ly.z_mm is not None and ly.layer_type.lower() in ("copper", "signal", "plane", ""):
                layer_z[ly.name] = float(ly.z_mm)
    else:
        has_thickness = any(
            (ly.thickness_mm > 0.0 or ly.dielectric_below_mm > 0.0) for ly in stackup
        )
        if not has_thickness:
            return {}, 0.0, 0.0, er_eff
        z_cur = 0.0
        for ly in stackup:
            lt = ly.layer_type.lower()
            if lt in ("copper", "signal", "plane", ""):
                layer_z[ly.name] = z_cur + 0.5 * ly.thickness_mm
                z_cur += ly.thickness_mm + ly.dielectric_below_mm
            else:
                z_cur += ly.thickness_mm + ly.dielectric_below_mm

    if len(layer_z) < 2:
        return {}, 0.0, 0.0, er_eff

    z_vals = list(layer_z.values())
    return layer_z, min(z_vals), max(z_vals), er_eff


def _is_through_via(via: _P2Via, top_layer: str, bottom_layer: str) -> bool:
    span = via.layer_span.strip().lower()
    if span == "through":
        return True
    if via.start_layer and via.end_layer:
        ends = {via.start_layer, via.end_layer}
        if ends == {top_layer, bottom_layer}:
            return True
    return False


def _point_to_segment_dist(
    px: float, py: float, x1: float, y1: float, x2: float, y2: float
) -> float:
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def via_stub_length(
    board: _P2BoardData,
    config: Optional[_P2SIConfig] = None,
) -> List[_P2Finding]:
    """Check through-hole via unused stub length and quarter-wave resonance."""
    cfg = config or _P2SIConfig()
    layer_z, z_top, z_bottom, er_eff = _resolve_stackup_z(board.stackup, cfg.default_er_eff)

    if not layer_z:
        if cfg.report_info:
            return [
                _P2Finding(
                    check="via_stub_length",
                    severity="INFO",
                    message="Skipped via_stub_length: no stackup Z-height or thickness data provided.",
                    recommendation="Provide stackup layers with z_mm or thickness_mm/dielectric_below_mm.",
                )
            ]
        return []

    sorted_layers = sorted(layer_z.items(), key=lambda kv: kv[1])
    top_layer = sorted_layers[0][0]
    bottom_layer = sorted_layers[-1][0]

    dp_map = _diff_pair_map(board)

    tracks_by_net: Dict[str, List[_P2TrackSegment]] = defaultdict(list)
    for t in board.tracks:
        if t.layer in layer_z:
            tracks_by_net[t.net].append(t)

    pads_by_net: Dict[str, List[_P2Pad]] = defaultdict(list)
    for p in board.pads:
        pads_by_net[p.net].append(p)

    findings: List[_P2Finding] = []
    for via in board.vias:
        if not _is_hs_or_rf_or_clock_net(via.net, board, dp_map):
            continue
        if _is_power_or_gnd_net(via.net, board):
            continue
        if not _is_through_via(via, top_layer, bottom_layer):
            continue

        connect_r = 0.5 * max(via.diameter_mm, via.drill_mm) + cfg.via_connect_tol_mm
        connected: Set[str] = set()

        for t in tracks_by_net.get(via.net, ()):
            d = _point_to_segment_dist(via.x, via.y, t.x1, t.y1, t.x2, t.y2)
            if d <= connect_r + 0.5 * t.width_mm:
                connected.add(t.layer)

        for p in pads_by_net.get(via.net, ()):
            if math.hypot(via.x - p.x, via.y - p.y) <= connect_r:
                for ly in layer_z:
                    if p.on_layer(ly):
                        connected.add(ly)

        if len(connected) < 2:
            continue

        z_min = min(layer_z[ly] for ly in connected)
        z_max = max(layer_z[ly] for ly in connected)
        stub_top = max(0.0, z_min - z_top)
        stub_bottom = max(0.0, z_bottom - z_max)
        stub_len_mm = max(stub_top, stub_bottom)

        if stub_len_mm <= cfg.stub_warn_mm:
            continue

        stub_len_mil = stub_len_mm / MM_PER_MIL
        f_res_ghz = SPEED_OF_LIGHT_MM_GHZ / (4.0 * stub_len_mm * math.sqrt(er_eff))
        severity = "ERROR" if stub_len_mm > cfg.stub_error_mm else "WARN"
        stub_side = "top" if stub_top >= stub_bottom else "bottom"

        findings.append(
            _P2Finding(
                check="via_stub_length",
                severity=severity,
                message=(
                    f"_P2Via on {via.net} at ({via.x:.2f}, {via.y:.2f}) has "
                    f"{stub_len_mm:.3f} mm ({stub_len_mil:.1f} mil) {stub_side} stub "
                    f"(f_res ~ {f_res_ghz:.2f} GHz, connected {sorted(connected)})"
                ),
                nets=(via.net,),
                layer=f"{top_layer}-{bottom_layer}",
                coord_mm=(via.x, via.y),
                metrics={
                    "stub_len_mm": round(stub_len_mm, 4),
                    "stub_len_mil": round(stub_len_mil, 2),
                    "f_res_ghz": round(f_res_ghz, 3),
                    "er_eff": round(er_eff, 3),
                    "connected_layers": sorted(connected),
                    "stub_side": stub_side,
                },
                recommendation=(
                    "Recommend back-drilling, switching to a blind/buried via, or "
                    "routing to an outer layer to keep stub <= 0.381 mm (15 mil)."
                ),
            )
        )

    findings.sort(
        key=lambda f: (
            SEVERITY_RANK.get(f.severity, 9),
            -f.metrics.get("stub_len_mm", 0.0),
            f.nets,
            f.coord_mm or (0.0, 0.0),
        )
    )
    return findings


# ---------------------------------------------------------------------------
# Check 3: diff_pair_local_skew
# ---------------------------------------------------------------------------

def _reconstruct_ordered_path(
    tracks: Sequence[_P2TrackSegment],
    vias: Sequence[_P2Via],
    snap_mm: float,
) -> Tuple[List[Tuple[float, float]], List[float]]:
    """Reconstruct an ordered 2D polyline (vertices, cumulative_lengths) for one net."""
    if not tracks:
        return [], []

    # Snap endpoint coordinates into nodes
    nodes: List[Tuple[float, float]] = []

    def get_node(x: float, y: float) -> int:
        for idx, (nx, ny) in enumerate(nodes):
            if math.hypot(x - nx, y - ny) <= snap_mm:
                return idx
        nodes.append((x, y))
        return len(nodes) - 1

    adj: Dict[int, List[Tuple[int, float]]] = defaultdict(list)
    for t in tracks:
        if t.length_mm <= 1e-6:
            continue
        u = get_node(t.x1, t.y1)
        v = get_node(t.x2, t.y2)
        if u == v:
            continue
        adj[u].append((v, t.length_mm))
        adj[v].append((u, t.length_mm))

    # Connect nearby nodes that share a via on this net (e.g. layer transitions)
    for via in vias:
        near = [
            idx
            for idx, (nx, ny) in enumerate(nodes)
            if math.hypot(via.x - nx, via.y - ny) <= max(snap_mm, 0.5 * via.diameter_mm)
        ]
        for a_i in range(len(near)):
            for b_i in range(a_i + 1, len(near)):
                u, v = near[a_i], near[b_i]
                if not any(nb == v for nb, _ in adj[u]):
                    adj[u].append((v, 0.0))
                    adj[v].append((u, 0.0))

    if not adj:
        return [], []

    # Pick degree-1 endpoints as candidate starts; fall back to sorted nodes
    endpoints = sorted(
        [n for n, nbs in adj.items() if len(nbs) == 1],
        key=lambda n: (nodes[n][0], nodes[n][1]),
    )
    if not endpoints:
        endpoints = sorted(adj.keys(), key=lambda n: (nodes[n][0], nodes[n][1]))

    # Walk from each candidate endpoint to find the longest simple path
    best_path: List[int] = []
    best_len = -1.0

    def walk_longest(start: int) -> Tuple[List[int], float]:
        # Fast greedy walk with preference for unvisited longest continuation
        path = [start]
        visited = {start}
        total = 0.0
        cur = start
        while True:
            cands = [(nb, w) for nb, w in adj[cur] if nb not in visited]
            if not cands:
                break
            # Prefer continuing straight along the longest branch if branching
            cands.sort(key=lambda item: (-item[1], nodes[item[0]][0], nodes[item[0]][1]))
            nxt, w = cands[0]
            visited.add(nxt)
            path.append(nxt)
            total += w
            cur = nxt
        return path, total

    for ep in endpoints[:8]:  # bounded for performance on heavily branched nets
        p, length = walk_longest(ep)
        if length > best_len:
            best_len = length
            best_path = p

    if len(best_path) < 2:
        return [], []

    verts = [nodes[i] for i in best_path]
    cum_lens = [0.0]
    for i in range(1, len(verts)):
        d = math.hypot(verts[i][0] - verts[i - 1][0], verts[i][1] - verts[i - 1][1])
        cum_lens.append(cum_lens[-1] + d)
    return verts, cum_lens


def _sample_polyline(
    verts: Sequence[Tuple[float, float]],
    cum_lens: Sequence[float],
    step_mm: float,
) -> List[Tuple[float, float, float]]:
    """Return list of (x, y, cum_len) sampled along polyline every step_mm."""
    total = cum_lens[-1]
    if total <= 1e-6:
        return [(verts[0][0], verts[0][1], 0.0)]

    samples: List[Tuple[float, float, float]] = []
    s = 0.0
    seg_idx = 0
    while s <= total:
        while seg_idx < len(cum_lens) - 2 and cum_lens[seg_idx + 1] < s:
            seg_idx += 1
        s0, s1 = cum_lens[seg_idx], cum_lens[seg_idx + 1]
        ds = s1 - s0
        frac = (s - s0) / ds if ds > 1e-9 else 0.0
        x = verts[seg_idx][0] + frac * (verts[seg_idx + 1][0] - verts[seg_idx][0])
        y = verts[seg_idx][1] + frac * (verts[seg_idx + 1][1] - verts[seg_idx][1])
        samples.append((x, y, s))
        s += step_mm

    if samples[-1][2] < total - 1e-6:
        samples.append((verts[-1][0], verts[-1][1], total))
    return samples


def _project_point_to_polyline_cumlen(
    px: float,
    py: float,
    verts: Sequence[Tuple[float, float]],
    cum_lens: Sequence[float],
) -> float:
    """Return cumulative arc length at the closest point on the polyline to (px, py)."""
    best_d2 = float("inf")
    best_s = 0.0
    for i in range(len(verts) - 1):
        x1, y1 = verts[i]
        x2, y2 = verts[i + 1]
        dx, dy = x2 - x1, y2 - y1
        l2 = dx * dx + dy * dy
        if l2 <= 1e-12:
            t = 0.0
        else:
            t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
        cx = x1 + t * dx
        cy = y1 + t * dy
        d2 = (px - cx) ** 2 + (py - cy) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_s = cum_lens[i] + t * (cum_lens[i + 1] - cum_lens[i])
    return best_s


def _local_skew_threshold_mm(dp: _P2DiffPair, config: _P2SIConfig) -> float:
    if config.local_skew_max_mm is not None:
        return config.local_skew_max_mm
    label = f"{dp.interface} {dp.name} {dp.pos_net} {dp.neg_net}"
    if STRICT_SKEW_RE.search(label):
        return config.local_skew_hs_mm
    return config.local_skew_generic_mm


def diff_pair_local_skew(
    board: _P2BoardData,
    config: Optional[_P2SIConfig] = None,
) -> List[_P2Finding]:
    """Check intra-pair local skew along routed differential pairs (TI SLLA414 §3.3)."""
    cfg = config or _P2SIConfig()
    if not board.diff_pairs:
        return []

    tracks_by_net: Dict[str, List[_P2TrackSegment]] = defaultdict(list)
    for t in board.tracks:
        tracks_by_net[t.net].append(t)

    vias_by_net: Dict[str, List[_P2Via]] = defaultdict(list)
    for v in board.vias:
        vias_by_net[v.net].append(v)

    findings: List[_P2Finding] = []
    step = max(0.5, cfg.local_skew_sample_step_mm)

    for dp in sorted(board.diff_pairs, key=lambda d: (d.name, d.pos_net, d.neg_net)):
        p_tracks = tracks_by_net.get(dp.pos_net)
        n_tracks = tracks_by_net.get(dp.neg_net)
        if not p_tracks or not n_tracks:
            continue

        verts_p, cum_p = _reconstruct_ordered_path(p_tracks, vias_by_net.get(dp.pos_net, ()), cfg.endpoint_snap_mm)
        verts_n, cum_n = _reconstruct_ordered_path(n_tracks, vias_by_net.get(dp.neg_net, ()), cfg.endpoint_snap_mm)
        if len(verts_p) < 2 or len(verts_n) < 2:
            continue

        # Align traversal directions so both start at the same physical end
        d_same = (
            math.hypot(verts_p[0][0] - verts_n[0][0], verts_p[0][1] - verts_n[0][1])
            + math.hypot(verts_p[-1][0] - verts_n[-1][0], verts_p[-1][1] - verts_n[-1][1])
        )
        d_flip = (
            math.hypot(verts_p[0][0] - verts_n[-1][0], verts_p[0][1] - verts_n[-1][1])
            + math.hypot(verts_p[-1][0] - verts_n[0][0], verts_p[-1][1] - verts_n[0][1])
        )
        if d_flip < d_same:
            verts_n = list(reversed(verts_n))
            total_n_rev = cum_n[-1]
            cum_n = [total_n_rev - s for s in reversed(cum_n)]

        total_p = cum_p[-1]
        total_n = cum_n[-1]
        total_end_skew = abs(total_p - total_n)

        samples_p = _sample_polyline(verts_p, cum_p, step)
        max_local_skew = 0.0
        worst_coord: Tuple[float, float] = (verts_p[0][0], verts_p[0][1])
        worst_s_p = 0.0

        for x, y, s_p in samples_p:
            s_n = _project_point_to_polyline_cumlen(x, y, verts_n, cum_n)
            local_skew = abs(s_p - s_n)
            if local_skew > max_local_skew:
                max_local_skew = local_skew
                worst_coord = (x, y)
                worst_s_p = s_p

        threshold = _local_skew_threshold_mm(dp, cfg)
        if max_local_skew <= threshold:
            continue

        late_compensation = total_end_skew <= threshold
        severity = "ERROR" if max_local_skew > 2.0 * threshold else "WARN"
        pair_label = dp.name or f"{dp.pos_net}/{dp.neg_net}"

        late_note = " (compensated too late near the far end)" if late_compensation else ""
        findings.append(
            _P2Finding(
                check="diff_pair_local_skew",
                severity=severity,
                message=(
                    f"Pair {pair_label}: max local skew {max_local_skew:.3f} mm > "
                    f"{threshold:.3f} mm at ({worst_coord[0]:.2f}, {worst_coord[1]:.2f}), "
                    f"total end skew {total_end_skew:.3f} mm{late_note}"
                ),
                nets=(dp.pos_net, dp.neg_net),
                coord_mm=worst_coord,
                metrics={
                    "max_local_skew_mm": round(max_local_skew, 4),
                    "total_end_skew_mm": round(total_end_skew, 4),
                    "threshold_mm": round(threshold, 4),
                    "worst_coord_mm": [round(worst_coord[0], 4), round(worst_coord[1], 4)],
                    "worst_offset_along_pair_mm": round(worst_s_p, 4),
                    "late_compensation": late_compensation,
                    "total_len_p_mm": round(total_p, 4),
                    "total_len_n_mm": round(total_n, 4),
                },
                recommendation=(
                    "Add serpentine length matching as close to the mismatch source as possible "
                    "so intra-pair skew does not accumulate along the route (TI SLLA414 §3.3)."
                ),
            )
        )

    findings.sort(
        key=lambda f: (
            SEVERITY_RANK.get(f.severity, 9),
            -f.metrics.get("max_local_skew_mm", 0.0),
            f.nets,
        )
    )
    return findings


# ---------------------------------------------------------------------------
# JSON Loader & Runner
# ---------------------------------------------------------------------------

_P2CHECKS: Dict[str, Callable[[_P2BoardData, _P2SIConfig], List[_P2Finding]]] = {
    "inter_net_crosstalk_spacing": inter_net_crosstalk_spacing,
    "via_stub_length": via_stub_length,
    "diff_pair_local_skew": diff_pair_local_skew,
}


def _P2load_board_from_dict(data: Dict[str, Any]) -> _P2BoardData:
    """Parse a generic, EDA-agnostic JSON dict into a _P2BoardData object."""
    tracks = [
        _P2TrackSegment(
            x1=float(t["x1"]),
            y1=float(t["y1"]),
            x2=float(t["x2"]),
            y2=float(t["y2"]),
            width_mm=float(t.get("width_mm", t.get("width", 0.15))),
            layer=str(t.get("layer", "L1")),
            net=str(t.get("net", "")),
        )
        for t in data.get("tracks", ())
    ]
    pads = [
        _P2Pad(
            x=float(p["x"]),
            y=float(p["y"]),
            layer=str(p.get("layer", "L1")),
            net=str(p.get("net", "")),
            layers=tuple(str(ly) for ly in p.get("layers", ())),
        )
        for p in data.get("pads", ())
    ]
    vias = [
        _P2Via(
            x=float(v["x"]),
            y=float(v["y"]),
            net=str(v.get("net", "")),
            drill_mm=float(v.get("drill_mm", v.get("drill", 0.2))),
            diameter_mm=float(v.get("diameter_mm", v.get("diameter", 0.45))),
            layer_span=str(v.get("layer_span", "through")),
            start_layer=str(v.get("start_layer", "")),
            end_layer=str(v.get("end_layer", "")),
        )
        for v in data.get("vias", ())
    ]
    diff_pairs = [
        _P2DiffPair(
            pos_net=str(dp["pos_net"]),
            neg_net=str(dp["neg_net"]),
            name=str(dp.get("name", "")),
            interface=str(dp.get("interface", "")),
        )
        for dp in data.get("diff_pairs", ())
    ]
    stackup = [
        _P2StackupLayer(
            name=str(ly["name"]),
            z_mm=float(ly["z_mm"]) if ly.get("z_mm") is not None else None,
            thickness_mm=float(ly.get("thickness_mm", 0.0)),
            dielectric_below_mm=float(ly.get("dielectric_below_mm", 0.0)),
            er=float(ly["er"]) if ly.get("er") is not None else None,
            layer_type=str(ly.get("layer_type", "copper")),
        )
        for ly in data.get("stackup", ())
    ]
    return _P2BoardData(
        tracks=tracks,
        pads=pads,
        vias=vias,
        diff_pairs=diff_pairs,
        stackup=stackup,
        pours_nets=set(str(n) for n in data.get("pours_nets", ())),
        clock_nets=set(str(n) for n in data.get("clock_nets", ())),
        hs_nets=set(str(n) for n in data.get("hs_nets", ())),
        rf_nets=set(str(n) for n in data.get("rf_nets", ())),
    )


def _P2run_checks(
    board: _P2BoardData,
    config: Optional[_P2SIConfig] = None,
    only: Optional[Iterable[str]] = None,
) -> _P2SIReport:
    cfg = config or _P2SIConfig()
    selected = list(only) if only else list(_P2CHECKS.keys())
    unknown = [c for c in selected if c not in _P2CHECKS]
    if unknown:
        raise ValueError(f"Unknown check(s): {', '.join(sorted(unknown))}")

    all_findings: List[_P2Finding] = []
    for name in selected:
        all_findings.extend(_P2CHECKS[name](board, cfg))

    return _P2SIReport(findings=all_findings, checks_run=selected)


# ---------------------------------------------------------------------------
# Report Formatting & CLI
# ---------------------------------------------------------------------------



# ===========================================================================
# Part 3: ESD/TVS Path, Isolation/HV, Kelvin Sense, Fiber Weave Checks
# ===========================================================================

_TVS_REF_RE = re.compile(r"^(?:TVS|ESD|D_ESD|U_ESD|PESD|TPD)", re.IGNORECASE)
_CONN_REF_RE = re.compile(r"^(?:J|CN|CON|USB|HDMI|RJ|P)\d+", re.IGNORECASE)
_KELVIN_NET_RE = re.compile(
    r"(?:^|[_\-\.])(?:CSA|CSB|ISENSE|ISNS|CS_?[PN]|VSENSE|VSNS|VFB|FB|SENSE_?[PN]|KELVIN)(?:$|[_\-\.\d])",
    re.IGNORECASE,
)
_SW_AGGRESSOR_RE = re.compile(
    r"(?:^|[_\-\.])(?:SW\d*|PH|PHASE|BST\d*|BOOT\d*|GATE|HG|LG|HO|LO|DRV|LX\d*)(?:$|[_\-\.])",
    re.IGNORECASE,
)
_UHS_WEAVE_RE = re.compile(
    r"(?:USB3|USB_3|USB-3|SS[TR]X|PCIE|PCI_E|HDMI|SATA|MIPI|SERDES|10G|DDR4|LPDDR4|DDR5)",
    re.IGNORECASE,
)


def _check_esd_tvs_path_via_and_stub(
    board: BoardData, raw: Dict[str, Any], cfg: SIConfig
) -> List[Finding]:
    """TI SLVA680A / SLVAEX9B: forbid vias between connector and TVS; flag long TVS stubs."""
    findings: List[Finding] = []
    scale = board.unit_scale

    # Identify TVS & connector components
    tvs_refs: Set[str] = set()
    conn_refs: Set[str] = set()
    for c in board.components:
        ctype = (c.comp_type or "").lower()
        if ctype in ("tvs", "esd", "esd_diode") or _TVS_REF_RE.search(c.ref):
            tvs_refs.add(c.ref)
        elif ctype in ("connector", "conn", "usb", "jack", "header") or _CONN_REF_RE.search(c.ref):
            conn_refs.add(c.ref)
    for r in raw.get("esd_components") or []:
        tvs_refs.add(str(r))
    for r in raw.get("connectors") or []:
        conn_refs.add(str(r))

    if not tvs_refs or not conn_refs:
        return findings

    pads_by_net: Dict[str, List[Pad]] = defaultdict(list)
    for pad in board.pads:
        if pad.net:
            pads_by_net[pad.net].append(pad)

    tracks_by_net: Dict[str, List[Track]] = defaultdict(list)
    for tr in board.tracks:
        if tr.net:
            tracks_by_net[tr.net].append(tr)

    vias_by_net: Dict[str, List[Via]] = defaultdict(list)
    for v in board.vias:
        if v.net:
            vias_by_net[v.net].append(v)

    for net, net_pads in sorted(pads_by_net.items()):
        if is_ground_net(net) or is_power_net(net):
            continue
        c_pads = [p for p in net_pads if p.comp in conn_refs]
        t_pads = [p for p in net_pads if p.comp in tvs_refs]
        if not c_pads or not t_pads:
            continue

        net_vias = vias_by_net.get(net, [])
        net_tracks = tracks_by_net.get(net, [])

        # Pair each connector pad with its closest TVS pad on this net
        for cp in c_pads:
            tp = min(t_pads, key=lambda p: point_to_point_distance(cp.center, p.center))
            dist_ct = point_to_point_distance(cp.center, tp.center)
            if dist_ct < 1e-6:
                continue

            # (a) Check for any same-net via lying between connector pad and TVS pad
            for v in net_vias:
                # Project via onto segment cp -> tp
                dx, dy = tp.x - cp.x, tp.y - cp.y
                t_proj = ((v.x - cp.x) * dx + (v.y - cp.y) * dy) / (dist_ct * dist_ct)
                if 0.05 <= t_proj <= 0.95:
                    perp = point_to_segment_distance(v.center, cp.center, tp.center)
                    if perp <= max(1.5, dist_ct * 0.35):
                        findings.append(
                            Finding(
                                check="esd_tvs_path_via_and_stub",
                                severity="ERROR",
                                net=net,
                                layer=cp.layer,
                                message=(
                                    f"Via {v.id} on net {net} sits between connector {cp.comp} "
                                    f"and ESD/TVS {tp.comp} (degrades clamping / increases V_ESD at IC)"
                                ),
                                coords_mm=[[round(v.x, 4), round(v.y, 4)]],
                                details={
                                    "subcheck": "via_between_connector_and_tvs",
                                    "via_id": v.id,
                                    "connector_ref": cp.comp,
                                    "tvs_ref": tp.comp,
                                    "conn_to_tvs_mm": round(dist_ct, 3),
                                },
                            )
                        )

            # (b) Check for long dead-end T-stub to TVS pad (instead of flow-through)
            if net_tracks:
                snap = 0.15
                touching = [
                    tr
                    for tr in net_tracks
                    if tr.layer == tp.layer
                    and (
                        point_to_point_distance((tr.sx, tr.sy), tp.center) <= max(snap, tp.width * 0.6)
                        or point_to_point_distance((tr.ex, tr.ey), tp.center) <= max(snap, tp.width * 0.6)
                    )
                ]
                # Flow-through has >= 2 tracks meeting at the TVS pad (or pad sits mid-segment)
                mid_pass = any(
                    tr.layer == tp.layer
                    and point_to_segment_distance(tp.center, (tr.sx, tr.sy), (tr.ex, tr.ey)) <= max(snap, tp.width * 0.5)
                    and point_to_point_distance((tr.sx, tr.sy), tp.center) > max(snap, tp.width * 0.6)
                    and point_to_point_distance((tr.ex, tr.ey), tp.center) > max(snap, tp.width * 0.6)
                    for tr in net_tracks
                )
                if len(touching) == 1 and not mid_pass:
                    stub_tr = touching[0]
                    stub_len = stub_tr.length
                    if stub_len > cfg.tvs_stub_warn_mm:
                        sev = "ERROR" if stub_len > cfg.tvs_stub_error_mm else "WARN"
                        findings.append(
                            Finding(
                                check="esd_tvs_path_via_and_stub",
                                severity=sev,
                                net=net,
                                layer=tp.layer,
                                message=(
                                    f"ESD/TVS {tp.comp} on net {net} is fed by a {stub_len:.2f} mm T-stub "
                                    f"(> {cfg.tvs_stub_warn_mm:.2f} mm; route flow-through directly across TVS pad)"
                                ),
                                coords_mm=[[round(tp.x, 4), round(tp.y, 4)]],
                                details={
                                    "subcheck": "tvs_stub_too_long",
                                    "tvs_ref": tp.comp,
                                    "stub_length_mm": round(stub_len, 3),
                                    "threshold_mm": cfg.tvs_stub_warn_mm,
                                },
                            )
                        )
    return findings


def _check_isolation_barrier_and_hv_clearance(
    board: BoardData, raw: Dict[str, Any], cfg: SIConfig
) -> List[Finding]:
    """TI SLLA284G / ADI AN-1109 / TI SLUP419: isolation barrier keepout & HV clearance."""
    findings: List[Finding] = []
    scale = board.unit_scale

    raw_barriers = raw.get("isolation_barriers") or raw.get("isolation_keepouts") or []
    for idx, rb in enumerate(raw_barriers if isinstance(raw_barriers, list) else []):
        if not isinstance(rb, dict):
            continue
        bid = str(rb.get("id") or f"barrier_{idx}")
        poly: Optional[Polygon] = None
        if rb.get("polygon"):
            poly = _as_polygon(rb["polygon"], scale)
        elif rb.get("bbox") and len(rb["bbox"]) == 4:
            poly = bbox_to_polygon([float(v) * scale for v in rb["bbox"]])
        if not poly or len(poly) < 3:
            continue
        owner_refs = {str(r) for r in (rb.get("owner_refs") or [])}
        layers_raw = rb.get("layers")
        target_layers: Optional[Set[str]] = None
        if isinstance(layers_raw, list) and layers_raw:
            target_layers = {canonical_layer_name(str(l)) for l in layers_raw}

        def _layer_in_scope(lyr: str) -> bool:
            return target_layers is None or canonical_layer_name(lyr) in target_layers

        # Check pours intruding into barrier
        for pr in board.pours:
            if not _layer_in_scope(pr.layer):
                continue
            for p_ring in pr.polygons:
                hit = any(point_in_polygon(pt, poly) for pt in p_ring) or any(
                    point_in_polygon(pt, p_ring) for pt in poly
                )
                if not hit:
                    n_p = len(p_ring)
                    for i in range(n_p):
                        if segment_intersects_polygon(p_ring[i], p_ring[(i + 1) % n_p], poly):
                            hit = True
                            break
                if hit:
                    c_pt = poly[0]
                    findings.append(
                        Finding(
                            check="isolation_barrier_and_hv_clearance",
                            severity="ERROR",
                            net=pr.net or "POUR",
                            layer=pr.layer,
                            message=(
                                f"Copper pour {pr.id} ({pr.net}) on {pr.layer} intrudes into "
                                f"isolation barrier {bid} (violates isolation keepout)"
                            ),
                            coords_mm=[[round(c_pt[0], 4), round(c_pt[1], 4)]],
                            details={"subcheck": "isolation_barrier_pour", "barrier_id": bid, "pour_id": pr.id},
                        )
                    )
                    break

        # Check traces intruding into barrier
        for tr in board.tracks:
            if not _layer_in_scope(tr.layer):
                continue
            if segment_intersects_polygon((tr.sx, tr.sy), (tr.ex, tr.ey), poly):
                mid = ((tr.sx + tr.ex) * 0.5, (tr.sy + tr.ey) * 0.5)
                findings.append(
                    Finding(
                        check="isolation_barrier_and_hv_clearance",
                        severity="ERROR",
                        net=tr.net,
                        layer=tr.layer,
                        message=(
                            f"Trace {tr.id} ({tr.net}) on {tr.layer} crosses isolation barrier {bid}"
                        ),
                        coords_mm=[[round(mid[0], 4), round(mid[1], 4)]],
                        details={"subcheck": "isolation_barrier_trace", "barrier_id": bid, "track_id": tr.id},
                    )
                )

        # Check vias intruding into barrier
        for v in board.vias:
            if point_in_polygon(v.center, poly) or point_to_polygon_edge_distance(v.center, poly) < v.diameter * 0.5:
                findings.append(
                    Finding(
                        check="isolation_barrier_and_hv_clearance",
                        severity="ERROR",
                        net=v.net,
                        layer="ALL",
                        message=f"Via {v.id} ({v.net}) intrudes into isolation barrier {bid}",
                        coords_mm=[[round(v.x, 4), round(v.y, 4)]],
                        details={"subcheck": "isolation_barrier_via", "barrier_id": bid, "via_id": v.id},
                    )
                )

        # Check non-owner pads intruding into barrier
        for pad in board.pads:
            if pad.comp and pad.comp in owner_refs:
                continue
            if not _layer_in_scope(pad.layer):
                continue
            if point_in_polygon(pad.center, poly):
                findings.append(
                    Finding(
                        check="isolation_barrier_and_hv_clearance",
                        severity="ERROR",
                        net=pad.net,
                        layer=pad.layer,
                        message=f"Pad {pad.id} ({pad.comp}/{pad.net}) intrudes into isolation barrier {bid}",
                        coords_mm=[[round(pad.x, 4), round(pad.y, 4)]],
                        details={"subcheck": "isolation_barrier_pad", "barrier_id": bid, "pad_id": pad.id},
                    )
                )

    # Check explicit HV clearance rules
    raw_hv = raw.get("hv_rules") or []
    if isinstance(raw_hv, list) and raw_hv:
        tracks_by_layer: Dict[str, List[Track]] = defaultdict(list)
        for tr in board.tracks:
            tracks_by_layer[tr.layer].append(tr)

        for r_idx, rule in enumerate(raw_hv):
            if not isinstance(rule, dict):
                continue
            net_a = str(rule.get("net_a") or "")
            net_b = str(rule.get("net_b") or "")
            min_clr = float(rule.get("min_clearance_mm") or 0.0)
            if not net_a or not net_b or min_clr <= 0:
                continue
            for lyr, l_tracks in sorted(tracks_by_layer.items()):
                ta_list = [t for t in l_tracks if t.net == net_a]
                tb_list = [t for t in l_tracks if t.net == net_b]
                if not ta_list or not tb_list:
                    continue
                worst_gap: Optional[float] = None
                worst_pt: Optional[Point] = None
                for ta in ta_list:
                    for tb in tb_list:
                        if segments_intersect((ta.sx, ta.sy), (ta.ex, ta.ey), (tb.sx, tb.sy), (tb.ex, tb.ey)):
                            d_cc = 0.0
                        else:
                            d_cc = min(
                                point_to_segment_distance((ta.sx, ta.sy), (tb.sx, tb.sy), (tb.ex, tb.ey)),
                                point_to_segment_distance((ta.ex, ta.ey), (tb.sx, tb.sy), (tb.ex, tb.ey)),
                                point_to_segment_distance((tb.sx, tb.sy), (ta.sx, ta.sy), (ta.ex, ta.ey)),
                                point_to_segment_distance((tb.ex, tb.ey), (ta.sx, ta.sy), (ta.ex, ta.ey)),
                            )
                        gap = max(0.0, d_cc - 0.5 * (ta.width + tb.width))
                        if worst_gap is None or gap < worst_gap:
                            worst_gap = gap
                            worst_pt = ((ta.sx + ta.ex) * 0.5, (ta.sy + ta.ey) * 0.5)
                if worst_gap is not None and worst_gap + 1e-6 < min_clr:
                    findings.append(
                        Finding(
                            check="isolation_barrier_and_hv_clearance",
                            severity="ERROR",
                            net=f"{net_a},{net_b}",
                            layer=lyr,
                            message=(
                                f"HV clearance between {net_a} and {net_b} on {lyr} is {worst_gap:.3f} mm "
                                f"(< required {min_clr:.3f} mm)"
                            ),
                            coords_mm=[[round(worst_pt[0], 4), round(worst_pt[1], 4)]] if worst_pt else [],
                            details={
                                "subcheck": "hv_clearance",
                                "net_a": net_a,
                                "net_b": net_b,
                                "measured_gap_mm": round(worst_gap, 4),
                                "min_clearance_mm": min_clr,
                            },
                        )
                    )
    return findings


def _check_kelvin_sense_noise_crossing(
    board: BoardData, cfg: SIConfig
) -> List[Finding]:
    """TI SLVAFJ3 §2.3: Kelvin current-sense / FB nets must not cross SW/BST/gate-drive noise."""
    findings: List[Finding] = []
    kelvin_tracks = [
        tr for tr in board.tracks
        if tr.net and not is_ground_net(tr.net) and _KELVIN_NET_RE.search(tr.net)
    ]
    sw_tracks = [
        tr for tr in board.tracks
        if tr.net and not is_ground_net(tr.net) and _SW_AGGRESSOR_RE.search(tr.net)
    ]
    sw_pours = [
        pr for pr in board.pours
        if pr.net and not is_ground_net(pr.net) and _SW_AGGRESSOR_RE.search(pr.net)
    ]
    if not kelvin_tracks or (not sw_tracks and not sw_pours):
        return findings

    # Build layer adjacency map from stackup
    adj_layers: Dict[str, Set[str]] = defaultdict(set)
    for i, lyr in enumerate(board.stackup):
        if i > 0:
            adj_layers[lyr.name].add(board.stackup[i - 1].name)
        if i + 1 < len(board.stackup):
            adj_layers[lyr.name].add(board.stackup[i + 1].name)

    for kt in kelvin_tracks:
        # Check against noisy switching pours (same or adjacent layer)
        for sp in sw_pours:
            same_l = kt.layer == sp.layer
            adj_l = sp.layer in adj_layers.get(kt.layer, set())
            if not (same_l or adj_l):
                continue
            for ring in sp.polygons:
                if segment_intersects_polygon((kt.sx, kt.sy), (kt.ex, kt.ey), ring):
                    mid = ((kt.sx + kt.ex) * 0.5, (kt.sy + kt.ey) * 0.5)
                    findings.append(
                        Finding(
                            check="kelvin_sense_noise_crossing",
                            severity="ERROR" if same_l else "WARN",
                            net=kt.net,
                            layer=kt.layer,
                            message=(
                                f"Kelvin/sense trace {kt.id} ({kt.net}) on {kt.layer} crosses "
                                f"noisy switching pour {sp.net} on {sp.layer}"
                            ),
                            coords_mm=[[round(mid[0], 4), round(mid[1], 4)]],
                            details={
                                "sense_track_id": kt.id,
                                "aggressor_net": sp.net,
                                "aggressor_layer": sp.layer,
                                "same_layer": same_l,
                            },
                        )
                    )
                    break

        # Check against noisy switching traces (same or adjacent layer)
        for st in sw_tracks:
            if st.net == kt.net:
                continue
            same_l = kt.layer == st.layer
            adj_l = st.layer in adj_layers.get(kt.layer, set())
            if not (same_l or adj_l):
                continue
            crosses = segments_intersect((kt.sx, kt.sy), (kt.ex, kt.ey), (st.sx, st.sy), (st.ex, st.ey))
            d_min = 0.0 if crosses else min(
                point_to_segment_distance((kt.sx, kt.sy), (st.sx, st.sy), (st.ex, st.ey)),
                point_to_segment_distance((kt.ex, kt.ey), (st.sx, st.sy), (st.ex, st.ey)),
                point_to_segment_distance((st.sx, st.sy), (kt.sx, kt.sy), (kt.ex, kt.ey)),
                point_to_segment_distance((st.ex, st.ey), (kt.sx, kt.sy), (kt.ex, kt.ey)),
            )
            if crosses or d_min < cfg.kelvin_sw_clearance_mm:
                mid = ((kt.sx + kt.ex) * 0.5, (kt.sy + kt.ey) * 0.5)
                findings.append(
                    Finding(
                        check="kelvin_sense_noise_crossing",
                        severity="ERROR" if (crosses or same_l) else "WARN",
                        net=kt.net,
                        layer=kt.layer,
                        message=(
                            f"Kelvin/sense trace {kt.id} ({kt.net}, {kt.layer}) "
                            f"{'crosses' if crosses else f'is {d_min:.2f} mm from'} "
                            f"switching node {st.net} ({st.layer})"
                        ),
                        coords_mm=[[round(mid[0], 4), round(mid[1], 4)]],
                        details={
                            "sense_track_id": kt.id,
                            "aggressor_net": st.net,
                            "aggressor_layer": st.layer,
                            "crosses": crosses,
                            "distance_mm": round(d_min, 4),
                        },
                    )
                )
    return findings


def _check_fiber_weave_skew_risk(
    board: BoardData, cfg: SIConfig
) -> List[Finding]:
    """TI SPRAAR7J §2.1: warn when long ultra-high-speed diff pairs run strictly 0/90 deg."""
    findings: List[Finding] = []
    if not board.diff_pairs:
        return findings

    tracks_by_net: Dict[str, List[Track]] = defaultdict(list)
    for tr in board.tracks:
        if tr.net:
            tracks_by_net[tr.net].append(tr)

    tol_deg = cfg.fiber_weave_ortho_tol_deg
    for dp in board.diff_pairs:
        if not (_UHS_WEAVE_RE.search(dp.name) or _UHS_WEAVE_RE.search(dp.pos_net) or _UHS_WEAVE_RE.search(dp.neg_net)):
            continue
        pair_tracks = tracks_by_net.get(dp.pos_net, []) + tracks_by_net.get(dp.neg_net, [])
        if not pair_tracks:
            continue
        total_len = 0.0
        ortho_len = 0.0
        for tr in pair_tracks:
            seg_len = tr.length
            if seg_len <= 1e-6:
                continue
            total_len += seg_len
            ang = abs(math.degrees(math.atan2(tr.ey - tr.sy, tr.ex - tr.sx))) % 90.0
            if ang <= tol_deg or abs(ang - 90.0) <= tol_deg:
                ortho_len += seg_len
        # Average per leg (divide by 2 since both P and N are summed)
        per_leg_total = total_len * 0.5
        per_leg_ortho = ortho_len * 0.5
        if per_leg_total <= 1e-6:
            continue
        ortho_ratio = per_leg_ortho / per_leg_total
        if per_leg_ortho >= cfg.fiber_weave_min_len_mm and ortho_ratio >= cfg.fiber_weave_min_ratio:
            sample_tr = pair_tracks[0]
            findings.append(
                Finding(
                    check="fiber_weave_skew_risk",
                    severity="WARN",
                    net=f"{dp.pos_net},{dp.neg_net}",
                    layer=sample_tr.layer,
                    message=(
                        f"Ultra-high-speed diff pair {dp.name} has {per_leg_ortho:.1f} mm/leg "
                        f"({ortho_ratio * 100:.0f}%) routed strictly orthogonal (0/90 deg); "
                        f"consider 10-35 deg rotation, zig-zag, or spread-glass weave (TI SPRAAR7J)"
                    ),
                    coords_mm=[[round(sample_tr.sx, 4), round(sample_tr.sy, 4)]],
                    details={
                        "diff_pair": dp.name,
                        "per_leg_ortho_mm": round(per_leg_ortho, 2),
                        "per_leg_total_mm": round(per_leg_total, 2),
                        "ortho_ratio": round(ortho_ratio, 3),
                    },
                )
            )
    return findings

# ===========================================================================
# Part 4: Differential-Pair Coupling & Via Symmetry (TI SLLA414 / USB 3.x)
# ===========================================================================

def _match_vias_nearest_neighbor(
    vias_p: Sequence[Via],
    vias_n: Sequence[Via],
) -> Tuple[List[float], List[Tuple[Via, Via, float]]]:
    """One-to-one nearest-neighbor matching between equal-length P/N via lists."""
    pairs: List[Tuple[float, int, int]] = []
    for i, vp in enumerate(vias_p):
        for j, vn in enumerate(vias_n):
            pairs.append((math.hypot(vp.x - vn.x, vp.y - vn.y), i, j))
    pairs.sort(key=lambda item: (item[0], item[1], item[2]))
    used_p: Set[int] = set()
    used_n: Set[int] = set()
    dists: List[float] = []
    matched: List[Tuple[Via, Via, float]] = []
    for d, i, j in pairs:
        if i in used_p or j in used_n:
            continue
        used_p.add(i)
        used_n.add(j)
        dists.append(d)
        matched.append((vias_p[i], vias_n[j], d))
    return dists, matched


def _sample_tracks_for_coupling(
    own_tracks: Sequence[Track],
    partner_tracks: Sequence[Track],
    excl_pads: Sequence[Pad],
    dp: DiffPair,
    cfg: SIConfig,
) -> Dict[str, Any]:
    """Sample own_tracks uniformly and measure separation/layer match against partner_tracks."""
    step = max(cfg.diff_pair_sample_step_mm, 1e-3)
    excl_r = max(cfg.diff_pair_fanout_excl_mm, 0.0)
    default_sep = cfg.diff_pair_default_sep_mm

    partner_by_layer: Dict[str, List[Track]] = defaultdict(list)
    for pt in partner_tracks:
        partner_by_layer[pt.layer].append(pt)

    total_len = 0.0
    coupled_len = 0.0
    uncoupled_len = 0.0
    layer_mismatch_len = 0.0
    raw_max_sep = 0.0
    body_max_sep = 0.0
    body_worst_pt: Optional[Point] = None
    raw_worst_pt: Optional[Point] = None
    has_body_sample = False

    for tr in own_tracks:
        seg_len = tr.length
        if seg_len <= 1e-6:
            continue
        n_steps = max(1, int(math.ceil(seg_len / step)))
        ds = seg_len / n_steps

        if dp.spacing_mm is not None:
            w_ref = dp.width_mm if dp.width_mm is not None else tr.width
            sep_thresh = max(default_sep, 2.5 * (w_ref + dp.spacing_mm))
        else:
            sep_thresh = default_sep

        same_layer_partner = partner_by_layer.get(tr.layer, ())

        for i in range(n_steps):
            frac = (i + 0.5) / n_steps
            px = tr.sx + (tr.ex - tr.sx) * frac
            py = tr.sy + (tr.ey - tr.sy) * frac
            pt = (px, py)

            # Closest same-layer partner distance
            d_same = math.inf
            for p_tr in same_layer_partner:
                d = point_to_segment_distance(pt, p_tr.start, p_tr.end)
                if d < d_same:
                    d_same = d

            # Closest any-layer partner distance
            d_any = d_same
            closest_layer_diff = False
            for p_tr in partner_tracks:
                if p_tr.layer == tr.layer:
                    continue
                d = point_to_segment_distance(pt, p_tr.start, p_tr.end)
                if d < d_any - 1e-6:
                    d_any = d
                    closest_layer_diff = True

            if not math.isfinite(d_same) and math.isfinite(d_any):
                closest_layer_diff = True

            is_coupled = d_same <= sep_thresh
            total_len += ds
            if is_coupled:
                coupled_len += ds
            else:
                uncoupled_len += ds
            if closest_layer_diff and not is_coupled:
                layer_mismatch_len += ds

            sep_val = d_any if math.isfinite(d_any) else d_same
            if math.isfinite(sep_val):
                if sep_val > raw_max_sep:
                    raw_max_sep = sep_val
                    raw_worst_pt = pt

            in_fanout = False
            if excl_r > 0.0 and excl_pads:
                for pad in excl_pads:
                    if math.hypot(px - pad.x, py - pad.y) <= excl_r:
                        in_fanout = True
                        break

            if not in_fanout:
                has_body_sample = True
                if math.isfinite(sep_val) and sep_val > body_max_sep:
                    body_max_sep = sep_val
                    body_worst_pt = pt

    return {
        "total_len": total_len,
        "coupled_len": coupled_len,
        "uncoupled_len": uncoupled_len,
        "layer_mismatch_len": layer_mismatch_len,
        "raw_max_sep": raw_max_sep,
        "body_max_sep": body_max_sep,
        "has_body_sample": has_body_sample,
        "body_worst_pt": body_worst_pt,
        "raw_worst_pt": raw_worst_pt,
    }


def analyze_diff_pair_coupling_and_vias(
    board: BoardData,
    cfg: Optional[SIConfig] = None,
) -> List[Dict[str, Any]]:
    """Measure coupling metrics and via symmetry for every differential pair on board."""
    config = cfg or SIConfig()
    if not board.diff_pairs:
        return []

    tracks_by_net: Dict[str, List[Track]] = defaultdict(list)
    for t in board.tracks:
        tracks_by_net[t.net].append(t)

    vias_by_net: Dict[str, List[Via]] = defaultdict(list)
    for v in board.vias:
        vias_by_net[v.net].append(v)

    pads_by_net: Dict[str, List[Pad]] = defaultdict(list)
    for p in board.pads:
        pads_by_net[p.net].append(p)

    results: List[Dict[str, Any]] = []
    for dp in sorted(board.diff_pairs, key=lambda d: (d.name, d.pos_net, d.neg_net)):
        p_tracks = tracks_by_net.get(dp.pos_net, [])
        n_tracks = tracks_by_net.get(dp.neg_net, [])
        p_vias = vias_by_net.get(dp.pos_net, [])
        n_vias = vias_by_net.get(dp.neg_net, [])
        excl_pads = list(pads_by_net.get(dp.pos_net, ())) + list(pads_by_net.get(dp.neg_net, ()))

        len_p = sum(t.length for t in p_tracks)
        len_n = sum(t.length for t in n_tracks)
        max_len = max(len_p, len_n)
        skew_mm = abs(len_p - len_n)

        layers_p = sorted({t.layer for t in p_tracks})
        layers_n = sorted({t.layer for t in n_tracks})
        all_layers = sorted(set(layers_p) | set(layers_n))

        # Symmetric coupling sampling over P->N and N->P
        if p_tracks and n_tracks:
            mp = _sample_tracks_for_coupling(p_tracks, n_tracks, excl_pads, dp, config)
            mn = _sample_tracks_for_coupling(n_tracks, p_tracks, excl_pads, dp, config)
            tot_both = mp["total_len"] + mn["total_len"]
            coupled_ratio = ((mp["coupled_len"] + mn["coupled_len"]) / tot_both) if tot_both > 1e-6 else 0.0
            uncoupled_len_mm = 0.5 * (mp["uncoupled_len"] + mn["uncoupled_len"])
            layer_mismatch_len_mm = 0.5 * (mp["layer_mismatch_len"] + mn["layer_mismatch_len"])
            raw_max_sep_mm = max(mp["raw_max_sep"], mn["raw_max_sep"])
            if mp["has_body_sample"] or mn["has_body_sample"]:
                if mp["body_max_sep"] >= mn["body_max_sep"]:
                    body_max_sep_mm = mp["body_max_sep"]
                    worst_pt = mp["body_worst_pt"] or mn["body_worst_pt"] or mp["raw_worst_pt"]
                else:
                    body_max_sep_mm = mn["body_max_sep"]
                    worst_pt = mn["body_worst_pt"] or mp["body_worst_pt"] or mn["raw_worst_pt"]
            else:
                body_max_sep_mm = 0.0
                worst_pt = mp["raw_worst_pt"] or mn["raw_worst_pt"]
        else:
            coupled_ratio = 0.0
            uncoupled_len_mm = max_len
            layer_mismatch_len_mm = 0.0
            raw_max_sep_mm = 0.0
            body_max_sep_mm = 0.0
            worst_pt = None

        # Via symmetry
        vias_p_count = len(p_vias)
        vias_n_count = len(n_vias)
        max_via_pair_dist_mm: Optional[float] = None
        via_worst_pt: Optional[Point] = None
        via_status = "PASS"
        if vias_p_count != vias_n_count:
            via_status = "ERROR"
            if p_vias:
                via_worst_pt = (p_vias[0].x, p_vias[0].y)
            elif n_vias:
                via_worst_pt = (n_vias[0].x, n_vias[0].y)
        elif vias_p_count > 0:
            dists, matched = _match_vias_nearest_neighbor(p_vias, n_vias)
            max_via_pair_dist_mm = max(dists) if dists else 0.0
            if matched:
                vp_w, vn_w, d_w = max(matched, key=lambda item: item[2])
                via_worst_pt = ((vp_w.x + vn_w.x) * 0.5, (vp_w.y + vn_w.y) * 0.5)
                if d_w > config.diff_pair_via_dist_error_mm:
                    via_status = "ERROR"
                elif d_w > config.diff_pair_via_dist_warn_mm:
                    via_status = "WARN"

        # Coupling status (skip very short direct connects < diff_pair_min_len_mm)
        coupling_status = "PASS"
        if max_len >= config.diff_pair_min_len_mm and p_tracks and n_tracks:
            if (
                coupled_ratio < config.diff_pair_coupled_ratio_error
                or body_max_sep_mm > config.diff_pair_body_max_sep_error_mm
                or uncoupled_len_mm > config.diff_pair_uncoupled_len_error_mm
            ):
                coupling_status = "ERROR"
            elif (
                coupled_ratio < config.diff_pair_coupled_ratio_warn
                or body_max_sep_mm > config.diff_pair_body_max_sep_warn_mm
            ):
                coupling_status = "WARN"

        # Combined status
        sev_rank = {"ERROR": 0, "WARN": 1, "PASS": 2}
        overall_status = min((coupling_status, via_status), key=lambda s: sev_rank[s])

        if dp.spacing_mm is not None:
            w_list = [t.width for t in p_tracks] + [t.width for t in n_tracks]
            w_ref = dp.width_mm if dp.width_mm is not None else (sum(w_list) / len(w_list) if w_list else 0.15)
            sep_threshold_mm = max(config.diff_pair_default_sep_mm, 2.5 * (w_ref + dp.spacing_mm))
        else:
            sep_threshold_mm = config.diff_pair_default_sep_mm

        results.append({
            "name": dp.name,
            "pos_net": dp.pos_net,
            "neg_net": dp.neg_net,
            "len_p_mm": round(len_p, 4),
            "len_n_mm": round(len_n, 4),
            "skew_mm": round(skew_mm, 4),
            "layers": all_layers,
            "layers_p": layers_p,
            "layers_n": layers_n,
            "sep_threshold_mm": round(sep_threshold_mm, 4),
            "coupled_ratio": round(coupled_ratio, 4),
            "uncoupled_len_mm": round(uncoupled_len_mm, 4),
            "layer_mismatch_len_mm": round(layer_mismatch_len_mm, 4),
            "body_max_sep_mm": round(body_max_sep_mm, 4),
            "raw_max_sep_mm": round(raw_max_sep_mm, 4),
            "worst_pt": [round(worst_pt[0], 4), round(worst_pt[1], 4)] if worst_pt else None,
            "vias_p": vias_p_count,
            "vias_n": vias_n_count,
            "max_via_pair_dist_mm": round(max_via_pair_dist_mm, 4) if max_via_pair_dist_mm is not None else None,
            "via_worst_pt": [round(via_worst_pt[0], 4), round(via_worst_pt[1], 4)] if via_worst_pt else None,
            "coupling_status": coupling_status,
            "via_status": via_status,
            "status": overall_status,
        })

    return results


def _check_diff_pair_coupling_and_vias(
    board: BoardData,
    cfg: SIConfig,
    enabled: Set[str],
) -> List[Finding]:
    findings: List[Finding] = []
    for m in analyze_diff_pair_coupling_and_vias(board, cfg):
        pair_label = m["name"] or f"{m['pos_net']}/{m['neg_net']}"
        net_field = f"{m['pos_net']},{m['neg_net']}"
        layer_field = ",".join(m["layers"]) if m["layers"] else "ALL"

        # Coupling findings
        c_status = m["coupling_status"]
        if c_status == "ERROR" and "diff_pair_uncoupled" in enabled:
            coords = [m["worst_pt"]] if m["worst_pt"] else []
            findings.append(
                Finding(
                    check="diff_pair_uncoupled",
                    severity="ERROR",
                    net=net_field,
                    layer=layer_field,
                    message=(
                        f"Pair {pair_label}: uncoupled/diverged (coupled_ratio={m['coupled_ratio']*100:.1f}%, "
                        f"body_max_sep={m['body_max_sep_mm']:.2f} mm, uncoupled_len={m['uncoupled_len_mm']:.2f} mm, "
                        f"layer_mismatch={m['layer_mismatch_len_mm']:.2f} mm)"
                    ),
                    coords_mm=coords,
                    details=dict(m),
                )
            )
        elif c_status == "WARN" and "diff_pair_coupling_loose" in enabled:
            coords = [m["worst_pt"]] if m["worst_pt"] else []
            findings.append(
                Finding(
                    check="diff_pair_coupling_loose",
                    severity="WARN",
                    net=net_field,
                    layer=layer_field,
                    message=(
                        f"Pair {pair_label}: loose coupling (coupled_ratio={m['coupled_ratio']*100:.1f}%, "
                        f"body_max_sep={m['body_max_sep_mm']:.2f} mm, uncoupled_len={m['uncoupled_len_mm']:.2f} mm, "
                        f"layer_mismatch={m['layer_mismatch_len_mm']:.2f} mm)"
                    ),
                    coords_mm=coords,
                    details=dict(m),
                )
            )

        # Via symmetry findings
        v_status = m["via_status"]
        if v_status in ("ERROR", "WARN") and "diff_pair_via_asymmetry" in enabled:
            coords = [m["via_worst_pt"]] if m["via_worst_pt"] else []
            if m["vias_p"] != m["vias_n"]:
                msg = f"Pair {pair_label}: asymmetric via count (P={m['vias_p']}, N={m['vias_n']})"
            else:
                msg = (
                    f"Pair {pair_label}: asymmetric via pair spacing "
                    f"(max_via_pair_dist={m['max_via_pair_dist_mm']:.2f} mm, "
                    f"P={m['vias_p']}, N={m['vias_n']})"
                )
            findings.append(
                Finding(
                    check="diff_pair_via_asymmetry",
                    severity=v_status,
                    net=net_field,
                    layer=layer_field,
                    message=msg,
                    coords_mm=coords,
                    details=dict(m),
                )
            )

    return findings


# ===========================================================================
# Unified Public API & CLI (pcb_si_check.py)
# ===========================================================================

ALL_CHECKS: Tuple[str, ...] = (
    "reference_plane_split_crossing",
    "ref_plane_transition_return",
    "plane_edge_clearance",
    "antipad_slot_crossing",
    "inter_net_crosstalk_spacing",
    "via_stub_length",
    "diff_pair_local_skew",
    "diff_pair_uncoupled",
    "diff_pair_coupling_loose",
    "diff_pair_via_asymmetry",
    "esd_tvs_path_via_and_stub",
    "isolation_barrier_and_hv_clearance",
    "kelvin_sense_noise_crossing",
    "fiber_weave_skew_risk",
)


@dataclass(frozen=True)
class Finding:
    check: str
    severity: str  # ERROR, WARN, INFO
    net: str
    layer: str
    message: str
    coords_mm: List[List[float]] = field(default_factory=list)
    details: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "check": self.check,
            "severity": self.severity,
            "net": self.net,
            "layer": self.layer,
            "message": self.message,
            "coords_mm": self.coords_mm,
            "details": self.details,
        }


@dataclass
class SIConfig:
    # Part 1: Return path & reference plane
    sample_step_mm: float = 0.25
    stitching_cap_radius_mm: float = 2.54
    return_via_warn_mm: float = 2.54
    return_via_error_mm: float = 5.08
    diff_via_pair_max_mm: float = 2.5
    void_gap_width_mult: float = 1.5
    edge_clearance_mm: float = 0.5
    edge_h_mult: float = 3.0
    edge_error_mm: float = 0.25
    default_h_mm: float = 0.18
    antipad_cluster_gap_mm: float = 0.05
    antipad_trace_proximity_mm: float = 0.15
    antipad_cluster_warn_count: int = 3
    antipad_cluster_error_count: int = 4
    twenty_h_mult: float = 20.0
    twenty_h_max_inset_mm: float = 1.0

    # Part 2: Crosstalk, via stub, local skew
    min_parallel_len_mm: float = 3.0
    pad_fanout_excl_mm: float = 1.5
    parallel_angle_deg: float = 15.0
    grid_cell_mm: float = 2.0
    diff_vs_clock_min_mm: float = 1.27
    diff_vs_clock_error_mm: float = 0.762
    diff_vs_clock_w_mult: float = 5.0
    diff_vs_other_min_mm: float = 0.762
    diff_vs_other_w_mult: float = 5.0
    diff_vs_other_error_w_mult: float = 3.0
    se_hs_3w_mult: float = 3.0
    stub_warn_mm: float = 0.381
    stub_error_mm: float = 0.762
    default_er_eff: float = 4.2
    via_connect_tol_mm: float = 0.05
    local_skew_max_mm: Optional[float] = None
    local_skew_hs_mm: float = 0.50
    local_skew_generic_mm: float = 2.50
    local_skew_sample_step_mm: float = 2.0
    endpoint_snap_mm: float = 0.05

    # Part 3: ESD/TVS, Isolation/HV, Kelvin sense, Fiber weave
    tvs_stub_warn_mm: float = 2.0
    tvs_stub_error_mm: float = 5.0
    kelvin_sw_clearance_mm: float = 1.0
    fiber_weave_min_len_mm: float = 50.0
    fiber_weave_min_ratio: float = 0.90
    fiber_weave_ortho_tol_deg: float = 2.0

    # Part 4: Diff-pair coupling & via symmetry
    diff_pair_sample_step_mm: float = 0.25
    diff_pair_fanout_excl_mm: float = 1.0
    diff_pair_min_len_mm: float = 3.0
    diff_pair_default_sep_mm: float = 0.75
    diff_pair_coupled_ratio_error: float = 0.70
    diff_pair_coupled_ratio_warn: float = 0.85
    diff_pair_body_max_sep_error_mm: float = 1.50
    diff_pair_body_max_sep_warn_mm: float = 0.85
    diff_pair_uncoupled_len_error_mm: float = 4.0
    diff_pair_via_dist_warn_mm: float = 1.0
    diff_pair_via_dist_error_mm: float = 2.0

    # General
    report_info: bool = False
    enabled_checks: Tuple[str, ...] = ALL_CHECKS


def _to_p1_config(cfg: SIConfig) -> _P1Config:
    return _P1Config(
        sample_step_mm=cfg.sample_step_mm,
        stitching_cap_radius_mm=cfg.stitching_cap_radius_mm,
        return_via_warn_mm=cfg.return_via_warn_mm,
        return_via_error_mm=cfg.return_via_error_mm,
        diff_via_pair_max_mm=cfg.diff_via_pair_max_mm,
        void_gap_width_mult=cfg.void_gap_width_mult,
        edge_clearance_mm=cfg.edge_clearance_mm,
        edge_h_mult=cfg.edge_h_mult,
        edge_error_mm=cfg.edge_error_mm,
        default_h_mm=cfg.default_h_mm,
        antipad_cluster_gap_mm=cfg.antipad_cluster_gap_mm,
        antipad_trace_proximity_mm=cfg.antipad_trace_proximity_mm,
        antipad_cluster_warn_count=cfg.antipad_cluster_warn_count,
        antipad_cluster_error_count=cfg.antipad_cluster_error_count,
        report_info=cfg.report_info,
        twenty_h_mult=cfg.twenty_h_mult,
        twenty_h_max_inset_mm=cfg.twenty_h_max_inset_mm,
    )


def _to_p2_config(cfg: SIConfig) -> _P2SIConfig:
    return _P2SIConfig(
        min_parallel_len_mm=cfg.min_parallel_len_mm,
        pad_fanout_excl_mm=cfg.pad_fanout_excl_mm,
        parallel_angle_deg=cfg.parallel_angle_deg,
        grid_cell_mm=cfg.grid_cell_mm,
        diff_vs_clock_min_mm=cfg.diff_vs_clock_min_mm,
        diff_vs_clock_error_mm=cfg.diff_vs_clock_error_mm,
        diff_vs_clock_w_mult=cfg.diff_vs_clock_w_mult,
        diff_vs_other_min_mm=cfg.diff_vs_other_min_mm,
        diff_vs_other_w_mult=cfg.diff_vs_other_w_mult,
        diff_vs_other_error_w_mult=cfg.diff_vs_other_error_w_mult,
        se_hs_3w_mult=cfg.se_hs_3w_mult,
        stub_warn_mm=cfg.stub_warn_mm,
        stub_error_mm=cfg.stub_error_mm,
        default_er_eff=cfg.default_er_eff,
        via_connect_tol_mm=cfg.via_connect_tol_mm,
        local_skew_max_mm=cfg.local_skew_max_mm,
        local_skew_hs_mm=cfg.local_skew_hs_mm,
        local_skew_generic_mm=cfg.local_skew_generic_mm,
        local_skew_sample_step_mm=cfg.local_skew_sample_step_mm,
        endpoint_snap_mm=cfg.endpoint_snap_mm,
        report_info=cfg.report_info,
    )


def _convert_p1_finding(f: _P1Finding) -> Finding:
    coords = (
        [[round(f.location[0], 4), round(f.location[1], 4)]]
        if f.location is not None
        else []
    )
    return Finding(
        check=f.rule,
        severity=f.severity,
        net=f.net or "ALL",
        layer=f.layer or "ALL",
        message=f.message,
        coords_mm=coords,
        details=dict(f.details),
    )


def _convert_p2_finding(f: _P2Finding) -> Finding:
    coords = (
        [[round(f.coord_mm[0], 4), round(f.coord_mm[1], 4)]]
        if f.coord_mm is not None
        else []
    )
    details = dict(f.metrics)
    if f.nets:
        details["nets"] = list(f.nets)
    if f.recommendation:
        details["recommendation"] = f.recommendation
    return Finding(
        check=f.check,
        severity=f.severity,
        net=",".join(f.nets) if f.nets else "ALL",
        layer=f.layer or "ALL",
        message=f.message,
        coords_mm=coords,
        details=details,
    )


def _board1_to_p2(board1: BoardData) -> _P2BoardData:
    """Convert canonical mm-normalized BoardData into Part 2's data model."""
    tracks = [
        _P2TrackSegment(
            x1=t.sx,
            y1=t.sy,
            x2=t.ex,
            y2=t.ey,
            width_mm=t.width,
            layer=t.layer,
            net=t.net,
        )
        for t in board1.tracks
    ]
    pads = [
        _P2Pad(
            x=p.x,
            y=p.y,
            layer=p.layer,
            net=p.net,
            layers=("ALL",) if p.is_through_hole else (p.layer,),
        )
        for p in board1.pads
    ]
    vias = [
        _P2Via(
            x=v.x,
            y=v.y,
            net=v.net,
            drill_mm=v.drill,
            diameter_mm=v.diameter,
            layer_span="through" if (not v.start_layer or not v.end_layer) else "partial",
            start_layer=v.start_layer or "",
            end_layer=v.end_layer or "",
        )
        for v in board1.vias
    ]
    diff_pairs = [
        _P2DiffPair(
            name=dp.name,
            pos_net=dp.pos_net,
            neg_net=dp.neg_net,
        )
        for dp in board1.diff_pairs
    ]
    stackup = [
        _P2StackupLayer(
            name=lyr.name,
            z_mm=lyr.z_mm,
            thickness_mm=0.0,
            dielectric_below_mm=lyr.dielectric_below_mm,
            er=lyr.er if lyr.er is not None else 4.2,
            layer_type=lyr.layer_type,
        )
        for lyr in board1.stackup
    ]
    power_or_gnd_nets = {
        pr.net for pr in board1.pours if pr.net and (is_ground_net(pr.net) or is_power_net(pr.net))
    }
    return _P2BoardData(
        tracks=tracks,
        pads=pads,
        vias=vias,
        diff_pairs=diff_pairs,
        stackup=stackup,
        pours_nets=power_or_gnd_nets,
    )


def run_audit(raw: Dict[str, Any], config: Optional[SIConfig] = None) -> Dict[str, Any]:
    cfg = config or SIConfig()
    enabled = set(cfg.enabled_checks)
    unknown = enabled - set(ALL_CHECKS)
    if unknown:
        raise ValueError(f"Unknown check(s): {', '.join(sorted(unknown))}")

    board1 = parse_board(raw)
    p1_cfg = _to_p1_config(cfg)
    p2_cfg = _to_p2_config(cfg)

    findings: List[Finding] = []
    if "reference_plane_split_crossing" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_reference_plane_split_crossing(board1, p1_cfg))
    if "ref_plane_transition_return" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_ref_plane_transition_return(board1, p1_cfg))
    if "plane_edge_clearance" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_plane_edge_clearance(board1, p1_cfg))
    if "antipad_slot_crossing" in enabled:
        findings.extend(_convert_p1_finding(f) for f in check_antipad_slot_crossing(board1, p1_cfg))

    p2_checks = [c for c in ("inter_net_crosstalk_spacing", "via_stub_length", "diff_pair_local_skew") if c in enabled]
    if p2_checks:
        board2 = _board1_to_p2(board1)
        p2_report = _P2run_checks(board2, config=p2_cfg, only=p2_checks)
        findings.extend(_convert_p2_finding(f) for f in p2_report.findings)

    if "diff_pair_uncoupled" in enabled or "diff_pair_coupling_loose" in enabled or "diff_pair_via_asymmetry" in enabled:
        findings.extend(_check_diff_pair_coupling_and_vias(board1, cfg, enabled))

    if "esd_tvs_path_via_and_stub" in enabled:
        findings.extend(_check_esd_tvs_path_via_and_stub(board1, raw, cfg))
    if "isolation_barrier_and_hv_clearance" in enabled:
        findings.extend(_check_isolation_barrier_and_hv_clearance(board1, raw, cfg))
    if "kelvin_sense_noise_crossing" in enabled:
        findings.extend(_check_kelvin_sense_noise_crossing(board1, cfg))
    if "fiber_weave_skew_risk" in enabled:
        findings.extend(_check_fiber_weave_skew_risk(board1, cfg))

    sev_rank = {"ERROR": 0, "WARN": 1, "INFO": 2}
    findings.sort(
        key=lambda f: (
            sev_rank.get(f.severity, 9),
            f.check,
            f.net,
            f.layer,
            f.coords_mm[0] if f.coords_mm else [0.0, 0.0],
            f.message,
        )
    )

    by_check: Dict[str, Dict[str, int]] = {
        c: {"ERROR": 0, "WARN": 0, "INFO": 0} for c in ALL_CHECKS
    }
    totals = {"ERROR": 0, "WARN": 0, "INFO": 0}
    for f in findings:
        by_check.setdefault(f.check, {"ERROR": 0, "WARN": 0, "INFO": 0})[f.severity] += 1
        totals[f.severity] += 1

    return {
        "units_detected": board1.units_input,
        "stats": {
            "tracks": len(board1.tracks),
            "vias": len(board1.vias),
            "pads": len(board1.pads),
            "diff_pairs": len(board1.diff_pairs),
            "pours": len(board1.pours),
            "stackup_layers": len(board1.stackup),
        },
        "summary": {
            "totals": totals,
            "by_check": by_check,
            "passed": totals["ERROR"] == 0,
        },
        "findings": [f.to_dict() for f in findings],
    }


def format_text_report(report: Dict[str, Any], max_per_check: int = 5) -> str:
    totals = report["summary"]["totals"]
    status = "PASS" if report["summary"]["passed"] else "FAIL"
    lines: List[str] = [
        f"PCB SI & Return-Path Audit: {status} "
        f"(ERROR={totals['ERROR']}, WARN={totals['WARN']}, INFO={totals['INFO']})",
        f"Units: {report['units_detected']} | Stats: {json.dumps(report['stats'])}",
        "By check:",
    ]
    for chk, cnt in report["summary"]["by_check"].items():
        if cnt["ERROR"] or cnt["WARN"] or cnt["INFO"]:
            lines.append(f"  - {chk}: ERROR={cnt['ERROR']} WARN={cnt['WARN']} INFO={cnt['INFO']}")
    grouped: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    for f in report["findings"]:
        grouped[f["check"]].append(f)
    for chk in ALL_CHECKS:
        items = grouped.get(chk, [])
        if not items:
            continue
        lines.append(f"\n[{chk}] ({len(items)} finding(s))")
        shown = items if max_per_check <= 0 else items[:max_per_check]
        for f in shown:
            lines.append(f"  [{f['severity']}] net={f['net']} layer={f['layer']} - {f['message']}")
        if max_per_check > 0 and len(items) > max_per_check:
            lines.append(f"  ... ({len(items) - max_per_check} more omitted; use --max-per-check 0 or --json)")
    return "\n".join(lines)


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Zero-dependency, EDA-agnostic PCB SI & return-path audit gate (11 checks)."
    )
    p.add_argument("input_json", help="Path to exported PCB geometry JSON file.")
    p.add_argument("--json", action="store_true", help="Print full JSON report to stdout.")
    p.add_argument("--out-json", default=None, help="Write full JSON report to file path.")
    p.add_argument("--only", default=None, help="Comma-separated subset of checks to run.")
    p.add_argument("--max-per-check", type=int, default=5, help="Max findings printed per check (0 = unlimited).")
    p.add_argument("--report-info", action="store_true", help="Include INFO findings (e.g. 20H, skipped checks).")
    p.add_argument("--local-skew-max-mm", type=float, default=None, help="Override diff_pair_local_skew threshold (mm).")
    p.add_argument("--edge-clearance-mm", type=float, default=0.5, help="Minimum plane/board edge clearance floor (mm).")
    p.add_argument("--min-parallel-len-mm", type=float, default=3.0, help="Minimum parallel overlap length for crosstalk (mm).")
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _build_parser().parse_args(argv)
    raw = json.loads(Path(args.input_json).read_text(encoding="utf-8"))
    enabled = (
        tuple(c.strip() for c in args.only.split(",") if c.strip())
        if args.only
        else ALL_CHECKS
    )
    cfg = SIConfig(
        report_info=args.report_info,
        enabled_checks=enabled,
        local_skew_max_mm=args.local_skew_max_mm,
        edge_clearance_mm=args.edge_clearance_mm,
        min_parallel_len_mm=args.min_parallel_len_mm,
    )
    report = run_audit(raw, cfg)
    if args.out_json:
        Path(args.out_json).write_text(json.dumps(report, indent=2), encoding="utf-8")
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(format_text_report(report, max_per_check=args.max_per_check))
    return 0 if report["summary"]["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
