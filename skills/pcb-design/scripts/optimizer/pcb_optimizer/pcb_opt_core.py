"""Core data structures, geometry, spatial grid, net graph, and transactions.

Pure Python 3 standard library only. All units are millimeters (mm).
"""

from __future__ import annotations

import copy
import json
import math
from collections import defaultdict, deque
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple

EPS = 1e-6
COORD_MATCH_TOL = 0.02
NODE_SNAP_TOL = 0.01
DEFAULT_MIN_CLEARANCE = 0.16

PROTOCOL_SKEW_LIMITS: Dict[str, float] = {
    "USB3": 0.127,
    "USB2": 1.27,
    "PCIE": 0.127,
    "HDMI": 0.127,
    "ETH": 1.27,
}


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
    if "*.Cu" in layers_a or "*.Cu" in layers_b:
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

    def is_smd(self) -> bool:
        return self.drill <= EPS and self.layer != "*.Cu"

    def radius(self) -> float:
        return max(self.width, self.height) * 0.5

    def covers_layer(self, layer: str) -> bool:
        return self.layer == "*.Cu" or self.layer == layer

    def layers_list(self) -> List[str]:
        if self.layer == "*.Cu":
            return ["*.Cu"]
        return [self.layer]

    def bbox(self, pad: float = 0.0) -> Tuple[float, float, float, float]:
        hw = self.width * 0.5 + pad
        hh = self.height * 0.5 + pad
        return (self.x - hw, self.y - hh, self.x + hw, self.y + hh)

    def distance_to_point(self, px: float, py: float) -> float:
        if abs(self.width - self.height) <= EPS and self.drill > EPS:
            return max(0.0, pt_dist(px, py, self.x, self.y) - self.width * 0.5)
        return point_to_rect_dist(
            px, py, self.x, self.y, self.width * 0.5, self.height * 0.5
        )

    def distance_to_segment(
        self, x1: float, y1: float, x2: float, y2: float
    ) -> float:
        if abs(self.width - self.height) <= EPS and self.drill > EPS:
            return max(
                0.0,
                point_to_seg_dist(self.x, self.y, x1, y1, x2, y2) - self.width * 0.5,
            )
        return seg_to_rect_dist(
            x1, y1, x2, y2, self.x, self.y, self.width * 0.5, self.height * 0.5
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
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

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "Pad":
        return cls(
            ref=str(d.get("ref", "")),
            pin=str(d.get("pin", "")),
            x=float(d["x"]),
            y=float(d["y"]),
            width=float(d["width"]),
            height=float(d["height"]),
            drill=float(d.get("drill", 0.0)),
            net=str(d.get("net", "")),
            layer=str(d.get("layer", "F.Cu")),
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
        self.bbox: Tuple[float, float, float, float] = self._compute_bbox()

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
    """Fast 2D uniform grid hash for clearance queries."""

    def __init__(self, cell_size: float = 1.0) -> None:
        self.cell_size = float(cell_size)
        self._tracks: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        self._vias: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        self._pads: Dict[Tuple[int, int], List[int]] = defaultdict(list)

    def clear(self) -> None:
        self._tracks.clear()
        self._vias.clear()
        self._pads.clear()

    def _cell_range(
        self, min_x: float, min_y: float, max_x: float, max_y: float
    ) -> Tuple[int, int, int, int]:
        inv = 1.0 / self.cell_size
        return (
            math.floor(min_x * inv),
            math.floor(min_y * inv),
            math.floor(max_x * inv),
            math.floor(max_y * inv),
        )

    def add_track(self, idx: int, track: Track) -> None:
        x0, y0, x1, y1 = self._cell_range(*track.bbox())
        for cx in range(x0, x1 + 1):
            for cy in range(y0, y1 + 1):
                self._tracks[(cx, cy)].append(idx)

    def add_via(self, idx: int, via: Via) -> None:
        x0, y0, x1, y1 = self._cell_range(*via.bbox())
        for cx in range(x0, x1 + 1):
            for cy in range(y0, y1 + 1):
                self._vias[(cx, cy)].append(idx)

    def add_pad(self, idx: int, pad: Pad) -> None:
        x0, y0, x1, y1 = self._cell_range(*pad.bbox())
        for cx in range(x0, x1 + 1):
            for cy in range(y0, y1 + 1):
                self._pads[(cx, cy)].append(idx)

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
        for cx in range(x0, x1 + 1):
            for cy in range(y0, y1 + 1):
                cell = (cx, cy)
                if cell in self._tracks:
                    t_idxs.update(self._tracks[cell])
                if cell in self._vias:
                    v_idxs.update(self._vias[cell])
                if cell in self._pads:
                    p_idxs.update(self._pads[cell])
        return t_idxs, v_idxs, p_idxs

    def min_clearance_for_track(
        self,
        track: Track,
        board: BoardModel,
        search_margin: float = 1.0,
        ignore_track_idxs: Optional[Set[int]] = None,
        ignore_via_idxs: Optional[Set[int]] = None,
    ) -> Tuple[float, Optional[str]]:
        t_idxs, v_idxs, p_idxs = self.query_bbox(*track.bbox(pad=search_margin))
        best = float("inf")
        blocker: Optional[str] = None
        ignore_t = ignore_track_idxs or set()
        ignore_v = ignore_via_idxs or set()
        hw = track.width * 0.5

        for idx in t_idxs:
            if idx in ignore_t or idx >= len(board.tracks):
                continue
            other = board.tracks[idx]
            if other.net == track.net or other.layer != track.layer:
                continue
            d = seg_to_seg_dist(
                track.x1, track.y1, track.x2, track.y2,
                other.x1, other.y1, other.x2, other.y2,
            ) - (hw + other.width * 0.5)
            if d < best:
                best = d
                blocker = f"track:{other.net}:{other.layer}"

        for idx in v_idxs:
            if idx in ignore_v or idx >= len(board.vias):
                continue
            via = board.vias[idx]
            if via.net == track.net or not layers_overlap([track.layer], via.layers):
                continue
            d = point_to_seg_dist(
                via.x, via.y, track.x1, track.y1, track.x2, track.y2
            ) - (hw + via.radius)
            if d < best:
                best = d
                blocker = f"via:{via.net}"

        for idx in p_idxs:
            if idx >= len(board.pads):
                continue
            pad = board.pads[idx]
            if pad.net == track.net or not pad.covers_layer(track.layer):
                continue
            d = pad.distance_to_segment(
                track.x1, track.y1, track.x2, track.y2
            ) - hw
            if d < best:
                best = d
                blocker = f"pad:{pad.ref}.{pad.pin}:{pad.net}"

        return best, blocker

    def min_clearance_for_via(
        self,
        via: Via,
        board: BoardModel,
        search_margin: float = 1.0,
        ignore_track_idxs: Optional[Set[int]] = None,
        ignore_via_idxs: Optional[Set[int]] = None,
    ) -> Tuple[float, Optional[str]]:
        t_idxs, v_idxs, p_idxs = self.query_bbox(*via.bbox(pad=search_margin))
        best = float("inf")
        blocker: Optional[str] = None
        ignore_t = ignore_track_idxs or set()
        ignore_v = ignore_via_idxs or set()

        for idx in t_idxs:
            if idx in ignore_t or idx >= len(board.tracks):
                continue
            t = board.tracks[idx]
            if t.net == via.net or not layers_overlap([t.layer], via.layers):
                continue
            d = point_to_seg_dist(via.x, via.y, t.x1, t.y1, t.x2, t.y2) - (
                via.radius + t.width * 0.5
            )
            if d < best:
                best = d
                blocker = f"track:{t.net}:{t.layer}"

        for idx in v_idxs:
            if idx in ignore_v or idx >= len(board.vias):
                continue
            other = board.vias[idx]
            if other.net == via.net or not layers_overlap(via.layers, other.layers):
                continue
            d = pt_dist(via.x, via.y, other.x, other.y) - (via.radius + other.radius)
            if d < best:
                best = d
                blocker = f"via:{other.net}"

        for idx in p_idxs:
            if idx >= len(board.pads):
                continue
            pad = board.pads[idx]
            if pad.net == via.net or not layers_overlap(pad.layers_list(), via.layers):
                continue
            d = pad.distance_to_point(via.x, via.y) - via.radius
            if d < best:
                best = d
                blocker = f"pad:{pad.ref}.{pad.pin}:{pad.net}"

        return best, blocker

    def check_track_clearance(
        self,
        track: Track,
        board: BoardModel,
        min_clr: float = DEFAULT_MIN_CLEARANCE,
        ignore_track_idxs: Optional[Set[int]] = None,
        ignore_via_idxs: Optional[Set[int]] = None,
    ) -> Tuple[bool, float, Optional[str]]:
        margin = max(1.0, min_clr + track.width + 0.5)
        clr, blocker = self.min_clearance_for_track(
            track, board, search_margin=margin,
            ignore_track_idxs=ignore_track_idxs, ignore_via_idxs=ignore_via_idxs,
        )
        return (clr + EPS >= min_clr), clr, blocker

    def check_via_clearance(
        self,
        via: Via,
        board: BoardModel,
        min_clr: float = DEFAULT_MIN_CLEARANCE,
        ignore_track_idxs: Optional[Set[int]] = None,
        ignore_via_idxs: Optional[Set[int]] = None,
    ) -> Tuple[bool, float, Optional[str]]:
        margin = max(1.0, min_clr + via.diameter + 0.5)
        clr, blocker = self.min_clearance_for_via(
            via, board, search_margin=margin,
            ignore_track_idxs=ignore_track_idxs, ignore_via_idxs=ignore_via_idxs,
        )
        return (clr + EPS >= min_clr), clr, blocker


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
    ) -> Dict[Tuple[str, str], Dict[Tuple[int, int], List[Tuple[Tuple[int, int], int]]]]:
        """Return adj[(net, layer)][u] = [(v, track_idx), ...]."""
        adj: Dict[Tuple[str, str], Dict[Tuple[int, int], List[Tuple[Tuple[int, int], int]]]] = defaultdict(
            lambda: defaultdict(list)
        )
        for i, t in enumerate(board.tracks):
            if net is not None and t.net != net:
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

    @classmethod
    def count_loops(
        cls,
        board: BoardModel,
        nets: Optional[Iterable[str]] = None,
        tol: float = NODE_SNAP_TOL,
    ) -> int:
        """Count independent fundamental cycles (cyclomatic number) per (net, layer)."""
        net_set = set(nets) if nets is not None else None
        adj_map = cls.build_adjacency(board, tol=tol)
        total_cycles = 0
        for (n, _layer), adj in adj_map.items():
            if net_set is not None and n not in net_set:
                continue
            visited: Set[Tuple[int, int]] = set()
            for start in adj:
                if start in visited:
                    continue
                # BFS component: cyclomatic number = E - V + 1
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
        tol: float = NODE_SNAP_TOL,
    ) -> List[Dict[str, Any]]:
        """Return list of cycle summaries per (net, layer)."""
        adj_map = cls.build_adjacency(board, net=net, layer=layer, tol=tol)
        loops: List[Dict[str, Any]] = []
        for (n, lyr), adj in adj_map.items():
            visited: Set[Tuple[int, int]] = set()
            for start in adj:
                if start in visited:
                    continue
                queue = deque([start])
                visited.add(start)
                edge_ids: Set[int] = set()
                comp_nodes: List[Tuple[int, int]] = []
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
    ) -> List[Dict[str, Any]]:
        """Detect collinear overlapping same-net tracks on the same layer."""
        net_set = set(nets) if nets is not None else None
        groups: Dict[Tuple[str, str], List[int]] = defaultdict(list)
        for i, t in enumerate(board.tracks):
            if net_set is not None and t.net not in net_set:
                continue
            if layer is not None and t.layer != layer:
                continue
            groups[(t.net, t.layer)].append(i)

        overlaps: List[Dict[str, Any]] = []
        for (n, lyr), idxs in groups.items():
            m = len(idxs)
            for a_pos in range(m):
                ia = idxs[a_pos]
                ta = board.tracks[ia]
                for b_pos in range(a_pos + 1, m):
                    ib = idxs[b_pos]
                    tb = board.tracks[ib]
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
        cls, board: BoardModel, nets: Optional[Iterable[str]] = None
    ) -> int:
        return len(cls.detect_same_net_overlaps(board, nets=nets))

    @classmethod
    def detect_dangling_endpoints(
        cls,
        board: BoardModel,
        net: Optional[str] = None,
        layer: Optional[str] = None,
        tol: float = NODE_SNAP_TOL,
        anchor_tol: float = 0.03,
    ) -> List[Dict[str, Any]]:
        """Detect degree-1 endpoints not anchored to a same-net pad or via."""
        adj_map = cls.build_adjacency(board, net=net, layer=layer, tol=tol)
        dangling: List[Dict[str, Any]] = []

        pads_by_net: Dict[str, List[Pad]] = defaultdict(list)
        for p in board.pads:
            pads_by_net[p.net].append(p)
        vias_by_net: Dict[str, List[Via]] = defaultdict(list)
        for v in board.vias:
            vias_by_net[v.net].append(v)

        for (n, lyr), adj in adj_map.items():
            for nk, nbrs in adj.items():
                if len(nbrs) != 1:
                    continue
                x = nk[0] * tol
                y = nk[1] * tol
                anchored = False
                for p in pads_by_net.get(n, ()):
                    if p.covers_layer(lyr) and p.distance_to_point(x, y) <= anchor_tol:
                        anchored = True
                        break
                if not anchored:
                    for v in vias_by_net.get(n, ()):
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
    def pad_components(cls, board: BoardModel, net: str, tol: float = 0.05) -> List[Set[str]]:
        """Return connected components of pads (by ref.pin) on `net` in 3D."""
        pads = [p for p in board.pads if p.net == net]
        if not pads:
            return []
        tracks = [t for t in board.tracks if t.net == net]
        vias = [v for v in board.vias if v.net == net]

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
            if p.layer == "*.Cu":
                for lyr in set(t.layer for t in tracks) | set(
                    l for v in vias for l in v.layers
                ) | {"F.Cu", "B.Cu"}:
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
    """Atomically validates and applies geometric edits, rolling back on failure."""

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

    def _resolve_track_index(self, ref: Any) -> Optional[int]:
        if isinstance(ref, int):
            return ref if 0 <= ref < len(self.board.tracks) else None
        if isinstance(ref, dict):
            ref = Track.from_dict(ref)
        if isinstance(ref, Track):
            for i, t in enumerate(self.board.tracks):
                if t.matches(ref):
                    return i
        return None

    def _resolve_via_index(self, ref: Any) -> Optional[int]:
        if isinstance(ref, int):
            return ref if 0 <= ref < len(self.board.vias) else None
        if isinstance(ref, dict):
            ref = Via.from_dict(ref)
        if isinstance(ref, Via):
            for i, v in enumerate(self.board.vias):
                if v.matches(ref):
                    return i
        return None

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

        # Collect affected nets and resolve indices before mutating
        rem_t_idxs: List[int] = []
        for r in remove_tracks:
            idx = self._resolve_track_index(r)
            if idx is None:
                self.rolled_back += 1
                self.last_error = f"track_not_found:{r}"
                return False, self.last_error, None
            if idx not in rem_t_idxs:
                rem_t_idxs.append(idx)

        new_tracks: List[Track] = [
            Track.from_dict(t) if isinstance(t, dict) else copy.deepcopy(t)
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
            to_via = Via.from_dict(target) if isinstance(target, dict) else copy.deepcopy(target)
            move_v_items.append((idx, to_via))

        rem_v_idxs: List[int] = []
        for ref in remove_vias:
            idx = self._resolve_via_index(ref)
            if idx is None:
                self.rolled_back += 1
                self.last_error = f"remove_via_not_found:{ref}"
                return False, self.last_error, None
            if idx not in rem_v_idxs:
                rem_v_idxs.append(idx)

        new_vias: List[Via] = [
            Via.from_dict(v) if isinstance(v, dict) else copy.deepcopy(v)
            for v in add_vias
        ]

        affected_nets: Set[str] = set()
        for idx in rem_t_idxs:
            affected_nets.add(self.board.tracks[idx].net)
        for t in new_tracks:
            affected_nets.add(t.net)
        for idx, _ in mod_w_items:
            affected_nets.add(self.board.tracks[idx].net)
        for idx, to_v in move_v_items:
            affected_nets.add(self.board.vias[idx].net)
            affected_nets.add(to_v.net)
        for idx in rem_v_idxs:
            affected_nets.add(self.board.vias[idx].net)
        for v in new_vias:
            affected_nets.add(v.net)

        # Pre-mutation metrics
        pre_loops = NetGraph.count_loops(self.board, nets=affected_nets)
        pre_overlaps = NetGraph.count_overlaps(self.board, nets=affected_nets)
        pre_skews = self.board.diff_pair_skews()
        pre_pad_comps = (
            {n: len(NetGraph.pad_components(self.board, n)) for n in affected_nets}
            if require_connectivity
            else {}
        )

        # Snapshot for clean rollback
        snap_tracks = copy.deepcopy(self.board.tracks)
        snap_vias = copy.deepcopy(self.board.vias)

        # Record patch payload before modifying indices
        patch = DeltaPatch(
            remove_tracks=[self.board.tracks[i].to_dict() for i in sorted(rem_t_idxs)],
            add_tracks=[t.to_dict() for t in new_tracks],
            move_vias=[
                {"from": self.board.vias[i].to_dict(), "to": to_v.to_dict()}
                for i, to_v in move_v_items
            ],
            remove_vias=[self.board.vias[i].to_dict() for i in sorted(rem_v_idxs)],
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

        def rollback(err: str) -> Tuple[bool, Optional[str], Optional[DeltaPatch]]:
            self.board.tracks = snap_tracks
            self.board.vias = snap_vias
            self.rolled_back += 1
            self.last_error = err
            return False, err, None

        # Apply modifications tentatively
        mod_t_check: List[Track] = []
        for idx, nw in mod_w_items:
            if idx not in rem_t_idxs:
                self.board.tracks[idx].width = nw
                mod_t_check.append(self.board.tracks[idx])

        rem_t_set = set(rem_t_idxs)
        if rem_t_set:
            self.board.tracks = [
                t for i, t in enumerate(self.board.tracks) if i not in rem_t_set
            ]
        # Track indices of newly added tracks
        add_t_start = len(self.board.tracks)
        self.board.tracks.extend(new_tracks)

        moved_v_objs: List[Via] = []
        for idx, to_v in move_v_items:
            if idx not in rem_v_idxs:
                self.board.vias[idx] = to_v
                moved_v_objs.append(to_v)

        rem_v_set = set(rem_v_idxs)
        if rem_v_set:
            self.board.vias = [
                v for i, v in enumerate(self.board.vias) if i not in rem_v_set
            ]
        add_v_start = len(self.board.vias)
        self.board.vias.extend(new_vias)

        # (a) Clearance validation using SpatialGrid
        grid = SpatialGrid(cell_size=1.0).build(self.board)
        for i in range(add_t_start, len(self.board.tracks)):
            t = self.board.tracks[i]
            ok, clr, blocker = grid.check_track_clearance(
                t, self.board, min_clr=self.min_clearance
            )
            if not ok:
                return rollback(
                    f"clearance_violation:track:{t.net}:{clr:.4f}<{self.min_clearance:.4f}:{blocker}"
                )
        for t in mod_t_check:
            ok, clr, blocker = grid.check_track_clearance(
                t, self.board, min_clr=self.min_clearance
            )
            if not ok:
                return rollback(
                    f"clearance_violation:width:{t.net}:{clr:.4f}<{self.min_clearance:.4f}:{blocker}"
                )
        for v in moved_v_objs:
            ok, clr, blocker = grid.check_via_clearance(
                v, self.board, min_clr=self.min_clearance
            )
            if not ok:
                return rollback(
                    f"clearance_violation:via:{v.net}:{clr:.4f}<{self.min_clearance:.4f}:{blocker}"
                )
        for i in range(add_v_start, len(self.board.vias)):
            v = self.board.vias[i]
            ok, clr, blocker = grid.check_via_clearance(
                v, self.board, min_clr=self.min_clearance
            )
            if not ok:
                return rollback(
                    f"clearance_violation:add_via:{v.net}:{clr:.4f}<{self.min_clearance:.4f}:{blocker}"
                )

        # (b) Zero new closed loops
        post_loops = NetGraph.count_loops(self.board, nets=affected_nets)
        if post_loops > pre_loops:
            return rollback(f"new_closed_loop:{pre_loops}->{post_loops}")

        # (c) Zero new same-net overlaps
        post_overlaps = NetGraph.count_overlaps(self.board, nets=affected_nets)
        if post_overlaps > pre_overlaps:
            return rollback(f"new_same_net_overlap:{pre_overlaps}->{post_overlaps}")

        # (d) Diff-pair skew check
        post_skews = self.board.diff_pair_skews()
        for name, post in post_skews.items():
            if post["p"] not in affected_nets and post["n"] not in affected_nets:
                continue
            pre = pre_skews.get(name, post)
            pre_s = pre["skew"]
            post_s = post["skew"]
            limit = post["limit"]
            if limit is not None:
                # Must not worsen beyond protocol limit, nor increase if already passing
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

        # Optional: verify pad connectivity didn't split
        if require_connectivity:
            for n in affected_nets:
                post_c = len(NetGraph.pad_components(self.board, n))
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
