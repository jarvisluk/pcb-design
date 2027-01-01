#!/usr/bin/env python3
"""EDA-agnostic PCB silkscreen overlap and DFM audit script.

Zero third-party dependencies (Python 3 standard library only). Reads an
EDA-exported PCB JSON snapshot (generic schema or CAD export) and
runs eight deterministic silkscreen checks:

1. silk_overlap                    -- Same-layer silkscreen text-to-text / designator collisions (OBB SAT)
2. silk_to_pad                     -- Silkscreen text/lines overlapping or too close to exposed pads / solder mask openings
3. silk_to_hole                    -- Silkscreen text/lines overlapping mounting holes, NPTH drills, or un-tented vias
4. silk_to_edge                    -- Silkscreen text/lines clipped by or too close to board outline / edge
5. silk_dfm                        -- Minimum silkscreen text height and stroke/line width DFM limits
6. silkscreen_owner_distance       -- Designator drifting too far from its owning component body/pad bbox
7. silkscreen_owner_ambiguity      -- Designator closer to a different same-side component than its owner
8. silkscreen_orientation_consistency -- Non-standard or upside-down designator reading angles (prefer 0° / 90°)
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import _audit_output

MIL_TO_MM = 0.0254
EPS = 1e-6

ALL_CHECKS = (
    "silk_overlap",
    "silk_to_pad",
    "silk_to_hole",
    "silk_to_edge",
    "silk_dfm",
    "silkscreen_owner_distance",
    "silkscreen_owner_ambiguity",
    "silkscreen_orientation_consistency",
    "silk_outline_intrusion",
    "silk_under_component_body",
)

TOP_SILK_ALIASES = {
    "top_silk",
    "topsilk",
    "topsilkscreen",
    "top_silkscreen",
    "topsilkscreenlayer",
    "topsilklayer",
    "f.silks",
    "f_silks",
    "f.silkscreen",
    "f_silkscreen",
    "topoverlay",
    "top_overlay",
    "gto",
    "3",
}

BOT_SILK_ALIASES = {
    "bottom_silk",
    "bottomsilk",
    "bottomsilkscreen",
    "bottom_silkscreen",
    "bottomsilkscreenlayer",
    "bottomsilklayer",
    "b.silks",
    "b_silks",
    "b.silkscreen",
    "b_silkscreen",
    "bottomoverlay",
    "bottom_overlay",
    "gbo",
    "4",
}

TOP_SIDE_ALIASES = TOP_SILK_ALIASES | {"top", "t", "f", "front", "toplayer", "f.cu", "f_cu", "gtl", "1"}
BOT_SIDE_ALIASES = BOT_SILK_ALIASES | {"bottom", "bot", "b", "back", "bottomlayer", "b.cu", "b_cu", "gbl", "2"}
BOTH_SIDE_ALIASES = {"12", "multi", "multilayer", "all", "through", "tht", "pth", "*.cu", "both"}
OUTLINE_ALIASES = {"edge.cuts", "edge_cuts", "boardoutline", "board_outline", "outline", "11", "gm1", "keepout"}


@dataclass(frozen=True)
class OBB:
    cx: float
    cy: float
    half_w: float
    half_h: float
    angle_rad: float

    def corners(self) -> list[tuple[float, float]]:
        ca = math.cos(self.angle_rad)
        sa = math.sin(self.angle_rad)
        ux, uy = ca * self.half_w, sa * self.half_w
        vx, vy = -sa * self.half_h, ca * self.half_h
        return [
            (self.cx - ux - vx, self.cy - uy - vy),
            (self.cx + ux - vx, self.cy + uy - vy),
            (self.cx + ux + vx, self.cy + uy + vy),
            (self.cx - ux + vx, self.cy - uy + vy),
        ]

    def aabb(self) -> tuple[float, float, float, float]:
        ca = abs(math.cos(self.angle_rad))
        sa = abs(math.sin(self.angle_rad))
        ex = ca * self.half_w + sa * self.half_h
        ey = sa * self.half_w + ca * self.half_h
        return (self.cx - ex, self.cy - ey, self.cx + ex, self.cy + ey)

    def axes(self) -> tuple[tuple[float, float], tuple[float, float]]:
        ca = math.cos(self.angle_rad)
        sa = math.sin(self.angle_rad)
        return ((ca, sa), (-sa, ca))


@dataclass(frozen=True)
class SilkText:
    text_id: str
    text: str
    layer: str  # "TOP" or "BOTTOM"
    x: float
    y: float
    height: float
    stroke_width: float
    rotation_deg: float
    obb: OBB
    kind: str = "text"  # "designator" or "text"
    comp: str = ""
    explicit_bbox: bool = False
    allow_on_body: bool = False


@dataclass(frozen=True)
class SilkLine:
    line_id: str
    layer: str  # "TOP" or "BOTTOM"
    sx: float
    sy: float
    ex: float
    ey: float
    width: float
    comp: str = ""

    def aabb(self) -> tuple[float, float, float, float]:
        r = self.width * 0.5
        return (
            min(self.sx, self.ex) - r,
            min(self.sy, self.ey) - r,
            max(self.sx, self.ex) + r,
            max(self.sy, self.ey) + r,
        )


@dataclass(frozen=True)
class Pad:
    pad_id: str
    layer: str  # "TOP", "BOTTOM", or "BOTH"
    x: float
    y: float
    width: float
    height: float
    rotation_deg: float
    shape: str  # "circle", "rect", "oval"
    mask_expansion: float
    is_through_hole: bool
    comp: str = ""
    num: str = ""
    net: str = ""

    def effective_dims(self) -> tuple[float, float]:
        ew = max(self.width, 0.0) + 2.0 * max(self.mask_expansion, 0.0)
        eh = max(self.height, 0.0) + 2.0 * max(self.mask_expansion, 0.0)
        return ew, eh

    def obb(self) -> OBB:
        ew, eh = self.effective_dims()
        return OBB(self.x, self.y, ew * 0.5, eh * 0.5, math.radians(self.rotation_deg))

    def _oval_capsule(self) -> tuple[float, float, float, float, float]:
        """Return (x1, y1, x2, y2, radius) for an expanded oval/stadium pad."""
        ew, eh = self.effective_dims()
        if ew >= eh:
            r = 0.5 * eh
            half_len = 0.5 * (ew - eh)
            ang = math.radians(self.rotation_deg)
        else:
            r = 0.5 * ew
            half_len = 0.5 * (eh - ew)
            ang = math.radians(self.rotation_deg) + 0.5 * math.pi
        dx = math.cos(ang) * half_len
        dy = math.sin(ang) * half_len
        return (self.x - dx, self.y - dy, self.x + dx, self.y + dy, r)

    def aabb(self) -> tuple[float, float, float, float]:
        if self.shape == "circle":
            ew, eh = self.effective_dims()
            r = max(ew, eh) * 0.5
            return (self.x - r, self.y - r, self.x + r, self.y + r)
        if self.shape == "oval":
            x1, y1, x2, y2, r = self._oval_capsule()
            return (min(x1, x2) - r, min(y1, y2) - r, max(x1, x2) + r, max(y1, y2) + r)
        return self.obb().aabb()


@dataclass(frozen=True)
class Via:
    via_id: str
    x: float
    y: float
    diameter: float
    hole: float
    tented: bool
    net: str = ""


@dataclass(frozen=True)
class Hole:
    hole_id: str
    x: float
    y: float
    diameter: float
    kind: str = "hole"  # "mounting_hole", "npth", "hole"


@dataclass(frozen=True)
class OutlineSeg:
    sx: float
    sy: float
    ex: float
    ey: float


@dataclass(frozen=True)
class ComponentBox:
    ref: str
    layer: str  # "TOP" or "BOTTOM"
    min_x: float
    min_y: float
    max_x: float
    max_y: float
    rotation_deg: float = 0.0
    bbox_source: str = ""  # "courtyard" | "assembly" | "pad_bounds" | ""
    enclosure: bool = False

    @property
    def cx(self) -> float:
        return 0.5 * (self.min_x + self.max_x)

    @property
    def cy(self) -> float:
        return 0.5 * (self.min_y + self.max_y)

    def obb(self) -> OBB:
        return OBB(
            self.cx,
            self.cy,
            0.5 * max(self.max_x - self.min_x, 0.0),
            0.5 * max(self.max_y - self.min_y, 0.0),
            math.radians(self.rotation_deg),
        )

    def aabb(self) -> tuple[float, float, float, float]:
        if abs(self.rotation_deg) <= EPS:
            return (self.min_x, self.min_y, self.max_x, self.max_y)
        return self.obb().aabb()


@dataclass
class Finding:
    check: str
    severity: str  # ERROR, WARN, INFO
    layer: str
    element: str
    message: str
    coords_mm: list[list[float]] = field(default_factory=list)
    details: dict[str, Any] = field(default_factory=dict)


@dataclass
class CheckConfig:
    units: str = "auto"
    silk_gap_mm: float = 0.0
    pad_clearance_mm: float = 0.15
    pad_error_clearance_mm: float = 0.10
    hole_clearance_mm: float = 0.15
    edge_clearance_mm: float = 0.20
    min_text_height_mm: float = 0.80
    hard_min_text_height_mm: float = 0.60
    min_stroke_width_mm: float = 0.15
    hard_min_stroke_width_mm: float = 0.10
    default_mask_expansion_mm: float = 0.05
    char_aspect: float = 0.65
    hole_severity: str = "ERROR"
    via_severity: str = "WARN"
    check_tented_vias: bool = False
    use_aabb_only: bool = False
    max_owner_dist_mm: float = 2.0
    owner_ambiguity_margin_mm: float = 0.15
    orientation_tol_deg: float = 2.0
    outline_clearance_mm: float = 0.0
    report_info: bool = False
    enabled_checks: tuple[str, ...] = ALL_CHECKS


def _to_float(val: Any, default: float = 0.0) -> float:
    if val is None:
        return default
    try:
        num = float(val)
        return num if math.isfinite(num) else default
    except (TypeError, ValueError):
        return default


def _first_present(obj: dict[str, Any], keys: tuple[str, ...], default: Any = None) -> Any:
    for k in keys:
        if k in obj and obj[k] is not None:
            return obj[k]
    return default


def _unwrap_list(val: Any) -> list[Any]:
    if isinstance(val, list):
        return val
    if isinstance(val, dict) and isinstance(val.get("result"), list):
        return val["result"]
    return []


def _norm_silk_layer(layer: Any, strict_silk_only: bool = False) -> str | None:
    if layer is None or str(layer).strip() == "":
        return None if strict_silk_only else "TOP"
    s = str(layer).strip().lower()
    if s in TOP_SILK_ALIASES:
        return "TOP"
    if s in BOT_SILK_ALIASES:
        return "BOTTOM"
    if not strict_silk_only:
        if s in TOP_SIDE_ALIASES:
            return "TOP"
        if s in BOT_SIDE_ALIASES:
            return "BOTTOM"
    if "silk" in s or "overlay" in s:
        if "bot" in s or s.startswith("b.") or s.startswith("b_"):
            return "BOTTOM"
        return "TOP"
    return None


def _norm_pad_layer(layer: Any, is_th: bool, layer_count: int | None = None) -> str:
    if is_th:
        return "BOTH"
    if layer is None or str(layer).strip() == "":
        return "TOP"
    s = str(layer).strip().lower()
    if s in BOTH_SIDE_ALIASES:
        return "BOTH"
    if s in ("l2", "layer2", "layer_2", "2"):
        if layer_count is None or layer_count <= 2:
            return "BOTTOM"
        return "TOP"
    if s in BOT_SIDE_ALIASES or "bot" in s or "back" in s or s.startswith("b.") or s.startswith("b_"):
        return "BOTTOM"
    return "TOP"


def _detect_units(raw: dict[str, Any], requested: str) -> str:
    if requested in ("mm", "mil"):
        return requested
    explicit = str(raw.get("units") or raw.get("unit") or "").strip().lower()
    if explicit in ("mm", "millimeter", "millimeters"):
        return "mm"
    if explicit in ("mil", "mils", "thou"):
        return "mil"

    text_heights: list[float] = []
    for key in ("silk_texts", "silkTexts", "silkscreen_texts", "texts", "strings", "designators"):
        for item in _unwrap_list(raw.get(key))[:300]:
            if isinstance(item, dict):
                h = _to_float(_first_present(item, ("height", "h", "fontSize", "font_size", "size", "sizeY")), 0.0)
                if h > 0:
                    text_heights.append(h)

    if text_heights:
        med_h = statistics.median(text_heights)
        return "mil" if med_h >= 10.0 else "mm"

    line_widths: list[float] = []
    for key in ("silk_lines", "silkLines", "silkscreen_lines", "graphics", "lines"):
        for item in _unwrap_list(raw.get(key))[:300]:
            if isinstance(item, dict):
                w = _to_float(_first_present(item, ("w", "width", "strokeWidth", "stroke_width", "lineWidth")), 0.0)
                if w > 0:
                    line_widths.append(w)
    if line_widths:
        return "mil" if statistics.median(line_widths) >= 2.0 else "mm"

    via_ds: list[float] = []
    for v in _unwrap_list(raw.get("vias"))[:200]:
        if isinstance(v, dict):
            d = _to_float(_first_present(v, ("d", "diameter", "outerDiameter")), 0.0)
            if d > 0:
                via_ds.append(d)
    if via_ds:
        return "mil" if statistics.median(via_ds) >= 8.0 else "mm"

    return "mm"


def _build_text_obb(
    item: dict[str, Any],
    text_str: str,
    x: float,
    y: float,
    height: float,
    rot_deg: float,
    scale: float,
    char_aspect: float,
) -> tuple[OBB, bool]:
    corners = _first_present(item, ("corners", "obb_corners"))
    if isinstance(corners, list) and len(corners) >= 4:
        pts = [(_to_float(c[0]) * scale, _to_float(c[1]) * scale) for c in corners[:4] if isinstance(c, (list, tuple)) and len(c) >= 2]
        if len(pts) == 4:
            cx = sum(p[0] for p in pts) / 4.0
            cy = sum(p[1] for p in pts) / 4.0
            e1x, e1y = pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]
            e2x, e2y = pts[3][0] - pts[0][0], pts[3][1] - pts[0][1]
            hw = 0.5 * math.hypot(e1x, e1y)
            hh = 0.5 * math.hypot(e2x, e2y)
            ang = math.atan2(e1y, e1x)
            return OBB(cx, cy, max(hw, 1e-4), max(hh, 1e-4), ang), True

    bbox = item.get("bbox")
    if isinstance(bbox, list) and len(bbox) == 4:
        x0, y0, x1, y1 = (_to_float(v) * scale for v in bbox)
        cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        hw, hh = 0.5 * abs(x1 - x0), 0.5 * abs(y1 - y0)
        return OBB(cx, cy, max(hw, 1e-4), max(hh, 1e-4), 0.0), True
    if isinstance(bbox, dict):
        if "minX" in bbox and "maxX" in bbox:
            x0 = _to_float(bbox["minX"]) * scale
            y0 = _to_float(bbox["minY"]) * scale
            x1 = _to_float(bbox["maxX"]) * scale
            y1 = _to_float(bbox["maxY"]) * scale
            return OBB(0.5 * (x0 + x1), 0.5 * (y0 + y1), max(0.5 * abs(x1 - x0), 1e-4), max(0.5 * abs(y1 - y0), 1e-4), 0.0), True
        if "width" in bbox and "height" in bbox:
            bw = _to_float(bbox["width"]) * scale
            bh = _to_float(bbox["height"]) * scale
            bx = _to_float(bbox.get("x"), x / scale) * scale
            by = _to_float(bbox.get("y"), y / scale) * scale
            ang = math.radians(_to_float(bbox.get("rotation"), rot_deg))
            return OBB(bx, by, max(bw * 0.5, 1e-4), max(bh * 0.5, 1e-4), ang), True

    explicit_w = _first_present(item, ("boxWidth", "box_width", "textWidth", "text_width", "bboxWidth"))
    lines = text_str.splitlines() or [text_str]
    max_chars = max((len(ln) for ln in lines), default=1)
    n_lines = max(len(lines), 1)
    h_eff = max(height, 0.1) * (1.0 if n_lines == 1 else (n_lines + 0.25 * (n_lines - 1)))
    if explicit_w is not None:
        w_eff = max(_to_float(explicit_w) * scale, 0.1)
        has_explicit = True
    else:
        w_eff = max(max_chars * max(height, 0.1) * char_aspect, max(height, 0.1) * 0.5)
        has_explicit = False

    anchor = str(_first_present(item, ("anchor", "align", "justify", "origin"), "center")).strip().lower()
    local_dx = 0.0
    local_dy = 0.0
    if "left" in anchor:
        local_dx = 0.5 * w_eff
    elif "right" in anchor:
        local_dx = -0.5 * w_eff
    if "bottom" in anchor:
        local_dy = 0.5 * h_eff
    elif "top" in anchor:
        local_dy = -0.5 * h_eff

    ang = math.radians(rot_deg)
    ca, sa = math.cos(ang), math.sin(ang)
    cx = x + local_dx * ca - local_dy * sa
    cy = y + local_dx * sa + local_dy * ca
    return OBB(cx, cy, w_eff * 0.5, h_eff * 0.5, ang), has_explicit


def _extract_pad_info(
    raw_pad: dict[str, Any],
    scale: float,
    default_sm: float,
    layer_count: int | None = None,
) -> Pad:
    x = _to_float(_first_present(raw_pad, ("x", "centerX", "cx"))) * scale
    y = _to_float(_first_present(raw_pad, ("y", "centerY", "cy"))) * scale
    w = _to_float(_first_present(raw_pad, ("width", "w", "sizeX", "size_x")), 0.0)
    h = _to_float(_first_present(raw_pad, ("height", "h", "sizeY", "size_y")), 0.0)
    shape_raw = str(_first_present(raw_pad, ("shape", "padShape", "type"), "")).strip().lower()

    pad_spec = raw_pad.get("pad")
    if isinstance(pad_spec, list) and len(pad_spec) >= 2:
        if not shape_raw and isinstance(pad_spec[0], str):
            shape_raw = pad_spec[0].strip().lower()
        w = _to_float(pad_spec[1], w)
        h = _to_float(pad_spec[2], w) if len(pad_spec) >= 3 else w

    if w <= 0 and h <= 0:
        d = _to_float(_first_present(raw_pad, ("d", "diameter")), 0.0)
        w = h = d
    elif h <= 0:
        h = w
    elif w <= 0:
        w = h

    hole = raw_pad.get("hole")
    is_th = False
    if isinstance(hole, list) and len(hole) >= 2 and _to_float(hole[1], 0.0) > 0:
        is_th = True
    elif isinstance(hole, (int, float)) and float(hole) > 0:
        is_th = True
    elif _to_float(_first_present(raw_pad, ("holeDiameter", "hole_diameter", "drill")), 0.0) > 0:
        is_th = True

    layer = _norm_pad_layer(raw_pad.get("layer"), is_th, layer_count=layer_count)
    if layer == "BOTH":
        is_th = True

    if shape_raw in ("circle", "round", "ellipse") and abs(w - h) <= 1e-4:
        shape = "circle"
    elif shape_raw in ("oval", "obround", "stadium"):
        shape = "oval"
    else:
        shape = "rect"

    rot = _to_float(_first_present(raw_pad, ("rotation", "rot", "angle")), 0.0)
    sm_raw = _first_present(raw_pad, ("solderMaskExpansion", "solder_mask_expansion", "maskExpansion", "mask_expansion", "smExpansion"))
    sm_exp = _to_float(sm_raw) * scale if sm_raw is not None else default_sm

    return Pad(
        pad_id=str(raw_pad.get("id") or ""),
        layer=layer,
        x=x,
        y=y,
        width=w * scale,
        height=h * scale,
        rotation_deg=rot,
        shape=shape,
        mask_expansion=sm_exp,
        is_through_hole=is_th,
        comp=str(_first_present(raw_pad, ("comp", "component", "ref"), "")),
        num=str(_first_present(raw_pad, ("num", "number", "pin"), "")),
        net=str(raw_pad.get("net") or ""),
    )


def _is_via_tented(raw_via: dict[str, Any]) -> bool:
    for key in ("tented", "isTented", "is_tented", "solderMaskTented", "solder_mask_tented", "covered", "plugged"):
        if key in raw_via and raw_via[key] is not None:
            val = raw_via[key]
            if isinstance(val, bool):
                return val
            if isinstance(val, (int, float)):
                return bool(val)
            if isinstance(val, str):
                return val.strip().lower() in ("true", "1", "yes", "tented", "covered", "plugged", "both")
    tenting = raw_via.get("tenting") or raw_via.get("solderMask") or raw_via.get("solder_mask")
    if isinstance(tenting, str):
        s = tenting.strip().lower()
        if s in ("none", "open", "untented", "exposed", "false", "0"):
            return False
        if s in ("top", "bottom", "both", "tented", "covered", "true", "1"):
            return True
    return False


def _parse_outline(raw: dict[str, Any], scale: float) -> tuple[list[OutlineSeg], list[list[tuple[float, float]]]]:
    segs: list[OutlineSeg] = []
    polygons: list[list[tuple[float, float]]] = []

    raw_outline = _first_present(
        raw,
        ("board_outline", "boardOutline", "outline", "edge_cuts", "edgeCuts", "board_edges", "boardEdges", "board"),
    )

    def add_poly(pts_raw: list[Any]) -> None:
        pts: list[tuple[float, float]] = []
        for p in pts_raw:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                pts.append((_to_float(p[0]) * scale, _to_float(p[1]) * scale))
            elif isinstance(p, dict) and ("x" in p and "y" in p):
                pts.append((_to_float(p["x"]) * scale, _to_float(p["y"]) * scale))
        if len(pts) >= 3:
            if math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < 1e-4:
                pts = pts[:-1]
            if len(pts) >= 3:
                polygons.append(pts)
                for i in range(len(pts)):
                    x1, y1 = pts[i]
                    x2, y2 = pts[(i + 1) % len(pts)]
                    if math.hypot(x2 - x1, y2 - y1) > 1e-5:
                        segs.append(OutlineSeg(x1, y1, x2, y2))

    def add_rect(x0: float, y0: float, x1: float, y1: float) -> None:
        pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        polygons.append(pts)
        for i in range(4):
            segs.append(OutlineSeg(pts[i][0], pts[i][1], pts[(i + 1) % 4][0], pts[(i + 1) % 4][1]))

    if isinstance(raw_outline, dict):
        if "minX" in raw_outline and "maxX" in raw_outline:
            add_rect(
                _to_float(raw_outline["minX"]) * scale,
                _to_float(raw_outline["minY"]) * scale,
                _to_float(raw_outline["maxX"]) * scale,
                _to_float(raw_outline["maxY"]) * scale,
            )
        elif "width" in raw_outline and "height" in raw_outline:
            x0 = _to_float(raw_outline.get("x"), 0.0) * scale
            y0 = _to_float(raw_outline.get("y"), 0.0) * scale
            add_rect(x0, y0, x0 + _to_float(raw_outline["width"]) * scale, y0 + _to_float(raw_outline["height"]) * scale)
        else:
            for k in ("segments", "lines", "edges"):
                for s in _unwrap_list(raw_outline.get(k)):
                    if isinstance(s, dict):
                        sx = _to_float(_first_present(s, ("sx", "startX", "x1"))) * scale
                        sy = _to_float(_first_present(s, ("sy", "startY", "y1"))) * scale
                        ex = _to_float(_first_present(s, ("ex", "endX", "x2"))) * scale
                        ey = _to_float(_first_present(s, ("ey", "endY", "y2"))) * scale
                        if math.hypot(ex - sx, ey - sy) > 1e-5:
                            segs.append(OutlineSeg(sx, sy, ex, ey))
            for k in ("polygon", "points", "vertices"):
                pts_raw = raw_outline.get(k)
                if isinstance(pts_raw, list) and pts_raw:
                    add_poly(pts_raw)
            for poly in _unwrap_list(raw_outline.get("polygons")):
                if isinstance(poly, list):
                    add_poly(poly)
    elif isinstance(raw_outline, list) and raw_outline:
        first = raw_outline[0]
        if isinstance(first, (list, tuple)) and len(first) == 2 and all(isinstance(v, (int, float)) for v in first):
            add_poly(raw_outline)
        elif isinstance(first, dict) and ("sx" in first or "startX" in first or "x1" in first):
            for s in raw_outline:
                if isinstance(s, dict):
                    sx = _to_float(_first_present(s, ("sx", "startX", "x1"))) * scale
                    sy = _to_float(_first_present(s, ("sy", "startY", "y1"))) * scale
                    ex = _to_float(_first_present(s, ("ex", "endX", "x2"))) * scale
                    ey = _to_float(_first_present(s, ("ey", "endY", "y2"))) * scale
                    if math.hypot(ex - sx, ey - sy) > 1e-5:
                        segs.append(OutlineSeg(sx, sy, ex, ey))
        elif isinstance(first, dict) and ("x" in first and "y" in first):
            add_poly(raw_outline)

    if not segs:
        for key in ("graphics", "lines"):
            for g in _unwrap_list(raw.get(key)):
                if not isinstance(g, dict):
                    continue
                l_str = str(g.get("layer") or "").strip().lower()
                if l_str in OUTLINE_ALIASES:
                    sx = _to_float(_first_present(g, ("sx", "startX", "x1"))) * scale
                    sy = _to_float(_first_present(g, ("sy", "startY", "y1"))) * scale
                    ex = _to_float(_first_present(g, ("ex", "endX", "x2"))) * scale
                    ey = _to_float(_first_present(g, ("ey", "endY", "y2"))) * scale
                    if math.hypot(ex - sx, ey - sy) > 1e-5:
                        segs.append(OutlineSeg(sx, sy, ex, ey))

    if segs and not polygons:
        polygons = _chain_segments_to_polygons(segs)

    return segs, polygons


def _parse_cutouts(raw: dict[str, Any], scale: float) -> tuple[list[OutlineSeg], list[list[tuple[float, float]]]]:
    """Parse inner PCB cutouts / milled windows from JSON.

    Supports keys: cutouts, slots, board_cutouts, boardCutouts.
    Supports item formats:
      - {"polygon"|"points"|"vertices": [[x, y], ...]}
      - {"polygons": [[[x, y], ...], ...]}
      - {"minX", "minY", "maxX", "maxY"}
      - {"x", "y", "width", "height"}
      - {"bbox": [x0, y0, x1, y1]}
      - [[x, y], ...] or [{"x": ..., "y": ...}, ...]
    """
    segs: list[OutlineSeg] = []
    polygons: list[list[tuple[float, float]]] = []

    def add_poly(pts_raw: list[Any]) -> None:
        pts: list[tuple[float, float]] = []
        for p in pts_raw:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                pts.append((_to_float(p[0]) * scale, _to_float(p[1]) * scale))
            elif isinstance(p, dict) and ("x" in p and "y" in p):
                pts.append((_to_float(p["x"]) * scale, _to_float(p["y"]) * scale))
        if len(pts) >= 3:
            if math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < 1e-4:
                pts = pts[:-1]
            if len(pts) >= 3:
                polygons.append(pts)
                for i in range(len(pts)):
                    x1, y1 = pts[i]
                    x2, y2 = pts[(i + 1) % len(pts)]
                    if math.hypot(x2 - x1, y2 - y1) > 1e-5:
                        segs.append(OutlineSeg(x1, y1, x2, y2))

    def add_rect(x0: float, y0: float, x1: float, y1: float) -> None:
        if abs(x1 - x0) <= 1e-5 or abs(y1 - y0) <= 1e-5:
            return
        pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        add_poly(pts)

    for key in ("cutouts", "slots", "board_cutouts", "boardCutouts"):
        for item in _unwrap_list(raw.get(key)):
            if isinstance(item, dict):
                added = False
                for pk in ("polygon", "points", "vertices"):
                    pts_raw = item.get(pk)
                    if isinstance(pts_raw, list) and len(pts_raw) >= 3:
                        add_poly(pts_raw)
                        added = True
                        break
                if not added:
                    for poly in _unwrap_list(item.get("polygons")):
                        if isinstance(poly, list) and len(poly) >= 3:
                            add_poly(poly)
                            added = True
                if not added:
                    if "minX" in item and "maxX" in item and "minY" in item and "maxY" in item:
                        add_rect(
                            _to_float(item["minX"]) * scale,
                            _to_float(item["minY"]) * scale,
                            _to_float(item["maxX"]) * scale,
                            _to_float(item["maxY"]) * scale,
                        )
                    elif "width" in item and "height" in item:
                        x0 = _to_float(item.get("x"), 0.0) * scale
                        y0 = _to_float(item.get("y"), 0.0) * scale
                        add_rect(
                            x0,
                            y0,
                            x0 + _to_float(item["width"]) * scale,
                            y0 + _to_float(item["height"]) * scale,
                        )
                    elif isinstance(item.get("bbox"), list) and len(item["bbox"]) == 4:
                        x0, y0, x1, y1 = (_to_float(v) * scale for v in item["bbox"])
                        add_rect(x0, y0, x1, y1)
            elif isinstance(item, list) and len(item) >= 3:
                add_poly(item)

    return segs, polygons


def _chain_segments_to_polygons(segs: list[OutlineSeg], tol: float = 0.05) -> list[list[tuple[float, float]]]:
    remaining = list(segs)
    polys: list[list[tuple[float, float]]] = []
    while remaining:
        first = remaining.pop(0)
        chain: list[tuple[float, float]] = [(first.sx, first.sy), (first.ex, first.ey)]
        changed = True
        while changed:
            changed = False
            tx, ty = chain[-1]
            for idx, s in enumerate(remaining):
                if math.hypot(s.sx - tx, s.sy - ty) <= tol:
                    chain.append((s.ex, s.ey))
                    remaining.pop(idx)
                    changed = True
                    break
                if math.hypot(s.ex - tx, s.ey - ty) <= tol:
                    chain.append((s.sx, s.sy))
                    remaining.pop(idx)
                    changed = True
                    break
        if len(chain) >= 4 and math.hypot(chain[0][0] - chain[-1][0], chain[0][1] - chain[-1][1]) <= tol:
            polys.append(chain[:-1])
    return polys


def parse_board(
    raw: dict[str, Any], config: CheckConfig
) -> tuple[list[SilkText], list[SilkLine], list[Pad], list[Via], list[Hole], list[OutlineSeg], list[list[tuple[float, float]]], str]:
    units = _detect_units(raw, config.units)
    scale = MIL_TO_MM if units == "mil" else 1.0

    texts: list[SilkText] = []
    text_sources: list[tuple[str, bool]] = [
        ("silk_texts", False),
        ("silkTexts", False),
        ("silkscreen_texts", False),
        ("designators", False),
        ("texts", True),
        ("strings", True),
        ("labels", True),
    ]
    seen_text_ids: set[str] = set()
    for key, mixed_layer in text_sources:
        for idx, item in enumerate(_unwrap_list(raw.get(key))):
            if not isinstance(item, dict):
                continue
            if item.get("visible") is False or item.get("hidden") is True or item.get("hide") is True:
                continue
            layer = _norm_silk_layer(item.get("layer"), strict_silk_only=mixed_layer and item.get("layer") is not None)
            if layer is None:
                continue
            txt = str(_first_present(item, ("text", "value", "string", "name", "designator", "ref"), "")).strip()
            if not txt:
                continue
            tid = str(item.get("id") or f"{key}_{idx}")
            if tid in seen_text_ids:
                continue
            seen_text_ids.add(tid)
            x = _to_float(_first_present(item, ("x", "cx", "centerX", "posX"))) * scale
            y = _to_float(_first_present(item, ("y", "cy", "centerY", "posY"))) * scale
            h = _to_float(_first_present(item, ("height", "h", "fontSize", "font_size", "size", "sizeY")), 0.0) * scale
            sw = _to_float(_first_present(item, ("strokeWidth", "stroke_width", "lineWidth", "line_width", "thickness", "stroke")), 0.0) * scale
            rot = _to_float(_first_present(item, ("rotation", "rot", "angle")), 0.0)
            obb, has_explicit = _build_text_obb(item, txt, x, y, h if h > 0 else 1.0, rot, scale, config.char_aspect)
            kind = str(item.get("kind") or ("designator" if key == "designators" or item.get("isDesignator") else "text"))
            comp = str(_first_present(item, ("comp", "component", "owner", "refdes", "parent"), ""))
            allow_on_body = bool(item.get("allow_on_body") or item.get("allowOnBody"))
            texts.append(
                SilkText(
                    text_id=tid,
                    text=txt,
                    layer=layer,
                    x=x,
                    y=y,
                    height=h,
                    stroke_width=sw,
                    rotation_deg=rot,
                    obb=obb,
                    kind=kind,
                    comp=comp,
                    explicit_bbox=has_explicit,
                    allow_on_body=allow_on_body,
                )
            )

    for c_key in ("components", "footprints"):
        for idx, comp in enumerate(_unwrap_list(raw.get(c_key))):
            if not isinstance(comp, dict):
                continue
            des = comp.get("designator")
            if isinstance(des, dict):
                if des.get("visible") is False or des.get("hidden") is True:
                    continue
                layer = _norm_silk_layer(des.get("layer") or comp.get("layer"), strict_silk_only=False) or "TOP"
                txt = str(_first_present(des, ("text", "value", "name"), comp.get("ref") or comp.get("name") or "")).strip()
                if not txt:
                    continue
                tid = str(des.get("id") or f"comp_des_{idx}")
                if tid in seen_text_ids:
                    continue
                seen_text_ids.add(tid)
                x = _to_float(_first_present(des, ("x", "cx"), comp.get("x"))) * scale
                y = _to_float(_first_present(des, ("y", "cy"), comp.get("y"))) * scale
                h = _to_float(_first_present(des, ("height", "h", "fontSize", "size")), 0.0) * scale
                sw = _to_float(_first_present(des, ("strokeWidth", "stroke_width", "lineWidth", "thickness")), 0.0) * scale
                rot = _to_float(_first_present(des, ("rotation", "rot", "angle")), 0.0)
                obb, has_explicit = _build_text_obb(des, txt, x, y, h if h > 0 else 1.0, rot, scale, config.char_aspect)
                texts.append(
                    SilkText(
                        text_id=tid,
                        text=txt,
                        layer=layer,
                        x=x,
                        y=y,
                        height=h,
                        stroke_width=sw,
                        rotation_deg=rot,
                        obb=obb,
                        kind="designator",
                        comp=str(comp.get("ref") or comp.get("name") or ""),
                        explicit_bbox=has_explicit,
                        allow_on_body=bool(des.get("allow_on_body") or des.get("allowOnBody")),
                    )
                )

    def _discretize_arc(
        lid_base: str,
        layer_name: str,
        cx: float,
        cy: float,
        radius: float,
        start_deg: float,
        end_deg: float,
        line_w: float,
        owner: str,
    ) -> None:
        if radius <= 1e-5:
            return
        sweep = end_deg - start_deg
        if abs(sweep) <= 1e-6:
            return
        arc_len = abs(math.radians(sweep)) * radius
        n_segs = max(8, min(64, int(math.ceil(arc_len / 0.2)))) if abs(sweep) < 359.999 else max(16, min(64, int(math.ceil(2.0 * math.pi * radius / 0.2))))
        step = sweep / n_segs
        prev_x = cx + radius * math.cos(math.radians(start_deg))
        prev_y = cy + radius * math.sin(math.radians(start_deg))
        for i in range(1, n_segs + 1):
            ang = math.radians(start_deg + i * step)
            nx = cx + radius * math.cos(ang)
            ny = cy + radius * math.sin(ang)
            if math.hypot(nx - prev_x, ny - prev_y) > 1e-5:
                silk_lines.append(SilkLine(f"{lid_base}_{i - 1}", layer_name, prev_x, prev_y, nx, ny, line_w, owner))
            prev_x, prev_y = nx, ny

    def _append_polyline(
        lid_base: str,
        layer_name: str,
        pts_raw: list[Any],
        closed: bool,
        line_w: float,
        owner: str,
    ) -> None:
        pts: list[tuple[float, float]] = []
        for p in pts_raw:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                pts.append((_to_float(p[0]) * scale, _to_float(p[1]) * scale))
            elif isinstance(p, dict) and ("x" in p and "y" in p):
                pts.append((_to_float(p["x"]) * scale, _to_float(p["y"]) * scale))
        if len(pts) < 2:
            return
        n = len(pts)
        count = n if closed else n - 1
        for i in range(count):
            x1, y1 = pts[i]
            x2, y2 = pts[(i + 1) % n]
            if math.hypot(x2 - x1, y2 - y1) > 1e-5:
                silk_lines.append(SilkLine(f"{lid_base}_{i}", layer_name, x1, y1, x2, y2, line_w, owner))

    def _append_rect(
        lid_base: str,
        layer_name: str,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        line_w: float,
        owner: str,
        rot_deg: float = 0.0,
    ) -> None:
        if abs(x1 - x0) <= 1e-5 or abs(y1 - y0) <= 1e-5:
            return
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        if abs(rot_deg) > EPS:
            cx_r, cy_r = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
            ca, sa = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))
            corners = [
                (cx_r + (px - cx_r) * ca - (py - cy_r) * sa, cy_r + (px - cx_r) * sa + (py - cy_r) * ca)
                for px, py in corners
            ]
        for i in range(4):
            a_pt, b_pt = corners[i], corners[(i + 1) % 4]
            if math.hypot(b_pt[0] - a_pt[0], b_pt[1] - a_pt[1]) > 1e-5:
                silk_lines.append(SilkLine(f"{lid_base}_{i}", layer_name, a_pt[0], a_pt[1], b_pt[0], b_pt[1], line_w, owner))

    def _append_graphic_item(
        item: dict[str, Any],
        default_layer: str | None,
        default_comp: str,
        lid_fallback: str,
        strict_silk_only: bool,
    ) -> None:
        raw_layer = item.get("layer")
        if raw_layer is None and default_layer is not None:
            layer_name = default_layer
        else:
            layer_name = _norm_silk_layer(raw_layer, strict_silk_only=strict_silk_only)
        if layer_name is None:
            return
        w = _to_float(_first_present(item, ("strokeWidth", "stroke_width", "lineWidth", "line_width", "thickness", "w", "width")), 0.0) * scale
        comp = str(_first_present(item, ("comp", "component", "owner", "refdes", "ref", "parent"), default_comp)).strip()
        lid = str(item.get("id") or lid_fallback)
        ptype = str(_first_present(item, ("type", "kind", "shape", "primitive"), "")).strip().lower()

        # Nested segments list
        if isinstance(item.get("segments"), list):
            for s_idx, seg in enumerate(item["segments"]):
                if isinstance(seg, dict):
                    _append_graphic_item(seg, layer_name, comp, f"{lid}_s{s_idx}", strict_silk_only=False)
                elif isinstance(seg, (list, tuple)) and len(seg) == 2 and isinstance(seg[0], (list, tuple)):
                    _append_polyline(f"{lid}_s{s_idx}", layer_name, list(seg), False, w, comp)
            return

        # Straight line segment
        if _first_present(item, ("sx", "startX", "x1")) is not None and _first_present(item, ("ex", "endX", "x2")) is not None:
            sx = _to_float(_first_present(item, ("sx", "startX", "x1"))) * scale
            sy = _to_float(_first_present(item, ("sy", "startY", "y1"))) * scale
            ex = _to_float(_first_present(item, ("ex", "endX", "x2"))) * scale
            ey = _to_float(_first_present(item, ("ey", "endY", "y2"))) * scale
            if math.hypot(ex - sx, ey - sy) > 1e-5:
                silk_lines.append(SilkLine(lid, layer_name, sx, sy, ex, ey, w, comp))
            return

        # Circle primitive
        if ptype == "circle" or (
            ptype in ("", "silk_circle")
            and _first_present(item, ("r", "radius")) is not None
            and _first_present(item, ("startAngle", "start_angle", "endAngle", "end_angle", "sweepAngle", "sweep")) is None
        ):
            r = _to_float(_first_present(item, ("r", "radius", "diameter", "d")), 0.0) * scale
            if _first_present(item, ("r", "radius")) is None and _first_present(item, ("diameter", "d")) is not None:
                r *= 0.5
            cx = _to_float(_first_present(item, ("cx", "centerX", "x"))) * scale
            cy = _to_float(_first_present(item, ("cy", "centerY", "y"))) * scale
            _discretize_arc(lid, layer_name, cx, cy, r, 0.0, 360.0, w, comp)
            return

        # Arc primitive
        if ptype == "arc" or (
            _first_present(item, ("startAngle", "start_angle")) is not None
            and (
                _first_present(item, ("endAngle", "end_angle", "sweepAngle", "sweep")) is not None
            )
        ):
            cx = _to_float(_first_present(item, ("cx", "centerX", "x"))) * scale
            cy = _to_float(_first_present(item, ("cy", "centerY", "y"))) * scale
            r = _to_float(_first_present(item, ("r", "radius")), 0.0) * scale
            start_a = _to_float(_first_present(item, ("startAngle", "start_angle")), 0.0)
            end_raw = _first_present(item, ("endAngle", "end_angle"))
            if end_raw is not None:
                end_a = _to_float(end_raw, start_a)
            else:
                sweep = _to_float(_first_present(item, ("sweepAngle", "sweep")), 0.0)
                end_a = start_a + sweep
            _discretize_arc(lid, layer_name, cx, cy, r, start_a, end_a, w, comp)
            return

        # Polygon / vertices / polyline
        for pk in ("polygon", "vertices"):
            pts_raw = item.get(pk)
            if isinstance(pts_raw, list) and len(pts_raw) >= 2:
                closed = bool(item.get("closed", True))
                _append_polyline(lid, layer_name, pts_raw, closed, w, comp)
                return
        if isinstance(item.get("points"), list) and len(item["points"]) >= 2:
            closed = bool(item.get("closed", ptype in ("polygon", "poly")))
            _append_polyline(lid, layer_name, item["points"], closed, w, comp)
            return

        # Rect primitive (bbox or minX/maxX or x/y/width/height or x/y/w/h)
        bbox = item.get("bbox")
        rot_deg = _to_float(_first_present(item, ("rotation", "rot", "angle")), 0.0)
        if isinstance(bbox, list) and len(bbox) == 4:
            x0, y0, x1, y1 = (_to_float(v) * scale for v in bbox)
            _append_rect(lid, layer_name, min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1), w, comp, rot_deg)
            return
        if isinstance(bbox, dict) and "minX" in bbox and "maxX" in bbox:
            x0 = _to_float(bbox["minX"]) * scale
            y0 = _to_float(bbox["minY"]) * scale
            x1 = _to_float(bbox["maxX"]) * scale
            y1 = _to_float(bbox["maxY"]) * scale
            _append_rect(lid, layer_name, min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1), w, comp, rot_deg)
            return
        if "minX" in item and "maxX" in item and "minY" in item and "maxY" in item:
            x0 = _to_float(item["minX"]) * scale
            y0 = _to_float(item["minY"]) * scale
            x1 = _to_float(item["maxX"]) * scale
            y1 = _to_float(item["maxY"]) * scale
            _append_rect(lid, layer_name, min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1), w, comp, rot_deg)
            return
        rect_w_raw = _first_present(item, ("rectWidth", "rect_width", "width", "w"))
        rect_h_raw = _first_present(item, ("rectHeight", "rect_height", "height", "h"))
        if rect_w_raw is not None and rect_h_raw is not None:
            stroke_w = _to_float(_first_present(item, ("strokeWidth", "stroke_width", "lineWidth", "line_width", "thickness")), 0.0) * scale
            rw = _to_float(rect_w_raw) * scale
            rh = _to_float(rect_h_raw) * scale
            if item.get("cx") is not None or item.get("centerX") is not None:
                cx_r = _to_float(_first_present(item, ("cx", "centerX"))) * scale
                cy_r = _to_float(_first_present(item, ("cy", "centerY"))) * scale
                _append_rect(lid, layer_name, cx_r - 0.5 * rw, cy_r - 0.5 * rh, cx_r + 0.5 * rw, cy_r + 0.5 * rh, stroke_w, comp, rot_deg)
            else:
                x0 = _to_float(_first_present(item, ("x", "x1")), 0.0) * scale
                y0 = _to_float(_first_present(item, ("y", "y1")), 0.0) * scale
                _append_rect(lid, layer_name, x0, y0, x0 + rw, y0 + rh, stroke_w, comp, rot_deg)
            return

    silk_lines: list[SilkLine] = []
    line_sources: list[tuple[str, bool]] = [
        ("silk_lines", False),
        ("silkLines", False),
        ("silkscreen_lines", False),
        ("silkscreen", False),
        ("silk_graphics", False),
        ("silkGraphics", False),
        ("silk_outlines", False),
        ("silkOutlines", False),
        ("graphics", True),
        ("lines", True),
    ]
    for key, mixed_layer in line_sources:
        for idx, item in enumerate(_unwrap_list(raw.get(key))):
            if isinstance(item, dict):
                _append_graphic_item(item, None, "", f"{key}_{idx}", strict_silk_only=mixed_layer)

    # Footprint/component-nested silkscreen graphics
    for c_key in ("components", "footprints"):
        for c_idx, comp_obj in enumerate(_unwrap_list(raw.get(c_key))):
            if not isinstance(comp_obj, dict):
                continue
            comp_ref = str(_first_present(comp_obj, ("ref", "refdes", "designator", "name"), "")).strip()
            if isinstance(comp_obj.get("designator"), dict):
                comp_ref = str(_first_present(comp_obj["designator"], ("text", "value", "name"), comp_ref)).strip()
            comp_layer = _norm_silk_layer(comp_obj.get("layer"), strict_silk_only=False) or "TOP"
            for gk in ("silk_lines", "silkLines", "silkscreen_lines", "silkscreen", "silk_graphics", "silkGraphics", "graphics", "lines"):
                strict = gk in ("graphics", "lines")
                for g_idx, g_item in enumerate(_unwrap_list(comp_obj.get(gk))):
                    if isinstance(g_item, dict):
                        _append_graphic_item(
                            g_item,
                            None if (strict and g_item.get("layer") is not None) else comp_layer,
                            comp_ref,
                            f"{comp_ref or f'{c_key}_{c_idx}'}_{gk}_{g_idx}",
                            strict_silk_only=strict and g_item.get("layer") is not None,
                        )

    layer_count_raw = _first_present(raw, ("layer_count", "layerCount", "copper_layers", "copperLayers", "num_layers", "numLayers"))
    layer_count = int(layer_count_raw) if isinstance(layer_count_raw, (int, float)) and layer_count_raw > 0 else None

    pads: list[Pad] = []
    for idx, p in enumerate(_unwrap_list(raw.get("pads"))):
        if not isinstance(p, dict):
            continue
        pad = _extract_pad_info(p, scale, config.default_mask_expansion_mm, layer_count=layer_count)
        if not pad.pad_id:
            pad = Pad(
                pad_id=f"pad_{idx}",
                layer=pad.layer,
                x=pad.x,
                y=pad.y,
                width=pad.width,
                height=pad.height,
                rotation_deg=pad.rotation_deg,
                shape=pad.shape,
                mask_expansion=pad.mask_expansion,
                is_through_hole=pad.is_through_hole,
                comp=pad.comp,
                num=pad.num,
                net=pad.net,
            )
        if pad.width > 0 or pad.height > 0:
            pads.append(pad)

    vias: list[Via] = []
    for idx, v in enumerate(_unwrap_list(raw.get("vias"))):
        if not isinstance(v, dict):
            continue
        x = _to_float(_first_present(v, ("x", "centerX", "cx"))) * scale
        y = _to_float(_first_present(v, ("y", "centerY", "cy"))) * scale
        d = _to_float(_first_present(v, ("d", "diameter", "outerDiameter")), 0.5 / scale) * scale
        hole = _to_float(_first_present(v, ("hole", "holeDiameter", "drill")), 0.3 / scale) * scale
        vias.append(
            Via(
                via_id=str(v.get("id") or f"via_{idx}"),
                x=x,
                y=y,
                diameter=max(d, hole),
                hole=hole,
                tented=_is_via_tented(v),
                net=str(v.get("net") or ""),
            )
        )

    holes: list[Hole] = []
    for key in ("holes", "mounting_holes", "mountingHoles", "npth", "drills"):
        for idx, h_obj in enumerate(_unwrap_list(raw.get(key))):
            if not isinstance(h_obj, dict):
                continue
            x = _to_float(_first_present(h_obj, ("x", "centerX", "cx"))) * scale
            y = _to_float(_first_present(h_obj, ("y", "centerY", "cy"))) * scale
            d = _to_float(_first_present(h_obj, ("d", "diameter", "drill", "hole", "holeDiameter")), 0.0) * scale
            if d <= 0:
                continue
            kind = str(h_obj.get("kind") or ("mounting_hole" if "mount" in key.lower() else ("npth" if key == "npth" else "hole")))
            holes.append(Hole(str(h_obj.get("id") or f"{key}_{idx}"), x, y, d, kind))

    outline_segs, outline_polys = _parse_outline(raw, scale)

    return texts, silk_lines, pads, vias, holes, outline_segs, outline_polys, units


def _round_pt(x: float, y: float) -> list[float]:
    return [round(x, 3), round(y, 3)]


def _aabb_overlap(a: tuple[float, float, float, float], b: tuple[float, float, float, float], margin: float = 0.0) -> bool:
    return not (
        a[2] + margin < b[0]
        or b[2] + margin < a[0]
        or a[3] + margin < b[1]
        or b[3] + margin < a[1]
    )


def _pt_to_seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    vx, vy = x2 - x1, y2 - y1
    l2 = vx * vx + vy * vy
    if l2 <= 1e-12:
        return math.hypot(px - x1, py - y1)
    t = ((px - x1) * vx + (py - y1) * vy) / l2
    t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    return math.hypot(px - (x1 + t * vx), py - (y1 + t * vy))


def _orient(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> float:
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def _on_seg(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> bool:
    return min(ax, bx) - EPS <= cx <= max(ax, bx) + EPS and min(ay, by) - EPS <= cy <= max(ay, by) + EPS


def _segs_intersect(x1: float, y1: float, x2: float, y2: float, x3: float, y3: float, x4: float, y4: float) -> bool:
    o1 = _orient(x1, y1, x2, y2, x3, y3)
    o2 = _orient(x1, y1, x2, y2, x4, y4)
    o3 = _orient(x3, y3, x4, y4, x1, y1)
    o4 = _orient(x3, y3, x4, y4, x2, y2)
    if ((o1 > EPS and o2 < -EPS) or (o1 < -EPS and o2 > EPS)) and (
        (o3 > EPS and o4 < -EPS) or (o3 < -EPS and o4 > EPS)
    ):
        return True
    if abs(o1) <= EPS and _on_seg(x1, y1, x2, y2, x3, y3):
        return True
    if abs(o2) <= EPS and _on_seg(x1, y1, x2, y2, x4, y4):
        return True
    if abs(o3) <= EPS and _on_seg(x3, y3, x4, y4, x1, y1):
        return True
    if abs(o4) <= EPS and _on_seg(x3, y3, x4, y4, x2, y2):
        return True
    return False


def _seg_to_seg_dist(x1: float, y1: float, x2: float, y2: float, x3: float, y3: float, x4: float, y4: float) -> float:
    if _segs_intersect(x1, y1, x2, y2, x3, y3, x4, y4):
        return 0.0
    return min(
        _pt_to_seg_dist(x1, y1, x3, y3, x4, y4),
        _pt_to_seg_dist(x2, y2, x3, y3, x4, y4),
        _pt_to_seg_dist(x3, y3, x1, y1, x2, y2),
        _pt_to_seg_dist(x4, y4, x1, y1, x2, y2),
    )


def _obb_sat_overlap(a: OBB, b: OBB) -> bool:
    """Exact Separating Axis Theorem intersection test for two 2D OBBs."""
    ca = a.corners()
    cb = b.corners()
    axes = a.axes() + b.axes()
    for ax, ay in axes:
        pa = [px * ax + py * ay for px, py in ca]
        pb = [px * ax + py * ay for px, py in cb]
        if max(pa) < min(pb) - EPS or max(pb) < min(pa) - EPS:
            return False
    return True


def _obb_to_obb_dist(a: OBB, b: OBB) -> float:
    if _obb_sat_overlap(a, b):
        return 0.0
    ca = a.corners()
    cb = b.corners()
    best = math.inf
    for i in range(4):
        a1, a2 = ca[i], ca[(i + 1) % 4]
        for j in range(4):
            b1, b2 = cb[j], cb[(j + 1) % 4]
            d = _seg_to_seg_dist(a1[0], a1[1], a2[0], a2[1], b1[0], b1[1], b2[0], b2[1])
            if d < best:
                best = d
    return best


def _pt_in_obb(px: float, py: float, obb: OBB) -> bool:
    dx, dy = px - obb.cx, py - obb.cy
    ca, sa = math.cos(-obb.angle_rad), math.sin(-obb.angle_rad)
    lx = dx * ca - dy * sa
    ly = dx * sa + dy * ca
    return abs(lx) <= obb.half_w + EPS and abs(ly) <= obb.half_h + EPS


def _obb_to_circle_dist(obb: OBB, cx: float, cy: float, radius: float) -> float:
    dx, dy = cx - obb.cx, cy - obb.cy
    ca, sa = math.cos(-obb.angle_rad), math.sin(-obb.angle_rad)
    lx = dx * ca - dy * sa
    ly = dx * sa + dy * ca
    qx = max(-obb.half_w, min(obb.half_w, lx))
    qy = max(-obb.half_h, min(obb.half_h, ly))
    return math.hypot(lx - qx, ly - qy) - radius


def _seg_to_obb_dist(sx: float, sy: float, ex: float, ey: float, obb: OBB) -> float:
    if _pt_in_obb(sx, sy, obb) or _pt_in_obb(ex, ey, obb):
        return 0.0
    corners = obb.corners()
    best = math.inf
    for i in range(4):
        c1, c2 = corners[i], corners[(i + 1) % 4]
        d = _seg_to_seg_dist(sx, sy, ex, ey, c1[0], c1[1], c2[0], c2[1])
        if d <= 0.0:
            return 0.0
        if d < best:
            best = d
    return best


def _pt_in_polygon(px: float, py: float, poly: list[tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if ((y1 > py) != (y2 > py)) and (px < (x2 - x1) * (py - y1) / (y2 - y1 + 1e-18) + x1):
            inside = not inside
    return inside


def _pt_inside_board(px: float, py: float, polys: list[list[tuple[float, float]]], segs: list[OutlineSeg]) -> bool:
    if not polys:
        return True
    for s in segs:
        if _pt_to_seg_dist(px, py, s.sx, s.sy, s.ex, s.ey) <= 1e-4:
            return True
    count = sum(1 for poly in polys if _pt_in_polygon(px, py, poly))
    return (count % 2) == 1


def check_silk_overlap(texts: list[SilkText], config: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []
    by_layer: dict[str, list[SilkText]] = defaultdict(list)
    for t in texts:
        by_layer[t.layer].append(t)

    gap_req = max(config.silk_gap_mm, 0.0)

    for layer, layer_texts in sorted(by_layer.items()):
        aabbs = [t.obb.aabb() for t in layer_texts]
        n = len(layer_texts)
        for i in range(n):
            ti = layer_texts[i]
            ai = aabbs[i]
            for j in range(i + 1, n):
                tj = layer_texts[j]
                aj = aabbs[j]
                if not _aabb_overlap(ai, aj, margin=gap_req):
                    continue
                if config.use_aabb_only:
                    dx = max(0.0, max(ai[0] - aj[2], aj[0] - ai[2]))
                    dy = max(0.0, max(ai[1] - aj[3], aj[1] - ai[3]))
                    dist = math.hypot(dx, dy)
                else:
                    dist = _obb_to_obb_dist(ti.obb, tj.obb)

                if dist <= gap_req + EPS:
                    overlapping = dist <= EPS
                    findings.append(
                        Finding(
                            check="silk_overlap",
                            severity="ERROR",
                            layer=layer,
                            element=f"{ti.text} / {tj.text}",
                            message=(
                                f"Silkscreen {'overlap' if overlapping else 'clearance violation'} on {layer}: "
                                f"'{ti.text}' ({ti.text_id}) vs '{tj.text}' ({tj.text_id}) "
                                f"(gap {dist:.3f} mm, required > {gap_req:.2f} mm)"
                            ),
                            coords_mm=[
                                _round_pt(ti.obb.cx, ti.obb.cy),
                                _round_pt(tj.obb.cx, tj.obb.cy),
                            ],
                            details={
                                "text_a": ti.text,
                                "text_b": tj.text,
                                "id_a": ti.text_id,
                                "id_b": tj.text_id,
                                "kind_a": ti.kind,
                                "kind_b": tj.kind,
                                "gap_mm": round(dist, 4),
                                "overlapping": overlapping,
                                "method": "aabb" if config.use_aabb_only else "obb_sat",
                            },
                        )
                    )
    return findings


def _pad_distance_to_obb(pad: Pad, obb: OBB) -> float:
    if pad.shape == "circle":
        ew, eh = pad.effective_dims()
        return _obb_to_circle_dist(obb, pad.x, pad.y, max(ew, eh) * 0.5)
    if pad.shape == "oval":
        x1, y1, x2, y2, r = pad._oval_capsule()
        return _seg_to_obb_dist(x1, y1, x2, y2, obb) - r
    return _obb_to_obb_dist(pad.obb(), obb)


def _pad_distance_to_line(pad: Pad, line: SilkLine) -> float:
    half_lw = line.width * 0.5
    if pad.shape == "circle":
        ew, eh = pad.effective_dims()
        return _pt_to_seg_dist(pad.x, pad.y, line.sx, line.sy, line.ex, line.ey) - max(ew, eh) * 0.5 - half_lw
    if pad.shape == "oval":
        x1, y1, x2, y2, r = pad._oval_capsule()
        return _seg_to_seg_dist(line.sx, line.sy, line.ex, line.ey, x1, y1, x2, y2) - r - half_lw
    return _seg_to_obb_dist(line.sx, line.sy, line.ex, line.ey, pad.obb()) - half_lw


def _classify_pad_ownership(silk_owner: str, pad_comp: str) -> tuple[bool, str]:
    so = silk_owner.strip()
    pc = pad_comp.strip()
    if not pc:
        return False, "unknown"
    if not so:
        return True, "foreign"
    if so == pc:
        return False, "own"
    return True, "foreign"


def _silk_to_pad_severity(
    is_foreign: bool,
    ownership: str,
    silk_type: str,
    dist: float,
    err_clr: float,
) -> str:
    overlapping = dist <= EPS
    if is_foreign or ownership == "unknown":
        if overlapping or dist < err_clr - EPS:
            return "ERROR"
        return "WARN"
    if silk_type == "line":
        return "INFO"
    return "ERROR" if overlapping else "WARN"


def check_silk_to_pad(
    texts: list[SilkText],
    silk_lines: list[SilkLine],
    pads: list[Pad],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    clr = max(config.pad_clearance_mm, 0.0)
    err_clr = min(max(config.pad_error_clearance_mm, 0.0), clr)
    pad_aabbs = [p.aabb() for p in pads]

    for t in texts:
        ta = t.obb.aabb()
        t_owner = t.comp.strip() or (t.text.strip() if t.kind == "designator" else "")
        for p, pa in zip(pads, pad_aabbs):
            if p.layer != "BOTH" and p.layer != t.layer:
                continue
            if not _aabb_overlap(ta, pa, margin=clr):
                continue
            dist = _pad_distance_to_obb(p, t.obb)
            if dist <= EPS or dist < clr - EPS:
                pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else (p.pad_id or "pad")
                is_foreign, ownership = _classify_pad_ownership(t_owner, p.comp)
                severity = _silk_to_pad_severity(is_foreign, ownership, "text", dist, err_clr)
                prefix = "Foreign-pad encroachment: " if is_foreign else ""
                findings.append(
                    Finding(
                        check="silk_to_pad",
                        severity=severity,
                        layer=t.layer,
                        element=f"{t.text} -> {pad_label}",
                        message=(
                            f"{prefix}Silkscreen text '{t.text}' "
                            f"(owner={t_owner or 'board'}) on {t.layer} "
                            f"{'overlaps' if dist <= 0 else 'violates clearance to'} pad {pad_label}: "
                            f"gap {max(dist, 0.0):.3f} mm < {clr:.2f} mm"
                        ),
                        coords_mm=[_round_pt(t.obb.cx, t.obb.cy), _round_pt(p.x, p.y)],
                        details={
                            "silk_type": "text",
                            "text": t.text,
                            "text_id": t.text_id,
                            "silk_owner": t_owner,
                            "pad_id": p.pad_id,
                            "pad_comp": p.comp,
                            "pad_num": p.num,
                            "pad_layer": p.layer,
                            "is_foreign_pad": is_foreign,
                            "pad_ownership": ownership,
                            "gap_mm": round(dist, 4),
                            "threshold_mm": clr,
                            "error_clearance_mm": err_clr,
                            "overlapping": dist <= EPS,
                        },
                    )
                )

    for ln in silk_lines:
        la = ln.aabb()
        ln_owner = ln.comp.strip()
        for p, pa in zip(pads, pad_aabbs):
            if p.layer != "BOTH" and p.layer != ln.layer:
                continue
            if not _aabb_overlap(la, pa, margin=clr):
                continue
            dist = _pad_distance_to_line(p, ln)
            if dist <= EPS or dist < clr - EPS:
                pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else (p.pad_id or "pad")
                is_foreign, ownership = _classify_pad_ownership(ln_owner, p.comp)
                severity = _silk_to_pad_severity(is_foreign, ownership, "line", dist, err_clr)
                prefix = "Foreign-pad encroachment: " if is_foreign else ""
                findings.append(
                    Finding(
                        check="silk_to_pad",
                        severity=severity,
                        layer=ln.layer,
                        element=f"{ln.line_id} -> {pad_label}",
                        message=(
                            f"{prefix}Silkscreen line {ln.line_id} "
                            f"(owner={ln_owner or 'board'}) on {ln.layer} "
                            f"{'overlaps' if dist <= 0 else 'violates clearance to'} pad {pad_label}: "
                            f"gap {max(dist, 0.0):.3f} mm < {clr:.2f} mm"
                        ),
                        coords_mm=[
                            _round_pt(0.5 * (ln.sx + ln.ex), 0.5 * (ln.sy + ln.ey)),
                            _round_pt(p.x, p.y),
                        ],
                        details={
                            "silk_type": "line",
                            "line_id": ln.line_id,
                            "silk_owner": ln_owner,
                            "pad_id": p.pad_id,
                            "pad_comp": p.comp,
                            "pad_num": p.num,
                            "pad_layer": p.layer,
                            "is_foreign_pad": is_foreign,
                            "pad_ownership": ownership,
                            "gap_mm": round(dist, 4),
                            "threshold_mm": clr,
                            "error_clearance_mm": err_clr,
                            "overlapping": dist <= EPS,
                        },
                    )
                )

    return findings


def check_silk_to_hole(
    texts: list[SilkText],
    silk_lines: list[SilkLine],
    vias: list[Via],
    holes: list[Hole],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    clr = max(config.hole_clearance_mm, 0.0)

    obstacles: list[tuple[str, float, float, float, str, str]] = []
    for h in holes:
        obstacles.append((h.hole_id, h.x, h.y, h.diameter * 0.5, h.kind, config.hole_severity))
    for v in vias:
        if v.tented and not config.check_tented_vias:
            continue
        r = max(v.diameter, v.hole) * 0.5
        kind = "tented_via" if v.tented else "untented_via"
        obstacles.append((v.via_id, v.x, v.y, r, kind, config.via_severity))

    for t in texts:
        ta = t.obb.aabb()
        for oid, ox, oy, rad, kind, sev in obstacles:
            oa = (ox - rad, oy - rad, ox + rad, oy + rad)
            if not _aabb_overlap(ta, oa, margin=clr):
                continue
            dist = _obb_to_circle_dist(t.obb, ox, oy, rad)
            if dist < clr - EPS:
                findings.append(
                    Finding(
                        check="silk_to_hole",
                        severity=sev,
                        layer=t.layer,
                        element=f"{t.text} -> {oid}",
                        message=(
                            f"Silkscreen text '{t.text}' on {t.layer} "
                            f"{'overlaps' if dist <= 0 else 'too close to'} {kind} {oid}: "
                            f"gap {max(dist, 0.0):.3f} mm < {clr:.2f} mm"
                        ),
                        coords_mm=[_round_pt(t.obb.cx, t.obb.cy), _round_pt(ox, oy)],
                        details={
                            "silk_type": "text",
                            "text": t.text,
                            "text_id": t.text_id,
                            "obstacle_id": oid,
                            "obstacle_kind": kind,
                            "obstacle_radius_mm": round(rad, 4),
                            "gap_mm": round(dist, 4),
                            "threshold_mm": clr,
                            "overlapping": dist <= EPS,
                        },
                    )
                )

    for ln in silk_lines:
        la = ln.aabb()
        half_lw = ln.width * 0.5
        for oid, ox, oy, rad, kind, sev in obstacles:
            oa = (ox - rad, oy - rad, ox + rad, oy + rad)
            if not _aabb_overlap(la, oa, margin=clr):
                continue
            dist = _pt_to_seg_dist(ox, oy, ln.sx, ln.sy, ln.ex, ln.ey) - rad - half_lw
            if dist < clr - EPS:
                findings.append(
                    Finding(
                        check="silk_to_hole",
                        severity=sev,
                        layer=ln.layer,
                        element=f"{ln.line_id} -> {oid}",
                        message=(
                            f"Silkscreen line {ln.line_id} on {ln.layer} "
                            f"{'overlaps' if dist <= 0 else 'too close to'} {kind} {oid}: "
                            f"gap {max(dist, 0.0):.3f} mm < {clr:.2f} mm"
                        ),
                        coords_mm=[
                            _round_pt(0.5 * (ln.sx + ln.ex), 0.5 * (ln.sy + ln.ey)),
                            _round_pt(ox, oy),
                        ],
                        details={
                            "silk_type": "line",
                            "line_id": ln.line_id,
                            "obstacle_id": oid,
                            "obstacle_kind": kind,
                            "obstacle_radius_mm": round(rad, 4),
                            "gap_mm": round(dist, 4),
                            "threshold_mm": clr,
                            "overlapping": dist <= EPS,
                        },
                    )
                )

    return findings


def check_silk_to_edge(
    texts: list[SilkText],
    silk_lines: list[SilkLine],
    outline_segs: list[OutlineSeg],
    outline_polys: list[list[tuple[float, float]]],
    config: CheckConfig,
    cutout_segs: list[OutlineSeg] | None = None,
    cutout_polys: list[list[tuple[float, float]]] | None = None,
) -> list[Finding]:
    c_segs = cutout_segs or []
    c_polys = cutout_polys or []
    if not outline_segs and not c_segs and not c_polys:
        return []
    findings: list[Finding] = []
    clr = max(config.edge_clearance_mm, 0.0)

    def _pt_in_any_cutout(px: float, py: float) -> bool:
        return any(_pt_in_polygon(px, py, cp) for cp in c_polys)

    for t in texts:
        corners = t.obb.corners()
        if outline_segs:
            outside = any(not _pt_inside_board(cx, cy, outline_polys, outline_segs) for cx, cy in corners)
            min_d = math.inf
            for s in outline_segs:
                d = _seg_to_obb_dist(s.sx, s.sy, s.ex, s.ey, t.obb)
                if d < min_d:
                    min_d = d
                if min_d <= 0.0:
                    break
            if outside or min_d < clr - EPS:
                clipped = outside or min_d <= EPS
                findings.append(
                    Finding(
                        check="silk_to_edge",
                        severity="ERROR",
                        layer=t.layer,
                        element=t.text,
                        message=(
                            f"Silkscreen text '{t.text}' ({t.text_id}) on {t.layer} "
                            f"{'clipped by / outside board edge' if clipped else f'too close to board edge ({min_d:.3f} mm < {clr:.2f} mm)'}"
                        ),
                        coords_mm=[_round_pt(t.obb.cx, t.obb.cy)],
                        details={
                            "silk_type": "text",
                            "text": t.text,
                            "text_id": t.text_id,
                            "edge_dist_mm": round(min_d, 4),
                            "threshold_mm": clr,
                            "clipped_or_outside": clipped,
                        },
                    )
                )

        if c_polys or c_segs:
            in_cutout = _pt_in_any_cutout(t.obb.cx, t.obb.cy) or any(
                _pt_in_any_cutout(cx, cy) for cx, cy in corners
            )
            c_min_d = math.inf
            for s in c_segs:
                d = _seg_to_obb_dist(s.sx, s.sy, s.ex, s.ey, t.obb)
                if d < c_min_d:
                    c_min_d = d
                if c_min_d <= 0.0:
                    break
            if in_cutout or c_min_d < clr - EPS:
                clipped = in_cutout or c_min_d <= EPS
                findings.append(
                    Finding(
                        check="silk_to_edge",
                        severity="ERROR",
                        layer=t.layer,
                        element=t.text,
                        message=(
                            f"Silkscreen text '{t.text}' ({t.text_id}) on {t.layer} "
                            f"{'inside / crosses inner PCB cutout' if clipped else f'too close to inner PCB cutout ({c_min_d:.3f} mm < {clr:.2f} mm)'}"
                        ),
                        coords_mm=[_round_pt(t.obb.cx, t.obb.cy)],
                        details={
                            "silk_type": "text",
                            "text": t.text,
                            "text_id": t.text_id,
                            "edge_dist_mm": 0.0 if in_cutout else round(c_min_d, 4),
                            "threshold_mm": clr,
                            "clipped_or_outside": clipped,
                            "cutout": True,
                            "inside_cutout": in_cutout,
                        },
                    )
                )

    for ln in silk_lines:
        half_lw = ln.width * 0.5
        if outline_segs:
            outside = (
                not _pt_inside_board(ln.sx, ln.sy, outline_polys, outline_segs)
                or not _pt_inside_board(ln.ex, ln.ey, outline_polys, outline_segs)
            )
            min_d = math.inf
            for s in outline_segs:
                d = _seg_to_seg_dist(ln.sx, ln.sy, ln.ex, ln.ey, s.sx, s.sy, s.ex, s.ey) - half_lw
                if d < min_d:
                    min_d = d
                if min_d <= 0.0:
                    break
            if outside or min_d < clr - EPS:
                clipped = outside or min_d <= EPS
                findings.append(
                    Finding(
                        check="silk_to_edge",
                        severity="ERROR",
                        layer=ln.layer,
                        element=ln.line_id,
                        message=(
                            f"Silkscreen line {ln.line_id} on {ln.layer} "
                            f"{'clipped by / outside board edge' if clipped else f'too close to board edge ({min_d:.3f} mm < {clr:.2f} mm)'}"
                        ),
                        coords_mm=[_round_pt(0.5 * (ln.sx + ln.ex), 0.5 * (ln.sy + ln.ey))],
                        details={
                            "silk_type": "line",
                            "line_id": ln.line_id,
                            "edge_dist_mm": round(min_d, 4),
                            "threshold_mm": clr,
                            "clipped_or_outside": clipped,
                        },
                    )
                )

        if c_polys or c_segs:
            mx, my = 0.5 * (ln.sx + ln.ex), 0.5 * (ln.sy + ln.ey)
            in_cutout = (
                _pt_in_any_cutout(ln.sx, ln.sy)
                or _pt_in_any_cutout(ln.ex, ln.ey)
                or _pt_in_any_cutout(mx, my)
            )
            c_min_d = math.inf
            for s in c_segs:
                d = _seg_to_seg_dist(ln.sx, ln.sy, ln.ex, ln.ey, s.sx, s.sy, s.ex, s.ey) - half_lw
                if d < c_min_d:
                    c_min_d = d
                if c_min_d <= 0.0:
                    break
            if in_cutout or c_min_d < clr - EPS:
                clipped = in_cutout or c_min_d <= EPS
                findings.append(
                    Finding(
                        check="silk_to_edge",
                        severity="ERROR",
                        layer=ln.layer,
                        element=ln.line_id,
                        message=(
                            f"Silkscreen line {ln.line_id} on {ln.layer} "
                            f"{'inside / crosses inner PCB cutout' if clipped else f'too close to inner PCB cutout ({c_min_d:.3f} mm < {clr:.2f} mm)'}"
                        ),
                        coords_mm=[_round_pt(mx, my)],
                        details={
                            "silk_type": "line",
                            "line_id": ln.line_id,
                            "edge_dist_mm": 0.0 if in_cutout else round(c_min_d, 4),
                            "threshold_mm": clr,
                            "clipped_or_outside": clipped,
                            "cutout": True,
                            "inside_cutout": in_cutout,
                        },
                    )
                )

    return findings


def check_silk_dfm(
    texts: list[SilkText],
    silk_lines: list[SilkLine],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    min_h = config.min_text_height_mm
    hard_min_h = min(config.hard_min_text_height_mm, min_h)
    min_sw = config.min_stroke_width_mm
    hard_min_sw = min(config.hard_min_stroke_width_mm, min_sw)

    for t in texts:
        if t.height > 0 and t.height + EPS < min_h:
            is_err = t.height + EPS < hard_min_h
            severity = "ERROR" if is_err else "WARN"
            limit_label = f"hard minimum {hard_min_h:.2f} mm" if is_err else f"minimum {min_h:.2f} mm"
            findings.append(
                Finding(
                    check="silk_dfm",
                    severity=severity,
                    layer=t.layer,
                    element=t.text,
                    message=(
                        f"Silkscreen text '{t.text}' ({t.text_id}) on {t.layer} height "
                        f"{t.height:.3f} mm < {limit_label}"
                    ),
                    coords_mm=[_round_pt(t.obb.cx, t.obb.cy)],
                    details={
                        "metric": "text_height",
                        "text": t.text,
                        "text_id": t.text_id,
                        "value_mm": round(t.height, 4),
                        "min_mm": min_h,
                        "hard_min_mm": hard_min_h,
                    },
                )
            )
        if t.stroke_width > 0 and t.stroke_width + EPS < min_sw:
            is_err = t.stroke_width + EPS < hard_min_sw
            severity = "ERROR" if is_err else "WARN"
            limit_label = f"hard minimum {hard_min_sw:.2f} mm" if is_err else f"minimum {min_sw:.2f} mm"
            findings.append(
                Finding(
                    check="silk_dfm",
                    severity=severity,
                    layer=t.layer,
                    element=t.text,
                    message=(
                        f"Silkscreen text '{t.text}' ({t.text_id}) on {t.layer} stroke width "
                        f"{t.stroke_width:.3f} mm < {limit_label}"
                    ),
                    coords_mm=[_round_pt(t.obb.cx, t.obb.cy)],
                    details={
                        "metric": "text_stroke_width",
                        "text": t.text,
                        "text_id": t.text_id,
                        "value_mm": round(t.stroke_width, 4),
                        "min_mm": min_sw,
                        "hard_min_mm": hard_min_sw,
                    },
                )
            )

    for ln in silk_lines:
        if ln.width > 0 and ln.width + EPS < min_sw:
            is_err = ln.width + EPS < hard_min_sw
            severity = "ERROR" if is_err else "WARN"
            limit_label = f"hard minimum {hard_min_sw:.2f} mm" if is_err else f"minimum {min_sw:.2f} mm"
            findings.append(
                Finding(
                    check="silk_dfm",
                    severity=severity,
                    layer=ln.layer,
                    element=ln.line_id,
                    message=(
                        f"Silkscreen line {ln.line_id} on {ln.layer} width "
                        f"{ln.width:.3f} mm < {limit_label}"
                    ),
                    coords_mm=[_round_pt(0.5 * (ln.sx + ln.ex), 0.5 * (ln.sy + ln.ey))],
                    details={
                        "metric": "line_width",
                        "line_id": ln.line_id,
                        "value_mm": round(ln.width, 4),
                        "min_mm": min_sw,
                        "hard_min_mm": hard_min_sw,
                    },
                )
            )

    return findings


def _parse_bbox_rect(val: Any, scale: float) -> tuple[float, float, float, float] | None:
    """Parse a bbox from [x0, y0, x1, y1] or {minX/min_x, minY/min_y, maxX/max_x, maxY/max_y}."""
    if isinstance(val, list) and len(val) == 4:
        x0, y0, x1, y1 = (_to_float(v) * scale for v in val)
        return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
    if isinstance(val, dict):
        if "minX" in val and "maxX" in val and "minY" in val and "maxY" in val:
            x0, y0 = _to_float(val["minX"]) * scale, _to_float(val["minY"]) * scale
            x1, y1 = _to_float(val["maxX"]) * scale, _to_float(val["maxY"]) * scale
            return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
        if "min_x" in val and "max_x" in val and "min_y" in val and "max_y" in val:
            x0, y0 = _to_float(val["min_x"]) * scale, _to_float(val["min_y"]) * scale
            x1, y1 = _to_float(val["max_x"]) * scale, _to_float(val["max_y"]) * scale
            return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
    return None


def _extract_components(raw: dict[str, Any], pads: list[Pad], scale: float) -> list[ComponentBox]:
    comps: dict[tuple[str, str], ComponentBox] = {}
    for c_key in ("components", "footprints"):
        for item in _unwrap_list(raw.get(c_key)):
            if not isinstance(item, dict):
                continue
            ref = str(_first_present(item, ("ref", "refdes", "designator", "name"), "")).strip()
            if isinstance(item.get("designator"), dict):
                ref = str(_first_present(item["designator"], ("text", "value", "name"), ref)).strip()
            if not ref:
                continue
            layer = _norm_silk_layer(item.get("layer"), strict_silk_only=False) or "TOP"
            rot = _to_float(_first_present(item, ("rotation", "rot", "angle")), 0.0)
            explicit_src = str(_first_present(item, ("bbox_source", "bboxSource"), "")).strip().lower()
            enclosure = bool(item.get("enclosure") or item.get("is_enclosure") or item.get("isEnclosure"))

            body_rect = _parse_bbox_rect(_first_present(item, ("body_bbox", "bodyBbox")), scale)
            courtyard_rect = _parse_bbox_rect(
                _first_present(item, ("courtyard", "courtyard_bbox", "courtyardBbox")), scale
            )
            bbox_rect = _parse_bbox_rect(item.get("bbox"), scale)

            if body_rect is not None:
                x0, y0, x1, y1 = body_rect
                src = explicit_src or "assembly"
                comps[(ref, layer)] = ComponentBox(ref, layer, x0, y0, x1, y1, 0.0, bbox_source=src, enclosure=enclosure)
            elif courtyard_rect is not None:
                x0, y0, x1, y1 = courtyard_rect
                src = explicit_src or "courtyard"
                comps[(ref, layer)] = ComponentBox(ref, layer, x0, y0, x1, y1, 0.0, bbox_source=src, enclosure=enclosure)
            elif bbox_rect is not None:
                x0, y0, x1, y1 = bbox_rect
                comps[(ref, layer)] = ComponentBox(ref, layer, x0, y0, x1, y1, 0.0, bbox_source=explicit_src, enclosure=enclosure)
            elif item.get("width") is not None and item.get("height") is not None:
                cx = _to_float(_first_present(item, ("x", "cx", "centerX"))) * scale
                cy = _to_float(_first_present(item, ("y", "cy", "centerY"))) * scale
                hw = 0.5 * _to_float(item.get("width")) * scale
                hh = 0.5 * _to_float(item.get("height")) * scale
                comps[(ref, layer)] = ComponentBox(
                    ref, layer, cx - hw, cy - hh, cx + hw, cy + hh, rot, bbox_source=explicit_src, enclosure=enclosure
                )
            elif item.get("x") is not None and item.get("y") is not None:
                cx = _to_float(_first_present(item, ("x", "cx", "centerX"))) * scale
                cy = _to_float(_first_present(item, ("y", "cy", "centerY"))) * scale
                comps[(ref, layer)] = ComponentBox(
                    ref, layer, cx, cy, cx, cy, rot, bbox_source=explicit_src, enclosure=enclosure
                )

    # Augment/derive component bboxes from pads when pads share a component ref
    pad_groups: dict[str, list[Pad]] = defaultdict(list)
    for p in pads:
        if p.comp:
            pad_groups[p.comp.strip()].append(p)
    for ref, gpads in pad_groups.items():
        min_x = min(p.aabb()[0] for p in gpads)
        min_y = min(p.aabb()[1] for p in gpads)
        max_x = max(p.aabb()[2] for p in gpads)
        max_y = max(p.aabb()[3] for p in gpads)
        side_layers = {p.layer for p in gpads if p.layer in ("TOP", "BOTTOM")}
        layer = next(iter(side_layers)) if len(side_layers) == 1 else "TOP"
        key = (ref, layer)
        if key in comps:
            old = comps[key]
            # Preserve explicit body/courtyard extents rather than expanding to pad bounds
            if abs(old.rotation_deg) <= EPS and old.bbox_source not in ("assembly", "courtyard"):
                comps[key] = ComponentBox(
                    ref,
                    layer,
                    min(old.min_x, min_x),
                    min(old.min_y, min_y),
                    max(old.max_x, max_x),
                    max(old.max_y, max_y),
                    bbox_source=old.bbox_source,
                    enclosure=old.enclosure,
                )
        else:
            comps[key] = ComponentBox(ref, layer, min_x, min_y, max_x, max_y, bbox_source="pad_bounds")

    return list(comps.values())


def _pt_to_box_dist(px: float, py: float, box: ComponentBox) -> float:
    if abs(box.rotation_deg) > EPS:
        obb = box.obb()
        dx, dy = px - obb.cx, py - obb.cy
        ca, sa = math.cos(-obb.angle_rad), math.sin(-obb.angle_rad)
        lx = dx * ca - dy * sa
        ly = dx * sa + dy * ca
        qx = max(-obb.half_w, min(obb.half_w, lx))
        qy = max(-obb.half_h, min(obb.half_h, ly))
        return math.hypot(lx - qx, ly - qy)
    dx = max(box.min_x - px, 0.0, px - box.max_x)
    dy = max(box.min_y - py, 0.0, py - box.max_y)
    return math.hypot(dx, dy)


def _resolve_owner_box(t: SilkText, comp_by_layer_ref: dict[tuple[str, str], ComponentBox], comp_by_ref: dict[str, ComponentBox]) -> ComponentBox | None:
    for candidate in (t.comp.strip(), t.text.strip()):
        if not candidate:
            continue
        if (t.layer, candidate) in comp_by_layer_ref:
            return comp_by_layer_ref[(t.layer, candidate)]
        if candidate in comp_by_ref and (t.kind == "designator" or candidate == t.comp.strip()):
            return comp_by_ref[candidate]
    return None


def check_owner_distance_and_ambiguity(
    texts: list[SilkText],
    components: list[ComponentBox],
    config: CheckConfig,
    run_dist: bool,
    run_ambig: bool,
) -> list[Finding]:
    if not components or (not run_dist and not run_ambig):
        return []
    findings: list[Finding] = []
    comp_by_layer_ref: dict[tuple[str, str], ComponentBox] = {(c.layer, c.ref): c for c in components}
    comp_by_ref: dict[str, ComponentBox] = {c.ref: c for c in components}
    comps_by_layer: dict[str, list[ComponentBox]] = defaultdict(list)
    for c in components:
        comps_by_layer[c.layer].append(c)

    max_d = max(config.max_owner_dist_mm, 0.0)
    margin = max(config.owner_ambiguity_margin_mm, 0.0)

    for t in texts:
        owner = _resolve_owner_box(t, comp_by_layer_ref, comp_by_ref)
        if owner is None:
            continue
        tx, ty = t.obb.cx, t.obb.cy
        d_owner = _pt_to_box_dist(tx, ty, owner)

        if run_dist and d_owner > max_d + EPS:
            findings.append(
                Finding(
                    check="silkscreen_owner_distance",
                    severity="WARN",
                    layer=t.layer,
                    element=f"{t.text} -> {owner.ref}",
                    message=(
                        f"Designator '{t.text}' ({t.text_id}) on {t.layer} is {d_owner:.2f} mm "
                        f"from owner {owner.ref} (> {max_d:.2f} mm limit)"
                    ),
                    coords_mm=[_round_pt(tx, ty), _round_pt(owner.cx, owner.cy)],
                    details={
                        "text": t.text,
                        "text_id": t.text_id,
                        "owner": owner.ref,
                        "distance_mm": round(d_owner, 4),
                        "threshold_mm": max_d,
                    },
                )
            )

        if run_ambig:
            best_other: ComponentBox | None = None
            best_other_d = math.inf
            for c in comps_by_layer.get(t.layer, ()):
                if c.ref == owner.ref:
                    continue
                d_c = _pt_to_box_dist(tx, ty, c)
                if d_c < best_other_d:
                    best_other_d = d_c
                    best_other = c
            if best_other is not None and best_other_d + margin < d_owner:
                findings.append(
                    Finding(
                        check="silkscreen_owner_ambiguity",
                        severity="WARN",
                        layer=t.layer,
                        element=f"{t.text} ({owner.ref} vs {best_other.ref})",
                        message=(
                            f"Designator '{t.text}' ({t.text_id}) on {t.layer} is closer to "
                            f"{best_other.ref} ({best_other_d:.2f} mm) than owner {owner.ref} ({d_owner:.2f} mm)"
                        ),
                        coords_mm=[_round_pt(tx, ty), _round_pt(best_other.cx, best_other.cy), _round_pt(owner.cx, owner.cy)],
                        details={
                            "text": t.text,
                            "text_id": t.text_id,
                            "owner": owner.ref,
                            "owner_dist_mm": round(d_owner, 4),
                            "closer_component": best_other.ref,
                            "closer_dist_mm": round(best_other_d, 4),
                            "margin_mm": margin,
                        },
                    )
                )

    return findings


def check_orientation_consistency(texts: list[SilkText], config: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []
    tol = max(config.orientation_tol_deg, 0.0)
    for t in texts:
        if t.kind != "designator" and not t.comp:
            continue
        ang = t.rotation_deg % 360.0
        # Standard readable orientations: 0 deg (horizontal) or 90 deg (vertical bottom-to-top)
        ok_0 = min(ang, 360.0 - ang) <= tol
        ok_90 = abs(ang - 90.0) <= tol
        if ok_0 or ok_90:
            continue
        findings.append(
            Finding(
                check="silkscreen_orientation_consistency",
                severity="WARN",
                layer=t.layer,
                element=t.text,
                message=(
                    f"Designator '{t.text}' ({t.text_id}) on {t.layer} has non-standard reading angle "
                    f"{ang:.1f} deg (prefer 0 or 90 deg)"
                ),
                coords_mm=[_round_pt(t.obb.cx, t.obb.cy)],
                details={
                    "text": t.text,
                    "text_id": t.text_id,
                    "rotation_deg": round(ang, 2),
                    "tolerance_deg": tol,
                },
            )
        )
    return findings


def _seg_clip_length_in_aabb(
    sx: float, sy: float, ex: float, ey: float,
    min_x: float, min_y: float, max_x: float, max_y: float,
) -> float:
    """Liang-Barsky exact clipped length of segment inside an axis-aligned box."""
    dx = ex - sx
    dy = ey - sy
    t0, t1 = 0.0, 1.0
    for p, q in (
        (-dx, sx - min_x),
        (dx, max_x - sx),
        (-dy, sy - min_y),
        (dy, max_y - sy),
    ):
        if abs(p) <= 1e-12:
            if q < -EPS:
                return 0.0
        else:
            r = q / p
            if p < 0.0:
                if r > t1:
                    return 0.0
                if r > t0:
                    t0 = r
            else:
                if r < t0:
                    return 0.0
                if r < t1:
                    t1 = r
    if t1 <= t0:
        return 0.0
    return (t1 - t0) * math.hypot(dx, dy)


def _segs_share_endpoint(a: SilkLine, b: SilkLine, tol: float = 0.05) -> bool:
    return (
        math.hypot(a.sx - b.sx, a.sy - b.sy) <= tol
        or math.hypot(a.sx - b.ex, a.sy - b.ey) <= tol
        or math.hypot(a.ex - b.sx, a.ey - b.sy) <= tol
        or math.hypot(a.ex - b.ex, a.ey - b.ey) <= tol
    )


def _is_enclosing_box(a: ComponentBox, b: ComponentBox) -> bool:
    """True if one component box strictly encloses a much smaller nested component (e.g. RF shield)."""
    area_a = max(a.max_x - a.min_x, 0.0) * max(a.max_y - a.min_y, 0.0)
    area_b = max(b.max_x - b.min_x, 0.0) * max(b.max_y - b.min_y, 0.0)
    if area_a <= EPS or area_b <= EPS:
        return False
    if (
        a.min_x <= b.min_x + EPS
        and a.max_x >= b.max_x - EPS
        and a.min_y <= b.min_y + EPS
        and a.max_y >= b.max_y - EPS
        and area_a >= 2.5 * area_b
    ):
        return True
    if (
        b.min_x <= a.min_x + EPS
        and b.max_x >= a.max_x - EPS
        and b.min_y <= a.min_y + EPS
        and b.max_y >= a.max_y - EPS
        and area_b >= 2.5 * area_a
    ):
        return True
    return False


def _resolve_line_owner(
    ln: SilkLine,
    same_layer_comps: list[ComponentBox],
) -> str:
    if ln.comp.strip():
        return ln.comp.strip()
    if not same_layer_comps:
        return ""
    mx = 0.5 * (ln.sx + ln.ex)
    my = 0.5 * (ln.sy + ln.ey)
    scored: list[tuple[float, str]] = []
    for c in same_layer_comps:
        d = _pt_to_box_dist(mx, my, c)
        if d <= 0.5:
            scored.append((d, c.ref))
    if not scored:
        return ""
    scored.sort(key=lambda item: item[0])
    if len(scored) == 1 or (scored[1][0] - scored[0][0] >= 0.15):
        return scored[0][1]
    return ""


def check_silk_outline_intrusion(
    silk_lines: list[SilkLine],
    texts: list[SilkText],
    components: list[ComponentBox],
    config: CheckConfig,
) -> list[Finding]:
    """Detect silkscreen outline intrusion into foreign component bodies, foreign outlines, or text."""
    findings: list[Finding] = []
    if not silk_lines:
        return findings

    clr = max(config.outline_clearance_mm, 0.0)
    gap_tol = max(clr, max(config.silk_gap_mm, 0.0))

    comps_by_layer: dict[str, list[ComponentBox]] = defaultdict(list)
    comp_lookup: dict[tuple[str, str], ComponentBox] = {}
    for c in components:
        comps_by_layer[c.layer].append(c)
        comp_lookup[(c.layer, c.ref)] = c

    # Pre-resolve line owners and AABBs
    resolved_owners: list[str] = [
        _resolve_line_owner(ln, comps_by_layer.get(ln.layer, [])) for ln in silk_lines
    ]
    line_aabbs: list[tuple[float, float, float, float]] = [ln.aabb() for ln in silk_lines]

    # 1) Silkscreen outline intruding into another same-side component body/bbox
    for idx, ln in enumerate(silk_lines):
        owner = resolved_owners[idx]
        owner_box = comp_lookup.get((ln.layer, owner)) if owner else None
        la = line_aabbs[idx]
        for comp in comps_by_layer.get(ln.layer, []):
            if owner and owner == comp.ref:
                continue
            bw = comp.max_x - comp.min_x
            bh = comp.max_y - comp.min_y
            if bw <= EPS or bh <= EPS:
                continue
            if owner_box is not None and _is_enclosing_box(owner_box, comp):
                continue
            ca = comp.aabb()
            if not _aabb_overlap(la, ca, margin=clr):
                continue
            comp_obb = comp.obb()
            dist = _seg_to_obb_dist(ln.sx, ln.sy, ln.ex, ln.ey, comp_obb) - 0.5 * ln.width
            if dist < clr - EPS:
                if abs(comp.rotation_deg) > EPS:
                    cr, sr = math.cos(-comp_obb.angle_rad), math.sin(-comp_obb.angle_rad)
                    s1x, s1y = ln.sx - comp_obb.cx, ln.sy - comp_obb.cy
                    e1x, e1y = ln.ex - comp_obb.cx, ln.ey - comp_obb.cy
                    lsx, lsy = s1x * cr - s1y * sr, s1x * sr + s1y * cr
                    lex, ley = e1x * cr - e1y * sr, e1x * sr + e1y * cr
                    in_len = _seg_clip_length_in_aabb(
                        lsx, lsy, lex, ley,
                        -comp_obb.half_w - 0.5 * ln.width,
                        -comp_obb.half_h - 0.5 * ln.width,
                        comp_obb.half_w + 0.5 * ln.width,
                        comp_obb.half_h + 0.5 * ln.width,
                    )
                else:
                    in_len = _seg_clip_length_in_aabb(
                        ln.sx, ln.sy, ln.ex, ln.ey,
                        comp.min_x - 0.5 * ln.width,
                        comp.min_y - 0.5 * ln.width,
                        comp.max_x + 0.5 * ln.width,
                        comp.max_y + 0.5 * ln.width,
                    )
                owner_tag = f"{owner}:{ln.line_id}" if owner else ln.line_id
                findings.append(
                    Finding(
                        check="silk_outline_intrusion",
                        severity="WARN",
                        layer=ln.layer,
                        element=f"{owner_tag} -> {comp.ref}",
                        message=(
                            f"Silkscreen outline {owner_tag} on {ln.layer} "
                            f"{'intrudes into' if dist <= EPS else 'violates clearance to'} "
                            f"component {comp.ref} body: gap {max(dist, 0.0):.3f} mm "
                            f"(intrusion {in_len:.2f} mm, threshold {clr:.2f} mm)"
                        ),
                        coords_mm=[
                            _round_pt(0.5 * (ln.sx + ln.ex), 0.5 * (ln.sy + ln.ey)),
                            _round_pt(comp.cx, comp.cy),
                        ],
                        details={
                            "subtype": "outline_into_component",
                            "line_id": ln.line_id,
                            "owner": owner,
                            "target_component": comp.ref,
                            "gap_mm": round(max(dist, 0.0), 4),
                            "intrusion_len_mm": round(in_len, 4),
                            "threshold_mm": clr,
                            "overlapping": dist <= EPS,
                        },
                    )
                )

    # 2) Cross-component silkscreen outline-to-outline collision
    n_lines = len(silk_lines)
    for i in range(n_lines):
        a = silk_lines[i]
        oa = resolved_owners[i]
        aa = line_aabbs[i]
        for j in range(i + 1, n_lines):
            b = silk_lines[j]
            if a.layer != b.layer:
                continue
            ob = resolved_owners[j]
            if oa and oa == ob:
                continue
            if not oa and not ob and _segs_share_endpoint(a, b):
                continue
            if not _aabb_overlap(aa, line_aabbs[j], margin=gap_tol):
                continue
            dist = _seg_to_seg_dist(a.sx, a.sy, a.ex, a.ey, b.sx, b.sy, b.ex, b.ey) - 0.5 * (a.width + b.width)
            if dist < gap_tol - EPS:
                la_tag = f"{oa}:{a.line_id}" if oa else a.line_id
                lb_tag = f"{ob}:{b.line_id}" if ob else b.line_id
                findings.append(
                    Finding(
                        check="silk_outline_intrusion",
                        severity="WARN",
                        layer=a.layer,
                        element=f"{la_tag} <-> {lb_tag}",
                        message=(
                            f"Silkscreen outlines {la_tag} and {lb_tag} on {a.layer} "
                            f"{'overlap/cross' if dist <= EPS else 'violate clearance'}: "
                            f"gap {max(dist, 0.0):.3f} mm < {gap_tol:.2f} mm"
                        ),
                        coords_mm=[
                            _round_pt(0.5 * (a.sx + a.ex), 0.5 * (a.sy + a.ey)),
                            _round_pt(0.5 * (b.sx + b.ex), 0.5 * (b.sy + b.ey)),
                        ],
                        details={
                            "subtype": "outline_to_outline",
                            "line_a": a.line_id,
                            "owner_a": oa,
                            "line_b": b.line_id,
                            "owner_b": ob,
                            "gap_mm": round(max(dist, 0.0), 4),
                            "threshold_mm": gap_tol,
                            "overlapping": dist <= EPS,
                        },
                    )
                )

    # 3) Silkscreen outline overlapping silkscreen text
    text_aabbs = [t.obb.aabb() for t in texts]
    for idx, ln in enumerate(silk_lines):
        owner = resolved_owners[idx]
        la = line_aabbs[idx]
        for t, ta in zip(texts, text_aabbs):
            if t.layer != ln.layer:
                continue
            if not _aabb_overlap(la, ta, margin=gap_tol):
                continue
            dist = _seg_to_obb_dist(ln.sx, ln.sy, ln.ex, ln.ey, t.obb) - 0.5 * ln.width
            if dist < gap_tol - EPS:
                owner_tag = f"{owner}:{ln.line_id}" if owner else ln.line_id
                findings.append(
                    Finding(
                        check="silk_outline_intrusion",
                        severity="WARN",
                        layer=ln.layer,
                        element=f"{owner_tag} -> {t.text}",
                        message=(
                            f"Silkscreen outline {owner_tag} on {ln.layer} "
                            f"{'overlaps' if dist <= EPS else 'violates clearance to'} "
                            f"text '{t.text}' ({t.text_id}): gap {max(dist, 0.0):.3f} mm < {gap_tol:.2f} mm"
                        ),
                        coords_mm=[
                            _round_pt(0.5 * (ln.sx + ln.ex), 0.5 * (ln.sy + ln.ey)),
                            _round_pt(t.obb.cx, t.obb.cy),
                        ],
                        details={
                            "subtype": "outline_to_text",
                            "line_id": ln.line_id,
                            "owner": owner,
                            "text": t.text,
                            "text_id": t.text_id,
                            "text_comp": t.comp,
                            "gap_mm": round(max(dist, 0.0), 4),
                            "threshold_mm": gap_tol,
                            "overlapping": dist <= EPS,
                        },
                    )
                )

    return findings


def _is_enclosure_component(comp: ComponentBox) -> bool:
    if comp.enclosure:
        return True
    ref_u = comp.ref.strip().upper()
    return ref_u.startswith("SHIELD")


def check_silk_under_component_body(
    texts: list[SilkText],
    components: list[ComponentBox],
    config: CheckConfig,
) -> list[Finding]:
    """Detect same-side silkscreen text overlapping opaque component bodies."""
    if not texts or not components:
        return []
    findings: list[Finding] = []
    comps_by_layer: dict[str, list[ComponentBox]] = defaultdict(list)
    for c in components:
        comps_by_layer[c.layer].append(c)

    candidate_comps_by_layer: dict[str, list[tuple[ComponentBox, OBB, tuple[float, float, float, float]]]] = {}
    for layer, lcomps in comps_by_layer.items():
        enclosing_refs: set[str] = set()
        n = len(lcomps)
        for i in range(n):
            ci = lcomps[i]
            ai = max(ci.max_x - ci.min_x, 0.0) * max(ci.max_y - ci.min_y, 0.0)
            if ai <= EPS:
                continue
            for j in range(n):
                if i == j:
                    continue
                cj = lcomps[j]
                aj = max(cj.max_x - cj.min_x, 0.0) * max(cj.max_y - cj.min_y, 0.0)
                if aj <= EPS or ai < 2.5 * aj:
                    continue
                if (
                    ci.min_x <= cj.min_x + EPS
                    and ci.max_x >= cj.max_x - EPS
                    and ci.min_y <= cj.min_y + EPS
                    and ci.max_y >= cj.max_y - EPS
                ):
                    enclosing_refs.add(ci.ref)
                    break

        cands: list[tuple[ComponentBox, OBB, tuple[float, float, float, float]]] = []
        for c in lcomps:
            if c.bbox_source == "pad_bounds":
                continue
            if _is_enclosure_component(c) or c.ref in enclosing_refs:
                continue
            bw = c.max_x - c.min_x
            bh = c.max_y - c.min_y
            if bw <= EPS or bh <= EPS:
                continue
            obb = c.obb()
            cands.append((c, obb, obb.aabb()))
        candidate_comps_by_layer[layer] = cands

    for t in texts:
        if t.allow_on_body:
            continue
        cands = candidate_comps_by_layer.get(t.layer)
        if not cands:
            continue
        t_owner = t.comp.strip() or (t.text.strip() if t.kind == "designator" else "")
        ta = t.obb.aabb()
        for comp, comp_obb, ca in cands:
            if not _aabb_overlap(ta, ca):
                continue
            if not _obb_sat_overlap(t.obb, comp_obb):
                continue
            is_own = bool(t_owner) and t_owner == comp.ref
            ownership = "own" if is_own else "foreign"
            findings.append(
                Finding(
                    check="silk_under_component_body",
                    severity="WARN",
                    layer=t.layer,
                    element=f"{t.text} -> {comp.ref}",
                    message=(
                        f"Silkscreen text '{t.text}' ({t.text_id}) on {t.layer} "
                        f"overlaps {ownership} component {comp.ref} body "
                        f"(source={comp.bbox_source or 'bbox'})"
                    ),
                    coords_mm=[
                        _round_pt(t.obb.cx, t.obb.cy),
                        _round_pt(comp.cx, comp.cy),
                    ],
                    details={
                        "text": t.text,
                        "text_id": t.text_id,
                        "silk_owner": t_owner,
                        "target_component": comp.ref,
                        "ownership": ownership,
                        "is_own_body": is_own,
                        "bbox_source": comp.bbox_source,
                    },
                )
            )
    return findings


def run_audit(raw: dict[str, Any], config: CheckConfig | None = None) -> dict[str, Any]:
    cfg = config or CheckConfig()
    texts, silk_lines, pads, vias, holes, outline_segs, outline_polys, units = parse_board(raw, cfg)
    scale = MIL_TO_MM if units == "mil" else 1.0
    cutout_segs, cutout_polys = _parse_cutouts(raw, scale)
    components = _extract_components(raw, pads, scale)

    findings: list[Finding] = []
    enabled = set(cfg.enabled_checks)

    if "silk_overlap" in enabled:
        findings.extend(check_silk_overlap(texts, cfg))
    if "silk_to_pad" in enabled:
        findings.extend(check_silk_to_pad(texts, silk_lines, pads, cfg))
    if "silk_to_hole" in enabled:
        findings.extend(check_silk_to_hole(texts, silk_lines, vias, holes, cfg))
    if "silk_to_edge" in enabled:
        findings.extend(
            check_silk_to_edge(
                texts,
                silk_lines,
                outline_segs,
                outline_polys,
                cfg,
                cutout_segs=cutout_segs,
                cutout_polys=cutout_polys,
            )
        )
    if "silk_dfm" in enabled:
        findings.extend(check_silk_dfm(texts, silk_lines, cfg))
    if "silkscreen_owner_distance" in enabled or "silkscreen_owner_ambiguity" in enabled:
        findings.extend(
            check_owner_distance_and_ambiguity(
                texts,
                components,
                cfg,
                run_dist="silkscreen_owner_distance" in enabled,
                run_ambig="silkscreen_owner_ambiguity" in enabled,
            )
        )
    if "silkscreen_orientation_consistency" in enabled:
        findings.extend(check_orientation_consistency(texts, cfg))
    if "silk_outline_intrusion" in enabled:
        findings.extend(check_silk_outline_intrusion(silk_lines, texts, components, cfg))
    if "silk_under_component_body" in enabled:
        findings.extend(check_silk_under_component_body(texts, components, cfg))

    by_check: dict[str, dict[str, int]] = {
        c: {"ERROR": 0, "WARN": 0, "INFO": 0} for c in ALL_CHECKS
    }
    totals = {"ERROR": 0, "WARN": 0, "INFO": 0}
    for f in findings:
        by_check.setdefault(f.check, {"ERROR": 0, "WARN": 0, "INFO": 0})[f.severity] += 1
        totals[f.severity] += 1

    return {
        "units_detected": units,
        "stats": {
            "texts": len(texts),
            "silk_lines": len(silk_lines),
            "pads": len(pads),
            "vias": len(vias),
            "holes": len(holes),
            "outline_segments": len(outline_segs),
            "cutouts": len(cutout_polys),
        },
        "summary": {
            "totals": totals,
            "by_check": by_check,
            "passed": totals["ERROR"] == 0,
        },
        "findings": [asdict(f) for f in findings],
    }


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="EDA-agnostic PCB silkscreen overlap and DFM audit tool."
    )
    p.add_argument("input", help="Path to PCB export JSON file (or '-' for stdin)")
    p.add_argument("--units", choices=("auto", "mm", "mil"), default="auto")
    p.add_argument("--json", action="store_true", help="Output full untruncated machine-readable JSON report to stdout")
    p.add_argument("--out-json", default=None, help="Write full untruncated JSON report to this file path")
    p.add_argument("--fail-on-warn", action="store_true", help="Exit non-zero on WARN as well as ERROR")
    p.add_argument("--report-info", action="store_true", help="Include INFO items in report")
    p.add_argument("--checks", default=",".join(ALL_CHECKS), help="Comma-separated checks to run")
    p.add_argument("--only", default="", help="Comma-separated exact check names to run (overrides --checks)")
    p.add_argument("--silk-gap-mm", type=float, default=0.0, help="Min gap between silkscreen texts (default 0.0 mm)")
    p.add_argument("--pad-clearance-mm", type=float, default=0.15, help="Min silkscreen-to-pad clearance (default 0.15 mm)")
    p.add_argument("--pad-error-clearance-mm", type=float, default=0.10, help="Registration-tolerance clearance below which foreign/unknown pad encroachment is ERROR (default 0.10 mm)")
    p.add_argument("--hole-clearance-mm", type=float, default=0.15, help="Min silkscreen-to-hole/via clearance (default 0.15 mm)")
    p.add_argument("--edge-clearance-mm", type=float, default=0.20, help="Min silkscreen-to-board-edge clearance (default 0.20 mm)")
    p.add_argument("--min-text-height-mm", type=float, default=0.80, help="Recommended min silkscreen text height before WARN (default 0.80 mm)")
    p.add_argument("--hard-min-text-height-mm", type=float, default=0.60, help="Hard min silkscreen text height before ERROR (default 0.60 mm)")
    p.add_argument("--min-stroke-width-mm", type=float, default=0.15, help="Recommended min silkscreen stroke/line width before WARN (default 0.15 mm)")
    p.add_argument("--hard-min-stroke-width-mm", type=float, default=0.10, help="Hard min silkscreen stroke/line width before ERROR (default 0.10 mm)")
    p.add_argument("--default-mask-expansion-mm", "--mask-expansion-mm", dest="default_mask_expansion_mm", type=float, default=0.05, help="Default solder mask expansion added to pads when unspecified (default 0.05 mm)")
    p.add_argument("--char-aspect", type=float, default=0.65, help="Estimated character width/height ratio when bbox is absent")
    p.add_argument("--hole-severity", choices=("ERROR", "WARN"), default="ERROR", help="Severity for mounting hole / NPTH overlaps")
    p.add_argument("--via-severity", choices=("ERROR", "WARN"), default="WARN", help="Severity for un-tented via overlaps")
    p.add_argument("--check-tented-vias", action="store_true", help="Also check tented vias for silkscreen overlap")
    p.add_argument("--aabb-only", action="store_true", help="Use conservative AABB instead of rotated OBB SAT for text-to-text checks")
    p.add_argument("--max-owner-dist-mm", type=float, default=2.0, help="Max designator distance to owning component bbox before WARN (default 2.0 mm)")
    p.add_argument("--owner-ambiguity-margin-mm", type=float, default=0.15, help="Margin before flagging designator closer to another component (default 0.15 mm)")
    p.add_argument("--orientation-tol-deg", type=float, default=2.0, help="Angle tolerance around 0/90 deg for designator reading orientation (default 2.0 deg)")
    p.add_argument("--outline-clearance-mm", type=float, default=0.0, help="Min clearance from component silkscreen outline to foreign component bodies/outlines/text (default 0.0 mm)")
    p.add_argument("--max-per-check", type=_audit_output.non_negative_int, default=0, help="Max findings printed per check in grouped text mode (default 0 = unlimited)")
    p.add_argument("--max-print", type=_audit_output.non_negative_int, default=0, help="Max findings printed in text mode (default 0 = unlimited)")
    _audit_output.add_output_filter_args(p)
    return p


def format_text_report(
    report: dict[str, Any],
    max_print: int = 0,
    max_per_check: int = 0,
    *,
    summary_only: bool = False,
    min_severity: str = "",
    net_patterns: tuple[str, ...] = (),
    layer_patterns: tuple[str, ...] = (),
    out_json_path: str | None = None,
) -> str:
    stats = report["stats"]
    totals = report["summary"]["totals"]
    lines = [
        f"PCB Silkscreen & DFM Audit (units={report['units_detected']})",
        f"Stats: texts={stats['texts']}, silk_lines={stats['silk_lines']}, pads={stats['pads']}, "
        f"vias={stats['vias']}, holes={stats['holes']}, outline_segments={stats['outline_segments']}",
        f"Summary: ERROR={totals['ERROR']}, WARN={totals['WARN']}, INFO={totals['INFO']} "
        f"[{'PASS' if report['summary']['passed'] else 'FAIL'}]",
        "",
        "By check:",
    ]
    for cname, counts in report["summary"]["by_check"].items():
        lines.append(
            f"  - {cname:<16} ERROR={counts['ERROR']:<4} WARN={counts['WARN']:<4} INFO={counts['INFO']}"
        )

    all_findings = report["findings"]
    if out_json_path:
        lines.append("")
        lines.append(f"Full untruncated JSON written to: {out_json_path}")

    if all_findings and (summary_only or len(all_findings) >= 10):
        lines.append("")
        lines.extend(_audit_output.format_root_cause_groups(all_findings, top_k=10, primary_key="layer"))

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

    sev_key = lambda f: (_audit_output.SEVERITY_RANK.get(f.get("severity", ""), 3), f.get("check", ""), f.get("layer", ""))
    if findings:
        lines.append("")
        if max_print > 0:
            ordered = sorted(findings, key=sev_key)
            shown = ordered[:max_print]
            lines.append(f"Findings ({len(shown)}/{len(findings)} shown):")
            for f in shown:
                lines.append(f"  [{f['severity']}] [{f['check']}] {f['message']}")
            if len(findings) > max_print:
                lines.append(f"  ... ({len(findings) - max_print} more findings; pass --max-print 0 or --out-json <path>)")
        elif max_per_check > 0:
            grouped: dict[str, list[dict[str, Any]]] = defaultdict(list)
            for f in findings:
                grouped[f["check"]].append(f)
            total_shown = 0
            section_lines: list[str] = []
            for cname in sorted(grouped.keys()):
                flist = sorted(grouped[cname], key=sev_key)
                shown_group = flist[:max_per_check]
                total_shown += len(shown_group)
                section_lines.append(f"  [{cname}] ({len(shown_group)}/{len(flist)} shown):")
                for f in shown_group:
                    section_lines.append(f"    [{f['severity']}] [{f['check']}] {f['message']}")
                if len(flist) > max_per_check:
                    section_lines.append(
                        f"    ... ({len(flist) - max_per_check} more in {cname}; pass --max-per-check 0 or --out-json <path>)"
                    )
            lines.append(f"Findings by check ({total_shown}/{len(findings)} shown):")
            lines.extend(section_lines)
        else:
            ordered = sorted(findings, key=sev_key)
            lines.append(f"Findings ({len(ordered)}/{len(findings)} shown):")
            for f in ordered:
                lines.append(f"  [{f['severity']}] [{f['check']}] {f['message']}")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.input == "-":
        raw = json.load(sys.stdin)
    else:
        raw = json.loads(Path(args.input).read_text(encoding="utf-8"))

    if args.only.strip():
        enabled = tuple(c.strip() for c in args.only.split(",") if c.strip())
    else:
        enabled = tuple(c.strip() for c in args.checks.split(",") if c.strip())
    unknown = [c for c in enabled if c not in ALL_CHECKS]
    if unknown:
        print(f"Unknown check(s): {', '.join(unknown)}", file=sys.stderr)
        return 2

    cfg = CheckConfig(
        units=args.units,
        silk_gap_mm=args.silk_gap_mm,
        pad_clearance_mm=args.pad_clearance_mm,
        pad_error_clearance_mm=args.pad_error_clearance_mm,
        hole_clearance_mm=args.hole_clearance_mm,
        edge_clearance_mm=args.edge_clearance_mm,
        min_text_height_mm=args.min_text_height_mm,
        hard_min_text_height_mm=args.hard_min_text_height_mm,
        min_stroke_width_mm=args.min_stroke_width_mm,
        hard_min_stroke_width_mm=args.hard_min_stroke_width_mm,
        default_mask_expansion_mm=args.default_mask_expansion_mm,
        char_aspect=args.char_aspect,
        hole_severity=args.hole_severity,
        via_severity=args.via_severity,
        check_tented_vias=args.check_tented_vias,
        use_aabb_only=args.aabb_only,
        max_owner_dist_mm=args.max_owner_dist_mm,
        owner_ambiguity_margin_mm=args.owner_ambiguity_margin_mm,
        orientation_tol_deg=args.orientation_tol_deg,
        outline_clearance_mm=args.outline_clearance_mm,
        report_info=args.report_info,
        enabled_checks=enabled,
    )

    report = run_audit(raw, cfg)
    triage_rc = _audit_output.handle_triage_output(
        report,
        args,
        script_name="pcb_silkscreen_check",
        format_fn=format_text_report,
        max_print=args.max_print,
        max_per_check=args.max_per_check,
        as_json=args.json,
    )
    if triage_rc is not None:
        return triage_rc
    if args.out_json:
        _audit_output.write_out_json(report, args.out_json)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(
            _audit_output.render_adaptive_text_report(
                report,
                script_name="pcb_silkscreen_check",
                format_fn=format_text_report,
                max_print=args.max_print,
                max_per_check=args.max_per_check,
                summary_only=args.summary_only,
                min_severity=args.min_severity,
                net_patterns=_audit_output.parse_csv_patterns(args.net),
                layer_patterns=_audit_output.parse_csv_patterns(args.layer),
                out_json_path=args.out_json,
                spillover_threshold=args.spillover_threshold,
            )
        )

    if report["summary"]["totals"]["ERROR"] > 0:
        return 1
    if args.fail_on_warn and report["summary"]["totals"]["WARN"] > 0:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
