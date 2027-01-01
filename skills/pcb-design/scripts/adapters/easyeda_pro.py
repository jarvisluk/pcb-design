#!/usr/bin/env python3
"""EasyEDA Pro (嘉立创 EDA 专业版) JSON normalizer for pcb-design audit scripts.

Zero third-party dependencies (Python 3 standard library only). Translates raw
EasyEDA Pro API JSON exports (in mil, with numeric layer IDs and array-encoded
pad specs) into the normalized JSON schema consumed by the EDA-agnostic audit
scripts (`pcb_geom_check.py`, `pcb_si_check.py`, `pcb_silkscreen_check.py`,
`pcb_antenna_check.py`, `pcb_sch_check.py`).

CLI examples:
  python3 scripts/adapters/easyeda_pro.py normalize-pcb raw_pcb.json -o board_export.json
  python3 scripts/adapters/easyeda_pro.py normalize-pcb raw_pcb.json --rules-manifest rules_manifest.json -o board_export.json
  python3 scripts/adapters/easyeda_pro.py normalize-sch raw_sch.json --pcb-json board_export.json --rules-manifest rules_manifest.json -o sch_export.json
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

MIL_TO_MM = 0.0254
MM_TO_MIL = 1.0 / MIL_TO_MM
DEFAULT_BRIDGE_PORTS: tuple[int, ...] = tuple(range(49620, 49630))

_MODEL3D_H_RE = re.compile(r"(?:^|[_-])H(\d+(?:\.\d+)?)\b", re.IGNORECASE)
_PKG_LW_RE = re.compile(r"(?:^|[_-])L(\d+(?:\.\d+)?)[_-]W(\d+(?:\.\d+)?)\b", re.IGNORECASE)
_IMPERIAL_BODY_MM: dict[str, tuple[float, float]] = {
    "0201": (0.60, 0.30),
    "0402": (1.00, 0.50),
    "0603": (1.60, 0.80),
    "0805": (2.00, 1.25),
    "1206": (3.20, 1.60),
    "1210": (3.20, 2.50),
    "1812": (4.50, 3.20),
    "2010": (5.00, 2.50),
    "2512": (6.30, 3.20),
}
_IMPERIAL_PKG_RE = re.compile(
    r"^(?:R|C|L|LED|FB|D|F|RN|CN)[_-]?(0201|0402|0603|0805|1206|1210|1812|2010|2512)(?:$|[_-])",
    re.IGNORECASE,
)

EASYEDA_LAYER_MAP: dict[int, str] = {
    1: "Top",
    2: "Bottom",
    3: "TopSilkLayer",
    4: "BottomSilkLayer",
    5: "TopSolderMaskLayer",
    6: "BottomSolderMaskLayer",
    7: "TopPasteMaskLayer",
    8: "BottomPasteMaskLayer",
    9: "TopAssembly",
    10: "BottomAssembly",
    11: "BoardOutLine",
    12: "Multi-Layer",
    13: "Document",
    14: "Mechanical",
    15: "In1.Cu",
    16: "In2.Cu",
    17: "In3.Cu",
    18: "In4.Cu",
    19: "In5.Cu",
    20: "In6.Cu",
    21: "In7.Cu",
    22: "In8.Cu",
}

CANONICAL_TO_EASYEDA_LAYER: dict[str, int] = {
    "top": 1, "f.cu": 1, "1": 1,
    "bottom": 2, "b.cu": 2, "2": 2,
    "topsilklayer": 3, "top_silk": 3, "f.silks": 3, "3": 3,
    "bottomsilklayer": 4, "bottom_silk": 4, "b.silks": 4, "4": 4,
    "boardoutline": 11, "edge.cuts": 11, "11": 11,
    "multi-layer": 12, "multilayer": 12, "12": 12,
    "in1.cu": 15, "15": 15,
    "in2.cu": 16, "16": 16,
    "in3.cu": 17, "17": 17,
    "in4.cu": 18, "18": 18,
    "in5.cu": 19, "19": 19,
    "in6.cu": 20, "20": 20,
}


def canonical_layer(layer: Any) -> str:
    if layer is None:
        return "UNKNOWN"
    if isinstance(layer, int):
        return EASYEDA_LAYER_MAP.get(layer, str(layer))
    s = str(layer).strip()
    if s.isdigit():
        return EASYEDA_LAYER_MAP.get(int(s), s)
    return s


def easyeda_layer_id(layer: Any) -> int:
    if isinstance(layer, int):
        return layer
    s = str(layer).strip().lower()
    if s in CANONICAL_TO_EASYEDA_LAYER:
        return CANONICAL_TO_EASYEDA_LAYER[s]
    if s.isdigit():
        return int(s)
    raise ValueError(f"Unsupported EasyEDA Pro layer identifier: {layer!r}")


def _to_float(val: Any, default: float = 0.0) -> float:
    if val is None:
        return default
    try:
        f = float(val)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


def _scale_val(val: float, units: str) -> float:
    return round(val * MIL_TO_MM, 4) if units == "mm" else round(val, 4)


def _unwrap_envelope(raw: dict[str, Any]) -> dict[str, Any]:
    if isinstance(raw, dict) and isinstance(raw.get("result"), dict):
        return raw["result"]
    return raw


def _parse_easyeda_pad(raw_pad: dict[str, Any], units: str) -> dict[str, Any]:
    w_mil = _to_float(raw_pad.get("w", raw_pad.get("width")), 0.0)
    h_mil = _to_float(raw_pad.get("h", raw_pad.get("height")), 0.0)
    shape = ""
    pad_spec = raw_pad.get("pad")
    if isinstance(pad_spec, list):
        if pad_spec and isinstance(pad_spec[0], str):
            shape = pad_spec[0].strip().lower()
        if len(pad_spec) >= 3:
            w_mil = _to_float(pad_spec[1], w_mil)
            h_mil = _to_float(pad_spec[2], h_mil)
        elif len(pad_spec) == 2:
            w_mil = _to_float(pad_spec[1], w_mil)
            h_mil = w_mil
    if not shape and isinstance(raw_pad.get("shape"), str):
        shape = raw_pad["shape"].strip().lower()

    rot = _to_float(raw_pad.get("rotation"), 0.0) % 360.0

    hole_mil = 0.0
    hole_raw = raw_pad.get("hole")
    if isinstance(hole_raw, list) and len(hole_raw) >= 2:
        hole_mil = _to_float(hole_raw[1], 0.0)
    elif isinstance(hole_raw, (int, float)):
        hole_mil = _to_float(hole_raw, 0.0)

    out: dict[str, Any] = {
        "id": str(raw_pad.get("id") or ""),
        "net": str(raw_pad.get("net") or "").strip(),
        "layer": canonical_layer(raw_pad.get("layer")),
        "x": _scale_val(_to_float(raw_pad.get("x")), units),
        "y": _scale_val(_to_float(raw_pad.get("y")), units),
        "w": _scale_val(w_mil, units),
        "h": _scale_val(h_mil, units),
        "hole": _scale_val(hole_mil, units),
        "rotation": round(rot, 2),
        "comp": str(raw_pad.get("comp") or "").strip(),
        "num": str(raw_pad.get("num") or "").strip(),
    }
    if shape:
        out["shape"] = shape
    sm_raw = raw_pad.get("solderMaskExpansion")
    if sm_raw is None:
        sm_raw = raw_pad.get("solder_mask_expansion")
    if sm_raw is not None:
        out["solderMaskExpansion"] = _scale_val(_to_float(sm_raw, 0.0), units)
    paste_apertures = _extract_paste_apertures(raw_pad, units)
    if paste_apertures:
        out["paste_apertures"] = paste_apertures
    smd_mode = _normalize_solder_mask_defined(raw_pad)
    if smd_mode is not None:
        out["solder_mask_defined"] = smd_mode
    return out


def _resolve_layer_count(
    raw: dict[str, Any],
    tracks: list[dict[str, Any]],
    pads: list[dict[str, Any]],
    pours: list[dict[str, Any]],
) -> int | None:
    for key in ("layer_count", "num_layers", "copper_layers"):
        val = raw.get(key)
        if isinstance(val, (int, float)) and not isinstance(val, bool) and int(val) > 0:
            return int(val)

    copper_layers: set[str] = set()
    for item in (*tracks, *pads, *pours):
        layer = str(item.get("layer") or "").strip()
        if not layer:
            continue
        low = layer.lower()
        if layer in ("Top", "Bottom") or (low.startswith("in") and low.endswith(".cu")):
            copper_layers.add(layer)

    if not copper_layers:
        return None
    if len(copper_layers) == 1 and copper_layers <= {"Top", "Bottom"}:
        return 1
    inner_indices: list[int] = []
    for layer in copper_layers:
        low = layer.lower()
        if low.startswith("in") and low.endswith(".cu"):
            num = low[2:-3]
            if num.isdigit():
                inner_indices.append(int(num))
    if inner_indices:
        return max(len(copper_layers), max(inner_indices) + 2)
    return max(2, len(copper_layers))


def _parse_bool_flag(val: Any) -> bool | None:
    if isinstance(val, bool):
        return val
    if isinstance(val, (int, float)) and not isinstance(val, bool):
        return bool(val)
    if isinstance(val, str):
        s = val.strip().lower()
        if s in ("true", "1", "yes", "tented", "covered", "plugged", "both", "top", "bottom"):
            return True
        if s in ("false", "0", "no", "none", "open", "untented", "exposed"):
            return False
    return None


def _extract_tented(raw_via: dict[str, Any]) -> bool | None:
    for key in ("tented", "isTented", "is_tented", "solderMaskTented", "solder_mask_tented", "covered", "plugged"):
        if key in raw_via and raw_via[key] is not None:
            parsed = _parse_bool_flag(raw_via[key])
            if parsed is not None:
                return parsed
    return None


def _rotated_pad_half_extents(w: float, h: float, rotation_deg: float, shape: str = "") -> tuple[float, float]:
    if shape in ("round", "circle") and abs(w - h) <= 1e-6:
        r = 0.5 * w
        return r, r
    rad = math.radians(rotation_deg)
    c = abs(math.cos(rad))
    s = abs(math.sin(rad))
    return 0.5 * (w * c + h * s), 0.5 * (w * s + h * c)


def _update_bounds(bounds: dict[str, list[float]], key: str, x0: float, y0: float, x1: float, y1: float) -> None:
    b = bounds.get(key)
    if b is None:
        bounds[key] = [x0, y0, x1, y1]
    else:
        b[0] = min(b[0], x0)
        b[1] = min(b[1], y0)
        b[2] = max(b[2], x1)
        b[3] = max(b[3], y1)


def _bbox_from_points(pts: list[list[float]]) -> list[float]:
    return [
        round(min(p[0] for p in pts), 4),
        round(min(p[1] for p in pts), 4),
        round(max(p[0] for p in pts), 4),
        round(max(p[1] for p in pts), 4),
    ]


def _polygon_area(pts: list[list[float]]) -> float:
    n = len(pts)
    if n < 3:
        return 0.0
    area2 = 0.0
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        area2 += x1 * y2 - x2 * y1
    return 0.5 * area2


def _stitch_outline_loops(
    segments: list[tuple[tuple[float, float], tuple[float, float]]],
    tol: float,
) -> list[list[list[float]]]:
    """Stitch unordered outline segments into closed polygon loops sorted by |area| desc."""
    nodes: list[list[float]] = []

    def _node_id(pt: tuple[float, float]) -> int:
        px, py = pt
        for idx, (nx, ny) in enumerate(nodes):
            if math.hypot(px - nx, py - ny) <= tol:
                return idx
        nodes.append([round(px, 4), round(py, 4)])
        return len(nodes) - 1

    edges: list[tuple[int, int]] = []
    adj: dict[int, list[int]] = {}
    for p0, p1 in segments:
        if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) <= tol * 0.1:
            continue
        u = _node_id(p0)
        v = _node_id(p1)
        if u == v:
            continue
        eid = len(edges)
        edges.append((u, v))
        adj.setdefault(u, []).append(eid)
        adj.setdefault(v, []).append(eid)

    used: set[int] = set()
    loops: list[list[list[float]]] = []

    for start_eid, (su, sv) in enumerate(edges):
        if start_eid in used:
            continue
        path_nodes = [su]
        used.add(start_eid)
        curr = sv
        closed = False
        while True:
            path_nodes.append(curr)
            if curr == su:
                closed = True
                break
            next_eid = None
            for cand in adj.get(curr, ()):
                if cand not in used:
                    next_eid = cand
                    break
            if next_eid is None:
                break
            used.add(next_eid)
            eu, ev = edges[next_eid]
            curr = ev if eu == curr else eu
        if closed and len(path_nodes) >= 4:
            poly = [nodes[nid] for nid in path_nodes[:-1]]
            if abs(_polygon_area(poly)) > 1e-6:
                loops.append(poly)

    loops.sort(key=lambda poly: abs(_polygon_area(poly)), reverse=True)
    return loops


def _extract_height_mm(raw_comp: dict[str, Any], units: str) -> float | None:
    for key in ("height_mm", "heightMm", "height3d_mm"):
        if raw_comp.get(key) is not None:
            val = _to_float(raw_comp.get(key), -1.0)
            if val >= 0.0:
                return round(val, 4)
    for key in ("height3D", "height_3d", "zHeight", "modelHeight"):
        if raw_comp.get(key) is not None:
            val = _to_float(raw_comp.get(key), -1.0)
            if val >= 0.0:
                return round(val * (MIL_TO_MM if units == "mil" else 1.0), 4)
    model3d = raw_comp.get("model3d")
    if isinstance(model3d, dict):
        for key in ("height_mm", "heightMm", "height"):
            if model3d.get(key) is not None:
                val = _to_float(model3d.get(key), -1.0)
                if val >= 0.0:
                    return round(val, 4)
    attrs = raw_comp.get("attributes")
    if isinstance(attrs, dict):
        for key in ("height_mm", "heightMm", "Height_mm"):
            if attrs.get(key) is not None:
                val = _to_float(attrs.get(key), -1.0)
                if val >= 0.0:
                    return round(val, 4)
    for key in ("model3d_name", "model3dTitle", "model3dName"):
        val_s = str(raw_comp.get(key) or "").strip()
        if val_s:
            m = _MODEL3D_H_RE.search(val_s)
            if m:
                return round(float(m.group(1)), 4)
    other = raw_comp.get("otherProperty") or raw_comp.get("other_property")
    if isinstance(other, dict):
        m3t = str(other.get("3D Model Title") or "").strip()
        if m3t:
            m = _MODEL3D_H_RE.search(m3t)
            if m:
                return round(float(m.group(1)), 4)
    return None


def _bbox_union(a: list[float] | None, b: list[float] | None) -> list[float] | None:
    if a is None:
        return list(b) if b is not None else None
    if b is None:
        return list(a)
    return [
        round(min(a[0], b[0]), 4),
        round(min(a[1], b[1]), 4),
        round(max(a[2], b[2]), 4),
        round(max(a[3], b[3]), 4),
    ]


def _parse_model3d_transform_bbox(
    raw_comp: dict[str, Any],
    cx: float,
    cy: float,
    rot_deg: float,
    layer_name: str,
    units: str,
) -> list[float] | None:
    """Derive board-space physical body bbox from EasyEDA Pro '3D Model Transform'.

    Format (mil, deg): dimX, dimY, z, rotZ, rotX, rotY, offX, offY, offZ.
    """
    tr_raw = raw_comp.get("model3d_transform") or raw_comp.get("model3dTransform")
    if not tr_raw:
        other = raw_comp.get("otherProperty") or raw_comp.get("other_property")
        if isinstance(other, dict):
            tr_raw = other.get("3D Model Transform")
    if not tr_raw:
        return None
    if isinstance(tr_raw, str):
        parts = [p.strip() for p in tr_raw.split(",") if p.strip() != ""]
        vals = [_to_float(p, float("nan")) for p in parts]
    elif isinstance(tr_raw, (list, tuple)):
        vals = [_to_float(p, float("nan")) for p in tr_raw]
    else:
        return None
    if len(vals) < 2 or not (math.isfinite(vals[0]) and math.isfinite(vals[1])):
        return None
    dim_x_mil, dim_y_mil = abs(vals[0]), abs(vals[1])
    if dim_x_mil <= 0.0 or dim_y_mil <= 0.0:
        return None
    rot_z = vals[3] if len(vals) > 3 and math.isfinite(vals[3]) else 0.0
    off_x_mil = vals[6] if len(vals) > 6 and math.isfinite(vals[6]) else 0.0
    off_y_mil = vals[7] if len(vals) > 7 and math.isfinite(vals[7]) else 0.0

    # First apply 3D model's own Z-rotation in footprint-local coordinates
    lhx, lhy = _rotated_pad_half_extents(dim_x_mil, dim_y_mil, rot_z)
    local_w_mil, local_h_mil = 2.0 * lhx, 2.0 * lhy
    # Then apply component placement rotation in board coordinates
    hx_mil, hy_mil = _rotated_pad_half_extents(local_w_mil, local_h_mil, rot_deg)
    hx = _scale_val(hx_mil, units)
    hy = _scale_val(hy_mil, units)

    # Rotate center offset by component rotation (mirror X on Bottom layer)
    if layer_name == "Bottom":
        off_x_mil = -off_x_mil
    rad = math.radians(rot_deg)
    dx_mil = off_x_mil * math.cos(rad) - off_y_mil * math.sin(rad)
    dy_mil = off_x_mil * math.sin(rad) + off_y_mil * math.cos(rad)
    bcx = cx + _scale_val(dx_mil, units)
    bcy = cy + _scale_val(dy_mil, units)
    return [round(bcx - hx, 4), round(bcy - hy, 4), round(bcx + hx, 4), round(bcy + hy, 4)]


def _infer_package_body_bbox(
    pkg: str,
    cx: float,
    cy: float,
    rot_deg: float,
    units: str,
) -> list[float] | None:
    """Fallback physical body bbox from standard footprint names (e.g., IND-SMD_L4.4-W4.2, C0603)."""
    if not pkg:
        return None
    w_mm = h_mm = 0.0
    m = _PKG_LW_RE.search(pkg)
    if m:
        w_mm = float(m.group(1))
        h_mm = float(m.group(2))
    else:
        m_imp = _IMPERIAL_PKG_RE.match(pkg)
        if m_imp:
            w_mm, h_mm = _IMPERIAL_BODY_MM[m_imp.group(1)]
    if w_mm <= 0.0 or h_mm <= 0.0:
        return None
    w_out = w_mm if units == "mm" else w_mm * MM_TO_MIL
    h_out = h_mm if units == "mm" else h_mm * MM_TO_MIL
    hx, hy = _rotated_pad_half_extents(w_out, h_out, rot_deg)
    return [round(cx - hx, 4), round(cy - hy, 4), round(cx + hx, 4), round(cy + hy, 4)]


def _scale_bbox4(raw_bbox: Any, units: str) -> list[float] | None:
    if isinstance(raw_bbox, (list, tuple)) and len(raw_bbox) == 4:
        xs = [_scale_val(_to_float(raw_bbox[0]), units), _scale_val(_to_float(raw_bbox[2]), units)]
        ys = [_scale_val(_to_float(raw_bbox[1]), units), _scale_val(_to_float(raw_bbox[3]), units)]
        return [min(xs), min(ys), max(xs), max(ys)]
    return None


def _is_empty_meta(val: Any) -> bool:
    if val is None:
        return True
    if isinstance(val, (str, list, dict, tuple, set)):
        return len(val) == 0
    return False


def _extract_mm_field(
    raw_obj: dict[str, Any],
    mm_keys: tuple[str, ...],
    mil_keys: tuple[str, ...],
    *,
    allow_zero: bool = True,
) -> float | None:
    """Extract a millimeter float from explicit *_mm keys or mil-denominated keys."""
    for key in mm_keys:
        val = raw_obj.get(key)
        if val is not None and val != "":
            parsed = _to_float(val, -1.0)
            if parsed > 0.0 or (allow_zero and parsed == 0.0):
                return round(parsed, 4)
    for key in mil_keys:
        val = raw_obj.get(key)
        if val is not None and val != "":
            parsed = _to_float(val, -1.0)
            if parsed > 0.0 or (allow_zero and parsed == 0.0):
                return round(parsed * MIL_TO_MM, 4)
    return None


def _scale_polygon(raw_pts: Any, units: str) -> list[list[float]]:
    if not isinstance(raw_pts, (list, tuple)):
        return []
    return [
        [_scale_val(_to_float(pt[0]), units), _scale_val(_to_float(pt[1]), units)]
        for pt in raw_pts
        if isinstance(pt, (list, tuple)) and len(pt) >= 2
    ]


def _extract_pour_voids(raw_pour: dict[str, Any], units: str) -> list[list[list[float]]]:
    voids_raw = raw_pour.get("voids")
    if voids_raw is None:
        voids_raw = raw_pour.get("cutouts")
    if not isinstance(voids_raw, list):
        return []
    out: list[list[list[float]]] = []
    for v in voids_raw:
        if isinstance(v, dict):
            pts = _scale_polygon(v.get("polygon") or v.get("points"), units)
        else:
            pts = _scale_polygon(v, units)
        if len(pts) >= 3:
            out.append(pts)
    return out


_CONNECT_MODE_MAP: dict[str, str] = {
    "solid": "solid",
    "direct": "solid",
    "full": "solid",
    "flood": "solid",
    "spoke": "spoke",
    "cross": "spoke",
    "relief": "thermal_relief",
    "thermal": "thermal_relief",
    "thermal_relief": "thermal_relief",
    "thermalrelief": "thermal_relief",
    "none": "none",
    "island": "none",
    "disconnected": "none",
}


def _normalize_connect_mode(raw_pour: dict[str, Any]) -> str | None:
    for key in ("connectMode", "connect_mode", "padConnection", "pad_connection"):
        val = raw_pour.get(key)
        if val is not None and str(val).strip() != "":
            s = str(val).strip().lower().replace("-", "_").replace(" ", "_")
            return _CONNECT_MODE_MAP.get(s, s)
    for key in ("thermalRelief", "thermal_relief"):
        if key in raw_pour and raw_pour[key] is not None:
            val = raw_pour[key]
            if isinstance(val, bool):
                return "thermal_relief" if val else "solid"
            s = str(val).strip().lower().replace("-", "_").replace(" ", "_")
            if s in _CONNECT_MODE_MAP:
                return _CONNECT_MODE_MAP[s]
            parsed = _parse_bool_flag(val)
            if parsed is not None:
                return "thermal_relief" if parsed else "solid"
    return None


_VIA_FILL_MAP: dict[str, str] = {
    "pofv": "pofv",
    "vippo": "pofv",
    "filled_capped": "pofv",
    "filled_and_capped": "pofv",
    "type_vii": "pofv",
    "vii": "pofv",
    "7": "pofv",
    "non_conductive_epoxy": "non_conductive_epoxy",
    "non_conductive": "non_conductive_epoxy",
    "nonconductive": "non_conductive_epoxy",
    "epoxy": "non_conductive_epoxy",
    "resin": "non_conductive_epoxy",
    "type_v": "non_conductive_epoxy",
    "v": "non_conductive_epoxy",
    "5": "non_conductive_epoxy",
    "conductive_epoxy": "conductive_epoxy",
    "conductive": "conductive_epoxy",
    "copper_filled": "conductive_epoxy",
    "type_vi": "conductive_epoxy",
    "vi": "conductive_epoxy",
    "6": "conductive_epoxy",
    "plugged": "plugged",
    "via_plug": "plugged",
    "type_iii": "plugged",
    "type_iv": "plugged",
    "iii": "plugged",
    "iv": "plugged",
    "3": "plugged",
    "4": "plugged",
    "none": "none",
    "open": "none",
    "unfilled": "none",
    "tented": "none",
    "type_i": "none",
    "type_ii": "none",
}


def _normalize_via_fill(raw_via: dict[str, Any]) -> str | None:
    for key in ("via_fill", "viaFill", "fillType", "fill_type", "ipc4761Type", "ipc4761_type"):
        val = raw_via.get(key)
        if val is not None and str(val).strip() != "":
            s = str(val).strip().lower().replace("-", "_").replace(" ", "_")
            return _VIA_FILL_MAP.get(s, s)
    return None


def _normalize_solder_mask_defined(raw_pad: dict[str, Any]) -> str | None:
    for key in ("solder_mask_defined", "solderMaskDefined", "maskDefined", "mask_defined", "smd"):
        if key not in raw_pad or raw_pad[key] is None:
            continue
        val = raw_pad[key]
        if isinstance(val, bool):
            return "smd" if val else "nsmd"
        if isinstance(val, str):
            s = val.strip().lower()
            if s in ("smd", "mask_defined", "mask-defined", "true", "1", "yes"):
                return "smd"
            if s in ("nsmd", "copper_defined", "copper-defined", "false", "0", "no"):
                return "nsmd"
    return None


def _extract_paste_apertures(raw_pad: dict[str, Any], units: str) -> list[Any]:
    raw_apertures = raw_pad.get("paste_apertures")
    if raw_apertures is None:
        raw_apertures = raw_pad.get("pasteApertures")
    if not isinstance(raw_apertures, list):
        return []
    out: list[Any] = []
    for ap in raw_apertures:
        if isinstance(ap, dict):
            pts = _scale_polygon(ap.get("polygon") or ap.get("points"), units)
            if len(pts) >= 3:
                item: dict[str, Any] = {"polygon": pts}
                if ap.get("bbox") is not None:
                    bb = _scale_bbox4(ap.get("bbox"), units)
                    if bb is not None:
                        item["bbox"] = bb
                out.append(item)
                continue
            bb = _scale_bbox4(ap.get("bbox"), units)
            if bb is not None:
                out.append({"bbox": bb})
                continue
            if ap.get("x") is not None and ap.get("y") is not None:
                item = {
                    "x": _scale_val(_to_float(ap.get("x")), units),
                    "y": _scale_val(_to_float(ap.get("y")), units),
                }
                if ap.get("w") is not None or ap.get("width") is not None:
                    item["w"] = _scale_val(_to_float(ap.get("w", ap.get("width"))), units)
                if ap.get("h") is not None or ap.get("height") is not None:
                    item["h"] = _scale_val(_to_float(ap.get("h", ap.get("height"))), units)
                if ap.get("rotation") is not None:
                    item["rotation"] = round(_to_float(ap.get("rotation"), 0.0) % 360.0, 2)
                out.append(item)
        elif isinstance(ap, (list, tuple)):
            pts = _scale_polygon(ap, units)
            if len(pts) >= 3:
                out.append(pts)
    return out


def _normalize_stackup(raw_stackup: Any) -> list[dict[str, Any]]:
    if not isinstance(raw_stackup, list):
        return []
    out: list[dict[str, Any]] = []
    for layer in raw_stackup:
        if not isinstance(layer, dict):
            continue
        entry: dict[str, Any] = {}
        name = layer.get("name")
        if name is not None and str(name).strip() != "":
            entry["name"] = str(name).strip()
        ltype = layer.get("type") or layer.get("layerType") or layer.get("layer_type")
        if ltype is not None and str(ltype).strip() != "":
            entry["type"] = str(ltype).strip()
        net = layer.get("net")
        if net is not None and str(net).strip() != "":
            entry["net"] = str(net).strip()
        thickness = layer.get("thickness_mm")
        if thickness is None:
            thickness = layer.get("thicknessMm")
        if thickness is not None and thickness != "":
            entry["thickness_mm"] = round(_to_float(thickness), 4)
        cu_oz = layer.get("copper_oz")
        if cu_oz is None:
            cu_oz = layer.get("copperOz")
        if cu_oz is not None and cu_oz != "":
            entry["copper_oz"] = round(_to_float(cu_oz), 4)
        diel = layer.get("dielectric_below_mm")
        if diel is None:
            diel = layer.get("dielectricBelowMm")
        if diel is None:
            diel = layer.get("dielectric_thickness_mm")
        if diel is not None and diel != "":
            entry["dielectric_below_mm"] = round(_to_float(diel), 4)
        er = layer.get("er")
        if er is None:
            er = layer.get("dk", layer.get("epsilon_r"))
        if er is not None and er != "":
            entry["er"] = round(_to_float(er), 4)
        glass = layer.get("glass_style") or layer.get("glassStyle") or layer.get("weave")
        if glass is not None and str(glass).strip() != "":
            entry["glass_style"] = str(glass).strip()
        if entry:
            out.append(entry)
    return out


_PIN_TYPE_MAP: dict[str, str] = {
    "input": "input",
    "in": "input",
    "output": "output",
    "out": "output",
    "power_in": "power_in",
    "powerin": "power_in",
    "pwr_in": "power_in",
    "power_out": "power_out",
    "powerout": "power_out",
    "pwr_out": "power_out",
    "passive": "passive",
    "unspecified": "passive",
    "nc": "nc",
    "no_connect": "nc",
    "noconnect": "nc",
    "bidirectional": "bidirectional",
    "bidir": "bidirectional",
    "io": "bidirectional",
    "open_drain": "open_drain",
    "opendrain": "open_drain",
    "open_collector": "open_drain",
    "opencollector": "open_drain",
    "od": "open_drain",
}


def _normalize_pin_type(raw_pin: dict[str, Any]) -> str | None:
    for key in ("pin_type", "pinType", "electricalType", "electrical_type", "type"):
        val = raw_pin.get(key)
        if val is not None and str(val).strip() != "":
            s = str(val).strip().lower().replace("-", "_").replace(" ", "_")
            return _PIN_TYPE_MAP.get(s, s)
    return None


def _extract_from_obj_or_attrs(raw_comp: dict[str, Any], keys: tuple[str, ...]) -> Any:
    for key in keys:
        if key in raw_comp and raw_comp[key] is not None and raw_comp[key] != "":
            return raw_comp[key]
    attrs = raw_comp.get("attributes")
    if isinstance(attrs, dict):
        for key in keys:
            if key in attrs and attrs[key] is not None and attrs[key] != "":
                return attrs[key]
    return None


def _extract_comp_electrical_meta(raw_comp: dict[str, Any]) -> dict[str, Any]:
    meta: dict[str, Any] = {}
    vr = _extract_from_obj_or_attrs(
        raw_comp, ("voltage_rating", "voltageRating", "ratedVoltage", "maxVoltage", "v_rating")
    )
    if vr is not None:
        v_val = _to_float(vr, -1.0)
        if v_val >= 0.0:
            meta["voltage_rating"] = round(v_val, 4)

    sh = _extract_from_obj_or_attrs(raw_comp, ("shielded", "isShielded", "is_shielded", "shield"))
    if sh is not None:
        parsed = _parse_bool_flag(sh)
        if parsed is not None:
            meta["shielded"] = parsed

    pd = _extract_from_obj_or_attrs(
        raw_comp,
        ("power_diss_w", "powerDissW", "power_w", "powerW", "powerDissipation", "power_dissipation_w", "p_diss_w"),
    )
    if pd is not None:
        pd_val = _to_float(pd, -1.0)
        if pd_val >= 0.0:
            meta["power_diss_w"] = round(pd_val, 4)

    pitch = _extract_mm_field(
        raw_comp,
        ("pitch_mm", "pitchMm", "pinPitchMm", "pin_pitch_mm"),
        ("pitch",),
        allow_zero=False,
    )
    if pitch is None and isinstance(raw_comp.get("attributes"), dict):
        pitch = _extract_mm_field(
            raw_comp["attributes"],
            ("pitch_mm", "pitchMm", "pinPitchMm", "pin_pitch_mm"),
            ("pitch",),
            allow_zero=False,
        )
    if pitch is not None:
        meta["pitch_mm"] = pitch

    th = _extract_from_obj_or_attrs(
        raw_comp, ("thermal", "hasThermalPad", "has_thermal_pad", "thermalPad", "exposed_pad", "is_thermal")
    )
    if th is not None:
        parsed = _parse_bool_flag(th)
        if parsed is not None:
            meta["thermal"] = parsed
    return meta


_DIFF_PAIR_EXTRA_STR_KEYS: tuple[str, ...] = ("interface", "bus_group")
_DIFF_PAIR_EXTRA_FLOAT_KEYS: tuple[str, ...] = ("data_rate_gbps", "target_z_ohm")
_DIFF_PAIR_EXTRA_ALIASES: dict[str, tuple[str, ...]] = {
    "interface": ("interface", "protocol"),
    "data_rate_gbps": ("data_rate_gbps", "dataRateGbps", "speed_gbps"),
    "bus_group": ("bus_group", "busGroup", "group"),
    "target_z_ohm": ("target_z_ohm", "targetZOhm", "impedance_ohm", "target_impedance_ohm"),
}


def _extract_diff_pair_extras(dp: dict[str, Any]) -> dict[str, Any]:
    extras: dict[str, Any] = {}
    for key in _DIFF_PAIR_EXTRA_STR_KEYS:
        for alias in _DIFF_PAIR_EXTRA_ALIASES[key]:
            val = dp.get(alias)
            if val is not None and str(val).strip() != "":
                extras[key] = str(val).strip()
                break
    for key in _DIFF_PAIR_EXTRA_FLOAT_KEYS:
        for alias in _DIFF_PAIR_EXTRA_ALIASES[key]:
            val = dp.get(alias)
            if val is not None and val != "":
                fval = _to_float(val, -1.0)
                if fval > 0.0:
                    extras[key] = round(fval, 4)
                    break
    return extras


def _merge_diff_pairs_manifest(
    diff_pairs: list[dict[str, Any]],
    manifest: dict[str, Any],
) -> tuple[list[dict[str, Any]], bool]:
    m_dps = manifest.get("diffPairs")
    if m_dps is None:
        m_dps = manifest.get("diff_pairs")
    if not isinstance(m_dps, list) or not m_dps:
        return diff_pairs, False

    by_name: dict[str, dict[str, Any]] = {}
    by_nets: dict[tuple[str, str], dict[str, Any]] = {}
    for mdp in m_dps:
        if not isinstance(mdp, dict):
            continue
        name = str(mdp.get("name") or "").strip()
        pos = str(mdp.get("pos") or mdp.get("positiveNet") or "").strip()
        neg = str(mdp.get("neg") or mdp.get("negativeNet") or "").strip()
        if name:
            by_name[name] = mdp
        if pos and neg:
            by_nets[(pos, neg)] = mdp

    merged_any = False
    existing_keys: set[tuple[str, str]] = set()
    for dp in diff_pairs:
        existing_keys.add((dp["pos"], dp["neg"]))
        mdp = by_name.get(dp.get("name", "")) or by_nets.get((dp["pos"], dp["neg"]))
        if not mdp:
            continue
        extras = _extract_diff_pair_extras(mdp)
        for k, v in extras.items():
            if _is_empty_meta(dp.get(k)):
                dp[k] = v
                merged_any = True
        if _is_empty_meta(dp.get("width")) and mdp.get("width") is not None:
            dp["width"] = round(_to_float(mdp["width"], 0.0), 4)
            merged_any = True
        if _is_empty_meta(dp.get("spacing")) and mdp.get("spacing") is not None:
            dp["spacing"] = round(_to_float(mdp["spacing"], 0.0), 4)
            merged_any = True

    for mdp in m_dps:
        if not isinstance(mdp, dict):
            continue
        pos = str(mdp.get("pos") or mdp.get("positiveNet") or "").strip()
        neg = str(mdp.get("neg") or mdp.get("negativeNet") or "").strip()
        if not (pos and neg) or (pos, neg) in existing_keys:
            continue
        entry: dict[str, Any] = {"name": str(mdp.get("name") or ""), "pos": pos, "neg": neg}
        if mdp.get("width") is not None:
            entry["width"] = round(_to_float(mdp["width"], 0.0), 4)
        if mdp.get("spacing") is not None:
            entry["spacing"] = round(_to_float(mdp["spacing"], 0.0), 4)
        entry.update(_extract_diff_pair_extras(mdp))
        diff_pairs.append(entry)
        existing_keys.add((pos, neg))
        merged_any = True

    return diff_pairs, merged_any


_MANIFEST_PASSTHROUGH_KEYS: tuple[str, ...] = (
    "rail_currents_a",
    "glass_style",
    "panel_rotation_deg",
    "antenna_zones",
    "rf_connectors",
    "isolation_barriers",
    "hv_rules",
    "esd_components",
    "connectors",
    "power_stages",
    "memory_type",
    "vref_by_ref",
    "strap_rules",
    "i2c_internal_pullup_nets",
)

_FAB_PARAM_KEYS: tuple[tuple[str, tuple[str, ...]], ...] = (
    ("board_thickness_mm", ("board_thickness_mm", "boardThicknessMm")),
    ("surface_finish", ("surface_finish", "surfaceFinish")),
    ("copper_weight_oz", ("copper_weight_oz", "copperWeightOz")),
    ("solder_mask_color", ("solder_mask_color", "solderMaskColor")),
)


def _merge_passthrough_field(
    raw: dict[str, Any],
    manifest: dict[str, Any],
    key: str,
    aliases: tuple[str, ...] = (),
) -> tuple[Any, str]:
    search_keys = (key, *aliases)
    for k in search_keys:
        val = raw.get(k)
        if not _is_empty_meta(val):
            return val, "raw"
    for k in search_keys:
        val = manifest.get(k)
        if not _is_empty_meta(val):
            return val, "manifest"
    return None, "absent"


_VOLT_WATT_RE = re.compile(
    r"(\d+(?:\.\d+)?)V.*?(\d+(?:\.\d+)?)W(?:$|[^A-Za-z])",
    re.IGNORECASE,
)
_AMPS_RE = re.compile(
    r"(?:^|[^0-9A-Za-z])(\d+(?:\.\d+)?)A(?:$|[^A-Za-z])",
    re.IGNORECASE,
)
_HIGH_POWER_NET_RE = re.compile(
    r"^(?:VBUS|VBAT|VIN)(?:$|[_-]|[0-9])|^PWR_.*W(?:$|[_-]|[0-9])",
    re.IGNORECASE,
)
_SENSE_NET_TOKENS = ("SENSE", "KELVIN", "VSNS", "_FB", "FB_")


def _infer_current_from_label(label: str) -> float | None:
    if not label:
        return None
    m_vw = _VOLT_WATT_RE.search(label)
    if m_vw:
        try:
            volts = float(m_vw.group(1))
            watts = float(m_vw.group(2))
            if volts > 0 and watts > 0:
                return round(watts / volts, 4)
        except (TypeError, ValueError):
            pass
    m_a = _AMPS_RE.search(label)
    if m_a:
        try:
            amps = float(m_a.group(1))
            if amps > 0:
                return round(amps, 4)
        except (TypeError, ValueError):
            pass
    return None


def _extract_netclass_labels(raw: dict[str, Any]) -> dict[str, list[str]]:
    out: dict[str, list[str]] = {}
    if not isinstance(raw, dict):
        return out
    for key in ("net_classes", "netClasses", "netclasses", "netclass_map"):
        src = raw.get(key)
        if not isinstance(src, dict):
            continue
        for k, v in src.items():
            if isinstance(v, list):
                cls_name = str(k).strip()
                for net in v:
                    net_s = str(net).strip()
                    if net_s and cls_name:
                        out.setdefault(net_s, []).append(cls_name)
            elif isinstance(v, str):
                net_s = str(k).strip()
                cls_name = v.strip()
                if net_s and cls_name:
                    out.setdefault(net_s, []).append(cls_name)
            elif isinstance(v, dict):
                cls_name = str(v.get("name") or v.get("class") or v.get("netclass") or k).strip()
                members = v.get("nets") or v.get("members")
                if isinstance(members, list):
                    for net in members:
                        net_s = str(net).strip()
                        if net_s and cls_name:
                            out.setdefault(net_s, []).append(cls_name)
                else:
                    net_s = str(k).strip()
                    if net_s and cls_name:
                        out.setdefault(net_s, []).append(cls_name)
    return out


def _infer_rail_currents(raw: dict[str, Any], nets: set[str]) -> dict[str, float]:
    nc_labels = _extract_netclass_labels(raw)
    all_nets = set(nets) | set(nc_labels.keys())
    inferred: dict[str, float] = {}
    for net in sorted(all_nets):
        upper_net = net.upper()
        if any(tok in upper_net for tok in _SENSE_NET_TOKENS):
            continue
        val: float | None = None
        for cls_label in nc_labels.get(net, ()):
            val = _infer_current_from_label(cls_label)
            if val is not None:
                break
        if val is None:
            val = _infer_current_from_label(net)
        if val is not None and val > 0:
            inferred[net] = val
    return inferred


def _build_metadata_coverage(
    field_sources: dict[str, str],
    summary_counts: dict[str, int],
) -> dict[str, Any]:
    present = sorted(k for k, src in field_sources.items() if src != "absent")
    absent = sorted(k for k, src in field_sources.items() if src == "absent")
    by_field = {
        k: {"present": src != "absent", "source": src}
        for k, src in sorted(field_sources.items())
    }
    return {
        "present": present,
        "absent": absent,
        "by_field": by_field,
        "summary": summary_counts,
    }


def normalize_pcb_payload(
    raw: dict[str, Any],
    units: str = "mm",
    rules_manifest: dict[str, Any] | None = None,
) -> dict[str, Any]:
    raw = _unwrap_envelope(raw)
    manifest = _unwrap_envelope(rules_manifest) if isinstance(rules_manifest, dict) else {}
    tracks: list[dict[str, Any]] = []
    silk_lines: list[dict[str, Any]] = []
    assembly_lines: list[dict[str, Any]] = []
    courtyard_lines: list[dict[str, Any]] = []
    outline_pts: list[list[float]] = []
    outline_segs: list[tuple[tuple[float, float], tuple[float, float]]] = []
    comp_assembly_bounds: dict[str, list[float]] = {}
    comp_courtyard_bounds: dict[str, list[float]] = {}
    comp_silk_bounds: dict[str, list[float]] = {}

    def _record_non_copper_line(ln: dict[str, Any], layer_name: str, sx: float, sy: float, ex: float, ey: float, w: float, comp: str) -> None:
        kind = str(ln.get("kind") or ln.get("type") or ln.get("role") or "").strip().lower()
        is_courtyard = "courtyard" in kind or "courtyard" in layer_name.lower() or bool(ln.get("isCourtyard"))
        entry: dict[str, Any] = {
            "id": str(ln.get("id") or ""),
            "layer": layer_name,
            "sx": sx,
            "sy": sy,
            "ex": ex,
            "ey": ey,
            "width": w,
            "comp": comp,
        }
        if is_courtyard:
            courtyard_lines.append(entry)
            if comp:
                _update_bounds(comp_courtyard_bounds, comp, min(sx, ex), min(sy, ey), max(sx, ex), max(sy, ey))
        else:
            assembly_lines.append(entry)
            if comp:
                _update_bounds(comp_assembly_bounds, comp, min(sx, ex), min(sy, ey), max(sx, ex), max(sy, ey))

    non_copper_layers = ("TopAssembly", "BottomAssembly", "Document", "Mechanical")

    for ln in raw.get("lines") or raw.get("tracks") or []:
        layer_name = canonical_layer(ln.get("layer"))
        comp = str(ln.get("comp") or ln.get("component") or ln.get("parent") or "").strip()
        poly_raw = ln.get("polygon") or ln.get("points")
        if isinstance(poly_raw, list) and len(poly_raw) >= 2:
            w = _scale_val(_to_float(ln.get("w", ln.get("lineWidth", ln.get("width")))), units)
            pts = [
                [_scale_val(_to_float(pt[0]), units), _scale_val(_to_float(pt[1]), units)]
                for pt in poly_raw
                if isinstance(pt, (list, tuple)) and len(pt) >= 2
            ]
            for i in range(len(pts)):
                sx, sy = pts[i]
                ex, ey = pts[(i + 1) % len(pts)]
                if i == len(pts) - 1 and (sx, sy) == (ex, ey):
                    continue
                if layer_name == "BoardOutLine":
                    outline_pts.append([sx, sy])
                    outline_pts.append([ex, ey])
                    outline_segs.append(((sx, sy), (ex, ey)))
                elif layer_name in ("TopSilkLayer", "BottomSilkLayer"):
                    silk_lines.append({"id": str(ln.get("id") or ""), "layer": layer_name, "sx": sx, "sy": sy, "ex": ex, "ey": ey, "width": w, "comp": comp})
                    if comp:
                        _update_bounds(comp_silk_bounds, comp, min(sx, ex), min(sy, ey), max(sx, ex), max(sy, ey))
                elif layer_name in non_copper_layers or "courtyard" in layer_name.lower():
                    _record_non_copper_line(ln, layer_name, sx, sy, ex, ey, w, comp)
            continue

        sx = _scale_val(_to_float(ln.get("sx", ln.get("startX", ln.get("x1")))), units)
        sy = _scale_val(_to_float(ln.get("sy", ln.get("startY", ln.get("y1")))), units)
        ex = _scale_val(_to_float(ln.get("ex", ln.get("endX", ln.get("x2")))), units)
        ey = _scale_val(_to_float(ln.get("ey", ln.get("endY", ln.get("y2")))), units)
        w = _scale_val(_to_float(ln.get("w", ln.get("lineWidth", ln.get("width")))), units)

        if layer_name in ("TopSilkLayer", "BottomSilkLayer"):
            silk_lines.append({"id": str(ln.get("id") or ""), "layer": layer_name, "sx": sx, "sy": sy, "ex": ex, "ey": ey, "width": w, "comp": comp})
            if comp:
                _update_bounds(comp_silk_bounds, comp, min(sx, ex), min(sy, ey), max(sx, ex), max(sy, ey))
        elif layer_name == "BoardOutLine":
            outline_pts.append([sx, sy])
            outline_pts.append([ex, ey])
            outline_segs.append(((sx, sy), (ex, ey)))
        elif layer_name in non_copper_layers or "courtyard" in layer_name.lower():
            _record_non_copper_line(ln, layer_name, sx, sy, ex, ey, w, comp)
        else:
            net = str(ln.get("net") or "").strip()
            if net:
                tracks.append({"id": str(ln.get("id") or ""), "net": net, "layer": layer_name, "sx": sx, "sy": sy, "ex": ex, "ey": ey, "w": w})

    for pg in raw.get("polygons") or []:
        if not isinstance(pg, dict):
            continue
        layer_name = canonical_layer(pg.get("layer"))
        comp = str(pg.get("comp") or pg.get("component") or pg.get("parent") or "").strip()
        w = _scale_val(_to_float(pg.get("w", pg.get("lineWidth", pg.get("width")))), units)
        pts = [
            [_scale_val(_to_float(pt[0]), units), _scale_val(_to_float(pt[1]), units)]
            for pt in (pg.get("polygon") or pg.get("points") or [])
            if isinstance(pt, (list, tuple)) and len(pt) >= 2
        ]
        if len(pts) < 2:
            continue
        for i in range(len(pts)):
            sx, sy = pts[i]
            ex, ey = pts[(i + 1) % len(pts)]
            if i == len(pts) - 1 and len(pts) < 3:
                continue
            if layer_name == "BoardOutLine":
                outline_pts.append([sx, sy])
                outline_pts.append([ex, ey])
                outline_segs.append(((sx, sy), (ex, ey)))
            elif layer_name in ("TopSilkLayer", "BottomSilkLayer"):
                silk_lines.append({"id": str(pg.get("id") or ""), "layer": layer_name, "sx": sx, "sy": sy, "ex": ex, "ey": ey, "width": w, "comp": comp})
                if comp:
                    _update_bounds(comp_silk_bounds, comp, min(sx, ex), min(sy, ey), max(sx, ex), max(sy, ey))
            elif layer_name in non_copper_layers or "courtyard" in layer_name.lower():
                _record_non_copper_line(pg, layer_name, sx, sy, ex, ey, w, comp)

    for ln in raw.get("assembly_lines") or []:
        if not isinstance(ln, dict):
            continue
        layer_name = canonical_layer(ln.get("layer") or "TopAssembly")
        comp = str(ln.get("comp") or ln.get("component") or ln.get("parent") or "").strip()
        sx = _scale_val(_to_float(ln.get("sx", ln.get("startX", ln.get("x1")))), units)
        sy = _scale_val(_to_float(ln.get("sy", ln.get("startY", ln.get("y1")))), units)
        ex = _scale_val(_to_float(ln.get("ex", ln.get("endX", ln.get("x2")))), units)
        ey = _scale_val(_to_float(ln.get("ey", ln.get("endY", ln.get("y2")))), units)
        w = _scale_val(_to_float(ln.get("w", ln.get("lineWidth", ln.get("width")))), units)
        assembly_lines.append({"id": str(ln.get("id") or ""), "layer": layer_name, "sx": sx, "sy": sy, "ex": ex, "ey": ey, "width": w, "comp": comp})
        if comp:
            _update_bounds(comp_assembly_bounds, comp, min(sx, ex), min(sy, ey), max(sx, ex), max(sy, ey))

    for ln in raw.get("courtyard_lines") or []:
        if not isinstance(ln, dict):
            continue
        layer_name = canonical_layer(ln.get("layer") or "Mechanical")
        comp = str(ln.get("comp") or ln.get("component") or ln.get("parent") or "").strip()
        sx = _scale_val(_to_float(ln.get("sx", ln.get("startX", ln.get("x1")))), units)
        sy = _scale_val(_to_float(ln.get("sy", ln.get("startY", ln.get("y1")))), units)
        ex = _scale_val(_to_float(ln.get("ex", ln.get("endX", ln.get("x2")))), units)
        ey = _scale_val(_to_float(ln.get("ey", ln.get("endY", ln.get("y2")))), units)
        w = _scale_val(_to_float(ln.get("w", ln.get("lineWidth", ln.get("width")))), units)
        courtyard_lines.append({"id": str(ln.get("id") or ""), "layer": layer_name, "sx": sx, "sy": sy, "ex": ex, "ey": ey, "width": w, "comp": comp})
        if comp:
            _update_bounds(comp_courtyard_bounds, comp, min(sx, ex), min(sy, ey), max(sx, ex), max(sy, ey))

    vias: list[dict[str, Any]] = []
    for v in raw.get("vias") or []:
        net = str(v.get("net") or "").strip()
        if not net:
            continue
        via_out: dict[str, Any] = {
            "id": str(v.get("id") or ""),
            "net": net,
            "x": _scale_val(_to_float(v.get("x")), units),
            "y": _scale_val(_to_float(v.get("y")), units),
            "d": _scale_val(_to_float(v.get("d", v.get("diameter"))), units),
            "hole": _scale_val(_to_float(v.get("hole", v.get("holeDiameter"))), units),
            "layer_span": str(v.get("viaType") or "through"),
        }
        tented = _extract_tented(v)
        if tented is not None:
            via_out["tented"] = tented
        start_l = v.get("startLayer", v.get("start_layer", v.get("fromLayer")))
        if start_l is not None and str(start_l).strip() != "":
            via_out["startLayer"] = canonical_layer(start_l)
        end_l = v.get("endLayer", v.get("end_layer", v.get("toLayer")))
        if end_l is not None and str(end_l).strip() != "":
            via_out["endLayer"] = canonical_layer(end_l)
        antipad_mm = _extract_mm_field(
            v,
            ("antipad_mm", "antiPadMm", "antipadMm"),
            ("antipad", "antiPad", "antiPadDiameter"),
            allow_zero=False,
        )
        if antipad_mm is not None:
            via_out["antipad_mm"] = antipad_mm
        for nfp_key in ("has_nfp", "hasNfp", "nonFunctionalPads", "non_functional_pads"):
            if nfp_key in v and v[nfp_key] is not None:
                parsed_nfp = _parse_bool_flag(v[nfp_key])
                if parsed_nfp is not None:
                    via_out["has_nfp"] = parsed_nfp
                    break
        via_fill = _normalize_via_fill(v)
        if via_fill is not None:
            via_out["via_fill"] = via_fill
        for plug_key in ("plugged", "isPlugged", "is_plugged"):
            if plug_key in v and v[plug_key] is not None:
                parsed_plug = _parse_bool_flag(v[plug_key])
                if parsed_plug is not None:
                    via_out["plugged"] = parsed_plug
                    break
        backdrill_mm = _extract_mm_field(
            v,
            ("backdrill_depth_mm", "backdrillDepthMm"),
            ("backdrillDepth", "backdrill_depth"),
            allow_zero=False,
        )
        if backdrill_mm is not None:
            via_out["backdrill_depth_mm"] = backdrill_mm
        vias.append(via_out)

    pads: list[dict[str, Any]] = []
    mounting_holes: list[dict[str, Any]] = []
    comp_pad_bounds: dict[str, list[float]] = {}

    for raw_p in raw.get("pads") or []:
        pad = _parse_easyeda_pad(raw_p, units)
        pads.append(pad)
        hole_mm = pad["hole"] * (MIL_TO_MM if units == "mil" else 1.0)
        if hole_mm >= 1.50 and (not pad["net"] or pad["net"].upper() in ("GND", "SHIELD", "CHASSIS")):
            mounting_holes.append({"id": pad["id"], "x": pad["x"], "y": pad["y"], "drill": pad["hole"], "net": pad["net"]})
        if pad["comp"]:
            hx, hy = _rotated_pad_half_extents(pad["w"], pad["h"], pad["rotation"], pad.get("shape", ""))
            _update_bounds(comp_pad_bounds, pad["comp"], pad["x"] - hx, pad["y"] - hy, pad["x"] + hx, pad["y"] + hy)

    pours: list[dict[str, Any]] = []
    for pr in raw.get("pours") or []:
        pts = _scale_polygon(pr.get("polygon") or [], units)
        bbox = [min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts)] if pts else None
        pour_out: dict[str, Any] = {
            "id": str(pr.get("id") or ""),
            "net": str(pr.get("net") or "").strip(),
            "layer": canonical_layer(pr.get("layer")),
            "polygon": pts,
            "bbox": bbox,
        }
        voids = _extract_pour_voids(pr, units)
        if voids:
            pour_out["voids"] = voids
        connect_mode = _normalize_connect_mode(pr)
        if connect_mode is not None:
            pour_out["connect_mode"] = connect_mode
        for fill_key in ("is_fill", "isFill", "fill"):
            if fill_key in pr and pr[fill_key] is not None:
                parsed_fill = _parse_bool_flag(pr[fill_key])
                if parsed_fill is not None:
                    pour_out["is_fill"] = parsed_fill
                    break
        pours.append(pour_out)

    components: list[dict[str, Any]] = []
    for c in raw.get("components") or []:
        ref = str(c.get("ref") or "").strip()
        comp_id = str(c.get("id") or c.get("primitiveId") or "").strip()
        rot = round(_to_float(c.get("rotation"), 0.0) % 360.0, 2)
        cx = _scale_val(_to_float(c.get("x")), units)
        cy = _scale_val(_to_float(c.get("y")), units)
        item: dict[str, Any] = {
            "ref": ref,
            "value": str(c.get("value") or "").strip(),
            "layer": canonical_layer(c.get("layer")),
            "x": cx,
            "y": cy,
            "rotation": rot,
        }
        if comp_id:
            item["id"] = comp_id
        pkg = str(c.get("package") or c.get("footprint") or c.get("footprintName") or "").strip()
        if pkg:
            item["package"] = pkg
        ctype = str(c.get("type") or c.get("kind") or c.get("category") or "").strip()
        if ctype:
            item["type"] = ctype
        mpn = str(c.get("mpn") or c.get("part_number") or c.get("partNumber") or c.get("manufacturerPart") or "").strip()
        if mpn:
            item["mpn"] = mpn
        for mkey in ("mirror", "mirrored", "flipped", "isMirror", "isFlipped"):
            if mkey in c and c[mkey] is not None:
                parsed_mirror = _parse_bool_flag(c[mkey])
                if parsed_mirror is not None:
                    item["mirror"] = parsed_mirror
                    break
        height_mm = _extract_height_mm(c, units)
        if height_mm is not None:
            item["height_mm"] = height_mm
        item.update(_extract_comp_electrical_meta(c))

        pad_bbox_raw = comp_pad_bounds.get(ref) or (comp_pad_bounds.get(comp_id) if comp_id else None)
        pad_bbox = [round(v, 4) for v in pad_bbox_raw] if pad_bbox_raw else None
        if pad_bbox is not None:
            item["pad_bbox"] = pad_bbox

        courtyard_bbox = _scale_bbox4(c.get("courtyard"), units)
        if courtyard_bbox is None:
            ct_raw = comp_courtyard_bounds.get(ref) or (comp_courtyard_bounds.get(comp_id) if comp_id else None)
            if ct_raw is not None:
                courtyard_bbox = [round(v, 4) for v in ct_raw]
        if courtyard_bbox is not None:
            item["courtyard"] = courtyard_bbox

        body_bbox = _scale_bbox4(c.get("body_bbox"), units)
        body_source: str | None = "assembly" if body_bbox is not None else None
        if body_bbox is None:
            asm_raw = comp_assembly_bounds.get(ref) or (comp_assembly_bounds.get(comp_id) if comp_id else None)
            if asm_raw is not None:
                body_bbox = [round(v, 4) for v in asm_raw]
                body_source = "assembly"
        if body_bbox is None and c.get("width") is not None and c.get("height") is not None:
            cw = _scale_val(_to_float(c.get("width")), units)
            ch = _scale_val(_to_float(c.get("height")), units)
            if cw > 0 and ch > 0:
                hx, hy = _rotated_pad_half_extents(cw, ch, rot)
                body_bbox = [round(cx - hx, 4), round(cy - hy, 4), round(cx + hx, 4), round(cy + hy, 4)]
                body_source = "assembly"
        if body_bbox is None:
            m3d_bbox = _parse_model3d_transform_bbox(c, cx, cy, rot, item["layer"], units)
            if m3d_bbox is not None:
                body_bbox = _bbox_union(m3d_bbox, pad_bbox)
                body_source = "model3d_bounds"
        if body_bbox is None:
            silk_raw = comp_silk_bounds.get(ref) or (comp_silk_bounds.get(comp_id) if comp_id else None)
            if silk_raw is not None:
                body_bbox = _bbox_union([round(v, 4) for v in silk_raw], pad_bbox)
                body_source = "silk_outline"
        if body_bbox is None and pkg:
            pkg_bbox = _infer_package_body_bbox(pkg, cx, cy, rot, units)
            if pkg_bbox is not None:
                body_bbox = _bbox_union(pkg_bbox, pad_bbox)
                body_source = "package_inferred"
        if body_bbox is not None:
            item["body_bbox"] = body_bbox

        if courtyard_bbox is not None:
            item["bbox"] = courtyard_bbox
            item["bbox_source"] = "courtyard"
        elif body_bbox is not None:
            item["bbox"] = body_bbox
            item["bbox_source"] = body_source or "assembly"
        elif pad_bbox is not None:
            item["bbox"] = pad_bbox
            item["bbox_source"] = "pad_bounds"

        components.append(item)

    silk_texts: list[dict[str, Any]] = []
    # Component designator silkscreen from EasyEDA Pro pcb_PrimitiveAttribute (key == "Designator")
    for a in raw.get("attributes") or []:
        if str(a.get("key") or "") != "Designator":
            continue
        if a.get("showValue") is False or a.get("visible") is False:
            continue
        layer_name = canonical_layer(a.get("layer"))
        if layer_name not in ("TopSilkLayer", "BottomSilkLayer"):
            continue
        val = str(a.get("val") or a.get("value") or "").strip()
        if not val:
            continue
        silk_texts.append({
            "id": str(a.get("id") or ""),
            "text": val,
            "layer": layer_name,
            "x": _scale_val(_to_float(a.get("x")), units),
            "y": _scale_val(_to_float(a.get("y")), units),
            "height": _scale_val(_to_float(a.get("fontSize", a.get("height")), 40.0), units),
            "stroke_width": _scale_val(_to_float(a.get("lineWidth", a.get("stroke_width")), 6.0), units),
            "rotation": round(_to_float(a.get("rot", a.get("rotation")), 0.0) % 360.0, 2),
            "comp": val,
            "kind": "designator",
        })

    for s in raw.get("strings") or raw.get("silk_texts") or []:
        layer_name = canonical_layer(s.get("layer"))
        if layer_name not in ("TopSilkLayer", "BottomSilkLayer"):
            continue
        silk_texts.append({
            "id": str(s.get("id") or ""),
            "text": str(s.get("text") or ""),
            "layer": layer_name,
            "x": _scale_val(_to_float(s.get("x")), units),
            "y": _scale_val(_to_float(s.get("y")), units),
            "height": _scale_val(_to_float(s.get("height"), 40.0), units),
            "stroke_width": _scale_val(_to_float(s.get("stroke_width"), 6.0), units),
            "rotation": round(_to_float(s.get("rotation"), 0.0) % 360.0, 2),
            "comp": str(s.get("comp") or "").strip(),
        })

    diff_pairs: list[dict[str, Any]] = []
    for dp in raw.get("diffPairs") or []:
        pos = str(dp.get("pos") or dp.get("positiveNet") or "").strip()
        neg = str(dp.get("neg") or dp.get("negativeNet") or "").strip()
        if not (pos and neg):
            continue
        entry: dict[str, Any] = {"name": str(dp.get("name") or ""), "pos": pos, "neg": neg}
        raw_w = dp.get("width")
        if raw_w is None:
            raw_w = dp.get("traceWidth")
        if raw_w is not None:
            entry["width"] = _scale_val(_to_float(raw_w, 0.0), units)
        raw_s = dp.get("spacing")
        if raw_s is None:
            raw_s = dp.get("gap")
        if raw_s is not None:
            entry["spacing"] = _scale_val(_to_float(raw_s, 0.0), units)
        entry.update(_extract_diff_pair_extras(dp))
        diff_pairs.append(entry)

    diff_pairs_manifest_merged = False
    if manifest:
        diff_pairs, diff_pairs_manifest_merged = _merge_diff_pairs_manifest(diff_pairs, manifest)

    stitch_tol = 0.05 if units == "mm" else 2.0
    outline_loops = _stitch_outline_loops(outline_segs, tol=stitch_tol) if outline_segs else []
    cutouts: list[dict[str, Any]] = []
    if outline_loops:
        outer_poly = outline_loops[0]
        board_outline: dict[str, Any] | None = {
            "polygon": outer_poly,
            "bbox": _bbox_from_points(outer_poly),
        }
        for inner_poly in outline_loops[1:]:
            cutouts.append({
                "polygon": inner_poly,
                "bbox": _bbox_from_points(inner_poly),
            })
    elif outline_pts:
        board_outline = {"bbox": _bbox_from_points(outline_pts)}
    else:
        board_outline = None

    for key in ("cutouts", "slots"):
        for co in raw.get(key) or []:
            if not isinstance(co, dict):
                continue
            pts = [
                [_scale_val(_to_float(pt[0]), units), _scale_val(_to_float(pt[1]), units)]
                for pt in (co.get("polygon") or co.get("points") or [])
                if isinstance(pt, (list, tuple)) and len(pt) >= 2
            ]
            if len(pts) >= 3:
                cutout_out: dict[str, Any] = {"polygon": pts, "bbox": _bbox_from_points(pts)}
                for pl_key in ("plated", "isPlated", "is_plated", "pth"):
                    if pl_key in co and co[pl_key] is not None:
                        parsed_pl = _parse_bool_flag(co[pl_key])
                        if parsed_pl is not None:
                            cutout_out["plated"] = parsed_pl
                            break
                cutouts.append(cutout_out)

    result: dict[str, Any] = {
        "units": units,
        "source": {"eda": "easyeda-pro"},
        "tracks": tracks,
        "vias": vias,
        "pads": pads,
        "diffPairs": diff_pairs,
        "pours": pours,
        "components": components,
        "silk_texts": silk_texts,
        "silk_lines": silk_lines,
        "assembly_lines": assembly_lines,
        "courtyard_lines": courtyard_lines,
        "mounting_holes": mounting_holes,
        "board_outline": board_outline,
        "cutouts": cutouts,
    }
    field_sources: dict[str, str] = {}

    raw_stackup = raw.get("stackup")
    manifest_stackup = manifest.get("stackup")
    stackup: list[dict[str, Any]] = []
    if not _is_empty_meta(raw_stackup):
        stackup = _normalize_stackup(raw_stackup)
        if stackup:
            field_sources["stackup"] = "raw"
    elif not _is_empty_meta(manifest_stackup):
        stackup = _normalize_stackup(manifest_stackup)
        if stackup:
            field_sources["stackup"] = "manifest"
    if stackup:
        result["stackup"] = stackup
    else:
        field_sources["stackup"] = "absent"

    for fab_key, fab_aliases in _FAB_PARAM_KEYS:
        val, src = _merge_passthrough_field(raw, manifest, fab_key, fab_aliases)
        field_sources[fab_key] = src
        if src != "absent":
            if fab_key in ("board_thickness_mm", "copper_weight_oz"):
                result[fab_key] = round(_to_float(val), 4)
            else:
                result[fab_key] = str(val).strip()

    layer_count = _resolve_layer_count(raw, tracks, pads, pours)
    layer_count_src = "absent"
    if layer_count is not None:
        layer_count_src = "raw"
    elif manifest:
        for lc_key in ("layer_count", "num_layers", "copper_layers"):
            lc_val = manifest.get(lc_key)
            if isinstance(lc_val, (int, float)) and not isinstance(lc_val, bool) and int(lc_val) > 0:
                layer_count = int(lc_val)
                layer_count_src = "manifest"
                break
    if layer_count is None and stackup:
        cu_layers = [
            ly for ly in stackup
            if str(ly.get("type") or "").lower() in ("copper", "signal", "plane", "power", "ground", "gnd", "pwr")
            or str(ly.get("name") or "").lower() in ("top", "bottom", "f.cu", "b.cu")
            or (str(ly.get("name") or "").lower().startswith("in") and str(ly.get("name") or "").lower().endswith(".cu"))
        ]
        if cu_layers:
            layer_count = len(cu_layers)
            layer_count_src = field_sources.get("stackup", "raw")
    if layer_count is not None:
        result["layer_count"] = layer_count
    field_sources["layer_count"] = layer_count_src

    for mkey in _MANIFEST_PASSTHROUGH_KEYS:
        val, src = _merge_passthrough_field(raw, manifest, mkey)
        field_sources[mkey] = src
        if src != "absent":
            result[mkey] = val

    # Infer default rail_currents_a from net_classes/netClasses/netclass_map and net names.
    seen_nets: set[str] = {
        str(item.get("net") or "").strip()
        for item in (*tracks, *vias, *pads, *pours)
        if str(item.get("net") or "").strip()
    }
    inferred_currents = _infer_rail_currents(raw, seen_nets)
    if inferred_currents:
        existing_rc = result.get("rail_currents_a")
        if isinstance(existing_rc, dict) and existing_rc:
            merged_rc = dict(inferred_currents)
            merged_rc.update(existing_rc)
            result["rail_currents_a"] = merged_rc
        else:
            result["rail_currents_a"] = inferred_currents
            field_sources["rail_currents_a"] = "inferred"

    resolved_rc = result.get("rail_currents_a") if isinstance(result.get("rail_currents_a"), dict) else {}
    missing_hp_nets = sorted(
        n for n in seen_nets if _HIGH_POWER_NET_RE.search(n) and n not in resolved_rc
    )

    if diff_pairs:
        has_raw_dp = bool(raw.get("diffPairs"))
        field_sources["diffPairs"] = "merged" if (has_raw_dp and diff_pairs_manifest_merged) else ("manifest" if diff_pairs_manifest_merged else "raw")
    else:
        field_sources["diffPairs"] = "absent"

    elec_keys = ("voltage_rating", "shielded", "power_diss_w", "pitch_mm", "thermal")
    summary_counts = {
        "pours_with_voids": sum(1 for pr in pours if pr.get("voids")),
        "pours_with_connect_mode": sum(1 for pr in pours if "connect_mode" in pr),
        "pours_with_is_fill": sum(1 for pr in pours if "is_fill" in pr),
        "vias_with_antipad": sum(1 for v in vias if "antipad_mm" in v),
        "vias_with_has_nfp": sum(1 for v in vias if "has_nfp" in v),
        "vias_with_via_fill": sum(1 for v in vias if "via_fill" in v),
        "vias_with_plugged": sum(1 for v in vias if "plugged" in v),
        "vias_with_backdrill": sum(1 for v in vias if "backdrill_depth_mm" in v),
        "pads_with_solder_mask_expansion": sum(1 for p in pads if "solderMaskExpansion" in p),
        "pads_with_paste_apertures": sum(1 for p in pads if p.get("paste_apertures")),
        "pads_with_mask_defined": sum(1 for p in pads if "solder_mask_defined" in p),
        "cutouts_with_plated": sum(1 for co in cutouts if "plated" in co),
        "components_with_electrical_meta": sum(1 for c in components if any(k in c for k in elec_keys)),
        "diff_pairs_with_extras": sum(
            1 for dp in diff_pairs
            if any(k in dp for k in ("interface", "data_rate_gbps", "bus_group", "target_z_ohm"))
        ),
    }
    cov = _build_metadata_coverage(field_sources, summary_counts)
    cov["rail_currents_missing"] = bool(missing_hp_nets)
    if missing_hp_nets:
        cov["rail_currents_missing_nets"] = missing_hp_nets
    result["metadata_coverage"] = cov
    return result


def normalize_sch_payload(
    raw_sch: dict[str, Any],
    normalized_pcb: dict[str, Any] | None = None,
    rules_manifest: dict[str, Any] | None = None,
) -> dict[str, Any]:
    raw_sch = _unwrap_envelope(raw_sch)
    manifest = _unwrap_envelope(rules_manifest) if isinstance(rules_manifest, dict) else {}

    # Parse EasyEDA Pro v2.0.0 netlist (string or dict with components.*.pinInfoMap)
    raw_nl = raw_sch.get("netlist")
    if isinstance(raw_nl, str):
        try:
            raw_nl = json.loads(raw_nl)
        except Exception:
            raw_nl = None
    des_pin_to_net: dict[tuple[str, str], str] = {}
    netlist: dict[str, list[str]] = {}
    netlist_seen: dict[str, set[str]] = {}

    def _add_nl(net_name: str, token: str) -> None:
        if not net_name or not token:
            return
        seen = netlist_seen.setdefault(net_name, set())
        if token not in seen:
            seen.add(token)
            netlist.setdefault(net_name, []).append(token)

    if isinstance(raw_nl, dict):
        nl_comps = raw_nl.get("components")
        if isinstance(nl_comps, dict):
            for cinfo in nl_comps.values():
                if not isinstance(cinfo, dict):
                    continue
                props = cinfo.get("props") if isinstance(cinfo.get("props"), dict) else {}
                des = str(
                    props.get("Designator") or props.get("designator")
                    or cinfo.get("designator") or cinfo.get("ref") or ""
                ).strip()
                pmap = cinfo.get("pinInfoMap")
                if des and isinstance(pmap, dict):
                    for pnum, pinfo in pmap.items():
                        if not isinstance(pinfo, dict):
                            continue
                        pnet = str(pinfo.get("net") or "").strip()
                        pnum_s = str(pinfo.get("number") or pnum or "").strip()
                        if pnet:
                            des_pin_to_net[(des, pnum_s)] = pnet
                            _add_nl(pnet, f"{des}.{pnum_s}" if pnum_s else des)
        else:
            # Flat {net_name: [...]} netlist dict
            for net_name, members in raw_nl.items():
                if not isinstance(members, list):
                    continue
                for m in members:
                    if isinstance(m, str):
                        _add_nl(str(net_name).strip(), m.strip())
                    elif isinstance(m, dict):
                        des = str(m.get("ref") or m.get("comp") or m.get("designator") or "").strip()
                        pnum_s = str(m.get("pin") or m.get("num") or "").strip()
                        if des:
                            if pnum_s:
                                des_pin_to_net[(des, pnum_s)] = str(net_name).strip()
                            _add_nl(str(net_name).strip(), f"{des}.{pnum_s}" if pnum_s else des)

    sch_components: list[dict[str, Any]] = []
    for raw_c in raw_sch.get("sch_components") or raw_sch.get("components") or []:
        if not isinstance(raw_c, dict):
            continue
        c_out = dict(raw_c)
        c_out.update(_extract_comp_electrical_meta(raw_c))
        sch_components.append(c_out)

    sch_pins: list[dict[str, Any]] = []
    for raw_pin in raw_sch.get("sch_pins") or raw_sch.get("pins") or []:
        if not isinstance(raw_pin, dict):
            continue
        pin_out = dict(raw_pin)
        comp = str(pin_out.get("comp") or pin_out.get("designator") or pin_out.get("ref") or "").strip()
        num = str(pin_out.get("num") or pin_out.get("pinNumber") or pin_out.get("pin") or pin_out.get("number") or "").strip()
        if comp and not pin_out.get("comp"):
            pin_out["comp"] = comp
        if num and not pin_out.get("num"):
            pin_out["num"] = num
        if not str(pin_out.get("net") or "").strip() and (comp, num) in des_pin_to_net:
            pin_out["net"] = des_pin_to_net[(comp, num)]
        pin_type = _normalize_pin_type(raw_pin)
        if pin_type is not None:
            pin_out["pin_type"] = pin_type
        for nc_key in ("no_connect", "noConnect", "isNoConnect", "nc"):
            if nc_key in raw_pin and raw_pin[nc_key] is not None:
                parsed_nc = _parse_bool_flag(raw_pin[nc_key])
                if parsed_nc is not None:
                    pin_out["no_connect"] = parsed_nc
                    break
        sch_pins.append(pin_out)

        net = str(pin_out.get("net") or "").strip()
        if net and comp:
            _add_nl(net, f"{comp}.{num}" if num else comp)

    result: dict[str, Any] = {
        "source": {"eda": "easyeda-pro"},
        "sch_components": sch_components,
        "sch_pins": sch_pins,
        "sch_wires": raw_sch.get("sch_wires") or [],
        "netlist": netlist,
    }
    if normalized_pcb:
        pcb_comps: list[dict[str, Any]] = []
        for c in normalized_pcb.get("components") or []:
            if not c.get("ref"):
                continue
            entry: dict[str, Any] = {
                "ref": c["ref"],
                "x": c["x"],
                "y": c["y"],
                "layer": c["layer"],
            }
            for key in (
                "rotation", "bbox", "courtyard", "package",
                "voltage_rating", "shielded", "power_diss_w", "pitch_mm", "thermal",
            ):
                if key in c and c[key] is not None and c[key] != "":
                    entry[key] = c[key]
            pcb_comps.append(entry)
        result["pcb_components"] = pcb_comps
        result["pcb_pads"] = [
            {"comp": p["comp"], "num": p["num"], "net": p["net"], "x": p["x"], "y": p["y"], "layer": p["layer"]}
            for p in normalized_pcb.get("pads") or []
            if p.get("comp")
        ]

    field_sources: dict[str, str] = {}
    for mkey in _MANIFEST_PASSTHROUGH_KEYS:
        val, src = _merge_passthrough_field(raw_sch, manifest, mkey)
        field_sources[mkey] = src
        if src != "absent":
            result[mkey] = val

    elec_keys = ("voltage_rating", "shielded", "power_diss_w", "pitch_mm", "thermal")
    summary_counts = {
        "sch_pins_with_pin_type": sum(1 for p in sch_pins if "pin_type" in p),
        "sch_pins_with_no_connect": sum(1 for p in sch_pins if "no_connect" in p),
        "sch_components_with_electrical_meta": sum(1 for c in sch_components if any(k in c for k in elec_keys)),
    }
    result["metadata_coverage"] = _build_metadata_coverage(field_sources, summary_counts)
    return result


def discover_bridge_url(ports: tuple[int, ...] = DEFAULT_BRIDGE_PORTS, timeout: float = 2.0) -> str:
    """Scan local EasyEDA Pro Bridge HTTP ports (49620-49629) and return the first live base URL."""
    for port in ports:
        base = f"http://127.0.0.1:{port}"
        for path in ("/eda-windows", "/health", "/windows"):
            try:
                with urllib.request.urlopen(f"{base}{path}", timeout=timeout) as resp:
                    if resp.status == 200:
                        return base
            except Exception:
                continue
    raise RuntimeError(
        f"No live EasyEDA Pro Bridge found on 127.0.0.1:{ports[0]}-{ports[-1]}. "
        "Ensure EasyEDA Pro and its WebSocket Bridge extension are running."
    )


class EasyEDABridgeClient:
    """Shared EasyEDA Pro local Bridge client for live PCB/DRC/Schematic export and automation."""

    def __init__(
        self,
        base_url: str | None = None,
        window_id: str | None = None,
        project_uuid: str | None = None,
        pcb_uuid: str | None = None,
        timeout: float = 60.0,
    ) -> None:
        raw_url = (base_url or "").strip().rstrip("/")
        if raw_url.endswith("/execute"):
            raw_url = raw_url[:-len("/execute")]
        self.base_url = raw_url or discover_bridge_url()
        self.window_id = window_id
        self.project_uuid = project_uuid
        self.pcb_uuid = pcb_uuid
        self.timeout = timeout

    def list_windows(self) -> list[dict[str, Any]]:
        last_err: Exception | None = None
        data: Any = None
        for path in ("/eda-windows", "/windows"):
            try:
                with urllib.request.urlopen(f"{self.base_url}{path}", timeout=min(10.0, self.timeout)) as resp:
                    data = json.loads(resp.read().decode("utf-8"))
                    break
            except Exception as exc:
                last_err = exc
                continue
        if data is None and last_err is not None:
            raise last_err
        if isinstance(data, list):
            return data
        if isinstance(data, dict):
            for k in ("windows", "clients", "data"):
                if isinstance(data.get(k), list):
                    return data[k]
        return []

    def resolve_window_id(self) -> str:
        if self.window_id:
            return self.window_id
        wins = self.list_windows()
        if not wins:
            raise RuntimeError(f"EasyEDA Pro Bridge at {self.base_url} has no connected windows.")
        if self.project_uuid:
            for w in wins:
                wid = w.get("windowId") or w.get("id")
                if not wid:
                    continue
                try:
                    info = self.run_js("return await eda.dmt_Project.getCurrentProjectInfo();", window_id=wid, timeout=10.0)
                    if isinstance(info, dict) and info.get("uuid") == self.project_uuid:
                        self.window_id = wid
                        return wid
                except Exception:
                    continue
        first_id = wins[0].get("windowId") or wins[0].get("id")
        if not first_id:
            raise RuntimeError(f"Unable to extract windowId from Bridge windows payload: {wins[0]!r}")
        self.window_id = str(first_id)
        return self.window_id

    def run_js(self, code: str, *, timeout: float | None = None, window_id: str | None = None) -> Any:
        wid = window_id or self.resolve_window_id()
        payload = json.dumps({"windowId": wid, "code": code}).encode("utf-8")
        req = urllib.request.Request(
            f"{self.base_url}/execute",
            data=payload,
            headers={"Content-Type": "application/json"},
        )
        with urllib.request.urlopen(req, timeout=timeout or self.timeout) as resp:
            res = json.loads(resp.read().decode("utf-8"))
        if not res.get("success"):
            raise RuntimeError(f"EasyEDA Pro Bridge JS error: {res}")
        return res.get("result")

    def ensure_document(self, pcb_uuid: str | None = None, project_uuid: str | None = None) -> dict[str, Any]:
        target_pcb = pcb_uuid or self.pcb_uuid
        target_proj = project_uuid or self.project_uuid
        if target_proj:
            proj = self.run_js("return await eda.dmt_Project.getCurrentProjectInfo();", timeout=15.0)
            if not isinstance(proj, dict) or proj.get("uuid") != target_proj:
                raise RuntimeError(f"Active project {proj!r} does not match target project_uuid={target_proj!r}")
        if target_pcb:
            doc = self.run_js(
                f"""
const cur = await eda.dmt_SelectControl.getCurrentDocumentInfo();
if (cur?.uuid !== {json.dumps(target_pcb)}) {{
  await eda.dmt_EditorControl.openDocument({json.dumps(target_pcb)});
  await new Promise(r => setTimeout(r, 800));
}}
return await eda.dmt_SelectControl.getCurrentDocumentInfo();
""",
                timeout=30.0,
            )
            if not isinstance(doc, dict) or doc.get("uuid") != target_pcb:
                raise RuntimeError(f"Failed to activate target PCB {target_pcb!r}; active={doc!r}")
            return doc
        return self.run_js("return await eda.dmt_SelectControl.getCurrentDocumentInfo();", timeout=15.0) or {}

    def rebuild_pours_and_save(self, *, pour_wait_s: float = 4.0, ratline_wait_s: float = 1.5) -> None:
        import time

        self.run_js("await eda.pcb_PrimitivePour.rebuildAllCopperRegions(); return true;", timeout=max(30.0, self.timeout))
        if pour_wait_s > 0:
            time.sleep(pour_wait_s)
        self.run_js("await eda.pcb_Document.startCalculatingRatline(); return true;", timeout=max(30.0, self.timeout))
        if ratline_wait_s > 0:
            time.sleep(ratline_wait_s)
        self.run_js("await eda.pcb_Document.save(); return true;", timeout=max(30.0, self.timeout))

    def check_drc_detailed(self) -> dict[str, Any]:
        return self.run_js("return await eda.pcb_Drc.checkDetailed();", timeout=max(90.0, self.timeout)) or {}

    def export_raw_pcb(
        self,
        *,
        board_w_mm: float | None = None,
        board_h_mm: float | None = None,
        include_drc: bool = False,
    ) -> dict[str, Any]:
        """Export full live PCB primitives including 3D Model Transform & footprint metadata."""
        self.ensure_document()
        w_mil_js = f"{board_w_mm * MM_TO_MIL:.4f}" if board_w_mm else "null"
        h_mil_js = f"{board_h_mm * MM_TO_MIL:.4f}" if board_h_mm else "null"
        js = f"""
const [comps, pads, lines, vias, attrs, pours, polylines, diffPairs, ratlines] = await Promise.all([
  eda.pcb_PrimitiveComponent.getAll(),
  eda.pcb_PrimitivePad.getAll(),
  eda.pcb_PrimitiveLine.getAll(),
  eda.pcb_PrimitiveVia.getAll(),
  eda.pcb_PrimitiveAttribute.getAll(),
  eda.pcb_PrimitivePour.getAll(),
  eda.pcb_PrimitivePolyline.getAll(),
  eda.pcb_Drc.getAllDifferentialPairs(),
  eda.pcb_Document.getRatlines(),
]);
const compById = {{}};
const padToComp = {{}};
const outComps = [];
for (const c of comps) {{
  const id = c.getState_PrimitiveId();
  const ref = c.getState_Designator() || '';
  compById[id] = ref;
  const fp = c.getState_Footprint ? c.getState_Footprint() : null;
  const m3 = c.getState_Model3D ? c.getState_Model3D() : null;
  const op = c.getState_OtherProperty ? (c.getState_OtherProperty() || {{}}) : {{}};
  for (const cp of (c.getState_Pads ? (c.getState_Pads() || []) : [])) {{
    if (cp && cp.primitiveId) {{
      padToComp[id + cp.primitiveId] = ref || id;
      padToComp[cp.primitiveId] = ref || id;
    }}
  }}
  outComps.push({{
    id,
    ref,
    value: c.getState_ManufacturerId ? (c.getState_ManufacturerId() || c.getState_Name() || '') : (c.getState_Name ? c.getState_Name() : ''),
    layer: c.getState_Layer(),
    x: c.getState_X(),
    y: c.getState_Y(),
    rotation: c.getState_Rotation() || 0,
    package: (fp && fp.name) ? fp.name : (op['Footprint'] || ''),
    model3d_name: (m3 && m3.name) ? m3.name : (op['3D Model Title'] || ''),
    model3d_transform: op['3D Model Transform'] || '',
    mpn: c.getState_ManufacturerId ? (c.getState_ManufacturerId() || '') : '',
    supplier_id: c.getState_SupplierId ? (c.getState_SupplierId() || '') : '',
  }});
}}
const outPads = pads.map(p => {{
  const id = p.getState_PrimitiveId();
  const cid = p.getState_ComponentId ? p.getState_ComponentId() : (p.getState_ParentId ? p.getState_ParentId() : '');
  const comp = padToComp[id] || compById[cid] || '';
  return {{
    id,
    net: p.getState_Net() || '',
    layer: p.getState_Layer(),
    x: p.getState_X(),
    y: p.getState_Y(),
    rotation: p.getState_Rotation() || 0,
    pad: p.getState_Pad ? p.getState_Pad() : null,
    hole: p.getState_Hole ? p.getState_Hole() : null,
    comp,
    num: p.getState_PadNumber ? (p.getState_PadNumber() || '') : '',
  }};
}});
const outLines = lines.map(t => ({{
  id: t.getState_PrimitiveId(),
  net: t.getState_Net() || '',
  layer: t.getState_Layer(),
  sx: t.getState_StartX(),
  sy: t.getState_StartY(),
  ex: t.getState_EndX(),
  ey: t.getState_EndY(),
  w: t.getState_LineWidth(),
}}));
const parsePolyPts = (arr) => {{
  const pts = [];
  if (!Array.isArray(arr)) return pts;
  let i = 0;
  while (i < arr.length) {{
    if (typeof arr[i] === 'string') {{
      if (arr[i] === 'ARC' && i + 3 < arr.length) {{ i += 2; continue; }}
      i += 1;
      continue;
    }}
    if (i + 1 < arr.length && typeof arr[i] === 'number' && typeof arr[i + 1] === 'number') {{
      pts.push([arr[i], arr[i + 1]]);
      i += 2;
    }} else {{
      i += 1;
    }}
  }}
  return pts;
}};
const outPolygons = [];
for (const pl of (polylines || [])) {{
  const lyr = pl.getState_Layer ? pl.getState_Layer() : null;
  const poly = pl.getState_Polygon ? pl.getState_Polygon() : null;
  if (poly && poly.polygon && Array.isArray(poly.polygon)) {{
    const pts = parsePolyPts(poly.polygon);
    if (pts.length >= 2) {{
      outPolygons.push({{ id: pl.getState_PrimitiveId(), layer: lyr, points: pts, w: pl.getState_LineWidth ? pl.getState_LineWidth() : 0 }});
    }}
  }}
}}
const wMil = {w_mil_js};
const hMil = {h_mil_js};
if (wMil && hMil && !outPolygons.some(p => p.layer === 11)) {{
  outPolygons.push({{ id: 'board_outline_rect', layer: 11, points: [[0, 0], [wMil, 0], [wMil, -hMil], [0, -hMil]], w: 0 }});
}}
const outVias = vias.map(v => ({{
  id: v.getState_PrimitiveId(),
  net: v.getState_Net() || '',
  x: v.getState_X(),
  y: v.getState_Y(),
  d: v.getState_Diameter(),
  hole: v.getState_HoleDiameter(),
  viaType: 'through',
}}));
const outPours = pours.map(pr => {{
  const poly = pr.getState_Polygon ? pr.getState_Polygon() : null;
  const pts = (poly && Array.isArray(poly.polygon)) ? parsePolyPts(poly.polygon) : [];
  return {{
    id: pr.getState_PrimitiveId(),
    net: pr.getState_Net() || '',
    layer: pr.getState_Layer(),
    polygon: pts,
  }};
}});
const outAttrs = attrs.map(a => ({{
  id: a.getState_PrimitiveId(),
  key: a.getState_Key ? a.getState_Key() : '',
  val: a.getState_Value ? a.getState_Value() : '',
  layer: a.getState_Layer(),
  x: a.getState_X(),
  y: a.getState_Y(),
  rotation: a.getState_Rotation() || 0,
  fontSize: a.getState_FontSize ? a.getState_FontSize() : 40,
  lineWidth: a.getState_LineWidth ? a.getState_LineWidth() : 6,
  showValue: a.getState_ShowValue !== undefined ? a.getState_ShowValue() : true,
  comp: compById[a.getState_ParentId ? a.getState_ParentId() : ''] || '',
}}));
return {{
  components: outComps,
  pads: outPads,
  lines: outLines,
  polygons: outPolygons,
  vias: outVias,
  pours: outPours,
  attributes: outAttrs,
  diffPairs: diffPairs || [],
  ratlines_count: (ratlines && typeof ratlines.total === 'number') ? ratlines.total : (Array.isArray(ratlines) ? ratlines.length : (Array.isArray(ratlines?.items) ? ratlines.items.length : 0)),
}};
"""
        raw = self.run_js(js, timeout=max(90.0, self.timeout))
        if include_drc and isinstance(raw, dict):
            raw["drc_strict_pass"] = self.run_js("return await eda.pcb_Drc.check(true, true);", timeout=max(90.0, self.timeout))
            raw["drc_basic_pass"] = self.run_js("return await eda.pcb_Drc.check(false, true);", timeout=max(90.0, self.timeout))
        return raw

    def export_pcb(
        self,
        *,
        units: str = "mm",
        rules_manifest: dict[str, Any] | None = None,
        board_w_mm: float | None = None,
        board_h_mm: float | None = None,
        include_drc: bool = True,
    ) -> dict[str, Any]:
        raw = self.export_raw_pcb(board_w_mm=board_w_mm, board_h_mm=board_h_mm, include_drc=include_drc)
        return normalize_pcb_payload(raw, units=units, rules_manifest=rules_manifest)


def export_live_pcb(
    *,
    pcb_uuid: str | None = None,
    project_uuid: str | None = None,
    window_id: str | None = None,
    bridge_url: str | None = None,
    units: str = "mm",
    rules_manifest: dict[str, Any] | None = None,
    board_w_mm: float | None = None,
    board_h_mm: float | None = None,
) -> dict[str, Any]:
    client = EasyEDABridgeClient(
        base_url=bridge_url,
        window_id=window_id,
        project_uuid=project_uuid,
        pcb_uuid=pcb_uuid,
    )
    return client.export_pcb(
        units=units,
        rules_manifest=rules_manifest,
        board_w_mm=board_w_mm,
        board_h_mm=board_h_mm,
    )


def _read_json(path: str) -> dict[str, Any]:
    text = sys.stdin.read() if path == "-" else Path(path).read_text(encoding="utf-8")
    return json.loads(text)


def _write_json(data: dict[str, Any], path: str) -> None:
    text = json.dumps(data, indent=2, ensure_ascii=False)
    if path == "-":
        print(text)
    else:
        Path(path).write_text(text, encoding="utf-8")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="EasyEDA Pro (嘉立创 EDA 专业版) JSON normalizer & live Bridge exporter for pcb-design audit scripts.")
    sub = parser.add_subparsers(dest="command", required=True)
    p_pcb = sub.add_parser("normalize-pcb", help="Normalize raw EasyEDA Pro PCB JSON (mil) into pcb-design JSON")
    p_pcb.add_argument("input", help="Input raw PCB JSON file (or '-' for stdin)")
    p_pcb.add_argument("-o", "--output", default="-", help="Output JSON path (default: stdout)")
    p_pcb.add_argument("--units", choices=("mm", "mil"), default="mm", help="Output coordinate units (default: mm)")
    p_pcb.add_argument("--rules-manifest", help="Optional rules manifest JSON sidecar to merge missing metadata fields")
    p_sch = sub.add_parser("normalize-sch", help="Normalize raw EasyEDA Pro Schematic JSON for pcb_sch_check.py")
    p_sch.add_argument("input", help="Input raw Schematic JSON file (or '-' for stdin)")
    p_sch.add_argument("--pcb-json", help="Optional normalized board_export.json to append PCB placement proximity")
    p_sch.add_argument("--rules-manifest", help="Optional rules manifest JSON sidecar to merge missing metadata fields")
    p_sch.add_argument("-o", "--output", default="-", help="Output JSON path (default: stdout)")
    p_exp = sub.add_parser("export-pcb", help="Export and normalize live PCB directly from local EasyEDA Pro Bridge")
    p_exp.add_argument("--bridge-url", help="Bridge base URL (default: auto-discover 127.0.0.1:49620-49629)")
    p_exp.add_argument("--window-id", help="EasyEDA Pro Bridge windowId")
    p_exp.add_argument("--project-uuid", help="Optional project UUID guard")
    p_exp.add_argument("--pcb-uuid", help="Optional PCB document UUID to activate before export")
    p_exp.add_argument("--board-w", type=float, help="Optional fallback board width in mm if outline polyline is absent")
    p_exp.add_argument("--board-h", type=float, help="Optional fallback board height in mm if outline polyline is absent")
    p_exp.add_argument("--units", choices=("mm", "mil"), default="mm", help="Output coordinate units (default: mm)")
    p_exp.add_argument("--rules-manifest", help="Optional rules manifest JSON sidecar to merge missing metadata fields")
    p_exp.add_argument("--raw-out", help="Optional path to also save raw mil-unit EasyEDA Pro payload")
    p_exp.add_argument("--drc-out", help="Optional path to save detailed live DRC JSON")
    p_exp.add_argument("-o", "--output", default="-", help="Output normalized JSON path (default: stdout)")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    manifest = _read_json(args.rules_manifest) if getattr(args, "rules_manifest", None) else None
    if args.command == "normalize-pcb":
        _write_json(normalize_pcb_payload(_read_json(args.input), units=args.units, rules_manifest=manifest), args.output)
        return 0
    if args.command == "normalize-sch":
        pcb = _read_json(args.pcb_json) if args.pcb_json else None
        _write_json(normalize_sch_payload(_read_json(args.input), normalized_pcb=pcb, rules_manifest=manifest), args.output)
        return 0
    if args.command == "export-pcb":
        client = EasyEDABridgeClient(
            base_url=args.bridge_url,
            window_id=args.window_id,
            project_uuid=args.project_uuid,
            pcb_uuid=args.pcb_uuid,
        )
        raw = client.export_raw_pcb(board_w_mm=args.board_w, board_h_mm=args.board_h)
        if args.raw_out:
            _write_json(raw, args.raw_out)
        normalized = normalize_pcb_payload(raw, units=args.units, rules_manifest=manifest)
        _write_json(normalized, args.output)
        if args.drc_out:
            _write_json(client.check_drc_detailed(), args.drc_out)
        return 0
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
