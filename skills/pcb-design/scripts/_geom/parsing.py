"""EDA-agnostic PCB JSON board, pour, and via-limit parsing."""

from __future__ import annotations

import math
import statistics
from typing import Any

from _pcb_common import first_present as _first_present
from _pcb_common import to_float as _to_float

from .models import CheckConfig, DiffPair, MIL_TO_MM, Pad, Pour, Segment, Via


_LAYER_ALIASES: dict[str, str] = {
    "1": "Top",
    "top": "Top",
    "toplayer": "Top",
    "top_layer": "Top",
    "f.cu": "Top",
    "f_cu": "Top",
    "gtl": "Top",
    "l1": "Top",
    "layer1": "Top",
    "2": "Bottom",
    "bottom": "Bottom",
    "bottomlayer": "Bottom",
    "bottom_layer": "Bottom",
    "b.cu": "Bottom",
    "b_cu": "Bottom",
    "gbl": "Bottom",
    "l2": "Bottom",
    "layer2": "Bottom",
}


def _norm_layer(layer: Any) -> str:
    if layer is None:
        return "UNKNOWN"
    s = str(layer).strip()
    if not s:
        return "UNKNOWN"
    return _LAYER_ALIASES.get(s.lower(), s)


def _detect_units(raw: dict[str, Any], requested: str) -> str:
    if requested in ("mm", "mil"):
        return requested
    explicit = str(raw.get("units") or raw.get("unit") or "").strip().lower()
    if explicit in ("mm", "millimeter", "millimeters"):
        return "mm"
    if explicit in ("mil", "mils", "thou"):
        return "mil"

    tracks = raw.get("tracks") or raw.get("lines") or []
    widths = []
    for t in tracks[:500]:
        if isinstance(t, dict):
            w = _to_float(_first_present(t, ("w", "width", "lineWidth", "line_width")), 0.0)
            if w > 0:
                widths.append(w)
    vias = raw.get("vias") or []
    via_ds = []
    for v in vias[:200]:
        if isinstance(v, dict):
            d = _to_float(_first_present(v, ("d", "diameter", "outerDiameter")), 0.0)
            if d > 0:
                via_ds.append(d)

    if widths:
        med_w = statistics.median(widths)
        if med_w >= 2.5:
            return "mil"
        if via_ds and statistics.median(via_ds) >= 8.0:
            return "mil"
        # Check if track widths are consistent with mm (< 2.5) while coords are huge
        return "mm"
    if via_ds:
        return "mil" if statistics.median(via_ds) >= 8.0 else "mm"
    # Fallback to pad dimensions when no tracks or vias are present
    pads = raw.get("pads") or []
    pad_dims = []
    for p in pads[:200] if isinstance(pads, list) else []:
        if isinstance(p, dict):
            pw = _to_float(_first_present(p, ("width", "w", "sizeX")), 0.0)
            if pw > 0:
                pad_dims.append(pw)
    if pad_dims and statistics.median(pad_dims) >= 15.0:
        return "mil"
    return "mm"


def _extract_pad_dims(raw_pad: dict[str, Any], scale: float) -> tuple[float, float, bool]:
    w = _to_float(_first_present(raw_pad, ("width", "w", "sizeX")), 0.0)
    h = _to_float(_first_present(raw_pad, ("height", "h", "sizeY")), 0.0)
    pad_spec = raw_pad.get("pad")
    if isinstance(pad_spec, list) and len(pad_spec) >= 3:
        w = _to_float(pad_spec[1], w)
        h = _to_float(pad_spec[2], h)
    elif isinstance(pad_spec, list) and len(pad_spec) == 2:
        w = _to_float(pad_spec[1], w)
        h = w

    hole = raw_pad.get("hole")
    is_th = False
    if isinstance(hole, list) and len(hole) >= 2 and _to_float(hole[1], 0.0) > 0:
        is_th = True
    elif isinstance(hole, (int, float)) and float(hole) > 0:
        is_th = True
    elif _to_float(_first_present(raw_pad, ("holeDiameter", "drill")), 0.0) > 0:
        is_th = True
    layer_str = _norm_layer(raw_pad.get("layer")).lower()
    if layer_str in ("12", "multi", "multilayer", "all", "through", "*.cu"):
        is_th = True

    return w * scale, h * scale, is_th


def parse_board(
    raw: dict[str, Any], config: CheckConfig
) -> tuple[list[Segment], list[Via], list[Pad], list[DiffPair], str]:
    units = _detect_units(raw, config.units)
    scale = MIL_TO_MM if units == "mil" else 1.0

    raw_tracks = raw.get("tracks")
    if raw_tracks is None:
        raw_tracks = raw.get("lines") or []
    if isinstance(raw_tracks, dict) and isinstance(raw_tracks.get("result"), list):
        raw_tracks = raw_tracks["result"]

    segments: list[Segment] = []
    for idx, t in enumerate(raw_tracks):
        if not isinstance(t, dict):
            continue
        net = str(t.get("net") or "").strip()
        if not net:
            continue
        sx = _to_float(_first_present(t, ("sx", "startX", "x1"))) * scale
        sy = _to_float(_first_present(t, ("sy", "startY", "y1"))) * scale
        ex = _to_float(_first_present(t, ("ex", "endX", "x2"))) * scale
        ey = _to_float(_first_present(t, ("ey", "endY", "y2"))) * scale
        w = _to_float(_first_present(t, ("w", "width", "lineWidth", "line_width"))) * scale
        if math.hypot(ex - sx, ey - sy) < 1e-5:
            continue
        segments.append(
            Segment(
                seg_id=str(t.get("id") or f"seg_{idx}"),
                net=net,
                layer=_norm_layer(t.get("layer")),
                sx=sx,
                sy=sy,
                ex=ex,
                ey=ey,
                width=w,
            )
        )

    raw_vias = raw.get("vias") or []
    if isinstance(raw_vias, dict) and isinstance(raw_vias.get("result"), list):
        raw_vias = raw_vias["result"]
    vias: list[Via] = []
    for idx, v in enumerate(raw_vias):
        if not isinstance(v, dict):
            continue
        net = str(v.get("net") or "").strip()
        if not net:
            continue
        x = _to_float(_first_present(v, ("x", "centerX", "cx"))) * scale
        y = _to_float(_first_present(v, ("y", "centerY", "cy"))) * scale
        d = _to_float(_first_present(v, ("d", "diameter", "outerDiameter")), 0.5 / scale) * scale
        hole = _to_float(_first_present(v, ("hole", "holeDiameter", "drill")), 0.3 / scale) * scale
        start_l = _first_present(v, ("startLayer", "start_layer", "fromLayer"))
        end_l = _first_present(v, ("endLayer", "end_layer", "toLayer"))
        layers_field = v.get("layers")
        if start_l is not None and end_l is not None:
            span = f"{start_l}->{end_l}"
        elif isinstance(layers_field, list) and layers_field:
            span = "->".join(str(x) for x in layers_field)
        else:
            span = str(v.get("viaType") or "through")
        vias.append(
            Via(
                via_id=str(v.get("id") or f"via_{idx}"),
                net=net,
                x=x,
                y=y,
                diameter=d,
                hole=hole,
                layer_span=span,
            )
        )

    raw_pads = raw.get("pads") or []
    if isinstance(raw_pads, dict) and isinstance(raw_pads.get("result"), list):
        raw_pads = raw_pads["result"]
    pads: list[Pad] = []
    for idx, p in enumerate(raw_pads):
        if not isinstance(p, dict):
            continue
        net = str(p.get("net") or "").strip()
        x = _to_float(_first_present(p, ("x", "centerX", "cx"))) * scale
        y = _to_float(_first_present(p, ("y", "centerY", "cy"))) * scale
        pw, ph, is_th = _extract_pad_dims(p, scale)
        rot = _to_float(_first_present(p, ("rotation", "angle", "rot")), 0.0)
        raw_shape = _first_present(p, ("shape", "padShape", "pad_shape"))
        if raw_shape is None and isinstance(p.get("pad"), list) and p["pad"]:
            raw_shape = p["pad"][0]
        shape = str(raw_shape or "").strip().lower()
        raw_has_paste = _first_present(p, ("has_paste", "hasPaste", "paste"))
        has_paste: bool | None = None
        if isinstance(raw_has_paste, bool):
            has_paste = raw_has_paste
        elif p.get("no_paste") is True or p.get("noPaste") is True:
            has_paste = False
        raw_is_tp = _first_present(p, ("is_test_pad", "isTestPad", "test_pad", "testPad"))
        is_test_pad = bool(raw_is_tp) if isinstance(raw_is_tp, bool) else False
        pads.append(
            Pad(
                pad_id=str(p.get("id") or f"pad_{idx}"),
                net=net,
                layer=_norm_layer(p.get("layer")),
                x=x,
                y=y,
                width=pw,
                height=ph,
                is_through_hole=is_th,
                comp=str(p.get("comp") or p.get("component") or ""),
                num=str(p.get("num") or p.get("number") or ""),
                rotation=rot,
                shape=shape,
                has_paste=has_paste,
                is_test_pad=is_test_pad,
            )
        )

    raw_dp = raw.get("diffPairs")
    if raw_dp is None:
        raw_dp = raw.get("diff_pairs") or []
    if isinstance(raw_dp, dict) and isinstance(raw_dp.get("result"), list):
        raw_dp = raw_dp["result"]

    diff_pairs: list[DiffPair] = []
    seen_pairs: set[tuple[str, str]] = set()
    for idx, dp in enumerate(raw_dp if isinstance(raw_dp, list) else []):
        if not isinstance(dp, dict):
            continue
        pos = str(_first_present(dp, ("positiveNet", "posNet", "pos", "p", "positive"), "")).strip()
        neg = str(_first_present(dp, ("negativeNet", "negNet", "neg", "n", "m", "negative"), "")).strip()
        if not pos or not neg:
            continue
        key = (pos, neg)
        if key in seen_pairs:
            continue
        seen_pairs.add(key)
        spacing_raw = _first_present(dp, ("spacing", "gap", "spacing_mm"))
        width_raw = _first_present(dp, ("width", "lineWidth", "width_mm"))
        spacing_mm = (
            _to_float(spacing_raw) * (1.0 if "spacing_mm" in dp else scale)
            if spacing_raw is not None
            else None
        )
        width_mm = (
            _to_float(width_raw) * (1.0 if "width_mm" in dp else scale)
            if width_raw is not None
            else None
        )
        diff_pairs.append(
            DiffPair(
                name=str(dp.get("name") or f"DP_{idx}"),
                pos_net=pos,
                neg_net=neg,
                spacing_mm=spacing_mm,
                width_mm=width_mm,
            )
        )

    for name, pos, neg in config.extra_diff_pairs:
        if (pos, neg) not in seen_pairs:
            seen_pairs.add((pos, neg))
            diff_pairs.append(DiffPair(name=name, pos_net=pos, neg_net=neg))

    return segments, vias, pads, diff_pairs, units


def _parse_pour_polygon(raw_pts: Any, scale: float) -> tuple[tuple[float, float], ...] | None:
    if not isinstance(raw_pts, list) or len(raw_pts) < 3:
        return None
    pts: list[tuple[float, float]] = []
    for pt in raw_pts:
        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
            pts.append((_to_float(pt[0]) * scale, _to_float(pt[1]) * scale))
        elif isinstance(pt, dict) and "x" in pt and "y" in pt:
            pts.append((_to_float(pt.get("x")) * scale, _to_float(pt.get("y")) * scale))
    return tuple(pts) if len(pts) >= 3 else None


def _parse_pour_bbox(raw_bbox: Any, scale: float) -> tuple[float, float, float, float] | None:
    if isinstance(raw_bbox, (list, tuple)) and len(raw_bbox) >= 4:
        x0, y0, x1, y1 = (
            _to_float(raw_bbox[0]) * scale,
            _to_float(raw_bbox[1]) * scale,
            _to_float(raw_bbox[2]) * scale,
            _to_float(raw_bbox[3]) * scale,
        )
        return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
    if isinstance(raw_bbox, dict):
        xmin = _first_present(raw_bbox, ("xmin", "x0", "minX", "left"))
        ymin = _first_present(raw_bbox, ("ymin", "y0", "minY", "bottom"))
        xmax = _first_present(raw_bbox, ("xmax", "x1", "maxX", "right"))
        ymax = _first_present(raw_bbox, ("ymax", "y1", "maxY", "top"))
        if xmin is not None and ymin is not None and xmax is not None and ymax is not None:
            x0, y0 = _to_float(xmin) * scale, _to_float(ymin) * scale
            x1, y1 = _to_float(xmax) * scale, _to_float(ymax) * scale
            return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
    return None


def parse_pours(raw: dict[str, Any], scale: float = 1.0) -> list[Pour]:
    """Parse optional pours/planes entries from an exported PCB JSON snapshot."""
    raw_pours = raw.get("pours")
    if raw_pours is None:
        raw_pours = raw.get("planes") or []
    if isinstance(raw_pours, dict) and isinstance(raw_pours.get("result"), list):
        raw_pours = raw_pours["result"]
    pours: list[Pour] = []
    for idx, pr in enumerate(raw_pours if isinstance(raw_pours, list) else []):
        if not isinstance(pr, dict):
            continue
        net = str(pr.get("net") or "").strip()
        if not net:
            continue
        poly = _parse_pour_polygon(
            _first_present(pr, ("polygon", "points", "outline")),
            scale,
        )
        bbox = _parse_pour_bbox(pr.get("bbox"), scale)
        if bbox is None and poly is not None:
            xs = [pt[0] for pt in poly]
            ys = [pt[1] for pt in poly]
            bbox = (min(xs), min(ys), max(xs), max(ys))
        pours.append(
            Pour(
                pour_id=str(pr.get("id") or f"pour_{idx}"),
                net=net,
                layer=_norm_layer(pr.get("layer")),
                name=str(pr.get("name") or ""),
                bbox=bbox,
                polygon=poly,
            )
        )
    return pours


def _parse_via_count_limits_json(raw: dict[str, Any]) -> list[tuple[str, int]]:
    obj = raw.get("via_count_limits")
    if obj is None:
        obj = raw.get("viaCountLimits")
    if not isinstance(obj, dict):
        return []
    out: list[tuple[str, int]] = []
    for pat, val in obj.items():
        try:
            limit = int(val)
        except (TypeError, ValueError):
            continue
        if limit >= 0:
            out.append((str(pat).strip(), limit))
    return out
