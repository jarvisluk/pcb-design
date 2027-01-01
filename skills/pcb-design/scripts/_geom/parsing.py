"""EDA-agnostic PCB JSON board, pour, and via-limit parsing."""

from __future__ import annotations

import math
import statistics
from typing import Any

from _pcb_common import first_present as _first_present
from _pcb_common import to_float as _to_float

from .models import BoardGeometry, CheckConfig, Component, DiffPair, MIL_TO_MM, Pad, Pour, Segment, Via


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
        raw_tented = _first_present(v, ("tented", "is_tented", "isTented"))
        tented: bool | None = raw_tented if isinstance(raw_tented, bool) else None
        raw_fill = _first_present(v, ("via_fill", "viaFill", "fill"), "")
        via_fill = str(raw_fill or "").strip().lower()
        raw_plugged = _first_present(v, ("plugged", "is_plugged", "isPlugged"))
        plugged: bool | None = raw_plugged if isinstance(raw_plugged, bool) else None
        vias.append(
            Via(
                via_id=str(v.get("id") or f"via_{idx}"),
                net=net,
                x=x,
                y=y,
                diameter=d,
                hole=hole,
                layer_span=span,
                tented=tented,
                via_fill=via_fill,
                plugged=plugged,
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
        comp_id = str(_first_present(p, ("comp_id", "compId", "component_id", "componentId"), "") or "").strip()
        castellated = bool(_first_present(p, ("castellated", "is_castellated", "isCastellated"), False))
        # Solder mask expansion
        sm_exp: float | None = None
        if "solder_mask_expansion_mm" in p and p["solder_mask_expansion_mm"] is not None:
            sm_exp = _to_float(p["solder_mask_expansion_mm"], 0.0)
        else:
            raw_sm = _first_present(p, ("solder_mask_expansion", "solderMaskExpansion"))
            if raw_sm is not None:
                sm_exp = _to_float(raw_sm, 0.0) * scale
        # Paste apertures (for QFN stencil window-pane check)
        raw_pa = _first_present(p, ("paste_apertures", "pasteApertures"))
        paste_apertures: tuple[tuple[float, float, float, float], ...] | None = None
        if isinstance(raw_pa, list):
            parsed_pa: list[tuple[float, float, float, float]] = []
            for ap in raw_pa:
                if isinstance(ap, dict):
                    aw = _to_float(_first_present(ap, ("w", "width")), 0.0) * scale
                    ah = _to_float(_first_present(ap, ("h", "height")), 0.0) * scale
                    ax = _to_float(_first_present(ap, ("x", "cx", "centerX")), 0.0) * scale
                    ay = _to_float(_first_present(ap, ("y", "cy", "centerY")), 0.0) * scale
                    if aw > 0 and ah > 0:
                        parsed_pa.append((ax, ay, aw, ah))
                elif isinstance(ap, (list, tuple)) and len(ap) >= 4:
                    ax, ay, aw, ah = (
                        _to_float(ap[0]) * scale,
                        _to_float(ap[1]) * scale,
                        _to_float(ap[2]) * scale,
                        _to_float(ap[3]) * scale,
                    )
                    if aw > 0 and ah > 0:
                        parsed_pa.append((ax, ay, aw, ah))
                elif isinstance(ap, (list, tuple)) and len(ap) == 2:
                    aw, ah = _to_float(ap[0]) * scale, _to_float(ap[1]) * scale
                    if aw > 0 and ah > 0:
                        parsed_pa.append((0.0, 0.0, aw, ah))
            paste_apertures = tuple(parsed_pa)
        # Hole diameter & plated flag
        hole_dia = 0.0
        for hk in ("drill_mm", "hole_mm", "holeDiameter_mm"):
            if p.get(hk) is not None:
                hole_dia = _to_float(p.get(hk), 0.0)
                break
        if hole_dia <= 0:
            raw_hole = p.get("hole")
            if isinstance(raw_hole, list) and len(raw_hole) >= 2:
                hole_dia = _to_float(raw_hole[1], 0.0) * scale
            elif isinstance(raw_hole, (int, float)) and float(raw_hole) > 0:
                hole_dia = float(raw_hole) * scale
            else:
                hole_dia = _to_float(_first_present(p, ("holeDiameter", "drill", "drillDiameter", "holeSize")), 0.0) * scale
        ptype = str(_first_present(p, ("pad_type", "padType", "type"), "") or "").strip().lower()
        raw_plated = _first_present(p, ("plated", "is_plated", "isPlated"))
        if isinstance(raw_plated, bool):
            plated = raw_plated
        elif ptype in ("npth", "mounting_hole", "mechanical", "hole"):
            plated = False
        else:
            plated = True
        raw_thermal = _first_present(p, ("thermal", "is_thermal", "isThermal"))
        thermal: bool | None = raw_thermal if isinstance(raw_thermal, bool) else None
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
                comp=str(p.get("comp") or p.get("component") or p.get("ref") or ""),
                num=str(p.get("num") or p.get("number") or p.get("pin") or ""),
                rotation=rot,
                shape=shape,
                has_paste=has_paste,
                is_test_pad=is_test_pad,
                comp_id=comp_id,
                castellated=castellated,
                solder_mask_expansion=sm_exp,
                paste_apertures=paste_apertures,
                hole_diameter=hole_dia,
                plated=plated,
                thermal=thermal,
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
        connect_mode = str(
            _first_present(pr, ("connect_mode", "connectMode", "pad_connect", "thermal_connect"), "") or ""
        ).strip().lower()
        pours.append(
            Pour(
                pour_id=str(pr.get("id") or f"pour_{idx}"),
                net=net,
                layer=_norm_layer(pr.get("layer")),
                name=str(pr.get("name") or ""),
                bbox=bbox,
                polygon=poly,
                connect_mode=connect_mode,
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


def _norm_comp_side(layer: Any) -> str:
    s = str(layer or "top").strip().lower()
    if s in ("1", "top", "toplayer", "top_layer", "f.cu", "f_cu", "gtl", "l1", "layer1"):
        return "top"
    if s in ("2", "bottom", "bottomlayer", "bottom_layer", "b.cu", "b_cu", "gbl", "l2", "layer2"):
        return "bottom"
    if s in ("12", "multi", "multilayer", "all", "through", "*.cu", "both"):
        return "both"
    return "top"


def _parse_box_to_obb(
    raw_box: Any, scale: float, default_rot: float = 0.0
) -> tuple[float, float, float, float, float] | None:
    if raw_box is None:
        return None
    if isinstance(raw_box, (list, tuple)) and len(raw_box) == 4:
        x0, y0, x1, y1 = (_to_float(v) * scale for v in raw_box)
        w = abs(x1 - x0)
        h = abs(y1 - y0)
        if w > 0 and h > 0:
            # 4-element [xmin, ymin, xmax, ymax] is already a world-space AABB.
            return (0.5 * (x0 + x1), 0.5 * (y0 + y1), w, h, 0.0)
    if isinstance(raw_box, dict):
        if "width" in raw_box or "w" in raw_box:
            cx = _to_float(_first_present(raw_box, ("x", "cx", "centerX")), 0.0) * scale
            cy = _to_float(_first_present(raw_box, ("y", "cy", "centerY")), 0.0) * scale
            w = _to_float(_first_present(raw_box, ("width", "w")), 0.0) * scale
            h = _to_float(_first_present(raw_box, ("height", "h")), 0.0) * scale
            rot = _to_float(_first_present(raw_box, ("rotation", "angle", "rot")), default_rot)
            if w > 0 and h > 0:
                return (cx, cy, w, h, rot)
        bbox = _parse_pour_bbox(raw_box, scale)
        if bbox is not None:
            x0, y0, x1, y1 = bbox
            w = abs(x1 - x0)
            h = abs(y1 - y0)
            rot = _to_float(_first_present(raw_box, ("rotation", "angle", "rot")), 0.0)
            if w > 0 and h > 0:
                return (0.5 * (x0 + x1), 0.5 * (y0 + y1), w, h, rot)
    return None


def parse_components(raw: dict[str, Any], scale: float = 1.0) -> list[Component]:
    """Parse EDA-agnostic component placement records from a PCB JSON snapshot."""
    raw_comps = raw.get("components")
    if raw_comps is None:
        raw_comps = raw.get("footprints") or []
    if isinstance(raw_comps, dict) and isinstance(raw_comps.get("result"), list):
        raw_comps = raw_comps["result"]
    if not isinstance(raw_comps, list):
        return []

    out: list[Component] = []
    for idx, c in enumerate(raw_comps):
        if not isinstance(c, dict):
            continue
        ref = str(c.get("ref") or c.get("designator") or c.get("id") or f"comp_{idx}").strip()
        comp_id = str(_first_present(c, ("comp_id", "compId", "id"), "") or "").strip()
        side = _norm_comp_side(_first_present(c, ("side", "layer"), "top"))
        rot = _to_float(_first_present(c, ("rotation", "angle", "rot")), 0.0)

        # Fallback center + width/height
        explicit_box: tuple[float, float, float, float, float] | None = None
        if c.get("width") is not None and c.get("height") is not None:
            cx = _to_float(_first_present(c, ("x", "centerX", "cx"))) * scale
            cy = _to_float(_first_present(c, ("y", "centerY", "cy"))) * scale
            cw = _to_float(_first_present(c, ("width", "w"))) * scale
            ch = _to_float(_first_present(c, ("height", "h"))) * scale
            if cw > 0 and ch > 0:
                explicit_box = (cx, cy, cw, ch, rot)

        cty_raw = _first_present(c, ("courtyard", "courtyard_bbox", "courtyardBbox"))
        body_raw = _first_present(c, ("body_bbox", "bodyBbox", "body"))
        bbox_raw = c.get("bbox")

        cty_parsed = _parse_box_to_obb(cty_raw, scale, rot)
        body_parsed = _parse_box_to_obb(body_raw, scale, rot)
        bbox_parsed = _parse_box_to_obb(bbox_raw, scale, rot)

        # Primary box preference: courtyard -> body_bbox -> bbox -> explicit x/y/w/h
        courtyard_box = cty_parsed or body_parsed or bbox_parsed or explicit_box
        body_box = body_parsed or bbox_parsed or cty_parsed or explicit_box
        primary = courtyard_box or body_box
        if primary is None:
            continue

        cx, cy, cw, ch, _ = primary
        raw_src = str(_first_present(c, ("bbox_source", "bboxSource"), "") or "").strip().lower()
        if not raw_src:
            if cty_parsed is not None:
                raw_src = "courtyard"
            elif body_parsed is not None:
                raw_src = "body_bbox"
            elif bbox_parsed is not None:
                raw_src = "bbox"
            else:
                raw_src = "explicit"

        raw_h = _first_present(c, ("height_mm", "heightMm", "height_3d", "height3d"))
        height_mm = _to_float(raw_h, 0.0) if raw_h is not None else None

        allow_raw = _first_present(c, ("allow_overlap_with", "allowOverlapWith"), ())
        if isinstance(allow_raw, str):
            allow_tuple = tuple(x.strip() for x in allow_raw.split(",") if x.strip())
        elif isinstance(allow_raw, (list, tuple)):
            allow_tuple = tuple(str(x).strip() for x in allow_raw if str(x).strip())
        else:
            allow_tuple = ()

        mating_side = str(_first_present(c, ("mating_side", "matingSide"), "") or "").strip().lower()
        raw_mk = _first_present(c, ("mating_keepout", "matingKeepout"))
        mating_keepout: tuple[tuple[float, float], ...] | None = None
        if isinstance(raw_mk, list):
            mating_keepout = _parse_pour_polygon(raw_mk, scale)
        elif isinstance(raw_mk, dict):
            mating_keepout = _parse_pour_polygon(_first_present(raw_mk, ("polygon", "points")), scale)
            if mating_keepout is None:
                mk_box = _parse_pour_bbox(raw_mk.get("bbox", raw_mk), scale)
                if mk_box is not None:
                    x0, y0, x1, y1 = mk_box
                    mating_keepout = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))

        out.append(
            Component(
                ref=ref,
                comp_id=comp_id,
                side=side,
                x=cx,
                y=cy,
                width=cw,
                height=ch,
                rotation=rot,
                bbox_source=raw_src,
                body_box=body_box,
                courtyard_box=courtyard_box,
                package=str(_first_present(c, ("package", "footprint"), "") or "").strip(),
                comp_type=str(_first_present(c, ("type", "kind", "category"), "") or "").strip(),
                height_mm=height_mm,
                edge_overhang=bool(_first_present(c, ("edge_overhang", "edgeOverhang"), False)),
                enclosure=bool(_first_present(c, ("enclosure", "is_enclosure", "isEnclosure"), False)),
                allow_overlap_with=allow_tuple,
                mating_side=mating_side,
                mating_keepout=mating_keepout,
                edge_mount=bool(_first_present(c, ("edge_mount", "edgeMount"), False)),
            )
        )
    return out


def _bbox_to_rect_poly(bbox: tuple[float, float, float, float]) -> tuple[tuple[float, float], ...]:
    x0, y0, x1, y1 = bbox
    return ((x0, y0), (x1, y0), (x1, y1), (x0, y1))


def parse_board_geometry(raw: dict[str, Any], scale: float = 1.0) -> BoardGeometry:
    """Parse board outline polygon/bbox and internal cutouts/slots."""
    outline_raw = _first_present(raw, ("board_outline", "boardOutline", "outline"))
    outline_poly: tuple[tuple[float, float], ...] | None = None
    outline_bbox: tuple[float, float, float, float] | None = None

    if isinstance(outline_raw, list):
        if len(outline_raw) == 4 and all(isinstance(v, (int, float)) for v in outline_raw):
            outline_bbox = _parse_pour_bbox(outline_raw, scale)
            if outline_bbox is not None:
                outline_poly = _bbox_to_rect_poly(outline_bbox)
        else:
            outline_poly = _parse_pour_polygon(outline_raw, scale)
            if outline_poly is not None:
                xs = [pt[0] for pt in outline_poly]
                ys = [pt[1] for pt in outline_poly]
                outline_bbox = (min(xs), min(ys), max(xs), max(ys))
    elif isinstance(outline_raw, dict):
        outline_poly = _parse_pour_polygon(_first_present(outline_raw, ("polygon", "points", "outline")), scale)
        outline_bbox = _parse_pour_bbox(outline_raw.get("bbox", outline_raw), scale)
        if outline_poly is None and outline_bbox is not None:
            outline_poly = _bbox_to_rect_poly(outline_bbox)
        elif outline_poly is not None and outline_bbox is None:
            xs = [pt[0] for pt in outline_poly]
            ys = [pt[1] for pt in outline_poly]
            outline_bbox = (min(xs), min(ys), max(xs), max(ys))

    cutouts: list[tuple[tuple[float, float], ...]] = []
    cutout_plated: list[bool] = []
    for key in ("cutouts", "slots", "board_cutouts", "boardCutouts", "internal_cutouts"):
        arr = raw.get(key)
        if isinstance(arr, dict) and isinstance(arr.get("result"), list):
            arr = arr["result"]
        if not isinstance(arr, list):
            continue
        for item in arr:
            if isinstance(item, list):
                if len(item) == 4 and all(isinstance(v, (int, float)) for v in item):
                    bb = _parse_pour_bbox(item, scale)
                    if bb is not None:
                        cutouts.append(_bbox_to_rect_poly(bb))
                        cutout_plated.append(False)
                else:
                    poly = _parse_pour_polygon(item, scale)
                    if poly is not None:
                        cutouts.append(poly)
                        cutout_plated.append(False)
            elif isinstance(item, dict):
                is_plated = bool(_first_present(item, ("plated", "is_plated", "isPlated"), False))
                poly = _parse_pour_polygon(_first_present(item, ("polygon", "points", "outline")), scale)
                if poly is not None:
                    cutouts.append(poly)
                    cutout_plated.append(is_plated)
                    continue
                if item.get("bbox") is not None:
                    bb = _parse_pour_bbox(item["bbox"], scale)
                    if bb is not None:
                        cutouts.append(_bbox_to_rect_poly(bb))
                        cutout_plated.append(is_plated)
                        continue
                if item.get("width") is not None and item.get("height") is not None:
                    cx = _to_float(_first_present(item, ("x", "cx", "centerX"))) * scale
                    cy = _to_float(_first_present(item, ("y", "cy", "centerY"))) * scale
                    hw = _to_float(_first_present(item, ("width", "w"))) * scale * 0.5
                    hh = _to_float(_first_present(item, ("height", "h"))) * scale * 0.5
                    if hw > 0 and hh > 0:
                        cutouts.append(((cx - hw, cy - hh), (cx + hw, cy - hh), (cx + hw, cy + hh), (cx - hw, cy + hh)))
                        cutout_plated.append(is_plated)
                        continue
                dia = _first_present(item, ("diameter", "d"))
                rad = _first_present(item, ("radius", "r"))
                r_mm = (_to_float(dia, 0.0) * 0.5 if dia is not None else _to_float(rad, 0.0)) * scale
                if r_mm > 0:
                    cx = _to_float(_first_present(item, ("x", "cx", "centerX"))) * scale
                    cy = _to_float(_first_present(item, ("y", "cy", "centerY"))) * scale
                    pts = tuple(
                        (
                            cx + r_mm * math.cos(2.0 * math.pi * k / 16.0),
                            cy + r_mm * math.sin(2.0 * math.pi * k / 16.0),
                        )
                        for k in range(16)
                    )
                    cutouts.append(pts)
                    cutout_plated.append(is_plated)

    return BoardGeometry(
        outline_polygon=outline_poly,
        outline_bbox=outline_bbox,
        cutouts=tuple(cutouts),
        cutout_plated=tuple(cutout_plated),
    )
