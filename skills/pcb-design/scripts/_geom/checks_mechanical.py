"""Mechanical mounting-hole screw-head & washer 3D clearance check."""

from __future__ import annotations

import math
import re
from collections import defaultdict
from typing import Any

from .geometry import (
    _circle_overlaps_pour,
    _circle_to_pad_edge_dist,
    _circle_to_rect_edge_dist,
    _pad_aabb_half_extents,
    _point_to_polygon_edge_dist,
    _point_to_seg_dist,
    _round_pt,
    _segment_intersects_polygon_edge,
)
from .models import BoardGeometry, CheckConfig, EPS, Finding, MountingHole, Pad, Pour, Segment, Via
from .parsing import _extract_pad_dims, _first_present, _norm_layer, _to_float


_SCREW_HEAD_TABLE_MM: dict[str, tuple[float, float]] = {
    "M1.6": (3.2, 4.0),
    "M2": (4.0, 5.0),
    "M2.5": (5.0, 6.0),
    "M3": (6.0, 7.0),
    "M3.5": (7.0, 8.0),
    "M4": (8.0, 9.0),
    "M5": (10.0, 10.0),
    "M6": (12.0, 12.0),
    "#2-56": (4.3, 5.2),
    "2-56": (4.3, 5.2),
    "#4-40": (5.6, 7.0),
    "4-40": (5.6, 7.0),
    "#6-32": (6.9, 8.5),
    "6-32": (6.9, 8.5),
    "#8-32": (8.2, 9.8),
    "8-32": (8.2, 9.8),
}


_MOUNTING_HOLE_REF_RE = re.compile(
    r"^(?:H|MH|MTG|MTH|HOLE|SCREW|STANDOFF|BOSS)\d*$|MOUNTING[_ -]?HOLE",
    re.IGNORECASE,
)


def _infer_screw_head_mm(
    drill_mm: float,
    screw_size: str,
    head_dia_explicit: float | None,
    include_washer: bool,
    fallback_scale: float,
) -> tuple[float, str]:
    size_norm = screw_size.strip().upper()
    if size_norm in _SCREW_HEAD_TABLE_MM:
        head_d, washer_d = _SCREW_HEAD_TABLE_MM[size_norm]
        default_d = washer_d if include_washer else head_d
        return (head_dia_explicit if (head_dia_explicit and head_dia_explicit > 0) else default_d), size_norm

    inferred = ""
    if 1.50 <= drill_mm < 1.95:
        inferred = "M1.6"
    elif 1.95 <= drill_mm < 2.45:
        inferred = "M2"
    elif 2.45 <= drill_mm < 2.95:
        inferred = "M2.5"
    elif 2.95 <= drill_mm < 3.65:
        inferred = "M3"
    elif 3.65 <= drill_mm < 4.75:
        inferred = "M4"
    elif 4.75 <= drill_mm < 5.80:
        inferred = "M5"
    elif 5.80 <= drill_mm <= 7.00:
        inferred = "M6"

    if inferred:
        head_d, washer_d = _SCREW_HEAD_TABLE_MM[inferred]
        default_d = washer_d if include_washer else head_d
        return (head_dia_explicit if (head_dia_explicit and head_dia_explicit > 0) else default_d), inferred

    fallback_d = max(drill_mm * fallback_scale, drill_mm + 2.5)
    if include_washer:
        fallback_d = max(fallback_d, drill_mm * 2.2)
    return (head_dia_explicit if (head_dia_explicit and head_dia_explicit > 0) else fallback_d), f"D{drill_mm:.1f}"


def _outer_layer_side(layer_str: str) -> str:
    s = layer_str.strip().lower()
    if s in ("1", "top", "toplayer", "top_layer", "f.cu", "f_cu", "gtl", "l1", "layer1"):
        return "top"
    if s in ("2", "bottom", "bottomlayer", "bottom_layer", "b.cu", "b_cu", "gbl", "l2", "layer2"):
        return "bottom"
    if s in ("12", "multi", "multilayer", "all", "through", "*.cu", "both"):
        return "both"
    return "inner"


def _extract_pad_drill_mm(raw_pad: dict[str, Any], scale: float) -> float:
    for k in ("drill_mm", "hole_mm", "holeDiameter_mm"):
        if raw_pad.get(k) is not None:
            v = _to_float(raw_pad.get(k), 0.0)
            if v > 0:
                return v
    hole = raw_pad.get("hole")
    if isinstance(hole, list) and len(hole) >= 2:
        return _to_float(hole[1], 0.0) * scale
    if isinstance(hole, (int, float)) and float(hole) > 0:
        return float(hole) * scale
    v = _to_float(_first_present(raw_pad, ("holeDiameter", "drill", "drillDiameter", "holeSize")), 0.0)
    return v * scale


def parse_mounting_holes(
    raw: dict[str, Any], scale: float, config: CheckConfig
) -> list[MountingHole]:
    holes: list[MountingHole] = []

    def _add_if_unique(mh: MountingHole) -> None:
        for existing in holes:
            if math.hypot(existing.x - mh.x, existing.y - mh.y) < 0.5:
                return
        holes.append(mh)

    # 1. Explicit mounting_holes / mechanical_holes / holes arrays
    explicit_keys = (
        ("mounting_holes", True),
        ("mountingHoles", True),
        ("mechanical_holes", True),
        ("mechanicalHoles", True),
        ("holes", False),
    )
    for key, is_explicit in explicit_keys:
        arr = raw.get(key)
        if isinstance(arr, dict) and isinstance(arr.get("result"), list):
            arr = arr["result"]
        if not isinstance(arr, list):
            continue
        for idx, h in enumerate(arr):
            if not isinstance(h, dict):
                continue
            x = _to_float(_first_present(h, ("x", "centerX", "cx"))) * scale
            y = _to_float(_first_present(h, ("y", "centerY", "cy"))) * scale
            drill_mm = 0.0
            for dk in ("drill_mm", "hole_mm", "holeDiameter_mm", "diameter_mm"):
                if h.get(dk) is not None:
                    drill_mm = _to_float(h.get(dk), 0.0)
                    break
            if drill_mm <= 0:
                drill_mm = _to_float(
                    _first_present(h, ("drill", "hole", "holeDiameter", "diameter", "d")), 0.0
                ) * scale
            if drill_mm <= 0:
                continue
            htype = str(h.get("type") or h.get("kind") or "").lower()
            comp = str(h.get("comp") or h.get("ref") or h.get("designator") or "").strip()
            if not is_explicit and drill_mm < config.mounting_hole_min_drill_mm:
                if not (
                    h.get("is_mounting_hole")
                    or "mount" in htype
                    or "screw" in htype
                    or (drill_mm >= 1.5 and _MOUNTING_HOLE_REF_RE.search(comp))
                ):
                    continue
            head_explicit: float | None = None
            for hk in (
                "head_diameter_mm",
                "screw_head_diameter_mm",
                "washer_diameter_mm",
                "keepout_diameter_mm",
                "head_dia_mm",
            ):
                if h.get(hk) is not None:
                    head_explicit = _to_float(h.get(hk), 0.0)
                    break
            if head_explicit is None:
                raw_hd = _first_present(
                    h, ("headDiameter", "screwHeadDiameter", "washerDiameter", "keepoutDiameter", "head_d")
                )
                if raw_hd is not None:
                    head_explicit = _to_float(raw_hd, 0.0) * scale
            screw_size = str(h.get("screw_size") or h.get("screwSize") or h.get("size") or "").strip()
            use_washer = bool(h.get("use_washer") or h.get("washer") or config.screw_include_washer)
            head_d, sz_label = _infer_screw_head_mm(
                drill_mm, screw_size, head_explicit, use_washer, config.screw_head_scale
            )
            pad_d = _to_float(
                _first_present(h, ("pad_diameter_mm", "padDiameter", "outerDiameter")), drill_mm / scale
            ) * (1.0 if "pad_diameter_mm" in h else scale)
            sides_raw = str(h.get("sides") or h.get("side") or "both").strip().lower()
            sides = sides_raw if sides_raw in ("top", "bottom", "both") else "both"
            _add_if_unique(
                MountingHole(
                    hole_id=str(h.get("id") or comp or f"mh_{idx}"),
                    x=x,
                    y=y,
                    drill_mm=drill_mm,
                    pad_diameter_mm=max(pad_d, drill_mm),
                    head_diameter_mm=max(head_d, drill_mm + 0.5),
                    screw_size=sz_label,
                    net=str(h.get("net") or "").strip(),
                    plated=bool(h.get("plated", False)),
                    sides=sides,
                    comp=comp,
                    source="explicit" if is_explicit else "hole_array",
                )
            )

    # 2. Auto-detect mounting holes from raw pads (including NPTH pads with empty net)
    raw_pads = raw.get("pads") or []
    if isinstance(raw_pads, dict) and isinstance(raw_pads.get("result"), list):
        raw_pads = raw_pads["result"]
    comp_pad_counts: dict[str, int] = defaultdict(int)
    for p in raw_pads if isinstance(raw_pads, list) else []:
        if isinstance(p, dict):
            c = str(p.get("comp") or p.get("component") or "").strip()
            if c:
                comp_pad_counts[c] += 1

    for idx, p in enumerate(raw_pads if isinstance(raw_pads, list) else []):
        if not isinstance(p, dict):
            continue
        drill_mm = _extract_pad_drill_mm(p, scale)
        if drill_mm < 1.50:
            continue
        comp = str(p.get("comp") or p.get("component") or "").strip()
        fp = str(p.get("footprint") or p.get("package") or "").strip()
        ptype = str(p.get("pad_type") or p.get("padType") or p.get("type") or "").lower()
        ref_matches = bool(_MOUNTING_HOLE_REF_RE.search(comp) or _MOUNTING_HOLE_REF_RE.search(fp))
        is_npth_flag = ptype in ("npth", "mounting_hole", "mechanical", "hole") or bool(p.get("is_mounting_hole"))
        if not (ref_matches or is_npth_flag):
            if drill_mm < config.mounting_hole_min_drill_mm:
                continue
            # Avoid false positives on multi-pin connector/jack/relay/switch shield tabs
            if comp and comp_pad_counts.get(comp, 0) >= 2:
                continue
        x = _to_float(_first_present(p, ("x", "centerX", "cx"))) * scale
        y = _to_float(_first_present(p, ("y", "centerY", "cy"))) * scale
        pw, ph, _ = _extract_pad_dims(p, scale)
        head_explicit = None
        for hk in ("head_diameter_mm", "screw_head_diameter_mm", "keepout_diameter_mm"):
            if p.get(hk) is not None:
                head_explicit = _to_float(p.get(hk), 0.0)
                break
        screw_size = str(p.get("screw_size") or p.get("screwSize") or "").strip()
        head_d, sz_label = _infer_screw_head_mm(
            drill_mm, screw_size, head_explicit, config.screw_include_washer, config.screw_head_scale
        )
        sides_raw = str(p.get("sides") or p.get("side") or "both").strip().lower()
        sides = sides_raw if sides_raw in ("top", "bottom", "both") else "both"
        _add_if_unique(
            MountingHole(
                hole_id=str(p.get("id") or comp or f"mh_pad_{idx}"),
                x=x,
                y=y,
                drill_mm=drill_mm,
                pad_diameter_mm=max(pw, ph, drill_mm),
                head_diameter_mm=max(head_d, drill_mm + 0.5),
                screw_size=sz_label,
                net=str(p.get("net") or "").strip(),
                plated=not is_npth_flag and max(pw, ph) > drill_mm + 0.05,
                sides=sides,
                comp=comp,
                source="auto_pad",
            )
        )

    return holes


def _parse_all_pads_for_mechanical(raw: dict[str, Any], scale: float) -> list[Pad]:
    raw_pads = raw.get("pads") or []
    if isinstance(raw_pads, dict) and isinstance(raw_pads.get("result"), list):
        raw_pads = raw_pads["result"]
    out: list[Pad] = []
    for idx, p in enumerate(raw_pads if isinstance(raw_pads, list) else []):
        if not isinstance(p, dict):
            continue
        x = _to_float(_first_present(p, ("x", "centerX", "cx"))) * scale
        y = _to_float(_first_present(p, ("y", "centerY", "cy"))) * scale
        pw, ph, is_th = _extract_pad_dims(p, scale)
        rot = _to_float(_first_present(p, ("rotation", "angle", "rot")), 0.0)
        raw_shape = _first_present(p, ("shape", "padShape", "pad_shape"))
        if raw_shape is None and isinstance(p.get("pad"), list) and p["pad"]:
            raw_shape = p["pad"][0]
        shape = str(raw_shape or "").strip().lower()
        out.append(
            Pad(
                pad_id=str(p.get("id") or f"pad_{idx}"),
                net=str(p.get("net") or "").strip(),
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
            )
        )
    return out


def check_mounting_hole_screw_head_clearance(
    raw: dict[str, Any],
    segments: list[Segment],
    scale: float,
    config: CheckConfig,
    vias: list[Via] | None = None,
    pours: list[Pour] | None = None,
) -> tuple[list[Finding], int]:
    """Check clearance from tightened screw head / washer envelope to pads, outer traces, vias, pours & bodies."""
    mounting_holes = parse_mounting_holes(raw, scale, config)
    if not mounting_holes:
        return [], 0

    all_pads = _parse_all_pads_for_mechanical(raw, scale)
    findings: list[Finding] = []
    pad_clr = config.screw_head_pad_clearance_mm
    trace_clr = config.screw_head_trace_clearance_mm

    # Optional component courtyards / bodies (with rotation)
    raw_comps = raw.get("components") or raw.get("footprints") or []
    if isinstance(raw_comps, dict) and isinstance(raw_comps.get("result"), list):
        raw_comps = raw_comps["result"]
    comp_boxes: list[tuple[str, str, float, float, float, float, float]] = []
    for idx, c in enumerate(raw_comps if isinstance(raw_comps, list) else []):
        if not isinstance(c, dict):
            continue
        ref = str(c.get("ref") or c.get("designator") or c.get("id") or f"comp_{idx}").strip()
        side = _outer_layer_side(_norm_layer(c.get("layer") or c.get("side") or "Top"))
        rot = _to_float(_first_present(c, ("rotation", "angle", "rot")), 0.0)
        bbox = c.get("bbox") or c.get("courtyard")
        if isinstance(bbox, list) and len(bbox) == 4:
            x0, y0, x1, y1 = [_to_float(v) * scale for v in bbox]
            comp_boxes.append((ref, side, 0.5 * (x0 + x1), 0.5 * (y0 + y1), abs(x1 - x0), abs(y1 - y0), rot))
        elif c.get("width") is not None and c.get("height") is not None:
            cx = _to_float(_first_present(c, ("x", "centerX", "cx"))) * scale
            cy = _to_float(_first_present(c, ("y", "centerY", "cy"))) * scale
            cw = _to_float(_first_present(c, ("width", "w"))) * scale
            ch = _to_float(_first_present(c, ("height", "h"))) * scale
            if cw > 0 and ch > 0:
                comp_boxes.append((ref, side, cx, cy, cw, ch, rot))

    for mh in mounting_holes:
        head_r = mh.head_diameter_mm * 0.5
        active_sides = {"top", "bottom"} if mh.sides == "both" else {mh.sides}
        self_ring_r = max(mh.pad_diameter_mm * 0.5, mh.drill_mm * 0.5) + 0.5

        # 1. Check exposed pads on active outer side(s)
        for p in all_pads:
            # Skip mounting hole's own pad or built-in grounding ring pads
            c_dist = math.hypot(p.x - mh.x, p.y - mh.y)
            if c_dist < 0.25:
                continue
            if mh.comp and p.comp == mh.comp and c_dist <= self_ring_r:
                continue
            p_side = "both" if p.is_through_hole else _outer_layer_side(p.layer)
            if p_side == "inner":
                continue
            if p_side != "both" and p_side not in active_sides:
                continue
            # Quick bbox reject
            hx, hy = _pad_aabb_half_extents(p)
            if (
                abs(mh.x - p.x) > hx + head_r + pad_clr + 0.05
                or abs(mh.y - p.y) > hy + head_r + pad_clr + 0.05
            ):
                continue
            edge_gap = _circle_to_pad_edge_dist(mh.x, mh.y, head_r, p)
            if edge_gap >= pad_clr - EPS:
                continue
            pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
            same_net = bool(mh.net and p.net and mh.net == p.net)
            if edge_gap <= EPS:
                sev = "ERROR"
                kind = "screw_head_pad_collision"
                msg = (
                    f"Pad {pad_label} (net {p.net or 'UNASSIGNED'}) physically overlaps "
                    f"{mh.screw_size} mounting hole {mh.hole_id} screw head "
                    f"(drill={mh.drill_mm:.2f} mm, head Ø={mh.head_diameter_mm:.2f} mm, "
                    f"clearance={edge_gap:.3f} mm <= 0; tightening screw will crush/short pad)"
                )
            elif same_net:
                sev = "WARN"
                kind = "screw_head_same_net_pad_tight"
                msg = (
                    f"Same-net pad {pad_label} (net {p.net}) is {edge_gap:.3f} mm from "
                    f"{mh.screw_size} mounting hole {mh.hole_id} screw head "
                    f"(head Ø={mh.head_diameter_mm:.2f} mm, recommended >= {pad_clr:.2f} mm for mechanical torque safety)"
                )
            else:
                sev = "ERROR"
                kind = "screw_head_pad_clearance"
                msg = (
                    f"Pad {pad_label} (net {p.net or 'UNASSIGNED'}) is only {edge_gap:.3f} mm from "
                    f"{mh.screw_size} mounting hole {mh.hole_id} screw head "
                    f"(head Ø={mh.head_diameter_mm:.2f} mm, min clearance {pad_clr:.2f} mm)"
                )
            findings.append(
                Finding(
                    check="mounting_hole_screw_head_clearance",
                    severity=sev,
                    net=p.net or mh.net or "MECHANICAL",
                    layer=p.layer,
                    message=msg,
                    coords_mm=[_round_pt(mh.x, mh.y), _round_pt(p.x, p.y)],
                    details={
                        "kind": kind,
                        "mounting_hole_id": mh.hole_id,
                        "screw_size": mh.screw_size,
                        "drill_mm": round(mh.drill_mm, 3),
                        "head_diameter_mm": round(mh.head_diameter_mm, 3),
                        "pad_id": p.pad_id,
                        "pad_label": pad_label,
                        "pad_net": p.net,
                        "hole_net": mh.net,
                        "clearance_to_head_mm": round(edge_gap, 4),
                        "threshold_mm": pad_clr,
                    },
                )
            )

        # 2. Check outer-layer copper traces on active side(s)
        for seg in segments:
            if mh.net and seg.net == mh.net:
                continue
            s_side = _outer_layer_side(seg.layer)
            if s_side not in active_sides:
                continue
            min_x = min(seg.sx, seg.ex) - seg.width * 0.5
            max_x = max(seg.sx, seg.ex) + seg.width * 0.5
            min_y = min(seg.sy, seg.ey) - seg.width * 0.5
            max_y = max(seg.sy, seg.ey) + seg.width * 0.5
            reach = head_r + trace_clr + 0.05
            if mh.x < min_x - reach or mh.x > max_x + reach or mh.y < min_y - reach or mh.y > max_y + reach:
                continue
            d_center = _point_to_seg_dist(mh.x, mh.y, seg.sx, seg.sy, seg.ex, seg.ey)
            edge_gap = d_center - seg.width * 0.5 - head_r
            if edge_gap >= trace_clr - EPS:
                continue
            if edge_gap <= EPS:
                sev = "ERROR"
                kind = "screw_head_trace_under_head"
                msg = (
                    f"Outer-layer trace {seg.seg_id} (net {seg.net}, {seg.layer}) runs under "
                    f"{mh.screw_size} mounting hole {mh.hole_id} screw head "
                    f"(head Ø={mh.head_diameter_mm:.2f} mm, clearance={edge_gap:.3f} mm <= 0; "
                    f"screw head may abrade solder mask and short trace)"
                )
            else:
                sev = "WARN"
                kind = "screw_head_trace_tight"
                msg = (
                    f"Outer-layer trace {seg.seg_id} (net {seg.net}, {seg.layer}) is {edge_gap:.3f} mm from "
                    f"{mh.screw_size} mounting hole {mh.hole_id} screw head "
                    f"(head Ø={mh.head_diameter_mm:.2f} mm, min {trace_clr:.2f} mm)"
                )
            findings.append(
                Finding(
                    check="mounting_hole_screw_head_clearance",
                    severity=sev,
                    net=seg.net,
                    layer=seg.layer,
                    message=msg,
                    coords_mm=[_round_pt(mh.x, mh.y), _round_pt(0.5 * (seg.sx + seg.ex), 0.5 * (seg.sy + seg.ey))],
                    details={
                        "kind": kind,
                        "mounting_hole_id": mh.hole_id,
                        "screw_size": mh.screw_size,
                        "drill_mm": round(mh.drill_mm, 3),
                        "head_diameter_mm": round(mh.head_diameter_mm, 3),
                        "segment_id": seg.seg_id,
                        "clearance_to_head_mm": round(edge_gap, 4),
                        "threshold_mm": trace_clr,
                    },
                )
            )

        # 3. Check vias under screw head / washer on active side(s)
        ground_ring_r = max(mh.pad_diameter_mm * 0.5, mh.drill_mm * 0.5) + 1.0
        for v in vias or ():
            c_dist = math.hypot(v.x - mh.x, v.y - mh.y)
            if c_dist < 0.25:
                continue
            edge_gap = c_dist - v.diameter * 0.5 - head_r
            if edge_gap > EPS:
                continue
            same_net = bool(mh.net and v.net and mh.net == v.net)
            if same_net:
                # Exempt same-net GND stitching vias inside an intentional plated grounding ring
                if mh.plated and c_dist <= ground_ring_r:
                    continue
                if v.tented is True:
                    continue
                sev = "WARN"
                kind = "screw_head_same_net_via_under_head"
                msg = (
                    f"Same-net non-tented via {v.via_id} (net {v.net}) sits under "
                    f"{mh.screw_size} mounting hole {mh.hole_id} screw head outside grounding ring "
                    f"(head Ø={mh.head_diameter_mm:.2f} mm, clearance={edge_gap:.3f} mm)"
                )
            else:
                sev = "ERROR"
                kind = "screw_head_via_under_head"
                msg = (
                    f"Foreign-net via {v.via_id} (net {v.net or 'UNASSIGNED'}) sits under "
                    f"{mh.screw_size} mounting hole {mh.hole_id} screw head "
                    f"(head Ø={mh.head_diameter_mm:.2f} mm, clearance={edge_gap:.3f} mm <= 0; "
                    f"screw head may crush/short via)"
                )
            findings.append(
                Finding(
                    check="mounting_hole_screw_head_clearance",
                    severity=sev,
                    net=v.net or mh.net or "MECHANICAL",
                    layer=v.layer_span,
                    message=msg,
                    coords_mm=[_round_pt(mh.x, mh.y), _round_pt(v.x, v.y)],
                    details={
                        "kind": kind,
                        "mounting_hole_id": mh.hole_id,
                        "screw_size": mh.screw_size,
                        "head_diameter_mm": round(mh.head_diameter_mm, 3),
                        "via_id": v.via_id,
                        "via_net": v.net,
                        "hole_net": mh.net,
                        "clearance_to_head_mm": round(edge_gap, 4),
                    },
                )
            )

        # 4. Check foreign-net copper pours overlapping screw head / washer zone
        for pr in pours or ():
            p_side = _outer_layer_side(pr.layer)
            if p_side not in active_sides:
                continue
            if mh.net and pr.net and mh.net == pr.net:
                continue
            if not _circle_overlaps_pour(mh.x, mh.y, head_r, pr):
                continue
            findings.append(
                Finding(
                    check="mounting_hole_screw_head_clearance",
                    severity="ERROR",
                    net=pr.net or mh.net or "MECHANICAL",
                    layer=pr.layer,
                    message=(
                        f"Copper pour {pr.pour_id} (net {pr.net or 'UNASSIGNED'}, {pr.layer}) overlaps "
                        f"{mh.screw_size} mounting hole {mh.hole_id} screw head zone "
                        f"(head Ø={mh.head_diameter_mm:.2f} mm; pull pour back from screw head)"
                    ),
                    coords_mm=[_round_pt(mh.x, mh.y)],
                    details={
                        "kind": "screw_head_pour_overlap",
                        "mounting_hole_id": mh.hole_id,
                        "screw_size": mh.screw_size,
                        "head_diameter_mm": round(mh.head_diameter_mm, 3),
                        "pour_id": pr.pour_id,
                        "pour_net": pr.net,
                        "hole_net": mh.net,
                    },
                )
            )

        # 5. Check optional component bodies/courtyards on active side(s) (with rotation)
        for ref, c_side, cx, cy, cw, ch, c_rot in comp_boxes:
            if mh.comp and ref == mh.comp:
                continue
            if _MOUNTING_HOLE_REF_RE.search(ref) and math.hypot(cx - mh.x, cy - mh.y) < 0.5:
                continue
            if c_side not in active_sides and c_side != "both":
                continue
            edge_gap = _circle_to_rect_edge_dist(mh.x, mh.y, head_r, cx, cy, cw, ch, rotation=c_rot)
            if edge_gap >= pad_clr - EPS:
                continue
            sev = "ERROR" if edge_gap <= EPS else "WARN"
            kind = "screw_head_component_collision" if edge_gap <= EPS else "screw_head_component_tight"
            findings.append(
                Finding(
                    check="mounting_hole_screw_head_clearance",
                    severity=sev,
                    net="MECHANICAL",
                    layer=c_side,
                    message=(
                        f"Component body {ref} ({c_side}) {'overlaps' if edge_gap <= EPS else f'is {edge_gap:.3f} mm from'} "
                        f"{mh.screw_size} mounting hole {mh.hole_id} screw head "
                        f"(head Ø={mh.head_diameter_mm:.2f} mm, clearance={edge_gap:.3f} mm)"
                    ),
                    coords_mm=[_round_pt(mh.x, mh.y), _round_pt(cx, cy)],
                    details={
                        "kind": kind,
                        "mounting_hole_id": mh.hole_id,
                        "screw_size": mh.screw_size,
                        "head_diameter_mm": round(mh.head_diameter_mm, 3),
                        "component": ref,
                        "clearance_to_head_mm": round(edge_gap, 4),
                        "threshold_mm": pad_clr,
                    },
                )
            )

    return findings, len(mounting_holes)


def _seg_to_poly_edge_dist(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    poly: tuple[tuple[float, float], ...],
) -> float:
    if _segment_intersects_polygon_edge(ax, ay, bx, by, poly, EPS):
        return 0.0
    best = min(
        _point_to_polygon_edge_dist(ax, ay, poly),
        _point_to_polygon_edge_dist(bx, by, poly),
    )
    for px, py in poly:
        d = _point_to_seg_dist(px, py, ax, ay, bx, by)
        if d < best:
            best = d
    return best


def check_trace_to_board_edge_and_slot_clearance(
    segments: list[Segment],
    vias: list[Via],
    pads: list[Pad],
    pours: list[Pour],
    board_geom: BoardGeometry,
    config: CheckConfig,
) -> list[Finding]:
    """Check copper tracks, vias, and pours against board outline (>=0.25 mm) and NPTH cutouts (>=0.20 mm)."""
    findings: list[Finding] = []
    outline = board_geom.outline_polygon
    cutouts = board_geom.cutouts
    cutout_plated = board_geom.cutout_plated

    if (outline is None or len(outline) < 3) and not cutouts:
        return []

    exempt_pads = [p for p in pads if p.castellated]

    def _near_castellated(x: float, y: float, margin: float = 0.5) -> bool:
        for ep in exempt_pads:
            if math.hypot(x - ep.x, y - ep.y) <= max(ep.width, ep.height) * 0.5 + margin:
                return True
        return False

    # 1. Board outline clearance (>= 0.25 mm)
    if outline is not None and len(outline) >= 3:
        min_edge = 0.25
        for s in segments:
            if _near_castellated(s.sx, s.sy) or _near_castellated(s.ex, s.ey):
                continue
            gap = _seg_to_poly_edge_dist(s.sx, s.sy, s.ex, s.ey, outline) - s.width * 0.5
            if gap + EPS < min_edge:
                findings.append(
                    Finding(
                        check="trace_to_board_edge_and_slot_clearance",
                        severity="ERROR",
                        net=s.net,
                        layer=s.layer,
                        message=(
                            f"Trace {s.seg_id} (net {s.net}) clearance to board edge {gap:.3f} mm "
                            f"< {min_edge:.2f} mm"
                        ),
                        coords_mm=[_round_pt(0.5 * (s.sx + s.ex), 0.5 * (s.sy + s.ey))],
                        details={
                            "kind": "trace_to_board_edge",
                            "segment_id": s.seg_id,
                            "gap_mm": round(gap, 4),
                            "threshold_mm": min_edge,
                        },
                    )
                )
        for v in vias:
            if _near_castellated(v.x, v.y):
                continue
            gap = _point_to_polygon_edge_dist(v.x, v.y, outline) - v.diameter * 0.5
            if gap + EPS < min_edge:
                findings.append(
                    Finding(
                        check="trace_to_board_edge_and_slot_clearance",
                        severity="ERROR",
                        net=v.net,
                        layer=v.layer_span,
                        message=(
                            f"Via {v.via_id} (net {v.net}) clearance to board edge {gap:.3f} mm "
                            f"< {min_edge:.2f} mm"
                        ),
                        coords_mm=[_round_pt(v.x, v.y)],
                        details={
                            "kind": "via_to_board_edge",
                            "via_id": v.via_id,
                            "gap_mm": round(gap, 4),
                            "threshold_mm": min_edge,
                        },
                    )
                )
        for pr in pours:
            poly = pr.polygon
            if poly is None and pr.bbox is not None:
                x0, y0, x1, y1 = pr.bbox
                poly = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
            if poly is None or len(poly) < 3:
                continue
            min_gap = min(_point_to_polygon_edge_dist(px, py, outline) for px, py in poly)
            if min_gap + EPS < min_edge:
                findings.append(
                    Finding(
                        check="trace_to_board_edge_and_slot_clearance",
                        severity="ERROR",
                        net=pr.net,
                        layer=pr.layer,
                        message=(
                            f"Pour {pr.pour_id} (net {pr.net}) clearance to board edge {min_gap:.3f} mm "
                            f"< {min_edge:.2f} mm"
                        ),
                        coords_mm=[_round_pt(poly[0][0], poly[0][1])],
                        details={
                            "kind": "pour_to_board_edge",
                            "pour_id": pr.pour_id,
                            "gap_mm": round(min_gap, 4),
                            "threshold_mm": min_edge,
                        },
                    )
                )

    # 2. Internal NPTH cutout/slot clearance (>= 0.20 mm)
    min_slot = 0.20
    for cidx, cut in enumerate(cutouts):
        if len(cut) < 3:
            continue
        if cidx < len(cutout_plated) and cutout_plated[cidx]:
            continue
        for s in segments:
            gap = _seg_to_poly_edge_dist(s.sx, s.sy, s.ex, s.ey, cut) - s.width * 0.5
            if gap + EPS < min_slot:
                findings.append(
                    Finding(
                        check="trace_to_board_edge_and_slot_clearance",
                        severity="ERROR",
                        net=s.net,
                        layer=s.layer,
                        message=(
                            f"Trace {s.seg_id} (net {s.net}) clearance to NPTH cutout #{cidx} {gap:.3f} mm "
                            f"< {min_slot:.2f} mm"
                        ),
                        coords_mm=[_round_pt(0.5 * (s.sx + s.ex), 0.5 * (s.sy + s.ey))],
                        details={
                            "kind": "trace_to_cutout",
                            "cutout_index": cidx,
                            "segment_id": s.seg_id,
                            "gap_mm": round(gap, 4),
                            "threshold_mm": min_slot,
                        },
                    )
                )
        for v in vias:
            gap = _point_to_polygon_edge_dist(v.x, v.y, cut) - v.diameter * 0.5
            if gap + EPS < min_slot:
                findings.append(
                    Finding(
                        check="trace_to_board_edge_and_slot_clearance",
                        severity="ERROR",
                        net=v.net,
                        layer=v.layer_span,
                        message=(
                            f"Via {v.via_id} (net {v.net}) clearance to NPTH cutout #{cidx} {gap:.3f} mm "
                            f"< {min_slot:.2f} mm"
                        ),
                        coords_mm=[_round_pt(v.x, v.y)],
                        details={
                            "kind": "via_to_cutout",
                            "cutout_index": cidx,
                            "via_id": v.via_id,
                            "gap_mm": round(gap, 4),
                            "threshold_mm": min_slot,
                        },
                    )
                )
        for pr in pours:
            poly = pr.polygon
            if poly is None and pr.bbox is not None:
                x0, y0, x1, y1 = pr.bbox
                poly = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
            if poly is None or len(poly) < 3:
                continue
            min_gap = float("inf")
            for i in range(len(poly)):
                ax, ay = poly[i]
                bx, by = poly[(i + 1) % len(poly)]
                d = _seg_to_poly_edge_dist(ax, ay, bx, by, cut)
                if d < min_gap:
                    min_gap = d
            if min_gap + EPS < min_slot:
                findings.append(
                    Finding(
                        check="trace_to_board_edge_and_slot_clearance",
                        severity="ERROR",
                        net=pr.net,
                        layer=pr.layer,
                        message=(
                            f"Pour {pr.pour_id} (net {pr.net}) clearance to NPTH cutout #{cidx} {min_gap:.3f} mm "
                            f"< {min_slot:.2f} mm"
                        ),
                        coords_mm=[_round_pt(cut[0][0], cut[0][1])],
                        details={
                            "kind": "pour_to_cutout",
                            "cutout_index": cidx,
                            "pour_id": pr.pour_id,
                            "gap_mm": round(min_gap, 4),
                            "threshold_mm": min_slot,
                        },
                    )
                )
    return findings
