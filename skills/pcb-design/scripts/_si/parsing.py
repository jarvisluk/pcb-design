"""EDA-agnostic PCB JSON board, stackup, and Part-1/Part-2 model parsing."""

from __future__ import annotations

import json
import math
import re
import statistics
import warnings
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from .geometry import bbox_to_polygon, point_to_point_distance, polygon_bbox
from .models import (
    BoardData,
    Component,
    Cutout,
    DiffPair,
    MIL_TO_MM,
    Pad,
    Point,
    Polygon,
    Pour,
    StackupLayer,
    Track,
    Via,
    _P2BoardData,
    _P2DiffPair,
    _P2Pad,
    _P2StackupLayer,
    _P2TrackSegment,
    _P2Via,
    canonical_layer_name,
    is_ground_net,
    is_power_net,
)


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
    units_raw = str(raw.get("units", raw.get("unit", "auto"))).strip().lower()
    if units_raw in ("mm", "millimeter", "millimeters"):
        return ("mm", 1.0)
    if units_raw in ("mil", "mils"):
        return ("mil", MIL_TO_MM)
    if units_raw in ("in", "inch", "inches"):
        return ("in", 25.4)

    # Auto-detect: if max absolute coordinate > 1000, assume mil
    max_coord = 0.0

    def _scan_num(v: Any) -> None:
        nonlocal max_coord
        if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v):
            max_coord = max(max_coord, abs(float(v)))

    def _scan_point(p: Any) -> None:
        if isinstance(p, (list, tuple)) and len(p) >= 2:
            _scan_num(p[0])
            _scan_num(p[1])
        elif isinstance(p, dict):
            _scan_num(p.get("x"))
            _scan_num(p.get("y"))

    for key in ("tracks", "lines"):
        for item in raw.get(key) or []:
            if not isinstance(item, dict):
                continue
            for k in ("sx", "sy", "ex", "ey", "x1", "y1", "x2", "y2"):
                _scan_num(item.get(k))
            for k in ("start", "end"):
                _scan_point(item.get(k))

    for key in ("vias", "pads", "components", "footprints"):
        for item in raw.get(key) or []:
            if not isinstance(item, dict):
                continue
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
            _scan_point(p)

    for key in ("pours", "planes"):
        for item in raw.get(key) or []:
            if not isinstance(item, dict):
                continue
            if "bbox" in item and isinstance(item["bbox"], (list, tuple)):
                for v in item["bbox"]:
                    _scan_num(v)
            if "polygon" in item and isinstance(item["polygon"], list):
                for p in item["polygon"]:
                    _scan_point(p)
            if "polygons" in item and isinstance(item["polygons"], list):
                for ring in item["polygons"]:
                    if isinstance(ring, list):
                        for p in ring:
                            _scan_point(p)
            for void_key in ("voids", "holes"):
                for raw_void in item.get(void_key) or []:
                    if isinstance(raw_void, dict) and "bbox" in raw_void:
                        for v in raw_void["bbox"]:
                            _scan_num(v)
                    elif isinstance(raw_void, list) and len(raw_void) == 4 and all(isinstance(v, (int, float)) for v in raw_void):
                        for v in raw_void:
                            _scan_num(v)
                    elif isinstance(raw_void, list):
                        for p in raw_void:
                            _scan_point(p)

    for key in ("cutouts", "slots"):
        for item in raw.get(key) or []:
            if isinstance(item, dict):
                if "bbox" in item and isinstance(item["bbox"], (list, tuple)):
                    for v in item["bbox"]:
                        _scan_num(v)
                elif "polygon" in item and isinstance(item["polygon"], list):
                    for p in item["polygon"]:
                        _scan_point(p)
            elif isinstance(item, list) and len(item) == 4 and all(isinstance(v, (int, float)) for v in item):
                for v in item:
                    _scan_num(v)
            elif isinstance(item, list):
                for p in item:
                    _scan_point(p)

    if max_coord > 1000.0:
        return ("auto->mil", MIL_TO_MM)
    return ("auto->mm", 1.0)


_NON_COPPER_STACKUP_TYPES = frozenset(
    {"dielectric", "core", "prepreg", "substrate", "soldermask", "silkscreen", "paste", "mask"}
)


def _extract_stackup_list(raw_stackup: Any) -> List[Dict[str, Any]]:
    """Normalize stackup payload (list or dict wrapper) into a list of layer dicts."""
    if raw_stackup is None:
        return []
    items: Any = None
    if isinstance(raw_stackup, list):
        items = raw_stackup
    elif isinstance(raw_stackup, dict):
        for key in ("layers", "stackup", "copper_layers"):
            cand = raw_stackup.get(key)
            if isinstance(cand, list):
                items = cand
                break
    if not isinstance(items, list):
        return []
    return [item for item in items if isinstance(item, dict)]


def _count_copper_layers(raw_list: Sequence[Dict[str, Any]]) -> int:
    return sum(
        1
        for item in raw_list
        if str(item.get("type", item.get("layer_type", "signal"))).strip().lower()
        not in _NON_COPPER_STACKUP_TYPES
    )


def _estimate_copper_layer_count(raw: Dict[str, Any]) -> Optional[int]:
    raw_list = _extract_stackup_list(raw.get("stackup"))
    if raw_list:
        copper_count = _count_copper_layers(raw_list)
        return copper_count if copper_count > 0 else len(raw_list)
    seen: Set[str] = set()
    for key in ("tracks", "lines", "pads", "pours", "planes", "components", "footprints", "cutouts", "slots"):
        for item in raw.get(key) or []:
            if isinstance(item, dict) and item.get("layer"):
                seen.add(str(item["layer"]).strip().lower())
    for item in raw.get("vias") or []:
        if not isinstance(item, dict):
            continue
        for k in ("start_layer", "end_layer"):
            if item.get(k):
                seen.add(str(item[k]).strip().lower())
    if not seen:
        return None
    inner_tokens = (
        "in1", "in1.cu", "inner1", "in2", "in2.cu", "inner2",
        "in3", "in3.cu", "inner3", "in4", "in4.cu", "inner4",
        "l3", "layer3", "l4", "layer4", "l5", "layer5", "l6", "layer6",
    )
    if any(s in inner_tokens for s in seen):
        return None
    if len(seen) <= 2:
        return len(seen)
    return None


def _infer_stackup(
    raw: Dict[str, Any],
    pours: Sequence[Pour],
    tracks: Sequence[Track],
    stackup_warnings: Optional[List[str]] = None,
) -> List[StackupLayer]:
    raw_stackup = raw.get("stackup")
    raw_list = _extract_stackup_list(raw_stackup)
    if raw_stackup is not None and not raw_list:
        msg = (
            "Stackup was provided but yielded no valid layer dicts after filtering; "
            "refusing to silently assume a valid 2-layer stackup."
        )
        warnings.warn(msg, UserWarning, stacklevel=2)
        if stackup_warnings is not None:
            stackup_warnings.append(msg)
    if raw_list:
        copper_count = _count_copper_layers(raw_list)
        if copper_count > 0 and copper_count % 2 == 1:
            msg = (
                f"Stackup has an odd copper layer count ({copper_count}); "
                "verify stackup layer definitions."
            )
            warnings.warn(msg, UserWarning, stacklevel=2)
            if stackup_warnings is not None:
                stackup_warnings.append(msg)
        layers: List[StackupLayer] = []
        # Pre-pass for z_mm and dielectric_below_mm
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
            name = canonical_layer_name(item.get("name", f"L{idx + 1}"), total_layers=n)
            ltype = str(item.get("type", "signal")).strip().lower()
            if ltype not in ("signal", "plane", "mixed"):
                ltype = "plane" if ("plane" in ltype or "gnd" in ltype or "pwr" in ltype) else "signal"
            er_raw = item.get("er", 4.2)
            above = below_list[idx - 1] if idx > 0 else None
            net = item.get("net")
            thick_raw = item.get("thickness_mm")
            if thick_raw is None:
                thick_raw = item.get("copper_thickness_mm", 0.0)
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
                    thickness_mm=float(thick_raw) if thick_raw is not None else 0.0,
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


def _extract_net_speed_tiers(raw: Dict[str, Any]) -> Dict[str, str]:
    """Collect explicit manifest/netclass speed-tier overrides keyed by net name."""
    tiers: Dict[str, str] = {}
    for key in ("net_speed_tiers", "net_tiers"):
        mapping = raw.get(key)
        if isinstance(mapping, dict):
            for net_name, val in mapping.items():
                if net_name and isinstance(val, str) and val.strip():
                    tiers[str(net_name).strip()] = val.strip()
    for key in ("netclasses", "net_classes"):
        nc_map = raw.get(key)
        if not isinstance(nc_map, dict):
            continue
        for k, v in nc_map.items():
            if isinstance(v, str) and v.strip():
                # Mapping: net_name -> class_name (e.g. "USB_DP": "USB2_FS")
                tiers[str(k).strip()] = v.strip()
            elif isinstance(v, dict):
                tier_val = v.get("speed_tier") or v.get("tier") or v.get("class")
                if isinstance(v.get("nets"), list) and tier_val:
                    # Mapping: class_name -> {"nets": [...], "speed_tier": ...}
                    for net_name in v["nets"]:
                        if net_name:
                            tiers[str(net_name).strip()] = str(tier_val).strip()
                elif isinstance(tier_val, str) and tier_val.strip():
                    # Mapping: net_name -> {"speed_tier": ...}
                    tiers[str(k).strip()] = tier_val.strip()
    return tiers


def parse_board(raw: Dict[str, Any]) -> BoardData:
    units_input, scale = _detect_unit_scale(raw)
    total_layers = _estimate_copper_layer_count(raw)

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
                layer=canonical_layer_name(str(item.get("layer", "Top")), total_layers=total_layers),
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
        antipad_explicit = False
        if antipad_raw is not None:
            antipad_mm = float(antipad_raw)
            antipad_explicit = True
        elif item.get("antipad") is not None:
            antipad_mm = float(item["antipad"]) * scale
            antipad_explicit = True
        else:
            antipad_mm = max(d_mm + 0.30, hole_mm + 0.50)

        has_nfp_raw = item.get("has_nfp")
        has_nfp = bool(has_nfp_raw) if has_nfp_raw is not None else None
        via_fill = str(item.get("via_fill", "") or "").strip().lower()
        bd_raw = item.get("backdrill_depth_mm")
        backdrill_depth_mm = float(bd_raw) if bd_raw is not None else None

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
                start_layer=canonical_layer_name(start_l, total_layers=total_layers) if start_l else None,
                end_layer=canonical_layer_name(end_l, total_layers=total_layers) if end_l else None,
                antipad_explicit=antipad_explicit,
                has_nfp=has_nfp,
                via_fill=via_fill,
                backdrill_depth_mm=backdrill_depth_mm,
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
                layer=canonical_layer_name(str(item.get("layer", "Top")), total_layers=total_layers),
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
        pos = (
            item.get("pos")
            or item.get("pos_net")
            or item.get("posNet")
            or item.get("positiveNet")
            or item.get("p")
            or ""
        )
        neg = (
            item.get("neg")
            or item.get("neg_net")
            or item.get("negNet")
            or item.get("negativeNet")
            or item.get("n")
            or ""
        )
        dr_val: Optional[float] = None
        for k in ("data_rate_gbps", "dataRateGbps", "rate_gbps", "speed_gbps", "bitrate_gbps", "gbps"):
            if item.get(k) is not None:
                try:
                    dr_val = float(item[k])
                except (TypeError, ValueError):
                    dr_val = None
                break
        bus_group = str(item.get("bus_group") or item.get("busGroup") or item.get("group") or "").strip()
        diff_pairs.append(
            DiffPair(
                name=str(item.get("name", f"DP{idx}")),
                pos_net=str(pos),
                neg_net=str(neg),
                width_mm=float(item["width_mm"]) if item.get("width_mm") is not None else None,
                spacing_mm=float(item["spacing_mm"]) if item.get("spacing_mm") is not None else None,
                interface=str(item.get("interface", "") or ""),
                speed_tier=str(item.get("speed_tier", "") or item.get("netclass", "") or ""),
                data_rate_gbps=dr_val,
                bus_group=bus_group,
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
                    layer=canonical_layer_name(str(item.get("layer", "In1.Cu")), total_layers=total_layers),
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
            layer_opt = canonical_layer_name(item["layer"], total_layers=total_layers) if item.get("layer") else None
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
        pkg = str(item.get("package") or item.get("footprint") or item.get("pkg") or "").strip()
        shielded_raw = item.get("shielded")
        shielded = bool(shielded_raw) if shielded_raw is not None else None
        ko_raw = item.get("keepout_layers")
        ko_layers: Tuple[str, ...] = ()
        if isinstance(ko_raw, (list, tuple)):
            ko_layers = tuple(
                canonical_layer_name(str(l), total_layers=total_layers)
                for l in ko_raw
                if str(l).strip()
            )
        elif isinstance(ko_raw, str) and ko_raw.strip():
            ko_layers = (canonical_layer_name(ko_raw.strip(), total_layers=total_layers),)
        components.append(
            Component(
                ref=ref,
                x=float(item.get("x", 0.0)) * scale,
                y=float(item.get("y", 0.0)) * scale,
                layer=canonical_layer_name(str(item.get("layer", "Top")), total_layers=total_layers),
                comp_type=str(item["type"]) if item.get("type") else None,
                value=str(item["value"]) if item.get("value") else None,
                nets=tuple(sorted(nets_set)),
                package=pkg,
                shielded=shielded,
                keepout_layers=ko_layers,
            )
        )

    stackup_warnings: List[str] = []
    stackup = _infer_stackup(raw, pours, tracks, stackup_warnings=stackup_warnings)
    net_speed_tiers = _extract_net_speed_tiers(raw)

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
        net_speed_tiers=net_speed_tiers,
        stackup_warnings=stackup_warnings,
    )


def load_board_json(path: str) -> BoardData:
    with open(path, "r", encoding="utf-8") as fh:
        raw = json.load(fh)
    return parse_board(raw)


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
            antipad_mm=float(v["antipad_mm"]) if v.get("antipad_mm") is not None else None,
            antipad_explicit=v.get("antipad_mm") is not None,
            has_nfp=bool(v["has_nfp"]) if v.get("has_nfp") is not None else None,
            via_fill=str(v.get("via_fill", "") or "").strip().lower(),
            backdrill_depth_mm=float(v["backdrill_depth_mm"]) if v.get("backdrill_depth_mm") is not None else None,
        )
        for v in data.get("vias", ())
    ]
    diff_pairs = [
        _P2DiffPair(
            pos_net=str(
                dp.get("pos_net")
                or dp.get("pos")
                or dp.get("posNet")
                or dp.get("positiveNet")
                or dp.get("p")
                or ""
            ),
            neg_net=str(
                dp.get("neg_net")
                or dp.get("neg")
                or dp.get("negNet")
                or dp.get("negativeNet")
                or dp.get("n")
                or ""
            ),
            name=str(dp.get("name", "")),
            interface=str(dp.get("interface", "")),
            speed_tier=str(dp.get("speed_tier", "") or dp.get("netclass", "") or ""),
            width_mm=float(dp["width_mm"]) if dp.get("width_mm") is not None else None,
            spacing_mm=float(dp["spacing_mm"]) if dp.get("spacing_mm") is not None else None,
            data_rate_gbps=float(dp["data_rate_gbps"]) if dp.get("data_rate_gbps") is not None else None,
            bus_group=str(dp.get("bus_group") or dp.get("busGroup") or dp.get("group") or "").strip(),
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
        net_speed_tiers=_extract_net_speed_tiers(data),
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
            antipad_mm=v.antipad_mm if v.antipad_explicit else None,
            antipad_explicit=v.antipad_explicit,
            has_nfp=v.has_nfp,
            via_fill=v.via_fill,
            backdrill_depth_mm=v.backdrill_depth_mm,
        )
        for v in board1.vias
    ]
    diff_pairs = [
        _P2DiffPair(
            name=dp.name,
            pos_net=dp.pos_net,
            neg_net=dp.neg_net,
            interface=dp.interface,
            speed_tier=dp.speed_tier,
            width_mm=dp.width_mm,
            spacing_mm=dp.spacing_mm,
            data_rate_gbps=dp.data_rate_gbps,
            bus_group=dp.bus_group,
        )
        for dp in board1.diff_pairs
    ]
    stackup = [
        _P2StackupLayer(
            name=lyr.name,
            z_mm=lyr.z_mm,
            thickness_mm=lyr.thickness_mm,
            dielectric_below_mm=lyr.dielectric_below_mm if lyr.dielectric_below_mm is not None else 0.0,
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
        net_speed_tiers=dict(board1.net_speed_tiers),
    )
