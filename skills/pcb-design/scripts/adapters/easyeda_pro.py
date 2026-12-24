#!/usr/bin/env python3
"""EasyEDA Pro (嘉立创 EDA 专业版) JSON normalizer for pcb-design audit scripts.

Zero third-party dependencies (Python 3 standard library only). Translates raw
EasyEDA Pro API JSON exports (in mil, with numeric layer IDs and array-encoded
pad specs) into the normalized JSON schema consumed by the EDA-agnostic audit
scripts (`pcb_geom_check.py`, `pcb_si_check.py`, `pcb_silkscreen_check.py`,
`pcb_antenna_check.py`, `pcb_sch_check.py`).

CLI examples:
  python3 scripts/adapters/easyeda_pro.py normalize-pcb raw_pcb.json -o board_export.json
  python3 scripts/adapters/easyeda_pro.py normalize-sch raw_sch.json --pcb-json board_export.json -o sch_export.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

MIL_TO_MM = 0.0254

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


def normalize_pcb_payload(raw: dict[str, Any], units: str = "mm") -> dict[str, Any]:
    raw = _unwrap_envelope(raw)
    tracks: list[dict[str, Any]] = []
    silk_lines: list[dict[str, Any]] = []
    outline_pts: list[list[float]] = []

    for ln in raw.get("lines") or raw.get("tracks") or []:
        layer_name = canonical_layer(ln.get("layer"))
        sx = _scale_val(_to_float(ln.get("sx", ln.get("startX", ln.get("x1")))), units)
        sy = _scale_val(_to_float(ln.get("sy", ln.get("startY", ln.get("y1")))), units)
        ex = _scale_val(_to_float(ln.get("ex", ln.get("endX", ln.get("x2")))), units)
        ey = _scale_val(_to_float(ln.get("ey", ln.get("endY", ln.get("y2")))), units)
        w = _scale_val(_to_float(ln.get("w", ln.get("lineWidth", ln.get("width")))), units)

        if layer_name in ("TopSilkLayer", "BottomSilkLayer"):
            silk_lines.append({"id": str(ln.get("id") or ""), "layer": layer_name, "sx": sx, "sy": sy, "ex": ex, "ey": ey, "width": w})
        elif layer_name == "BoardOutLine":
            outline_pts.append([sx, sy])
            outline_pts.append([ex, ey])
        else:
            net = str(ln.get("net") or "").strip()
            if net:
                tracks.append({"id": str(ln.get("id") or ""), "net": net, "layer": layer_name, "sx": sx, "sy": sy, "ex": ex, "ey": ey, "w": w})

    vias = [
        {
            "id": str(v.get("id") or ""),
            "net": str(v.get("net") or "").strip(),
            "x": _scale_val(_to_float(v.get("x")), units),
            "y": _scale_val(_to_float(v.get("y")), units),
            "d": _scale_val(_to_float(v.get("d", v.get("diameter"))), units),
            "hole": _scale_val(_to_float(v.get("hole", v.get("holeDiameter"))), units),
            "layer_span": str(v.get("viaType") or "through"),
        }
        for v in (raw.get("vias") or [])
        if str(v.get("net") or "").strip()
    ]

    pads: list[dict[str, Any]] = []
    mounting_holes: list[dict[str, Any]] = []
    comp_pad_bounds: dict[str, list[float]] = {}

    for raw_p in raw.get("pads") or []:
        pad = _parse_easyeda_pad(raw_p, units)
        pads.append(pad)
        hole_mm = pad["hole"] * (MIL_TO_MM if units == "mil" else 1.0)
        if hole_mm >= 2.0 and (not pad["net"] or pad["net"].upper() in ("GND", "SHIELD", "CHASSIS")):
            mounting_holes.append({"id": pad["id"], "x": pad["x"], "y": pad["y"], "drill": pad["hole"], "net": pad["net"]})
        if pad["comp"]:
            hx, hy = pad["w"] * 0.5, pad["h"] * 0.5
            b = comp_pad_bounds.get(pad["comp"])
            if b is None:
                comp_pad_bounds[pad["comp"]] = [pad["x"] - hx, pad["y"] - hy, pad["x"] + hx, pad["y"] + hy]
            else:
                b[0] = min(b[0], pad["x"] - hx)
                b[1] = min(b[1], pad["y"] - hy)
                b[2] = max(b[2], pad["x"] + hx)
                b[3] = max(b[3], pad["y"] + hy)

    pours: list[dict[str, Any]] = []
    for pr in raw.get("pours") or []:
        pts = [
            [_scale_val(_to_float(pt[0]), units), _scale_val(_to_float(pt[1]), units)]
            for pt in (pr.get("polygon") or [])
            if isinstance(pt, (list, tuple)) and len(pt) >= 2
        ]
        bbox = [min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts)] if pts else None
        pours.append({"id": str(pr.get("id") or ""), "net": str(pr.get("net") or "").strip(), "layer": canonical_layer(pr.get("layer")), "polygon": pts, "bbox": bbox})

    components: list[dict[str, Any]] = []
    for c in raw.get("components") or []:
        ref = str(c.get("ref") or "").strip()
        item: dict[str, Any] = {
            "ref": ref,
            "value": str(c.get("value") or "").strip(),
            "layer": canonical_layer(c.get("layer")),
            "x": _scale_val(_to_float(c.get("x")), units),
            "y": _scale_val(_to_float(c.get("y")), units),
            "rotation": round(_to_float(c.get("rotation"), 0.0) % 360.0, 2),
        }
        if ref in comp_pad_bounds:
            item["bbox"] = [round(v, 4) for v in comp_pad_bounds[ref]]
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
        diff_pairs.append(entry)

    board_outline = {"bbox": [min(p[0] for p in outline_pts), min(p[1] for p in outline_pts), max(p[0] for p in outline_pts), max(p[1] for p in outline_pts)]} if outline_pts else None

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
        "mounting_holes": mounting_holes,
        "board_outline": board_outline,
    }
    layer_count = _resolve_layer_count(raw, tracks, pads, pours)
    if layer_count is not None:
        result["layer_count"] = layer_count
    return result


def normalize_sch_payload(raw_sch: dict[str, Any], normalized_pcb: dict[str, Any] | None = None) -> dict[str, Any]:
    raw_sch = _unwrap_envelope(raw_sch)
    netlist: dict[str, list[str]] = {}
    for pin in raw_sch.get("sch_pins") or []:
        net = str(pin.get("net") or "").strip()
        comp = str(pin.get("comp") or "").strip()
        num = str(pin.get("num") or "").strip()
        if net and comp:
            netlist.setdefault(net, []).append(f"{comp}.{num}" if num else comp)

    result: dict[str, Any] = {
        "source": {"eda": "easyeda-pro"},
        "sch_components": raw_sch.get("sch_components") or [],
        "sch_pins": raw_sch.get("sch_pins") or [],
        "sch_wires": raw_sch.get("sch_wires") or [],
        "netlist": netlist,
    }
    if normalized_pcb:
        result["pcb_components"] = [{"ref": c["ref"], "x": c["x"], "y": c["y"], "layer": c["layer"]} for c in normalized_pcb.get("components") or [] if c.get("ref")]
        result["pcb_pads"] = [{"comp": p["comp"], "num": p["num"], "net": p["net"], "x": p["x"], "y": p["y"], "layer": p["layer"]} for p in normalized_pcb.get("pads") or [] if p.get("comp")]
    return result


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
    parser = argparse.ArgumentParser(description="EasyEDA Pro (嘉立创 EDA 专业版) JSON normalizer for pcb-design audit scripts.")
    sub = parser.add_subparsers(dest="command", required=True)
    p_pcb = sub.add_parser("normalize-pcb", help="Normalize raw EasyEDA Pro PCB JSON (mil) into pcb-design JSON")
    p_pcb.add_argument("input", help="Input raw PCB JSON file (or '-' for stdin)")
    p_pcb.add_argument("-o", "--output", default="-", help="Output JSON path (default: stdout)")
    p_pcb.add_argument("--units", choices=("mm", "mil"), default="mm", help="Output coordinate units (default: mm)")
    p_sch = sub.add_parser("normalize-sch", help="Normalize raw EasyEDA Pro Schematic JSON for pcb_sch_check.py")
    p_sch.add_argument("input", help="Input raw Schematic JSON file (or '-' for stdin)")
    p_sch.add_argument("--pcb-json", help="Optional normalized board_export.json to append PCB placement proximity")
    p_sch.add_argument("-o", "--output", default="-", help="Output JSON path (default: stdout)")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "normalize-pcb":
        _write_json(normalize_pcb_payload(_read_json(args.input), units=args.units), args.output)
        return 0
    if args.command == "normalize-sch":
        pcb = _read_json(args.pcb_json) if args.pcb_json else None
        _write_json(normalize_sch_payload(_read_json(args.input), normalized_pcb=pcb), args.output)
        return 0
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
