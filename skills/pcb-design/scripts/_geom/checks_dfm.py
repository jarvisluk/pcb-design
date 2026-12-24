"""DFM clearance, solder-mask bridge web, and QFN stencil window-pane checks."""

from __future__ import annotations

import math
import re
from collections import defaultdict
from typing import Any

from .geometry import (
    _obb_to_obb_gap,
    _pad_aabb_half_extents,
    _pad_local_coords,
    _point_to_seg_dist,
    _round_pt,
    _seg_to_seg_dist,
    _segments_intersect,
)
from .models import CheckConfig, Component, EPS, Finding, Pad, Pour, Segment

BGA_PKG_RE = re.compile(
    r"(?:^|[_ -])(?:BGA|FBGA|TFBGA|UFBGA|VFBGA|LFBGA|DSBGA|WLCSP|CSP|LGA|WLP)(?:$|[_ -]|\d)",
    re.IGNORECASE,
)

_MECH_REF_RE = re.compile(
    r"^(?:J|CN|CON|CONN|MH|H|MTG|MTH|SHD|SHIELD|ANT|SW|BT|BAT|USB|TP|TEST)\d*$",
    re.IGNORECASE,
)

_MECH_TYPE_RE = re.compile(
    r"(?:connector|shield|mechanical|mount|switch|battery|antenna|lug|tab|usb|jack|header)",
    re.IGNORECASE,
)


def _detect_copper_weight_oz(raw: dict[str, Any], config: CheckConfig) -> float:
    for k in ("copper_weight_oz", "copperWeightOz", "copper_oz", "copperOz"):
        val = raw.get(k)
        if val is not None:
            try:
                f = float(val)
                if f > 0:
                    return f
            except (TypeError, ValueError):
                pass
    return config.copper_weight_oz if config.copper_weight_oz > 0 else 1.0


def _detect_solder_mask_color(raw: dict[str, Any], config: CheckConfig) -> str:
    for k in ("solder_mask_color", "solderMaskColor", "mask_color", "maskColor"):
        val = raw.get(k)
        if val:
            return str(val).strip().lower()
    return config.solder_mask_color.strip().lower()


def _detect_layer_count(
    raw: dict[str, Any],
    segments: list[Segment],
    pads: list[Pad],
    pours: list[Pour] | None = None,
) -> int:
    for k in ("layer_count", "layerCount", "copper_layers", "copperLayers"):
        val = raw.get(k)
        if val is not None:
            try:
                n = int(val)
                if n >= 1:
                    return n
            except (TypeError, ValueError):
                pass
    raw_layers = raw.get("layers")
    if isinstance(raw_layers, list) and len(raw_layers) >= 1:
        return len(raw_layers)
    stackup = raw.get("stackup")
    if isinstance(stackup, dict):
        sl = stackup.get("layers") or stackup.get("copper_layers")
        if isinstance(sl, list) and len(sl) >= 1:
            return len(sl)
    elif isinstance(stackup, list) and len(stackup) >= 1:
        return len(stackup)

    seen: set[str] = set()
    for s in segments:
        if s.layer and s.layer != "UNKNOWN":
            seen.add(s.layer)
    for p in pads:
        if not p.is_through_hole and p.layer and p.layer != "UNKNOWN":
            seen.add(p.layer)
    for pr in pours or ():
        if pr.layer and pr.layer != "UNKNOWN":
            seen.add(pr.layer)
    return max(len(seen), 2)


def _detect_bga_comps(components: list[Component], pads: list[Pad]) -> set[str]:
    """Identify BGA/LGA/WLCSP component refs via package name or dense 2D pad grid."""
    bga_refs: set[str] = set()
    for c in components:
        if c.package and BGA_PKG_RE.search(c.package):
            bga_refs.add(c.ref)
        elif c.comp_type and BGA_PKG_RE.search(c.comp_type):
            bga_refs.add(c.ref)

    pads_by_comp: dict[str, list[Pad]] = defaultdict(list)
    for p in pads:
        if p.comp and not p.is_through_hole:
            pads_by_comp[p.comp].append(p)

    for ref, cpads in pads_by_comp.items():
        if ref in bga_refs or len(cpads) < 9:
            continue
        xs = sorted({round(p.x, 2) for p in cpads})
        ys = sorted({round(p.y, 2) for p in cpads})
        if len(xs) < 3 or len(ys) < 3:
            continue
        x_diffs = [xs[i + 1] - xs[i] for i in range(len(xs) - 1) if xs[i + 1] - xs[i] > 0.05]
        y_diffs = [ys[i + 1] - ys[i] for i in range(len(ys) - 1) if ys[i + 1] - ys[i] > 0.05]
        if x_diffs and y_diffs and min(x_diffs) <= 1.0 and min(y_diffs) <= 1.0:
            # Verify interior pads exist (grid, not perimeter QFN)
            min_x, max_x = xs[0], xs[-1]
            min_y, max_y = ys[0], ys[-1]
            interior = sum(
                1 for p in cpads if min_x + 0.2 < p.x < max_x - 0.2 and min_y + 0.2 < p.y < max_y - 0.2
            )
            if interior >= 1:
                bga_refs.add(ref)
    return bga_refs


def _is_exposed_thermal_pad(
    p: Pad,
    comp_by_ref: dict[str, Component],
    min_dim_mm: float = 1.5,
) -> bool:
    """Return True if `p` is an exposed SMD thermal pad (QFN/DFN/PowerPAD)."""
    if p.is_through_hole:
        return False
    if p.thermal is False:
        return False
    if max(p.width, p.height) < min_dim_mm or (p.width * p.height) < (min_dim_mm * min_dim_mm):
        return False
    if p.thermal is True:
        return True
    if p.comp:
        ref_s = p.comp.strip()
        if _MECH_REF_RE.match(ref_s):
            return False
        if re.match(r"^(?:C|R|L|FB|F|D|LED|TVS|ESD|J|P|CN|CON|SW|BTN|Y|X|TP)\d+$", ref_s, re.IGNORECASE):
            return False
    comp = comp_by_ref.get(p.comp)
    if comp is not None:
        if comp.comp_type and _MECH_TYPE_RE.search(comp.comp_type):
            return False
        if comp.package and _MECH_TYPE_RE.search(comp.package):
            return False
    return True


def _seg_to_pad_edge_dist(s: Segment, p: Pad) -> float:
    """Approximate signed edge-to-edge distance from segment `s` to pad `p`."""
    lsx, lsy = _pad_local_coords(s.sx, s.sy, p)
    lex, ley = _pad_local_coords(s.ex, s.ey, p)
    hw = p.width * 0.5
    hh = p.height * 0.5
    sw = s.width * 0.5

    if abs(lsx) <= hw and abs(lsy) <= hh:
        return -sw
    if abs(lex) <= hw and abs(ley) <= hh:
        return -sw

    corners = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]
    for i in range(4):
        ax, ay = corners[i]
        bx, by = corners[(i + 1) % 4]
        if _segments_intersect(
            Segment("_a", "", "", lsx, lsy, lex, ley, 0.0),
            Segment("_b", "", "", ax, ay, bx, by, 0.0),
        ):
            return -sw

    best = float("inf")
    for px, py in ((lsx, lsy), (lex, ley)):
        dx = max(abs(px) - hw, 0.0)
        dy = max(abs(py) - hh, 0.0)
        d = math.hypot(dx, dy)
        if d < best:
            best = d
    for cx, cy in corners:
        d = _point_to_seg_dist(cx, cy, lsx, lsy, lex, ley)
        if d < best:
            best = d
    return best - sw


def _pad_to_pad_edge_gap(a: Pad, b: Pad) -> float:
    return _obb_to_obb_gap(
        (a.x, a.y, a.width, a.height, a.rotation),
        (b.x, b.y, b.width, b.height, b.rotation),
    )


def _pad_same_component(a: Pad, b: Pad) -> bool:
    if a.comp_id and b.comp_id:
        return a.comp_id == b.comp_id
    return bool(a.comp and b.comp and a.comp == b.comp)


def check_trace_to_trace_pad_clearance(
    segments: list[Segment],
    pads: list[Pad],
    components: list[Component],
    raw: dict[str, Any],
    config: CheckConfig,
    pours: list[Pour] | None = None,
) -> list[Finding]:
    """Check foreign-net trace-to-trace, trace-to-pad, SMD pad-to-pad clearances, and global min trace width."""
    findings: list[Finding] = []
    copper_oz = _detect_copper_weight_oz(raw, config)
    layer_count = _detect_layer_count(raw, segments, pads, pours)
    is_4plus = layer_count >= 4

    min_t2t = 0.15 if copper_oz >= 2.0 else (0.09 if is_4plus else 0.10)
    min_width = 0.09 if is_4plus else 0.10
    min_t2p = 0.10
    min_t2p_bga = 0.09
    min_p2p = 0.15
    hard_short_p2p = 0.10

    bga_refs = _detect_bga_comps(components, pads)
    bga_pads = [p for p in pads if p.comp in bga_refs]

    bga_cell = 1.0
    bga_grid: dict[tuple[int, int], list[Pad]] = defaultdict(list)
    for bp in bga_pads:
        bga_grid[(int(math.floor(bp.x / bga_cell)), int(math.floor(bp.y / bga_cell)))].append(bp)

    def _near_bga_pad(x: float, y: float) -> bool:
        if not bga_pads:
            return False
        gx = int(math.floor(x / bga_cell))
        gy = int(math.floor(y / bga_cell))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for bp in bga_grid.get((gx + dx, gy + dy), ()):
                    if math.hypot(x - bp.x, y - bp.y) <= 1.0 + max(bp.width, bp.height) * 0.5:
                        return True
        return False

    # 1. Global min trace width
    for s in segments:
        if s.width > 0 and s.width + EPS < min_width:
            findings.append(
                Finding(
                    check="trace_to_trace_pad_clearance",
                    severity="ERROR",
                    net=s.net,
                    layer=s.layer,
                    message=(
                        f"Trace {s.seg_id} on net {s.net} layer {s.layer} width {s.width:.3f} mm "
                        f"< min {min_width:.2f} mm ({layer_count}-layer)"
                    ),
                    coords_mm=[_round_pt(s.sx, s.sy), _round_pt(s.ex, s.ey)],
                    details={
                        "kind": "min_trace_width",
                        "segment_id": s.seg_id,
                        "width_mm": round(s.width, 4),
                        "min_width_mm": min_width,
                        "layer_count": layer_count,
                    },
                )
            )

    # 2. Foreign-net trace-to-trace clearance (per layer with spatial grid bucketing)
    cell = max(min_t2t * 4.0, 1.0)
    segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
    for s in segments:
        segs_by_layer[s.layer].append(s)

    for layer, lsegs in sorted(segs_by_layer.items()):
        if len(lsegs) < 2:
            continue
        grid: dict[tuple[int, int], list[int]] = defaultdict(list)
        pad_margin = min_t2t + 0.01
        for idx, s in enumerate(lsegs):
            hw = s.width * 0.5 + pad_margin
            x0 = int(math.floor((min(s.sx, s.ex) - hw) / cell))
            x1 = int(math.floor((max(s.sx, s.ex) + hw) / cell))
            y0 = int(math.floor((min(s.sy, s.ey) - hw) / cell))
            y1 = int(math.floor((max(s.sy, s.ey) + hw) / cell))
            for gx in range(x0, x1 + 1):
                for gy in range(y0, y1 + 1):
                    grid[(gx, gy)].append(idx)

        seen_pairs: set[tuple[int, int]] = set()
        for bucket in grid.values():
            bn = len(bucket)
            if bn < 2:
                continue
            for bi in range(bn):
                i = bucket[bi]
                s1 = lsegs[i]
                for bj in range(bi + 1, bn):
                    j = bucket[bj]
                    s2 = lsegs[j]
                    if s1.net == s2.net:
                        continue
                    pair_key = (i, j) if i < j else (j, i)
                    if pair_key in seen_pairs:
                        continue
                    seen_pairs.add(pair_key)
                    req = min_t2t
                    reach = (s1.width + s2.width) * 0.5 + req
                    if (
                        max(s1.sx, s1.ex) + reach < min(s2.sx, s2.ex)
                        or max(s2.sx, s2.ex) + reach < min(s1.sx, s1.ex)
                        or max(s1.sy, s1.ey) + reach < min(s2.sy, s2.ey)
                        or max(s2.sy, s2.ey) + reach < min(s1.sy, s1.ey)
                    ):
                        continue
                    gap = _seg_to_seg_dist(s1, s2) - (s1.width + s2.width) * 0.5
                    if gap + EPS < req:
                        mx = 0.25 * (s1.sx + s1.ex + s2.sx + s2.ex)
                        my = 0.25 * (s1.sy + s1.ey + s2.sy + s2.ey)
                        findings.append(
                            Finding(
                                check="trace_to_trace_pad_clearance",
                                severity="ERROR",
                                net=f"{s1.net}/{s2.net}",
                                layer=layer,
                                message=(
                                    f"Foreign-net trace clearance {gap:.3f} mm < {req:.2f} mm on layer {layer}: "
                                    f"{s1.seg_id} ({s1.net}) vs {s2.seg_id} ({s2.net})"
                                ),
                                coords_mm=[_round_pt(mx, my)],
                                details={
                                    "kind": "trace_to_trace",
                                    "seg_a": s1.seg_id,
                                    "seg_b": s2.seg_id,
                                    "net_a": s1.net,
                                    "net_b": s2.net,
                                    "gap_mm": round(gap, 4),
                                    "threshold_mm": req,
                                },
                            )
                        )

    # 3. Foreign-net trace-to-pad clearance
    if segments and pads:
        pad_grid: dict[tuple[str, int, int], list[int]] = defaultdict(list)
        all_layers = set(segs_by_layer.keys())
        for pidx, p in enumerate(pads):
            if p.width <= 0 or p.height <= 0:
                continue
            hx, hy = _pad_aabb_half_extents(p)
            margin = min_t2p + 0.05
            x0 = int(math.floor((p.x - hx - margin) / cell))
            x1 = int(math.floor((p.x + hx + margin) / cell))
            y0 = int(math.floor((p.y - hy - margin) / cell))
            y1 = int(math.floor((p.y + hy + margin) / cell))
            target_layers = all_layers if p.is_through_hole else (p.layer,)
            for ly in target_layers:
                for gx in range(x0, x1 + 1):
                    for gy in range(y0, y1 + 1):
                        pad_grid[(ly, gx, gy)].append(pidx)

        seen_tp: set[tuple[str, str, int]] = set()
        for layer, lsegs in sorted(segs_by_layer.items()):
            for s in lsegs:
                hw = s.width * 0.5 + min_t2p + 0.05
                x0 = int(math.floor((min(s.sx, s.ex) - hw) / cell))
                x1 = int(math.floor((max(s.sx, s.ex) + hw) / cell))
                y0 = int(math.floor((min(s.sy, s.ey) - hw) / cell))
                y1 = int(math.floor((max(s.sy, s.ey) + hw) / cell))
                for gx in range(x0, x1 + 1):
                    for gy in range(y0, y1 + 1):
                        for pidx in pad_grid.get((layer, gx, gy), ()):
                            p = pads[pidx]
                            if not p.net or p.net == s.net:
                                continue
                            tp_key = (layer, s.seg_id, pidx)
                            if tp_key in seen_tp:
                                continue
                            seen_tp.add(tp_key)
                            hx, hy = _pad_aabb_half_extents(p)
                            reach = s.width * 0.5 + min_t2p
                            if (
                                max(s.sx, s.ex) + reach < p.x - hx
                                or min(s.sx, s.ex) - reach > p.x + hx
                                or max(s.sy, s.ey) + reach < p.y - hy
                                or min(s.sy, s.ey) - reach > p.y + hy
                            ):
                                continue
                            gap = _seg_to_pad_edge_dist(s, p)
                            if gap + EPS >= min_t2p:
                                continue
                            req = min_t2p_bga if (p.comp in bga_refs or _near_bga_pad(p.x, p.y)) else min_t2p
                            if gap + EPS < req:
                                pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
                                findings.append(
                                    Finding(
                                        check="trace_to_trace_pad_clearance",
                                        severity="ERROR",
                                        net=f"{s.net}/{p.net}",
                                        layer=layer,
                                        message=(
                                            f"Foreign-net trace-to-pad clearance {gap:.3f} mm < {req:.2f} mm on layer {layer}: "
                                            f"{s.seg_id} ({s.net}) vs pad {pad_label} ({p.net})"
                                        ),
                                        coords_mm=[_round_pt(p.x, p.y)],
                                        details={
                                            "kind": "trace_to_pad",
                                            "segment_id": s.seg_id,
                                            "pad_id": p.pad_id,
                                            "trace_net": s.net,
                                            "pad_net": p.net,
                                            "gap_mm": round(gap, 4),
                                            "threshold_mm": req,
                                        },
                                    )
                                )

    # 4. Foreign-net SMD pad-to-pad clearance
    smd_by_layer: dict[str, list[Pad]] = defaultdict(list)
    for p in pads:
        if not p.is_through_hole and p.width > 0 and p.height > 0:
            smd_by_layer[p.layer].append(p)

    comp_min_pitch: dict[tuple[str, str], float] = {}
    for layer, lpads in smd_by_layer.items():
        by_comp: dict[str, list[Pad]] = defaultdict(list)
        for p in lpads:
            key_c = p.comp_id or p.comp
            if key_c:
                by_comp[key_c].append(p)
        for key_c, cpads in by_comp.items():
            if len(cpads) < 2:
                continue
            best_pitch = float("inf")
            for i in range(len(cpads)):
                for j in range(i + 1, len(cpads)):
                    d = math.hypot(cpads[i].x - cpads[j].x, cpads[i].y - cpads[j].y)
                    if d > 0.01 and d < best_pitch:
                        best_pitch = d
            comp_min_pitch[(layer, key_c)] = best_pitch

    for layer, lpads in sorted(smd_by_layer.items()):
        if len(lpads) < 2:
            continue
        pgrid: dict[tuple[int, int], list[int]] = defaultdict(list)
        for idx, p in enumerate(lpads):
            hx, hy = _pad_aabb_half_extents(p)
            x0 = int(math.floor((p.x - hx - min_p2p) / cell))
            x1 = int(math.floor((p.x + hx + min_p2p) / cell))
            y0 = int(math.floor((p.y - hy - min_p2p) / cell))
            y1 = int(math.floor((p.y + hy + min_p2p) / cell))
            for gx in range(x0, x1 + 1):
                for gy in range(y0, y1 + 1):
                    pgrid[(gx, gy)].append(idx)

        seen_pp: set[tuple[int, int]] = set()
        for bucket in pgrid.values():
            bn = len(bucket)
            if bn < 2:
                continue
            for bi in range(bn):
                i = bucket[bi]
                p1 = lpads[i]
                for bj in range(bi + 1, bn):
                    j = bucket[bj]
                    p2 = lpads[j]
                    if p1.net and p2.net and p1.net == p2.net:
                        continue
                    pair_key = (i, j) if i < j else (j, i)
                    if pair_key in seen_pp:
                        continue
                    seen_pp.add(pair_key)
                    gap = _pad_to_pad_edge_gap(p1, p2)
                    if gap + EPS >= min_p2p:
                        continue
                    same_comp = _pad_same_component(p1, p2)
                    if same_comp:
                        key_c = p1.comp_id or p1.comp
                        pitch = comp_min_pitch.get((layer, key_c), 999.0)
                        if pitch < 0.55 and gap + EPS >= hard_short_p2p:
                            continue
                    l1 = f"{p1.comp}.{p1.num}" if (p1.comp and p1.num) else p1.pad_id
                    l2 = f"{p2.comp}.{p2.num}" if (p2.comp and p2.num) else p2.pad_id
                    req = hard_short_p2p if same_comp and comp_min_pitch.get((layer, p1.comp_id or p1.comp), 999.0) < 0.55 else min_p2p
                    findings.append(
                        Finding(
                            check="trace_to_trace_pad_clearance",
                            severity="ERROR",
                            net=f"{p1.net or 'UNASSIGNED'}/{p2.net or 'UNASSIGNED'}",
                            layer=layer,
                            message=(
                                f"Foreign-net SMD pad-to-pad clearance {gap:.3f} mm < {req:.2f} mm on layer {layer}: "
                                f"{l1} ({p1.net}) vs {l2} ({p2.net})"
                            ),
                            coords_mm=[_round_pt(0.5 * (p1.x + p2.x), 0.5 * (p1.y + p2.y))],
                            details={
                                "kind": "smd_pad_to_pad",
                                "pad_a": p1.pad_id,
                                "pad_b": p2.pad_id,
                                "same_component": same_comp,
                                "gap_mm": round(gap, 4),
                                "threshold_mm": req,
                            },
                        )
                    )

    return findings


def check_solder_mask_bridge_web(
    pads: list[Pad],
    components: list[Component],
    raw: dict[str, Any],
    config: CheckConfig,
) -> list[Finding]:
    """Check solder-mask bridge web between adjacent foreign-net SMD pads."""
    sm_pads = [
        p
        for p in pads
        if not p.is_through_hole and p.solder_mask_expansion is not None and p.width > 0 and p.height > 0
    ]
    if len(sm_pads) < 2:
        return []

    copper_oz = _detect_copper_weight_oz(raw, config)
    mask_color = _detect_solder_mask_color(raw, config)
    if copper_oz >= 2.0:
        min_web = 0.20
    elif mask_color in ("black", "white"):
        min_web = 0.13
    else:
        min_web = 0.10

    bga_refs = _detect_bga_comps(components, pads)
    by_layer: dict[str, list[Pad]] = defaultdict(list)
    for p in sm_pads:
        by_layer[p.layer].append(p)

    bga_pitch: dict[tuple[str, str], float] = {}
    for layer, lpads in by_layer.items():
        by_comp: dict[str, list[Pad]] = defaultdict(list)
        for p in lpads:
            if p.comp in bga_refs:
                by_comp[p.comp].append(p)
        for ref, cpads in by_comp.items():
            best = float("inf")
            for i in range(len(cpads)):
                for j in range(i + 1, len(cpads)):
                    d = math.hypot(cpads[i].x - cpads[j].x, cpads[i].y - cpads[j].y)
                    if 0.01 < d < best:
                        best = d
            bga_pitch[(layer, ref)] = best

    findings: list[Finding] = []
    cell = 1.0
    for layer, lpads in sorted(by_layer.items()):
        grid: dict[tuple[int, int], list[int]] = defaultdict(list)
        for idx, p in enumerate(lpads):
            hx, hy = _pad_aabb_half_extents(p)
            exp = p.solder_mask_expansion or 0.0
            reach = max(exp, 0.0) + min_web + 0.1
            x0 = int(math.floor((p.x - hx - reach) / cell))
            x1 = int(math.floor((p.x + hx + reach) / cell))
            y0 = int(math.floor((p.y - hy - reach) / cell))
            y1 = int(math.floor((p.y + hy + reach) / cell))
            for gx in range(x0, x1 + 1):
                for gy in range(y0, y1 + 1):
                    grid[(gx, gy)].append(idx)

        seen: set[tuple[int, int]] = set()
        for bucket in grid.values():
            bn = len(bucket)
            if bn < 2:
                continue
            for bi in range(bn):
                i = bucket[bi]
                p1 = lpads[i]
                for bj in range(bi + 1, bn):
                    j = bucket[bj]
                    p2 = lpads[j]
                    if p1.net and p2.net and p1.net == p2.net:
                        continue
                    pk = (i, j) if i < j else (j, i)
                    if pk in seen:
                        continue
                    seen.add(pk)
                    if (
                        p1.comp
                        and p1.comp == p2.comp
                        and p1.comp in bga_refs
                        and bga_pitch.get((layer, p1.comp), 999.0) < 0.65
                        and (p1.solder_mask_expansion or 0.0) > 0.0
                        and (p2.solder_mask_expansion or 0.0) > 0.0
                    ):
                        continue
                    edge_gap = _pad_to_pad_edge_gap(p1, p2)
                    exp_a = p1.solder_mask_expansion or 0.0
                    exp_b = p2.solder_mask_expansion or 0.0
                    web = edge_gap - exp_a - exp_b
                    if web + EPS < min_web:
                        l1 = f"{p1.comp}.{p1.num}" if (p1.comp and p1.num) else p1.pad_id
                        l2 = f"{p2.comp}.{p2.num}" if (p2.comp and p2.num) else p2.pad_id
                        sev = "ERROR" if web < 0.0 else "WARN"
                        findings.append(
                            Finding(
                                check="solder_mask_bridge_web",
                                severity=sev,
                                net=f"{p1.net or 'UNASSIGNED'}/{p2.net or 'UNASSIGNED'}",
                                layer=layer,
                                message=(
                                    f"Solder-mask web {web:.3f} mm < {min_web:.2f} mm between {l1} and {l2} "
                                    f"(edge gap {edge_gap:.3f} mm, exp {exp_a:.3f}/{exp_b:.3f} mm)"
                                ),
                                coords_mm=[_round_pt(0.5 * (p1.x + p2.x), 0.5 * (p1.y + p2.y))],
                                details={
                                    "pad_a": p1.pad_id,
                                    "pad_b": p2.pad_id,
                                    "web_mm": round(web, 4),
                                    "min_web_mm": min_web,
                                    "edge_gap_mm": round(edge_gap, 4),
                                    "mask_color": mask_color or "green",
                                    "copper_weight_oz": copper_oz,
                                },
                            )
                        )
    return findings


def check_qfn_stencil_window_pane(
    pads: list[Pad],
    components: list[Component],
    config: CheckConfig,
) -> list[Finding]:
    """Check QFN/exposed thermal pad paste aperture segmentation, coverage (50-75%), and web (>=0.30 mm)."""
    comp_by_ref = {c.ref: c for c in components}
    findings: list[Finding] = []
    min_web = 0.30

    for p in pads:
        if p.paste_apertures is None or len(p.paste_apertures) == 0:
            continue
        if not _is_exposed_thermal_pad(p, comp_by_ref, config.thermal_pad_min_dim_mm):
            continue
        pad_area = p.width * p.height
        if pad_area <= 0:
            continue
        aps = p.paste_apertures
        total_paste_area = sum(w * h for _, _, w, h in aps)
        coverage = total_paste_area / pad_area
        pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id

        if len(aps) == 1 and coverage >= 0.85:
            sev = "ERROR" if pad_area >= 4.0 else "WARN"
            findings.append(
                Finding(
                    check="qfn_stencil_window_pane",
                    severity=sev,
                    net=p.net,
                    layer=p.layer,
                    message=(
                        f"Exposed thermal pad {pad_label} has single unsegmented paste opening "
                        f"({coverage * 100:.1f}% coverage; use window-pane grid at 50-75%)"
                    ),
                    coords_mm=[_round_pt(p.x, p.y)],
                    details={
                        "kind": "unsegmented_paste_opening",
                        "pad_id": p.pad_id,
                        "aperture_count": 1,
                        "coverage_pct": round(coverage * 100.0, 1),
                    },
                )
            )
        elif coverage < 0.50 - EPS or coverage > 0.75 + EPS:
            findings.append(
                Finding(
                    check="qfn_stencil_window_pane",
                    severity="WARN",
                    net=p.net,
                    layer=p.layer,
                    message=(
                        f"Exposed thermal pad {pad_label} paste coverage {coverage * 100:.1f}% "
                        f"outside recommended 50%-75% range"
                    ),
                    coords_mm=[_round_pt(p.x, p.y)],
                    details={
                        "kind": "paste_coverage_out_of_range",
                        "pad_id": p.pad_id,
                        "aperture_count": len(aps),
                        "coverage_pct": round(coverage * 100.0, 1),
                    },
                )
            )

        if len(aps) >= 2:
            min_found_web = float("inf")
            for i in range(len(aps)):
                x1, y1, w1, h1 = aps[i]
                for j in range(i + 1, len(aps)):
                    x2, y2, w2, h2 = aps[j]
                    gx = max(abs(x1 - x2) - (w1 + w2) * 0.5, 0.0)
                    gy = max(abs(y1 - y2) - (h1 + h2) * 0.5, 0.0)
                    d = math.hypot(gx, gy)
                    if d < min_found_web:
                        min_found_web = d
            if min_found_web + EPS < min_web:
                findings.append(
                    Finding(
                        check="qfn_stencil_window_pane",
                        severity="WARN",
                        net=p.net,
                        layer=p.layer,
                        message=(
                            f"Exposed thermal pad {pad_label} stencil inter-aperture web "
                            f"{min_found_web:.3f} mm < {min_web:.2f} mm"
                        ),
                        coords_mm=[_round_pt(p.x, p.y)],
                        details={
                            "kind": "stencil_web_too_narrow",
                            "pad_id": p.pad_id,
                            "min_web_mm": round(min_found_web, 4),
                            "threshold_mm": min_web,
                        },
                    )
                )

    return findings
