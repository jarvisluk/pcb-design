"""EDA-agnostic PCB placement, overhang, mating-access, and rework clearance checks."""

from __future__ import annotations

import math
import re
from collections import defaultdict

from .geometry import (
    OBB,
    _obb_aabb,
    _obb_contains_obb,
    _obb_corners,
    _obb_to_obb_gap,
    _obb_to_poly_edge_min_dist,
    _point_to_obb_dist,
    _point_to_polygon_edge_dist,
    _poly_contains_point,
    _polygon_overlaps_polygon,
    _round_pt,
    _segment_intersects_polygon_edge,
    _segment_overlaps_polygon,
)
from .models import BoardGeometry, CheckConfig, Component, EPS, Finding, Pad, Segment, Via


_DUMMY_REF_RE = re.compile(
    r"^(?:H|MH|MTG|MTH|HOLE|FID|TP)\d*$",
    re.IGNORECASE,
)

_MOUNTING_HOLE_REF_RE = re.compile(
    r"^(?:H|MH|MTG|MTH|HOLE|SCREW|STANDOFF|BOSS)\d*$",
    re.IGNORECASE,
)

_ENCLOSURE_TOKEN_RE = re.compile(
    r"(?:SHIELD|SHLD|FRAME|BRACKET|ENCLOSURE|CAGE|CAN\b|RF[_-]?COVER|EMI[_-]?COVER)",
    re.IGNORECASE,
)

_SOLDER_BRIDGE_RE = re.compile(
    r"^(?:SB|NT|JP)\d*$|SOLDER[_ -]?BRIDGE|NET[_ -]?TIE",
    re.IGNORECASE,
)

_EDGE_OVERHANG_TOKEN_RE = re.compile(
    r"(?:USB|TYPE[_ -]?C|MICRO[_ -]?USB|MINI[_ -]?USB|HDMI|DISPLAYPORT|SD[_ -]?CARD|MICRO[_ -]?SD|TF[_ -]?CARD|SD[_ -]?SLOT|TF[_ -]?SLOT|RJ45|ETHERNET|BARREL|DC[_ -]?JACK|POWER[_ -]?JACK|AUDIO|HEADPHONE|3\.5MM|TRS|TRRS|SLIDE[_ -]?SW|TOGGLE[_ -]?SW|EDGE[_ -]?ANT|SWITCH|SW\d+)",
    re.IGNORECASE,
)

_SIDE_ENTRY_CONN_RE = re.compile(
    r"(?:USB[_ -]?C?|TYPE[_ -]?C|MICRO[_ -]?USB|MINI[_ -]?USB|HDMI|RJ45|ETHERNET|MICRO[_ -]?SD|SD[_ -]?CARD|TF[_ -]?CARD|SD[_ -]?SLOT|TF[_ -]?SLOT|AUDIO[_ -]?JACK|HEADPHONE|3\.5MM|TRS|TRRS|DC[_ -]?JACK|BARREL[_ -]?JACK|POWER[_ -]?JACK)",
    re.IGNORECASE,
)

_VERTICAL_OR_INTERNAL_CONN_RE = re.compile(
    r"(?:PIN[_ -]?HEADER|HEADER|B2B|BOARD[_ -]?TO[_ -]?BOARD|FFC|FPC|TEST[_ -]?HEADER|SWD|JTAG|DEBUG)",
    re.IGNORECASE,
)

_BGA_QFN_RE = re.compile(
    r"(?:BGA|QFN|LGA|WLCSP|CSP|DFN)",
    re.IGNORECASE,
)


def _pad_side(p: Pad) -> str:
    if p.is_through_hole:
        return "both"
    s = p.layer.strip().lower()
    if s in ("top", "toplayer", "top_layer", "f.cu", "f_cu", "gtl", "l1", "layer1", "1"):
        return "top"
    if s in ("bottom", "bottomlayer", "bottom_layer", "b.cu", "b_cu", "gbl", "l2", "layer2", "2"):
        return "bottom"
    if s in ("multi", "multilayer", "all", "through", "*.cu", "both", "12"):
        return "both"
    return "inner"


def _same_side(side_a: str, side_b: str) -> bool:
    if side_a == "both" or side_b == "both":
        return True
    return side_a == side_b


def _aabb_gap_exceeds(a: tuple[float, float, float, float], b: tuple[float, float, float, float], limit: float) -> bool:
    dx = max(0.0, a[0] - b[2], b[0] - a[2])
    dy = max(0.0, a[1] - b[3], b[1] - a[3])
    return dx > limit or dy > limit


def _build_comp_pad_map(pads: list[Pad]) -> dict[str, list[Pad]]:
    by_comp: dict[str, list[Pad]] = defaultdict(list)
    for p in pads:
        if p.comp:
            by_comp[p.comp].append(p)
        if p.comp_id and p.comp_id != p.comp:
            by_comp[p.comp_id].append(p)
    return by_comp


def _comp_pad_count(c: Component, pad_map: dict[str, list[Pad]]) -> int:
    seen: set[int] = set()
    for key in (c.ref, c.comp_id):
        if key:
            for p in pad_map.get(key, ()):
                seen.add(id(p))
    return len(seen)


def _is_dummy_footprint(c: Component, pad_map: dict[str, list[Pad]]) -> bool:
    if _DUMMY_REF_RE.match(c.ref):
        return _comp_pad_count(c, pad_map) <= 1
    return False


def _is_mounting_hole_comp(c: Component, pad_map: dict[str, list[Pad]]) -> bool:
    if _MOUNTING_HOLE_REF_RE.match(c.ref):
        return _comp_pad_count(c, pad_map) <= 1
    return False


def _is_solder_bridge_or_net_tie(c: Component) -> bool:
    hay = f"{c.ref} {c.package} {c.comp_type}"
    return bool(_SOLDER_BRIDGE_RE.search(hay))


def _is_enclosure_like(c: Component) -> bool:
    if c.enclosure:
        return True
    hay = f"{c.ref} {c.package} {c.comp_type}"
    return bool(_ENCLOSURE_TOKEN_RE.search(hay))


def _explicit_overlap_allowed(a: Component, b: Component) -> bool:
    if "*" in a.allow_overlap_with or "*" in b.allow_overlap_with:
        return True
    b_keys = {k for k in (b.ref, b.comp_id) if k}
    a_keys = {k for k in (a.ref, a.comp_id) if k}
    return bool(b_keys.intersection(a.allow_overlap_with) or a_keys.intersection(b.allow_overlap_with))


def _is_enclosing_exempt(a: Component, b: Component, box_a: OBB, box_b: OBB) -> bool:
    if _explicit_overlap_allowed(a, b):
        return True
    if _is_enclosure_like(a) and _obb_contains_obb(box_a, box_b, tol=0.05):
        return True
    if _is_enclosure_like(b) and _obb_contains_obb(box_b, box_a, tol=0.05):
        return True
    return False


def _pad_belongs_to_comp(p: Pad, c: Component) -> bool:
    if p.comp_id and c.comp_id:
        return p.comp_id == c.comp_id
    return bool(p.comp and p.comp == c.ref)


def _is_intentional_edge_overhang(c: Component) -> bool:
    if c.edge_overhang:
        return True
    hay = f"{c.ref} {c.package} {c.comp_type}"
    return bool(_EDGE_OVERHANG_TOKEN_RE.search(hay))


def _comp_courtyard_obb(c: Component) -> OBB:
    return c.courtyard_box or c.body_box or (c.x, c.y, c.width, c.height, c.rotation)


def _comp_body_obb(c: Component) -> OBB:
    return c.body_box or c.courtyard_box or (c.x, c.y, c.width, c.height, c.rotation)


def _pad_obb(p: Pad) -> OBB:
    return (p.x, p.y, max(p.width, 0.01), max(p.height, 0.01), p.rotation)


def check_component_body_collision(
    components: list[Component],
    pads: list[Pad],
    config: CheckConfig,
) -> list[Finding]:
    """Check same-side component courtyard/body OBB collisions and tight gaps."""
    if len(components) < 2:
        return []
    pad_map = _build_comp_pad_map(pads)
    min_gap = config.min_body_gap_mm

    active: list[tuple[Component, OBB, tuple[float, float, float, float]]] = []
    for c in components:
        if _is_dummy_footprint(c, pad_map):
            continue
        box = _comp_courtyard_obb(c)
        if box[2] <= 0 or box[3] <= 0:
            continue
        active.append((c, box, _obb_aabb(*box)))

    findings: list[Finding] = []
    n = len(active)
    for i in range(n):
        ca, box_a, aabb_a = active[i]
        for j in range(i + 1, n):
            cb, box_b, aabb_b = active[j]
            if not _same_side(ca.side, cb.side):
                continue
            if _aabb_gap_exceeds(aabb_a, aabb_b, min_gap + 0.05):
                continue
            if _is_enclosing_exempt(ca, cb, box_a, box_b):
                continue
            gap = _obb_to_obb_gap(box_a, box_b)
            if gap >= min_gap - EPS:
                continue
            both_pad_bounds = ca.bbox_source == "pad_bounds" and cb.bbox_source == "pad_bounds"
            if gap <= EPS:
                sev = "ERROR"
                kind = "component_overlap"
                msg = (
                    f"Component {ca.ref} ({ca.side}) overlaps {cb.ref} ({cb.side}) "
                    f"(penetration={abs(gap):.3f} mm, boxes={ca.bbox_source}/{cb.bbox_source})"
                )
            elif both_pad_bounds:
                sev = "INFO"
                kind = "component_gap_tight_pad_bounds"
                msg = (
                    f"Component {ca.ref} ({ca.side}) is {gap:.3f} mm from {cb.ref} ({cb.side}) "
                    f"(min {min_gap:.2f} mm; downgraded to INFO because both use pad_bounds)"
                )
            else:
                sev = "WARN"
                kind = "component_gap_tight"
                msg = (
                    f"Component {ca.ref} ({ca.side}) is only {gap:.3f} mm from {cb.ref} ({cb.side}) "
                    f"(min recommended gap {min_gap:.2f} mm)"
                )
            findings.append(
                Finding(
                    check="component_body_collision",
                    severity=sev,
                    net="MECHANICAL",
                    layer=ca.side if ca.side == cb.side else "both",
                    message=msg,
                    coords_mm=[_round_pt(box_a[0], box_a[1]), _round_pt(box_b[0], box_b[1])],
                    details={
                        "kind": kind,
                        "comp_a": ca.ref,
                        "comp_b": cb.ref,
                        "side_a": ca.side,
                        "side_b": cb.side,
                        "gap_mm": round(gap, 4),
                        "threshold_mm": min_gap,
                        "bbox_source_a": ca.bbox_source,
                        "bbox_source_b": cb.bbox_source,
                    },
                )
            )
    return findings


def check_foreign_pad_in_body(
    components: list[Component],
    pads: list[Pad],
    config: CheckConfig,
) -> list[Finding]:
    """Check every pad (rotated OBB) against foreign component body_bbox/courtyard."""
    del config  # fixed 0.25 mm threshold per placement hard gate spec
    if not components or not pads:
        return []
    warn_gap = 0.25
    pad_map = _build_comp_pad_map(pads)

    comp_by_ref: dict[str, Component] = {}
    comp_by_id: dict[str, Component] = {}
    active_comps: list[tuple[Component, OBB, tuple[float, float, float, float]]] = []
    for c in components:
        comp_by_ref[c.ref] = c
        if c.comp_id:
            comp_by_id[c.comp_id] = c
        if _is_dummy_footprint(c, pad_map):
            continue
        if _is_solder_bridge_or_net_tie(c):
            continue
        box = _comp_body_obb(c)
        if box[2] <= 0 or box[3] <= 0:
            continue
        active_comps.append((c, box, _obb_aabb(*box)))

    findings: list[Finding] = []
    for p in pads:
        p_side = _pad_side(p)
        if p_side == "inner":
            continue
        p_obb = _pad_obb(p)
        p_aabb = _obb_aabb(*p_obb)
        owner = (comp_by_id.get(p.comp_id) if p.comp_id else None) or comp_by_ref.get(p.comp)
        if owner is not None and _is_solder_bridge_or_net_tie(owner):
            continue

        for c, c_box, c_aabb in active_comps:
            if _pad_belongs_to_comp(p, c):
                continue
            if not p.is_through_hole and not _same_side(p_side, c.side):
                continue
            if _aabb_gap_exceeds(p_aabb, c_aabb, warn_gap + 0.05):
                continue
            # Exempt enclosing RF shield / mechanical bracket enclosing the pad's owner
            if owner is not None:
                o_box = _comp_body_obb(owner)
                if _is_enclosing_exempt(c, owner, c_box, o_box):
                    continue
            elif _is_enclosure_like(c) and _point_to_obb_dist(p.x, p.y, *c_box) < 0:
                continue

            gap = _obb_to_obb_gap(p_obb, c_box)
            if gap >= warn_gap - EPS:
                continue
            pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
            sev = "ERROR" if gap <= EPS else "WARN"
            kind = "foreign_pad_inside_body" if gap <= EPS else "foreign_pad_near_body"
            findings.append(
                Finding(
                    check="foreign_pad_in_body",
                    severity=sev,
                    net=p.net or "UNASSIGNED",
                    layer=p.layer,
                    message=(
                        f"Pad {pad_label} ({'TH' if p.is_through_hole else p_side}, net {p.net or 'UNASSIGNED'}) "
                        f"{'overlaps/is inside' if gap <= EPS else f'is only {gap:.3f} mm from'} "
                        f"foreign component body {c.ref} ({c.side})"
                    ),
                    coords_mm=[_round_pt(p.x, p.y), _round_pt(c_box[0], c_box[1])],
                    details={
                        "kind": kind,
                        "pad_id": p.pad_id,
                        "pad_label": pad_label,
                        "pad_comp": p.comp,
                        "foreign_comp": c.ref,
                        "is_through_hole": p.is_through_hole,
                        "gap_mm": round(gap, 4),
                        "threshold_mm": warn_gap,
                    },
                )
            )
    return findings


def check_board_outline_overhang(
    components: list[Component],
    pads: list[Pad],
    segments: list[Segment],
    vias: list[Via],
    board: BoardGeometry,
    config: CheckConfig,
) -> list[Finding]:
    """Check components, pads, tracks, and vias against board outline and internal cutouts/slots."""
    outline = board.outline_polygon
    if outline is None or len(outline) < 3:
        return []

    edge_clr = config.edge_clearance_mm
    pad_map = _build_comp_pad_map(pads)
    edge_overhang_refs = {c.ref for c in components if _is_intentional_edge_overhang(c)}
    edge_overhang_ids = {c.comp_id for c in components if c.comp_id and _is_intentional_edge_overhang(c)}
    mh_refs = {c.ref for c in components if _is_mounting_hole_comp(c, pad_map)}
    mh_ids = {c.comp_id for c in components if c.comp_id and _is_mounting_hole_comp(c, pad_map)}

    findings: list[Finding] = []

    # 1. Components
    for c in components:
        box = _comp_courtyard_obb(c)
        if box[2] <= 0 or box[3] <= 0:
            continue
        corners = _obb_corners(*box)
        is_edge_conn = _is_intentional_edge_overhang(c)
        is_mh = _is_mounting_hole_comp(c, pad_map)
        is_dummy = _is_dummy_footprint(c, pad_map)

        # Outside board outline
        outside = any(not _poly_contains_point(px, py, outline, tol=EPS) for px, py in corners)
        if outside:
            sev = "INFO" if is_edge_conn else "ERROR"
            kind = "component_edge_overhang_exempt" if is_edge_conn else "component_outline_overhang"
            findings.append(
                Finding(
                    check="board_outline_overhang",
                    severity=sev,
                    net="MECHANICAL",
                    layer=c.side,
                    message=(
                        f"Component {c.ref} ({c.side}) extends beyond board outline"
                        + (" (intentional edge-overhang connector)" if is_edge_conn else "")
                    ),
                    coords_mm=[_round_pt(box[0], box[1])],
                    details={"kind": kind, "component": c.ref, "side": c.side, "edge_overhang": is_edge_conn},
                )
            )
        elif not is_edge_conn and not is_dummy:
            edge_dist = _obb_to_poly_edge_min_dist(box, outline)
            if edge_dist < edge_clr - EPS:
                findings.append(
                    Finding(
                        check="board_outline_overhang",
                        severity="WARN",
                        net="MECHANICAL",
                        layer=c.side,
                        message=(
                            f"Component {c.ref} ({c.side}) is only {edge_dist:.3f} mm from board edge "
                            f"(min recommended clearance {edge_clr:.2f} mm)"
                        ),
                        coords_mm=[_round_pt(box[0], box[1])],
                        details={
                            "kind": "component_edge_clearance",
                            "component": c.ref,
                            "side": c.side,
                            "edge_clearance_mm": round(edge_dist, 4),
                            "threshold_mm": edge_clr,
                        },
                    )
                )

        # Internal cutouts / slots
        if not is_mh:
            for cut_idx, cutout in enumerate(board.cutouts):
                if _polygon_overlaps_polygon(corners, cutout, tol=EPS):
                    sev = "INFO" if is_edge_conn else "ERROR"
                    kind = "component_cutout_exempt" if is_edge_conn else "component_in_cutout"
                    findings.append(
                        Finding(
                            check="board_outline_overhang",
                            severity=sev,
                            net="MECHANICAL",
                            layer=c.side,
                            message=f"Component {c.ref} ({c.side}) intrudes into internal cutout/slot #{cut_idx}",
                            coords_mm=[_round_pt(box[0], box[1])],
                            details={"kind": kind, "component": c.ref, "cutout_index": cut_idx},
                        )
                    )

    # 2. Pads
    for p in pads:
        if p.castellated:
            continue
        p_obb = _pad_obb(p)
        corners = _obb_corners(*p_obb)
        pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
        outside = any(not _poly_contains_point(px, py, outline, tol=EPS) for px, py in corners)
        owner_is_edge = (p.comp in edge_overhang_refs) or (bool(p.comp_id) and p.comp_id in edge_overhang_ids)
        owner_is_mh = (p.comp in mh_refs) or (bool(p.comp_id) and p.comp_id in mh_ids)

        if outside:
            findings.append(
                Finding(
                    check="board_outline_overhang",
                    severity="ERROR",
                    net=p.net or "UNASSIGNED",
                    layer=p.layer,
                    message=f"Pad {pad_label} extends outside board outline",
                    coords_mm=[_round_pt(p.x, p.y)],
                    details={"kind": "pad_outline_overhang", "pad_id": p.pad_id, "pad_label": pad_label},
                )
            )
        elif not p.is_through_hole and not owner_is_edge and not owner_is_mh:
            edge_dist = _obb_to_poly_edge_min_dist(p_obb, outline)
            if edge_dist < edge_clr - EPS:
                findings.append(
                    Finding(
                        check="board_outline_overhang",
                        severity="WARN",
                        net=p.net or "UNASSIGNED",
                        layer=p.layer,
                        message=(
                            f"SMT pad {pad_label} is only {edge_dist:.3f} mm from board edge "
                            f"(min recommended clearance {edge_clr:.2f} mm)"
                        ),
                        coords_mm=[_round_pt(p.x, p.y)],
                        details={
                            "kind": "pad_edge_clearance",
                            "pad_id": p.pad_id,
                            "pad_label": pad_label,
                            "edge_clearance_mm": round(edge_dist, 4),
                            "threshold_mm": edge_clr,
                        },
                    )
                )

        if not owner_is_mh:
            for cut_idx, cutout in enumerate(board.cutouts):
                if _polygon_overlaps_polygon(corners, cutout, tol=EPS):
                    findings.append(
                        Finding(
                            check="board_outline_overhang",
                            severity="ERROR",
                            net=p.net or "UNASSIGNED",
                            layer=p.layer,
                            message=f"Pad {pad_label} intrudes into internal cutout/slot #{cut_idx}",
                            coords_mm=[_round_pt(p.x, p.y)],
                            details={"kind": "pad_in_cutout", "pad_id": p.pad_id, "cutout_index": cut_idx},
                        )
                    )

    # 3. Vias
    for v in vias:
        r = max(v.diameter * 0.5, 0.0)
        inside = _poly_contains_point(v.x, v.y, outline, tol=EPS)
        edge_d = _point_to_polygon_edge_dist(v.x, v.y, outline)
        if not inside or edge_d < r - EPS:
            findings.append(
                Finding(
                    check="board_outline_overhang",
                    severity="ERROR",
                    net=v.net,
                    layer=v.layer_span,
                    message=f"Via {v.via_id} (net {v.net}) extends outside board outline",
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={"kind": "via_outline_overhang", "via_id": v.via_id},
                )
            )
        for cut_idx, cutout in enumerate(board.cutouts):
            if _poly_contains_point(v.x, v.y, cutout, tol=EPS) or _point_to_polygon_edge_dist(v.x, v.y, cutout) < r - EPS:
                findings.append(
                    Finding(
                        check="board_outline_overhang",
                        severity="ERROR",
                        net=v.net,
                        layer=v.layer_span,
                        message=f"Via {v.via_id} (net {v.net}) intrudes into internal cutout/slot #{cut_idx}",
                        coords_mm=[_round_pt(v.x, v.y)],
                        details={"kind": "via_in_cutout", "via_id": v.via_id, "cutout_index": cut_idx},
                    )
                )

    # 4. Tracks
    for s in segments:
        out_start = not _poly_contains_point(s.sx, s.sy, outline, tol=EPS)
        out_end = not _poly_contains_point(s.ex, s.ey, outline, tol=EPS)
        crosses = _segment_intersects_polygon_edge(s.sx, s.sy, s.ex, s.ey, outline, eps=EPS)
        if out_start or out_end or (
            crosses
            and _point_to_polygon_edge_dist(s.sx, s.sy, outline) > EPS
            and _point_to_polygon_edge_dist(s.ex, s.ey, outline) > EPS
        ):
            findings.append(
                Finding(
                    check="board_outline_overhang",
                    severity="ERROR",
                    net=s.net,
                    layer=s.layer,
                    message=f"Track {s.seg_id} (net {s.net}, {s.layer}) extends outside board outline",
                    coords_mm=[_round_pt(s.sx, s.sy), _round_pt(s.ex, s.ey)],
                    details={"kind": "track_outline_overhang", "segment_id": s.seg_id},
                )
            )
        for cut_idx, cutout in enumerate(board.cutouts):
            if _segment_overlaps_polygon(s.sx, s.sy, s.ex, s.ey, cutout, tol=EPS):
                findings.append(
                    Finding(
                        check="board_outline_overhang",
                        severity="ERROR",
                        net=s.net,
                        layer=s.layer,
                        message=f"Track {s.seg_id} (net {s.net}, {s.layer}) crosses internal cutout/slot #{cut_idx}",
                        coords_mm=[_round_pt(s.sx, s.sy), _round_pt(s.ex, s.ey)],
                        details={"kind": "track_in_cutout", "segment_id": s.seg_id, "cutout_index": cut_idx},
                    )
                )

    return findings


def _is_side_entry_connector(c: Component) -> bool:
    if c.edge_mount or c.mating_side or c.mating_keepout is not None:
        return True
    hay = f"{c.ref} {c.package} {c.comp_type}"
    if _VERTICAL_OR_INTERNAL_CONN_RE.search(hay):
        return False
    return bool(_SIDE_ENTRY_CONN_RE.search(hay))


def _mating_unit_vec(c: Component, outline: tuple[tuple[float, float], ...]) -> tuple[float, float]:
    ms = c.mating_side.strip().lower()
    dir_map = {
        "+x": (1.0, 0.0),
        "right": (1.0, 0.0),
        "east": (1.0, 0.0),
        "-x": (-1.0, 0.0),
        "left": (-1.0, 0.0),
        "west": (-1.0, 0.0),
        "+y": (0.0, 1.0),
        "top": (0.0, 1.0),
        "north": (0.0, 1.0),
        "-y": (0.0, -1.0),
        "bottom": (0.0, -1.0),
        "south": (0.0, -1.0),
    }
    if ms in dir_map:
        return dir_map[ms]
    xs = [pt[0] for pt in outline]
    ys = [pt[1] for pt in outline]
    d_left = abs(c.x - min(xs))
    d_right = abs(max(xs) - c.x)
    d_bottom = abs(c.y - min(ys))
    d_top = abs(max(ys) - c.y)
    m = min(d_left, d_right, d_bottom, d_top)
    if m == d_left:
        return (-1.0, 0.0)
    if m == d_right:
        return (1.0, 0.0)
    if m == d_bottom:
        return (0.0, -1.0)
    return (0.0, 1.0)


def _ray_to_outline_dist(
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    outline: tuple[tuple[float, float], ...],
) -> float | None:
    best: float | None = None
    n = len(outline)
    for i in range(n):
        ax, ay = outline[i]
        bx, by = outline[(i + 1) % n]
        sx, sy = bx - ax, by - ay
        denom = dx * sy - dy * sx
        if abs(denom) <= 1e-12:
            continue
        t = ((ax - ox) * sy - (ay - oy) * sx) / denom
        u = ((ax - ox) * dy - (ay - oy) * dx) / denom
        if t >= -EPS and -EPS <= u <= 1.0 + EPS:
            if best is None or t < best:
                best = max(t, 0.0)
    return best


def check_connector_mating_access(
    components: list[Component],
    board: BoardGeometry,
    config: CheckConfig,
) -> list[Finding]:
    """Check side-entry connector distance to board edge and mating-corridor clearance."""
    outline = board.outline_polygon
    if outline is None or len(outline) < 3 or not components:
        return []

    max_edge_dist = config.conn_edge_max_mm
    findings: list[Finding] = []

    for c in components:
        if not _is_side_entry_connector(c):
            continue
        box = _comp_courtyard_obb(c)
        ux, uy = _mating_unit_vec(c, outline)
        if c.rotation:
            rad = math.radians(c.rotation)
            ax = (math.cos(rad), math.sin(rad))
            ay = (-math.sin(rad), math.cos(rad))
        else:
            ax, ay = (1.0, 0.0), (0.0, 1.0)
        half_along = (
            box[2] * 0.5 * abs(ax[0] * ux + ax[1] * uy)
            + box[3] * 0.5 * abs(ay[0] * ux + ay[1] * uy)
        )
        half_perp = (
            box[2] * 0.5 * abs(ax[0] * -uy + ax[1] * ux)
            + box[3] * 0.5 * abs(ay[0] * -uy + ay[1] * ux)
        )
        face_x = box[0] + ux * half_along
        face_y = box[1] + uy * half_along

        face_inside = _poly_contains_point(face_x, face_y, outline, tol=EPS)
        if face_inside:
            ray_d = _ray_to_outline_dist(face_x, face_y, ux, uy, outline)
            if ray_d is not None and ray_d > max_edge_dist + EPS:
                findings.append(
                    Finding(
                        check="connector_mating_access",
                        severity="WARN",
                        net="MECHANICAL",
                        layer=c.side,
                        message=(
                            f"Connector {c.ref} ({c.side}) mating face is {ray_d:.2f} mm from the board edge "
                            f"along its mating direction (max {max_edge_dist:.2f} mm; may be buried or facing inward)"
                        ),
                        coords_mm=[_round_pt(face_x, face_y)],
                        details={
                            "kind": "connector_buried_or_inward",
                            "component": c.ref,
                            "edge_dist_mm": round(ray_d, 4),
                            "threshold_mm": max_edge_dist,
                            "mating_dir": [round(ux, 3), round(uy, 3)],
                        },
                    )
                )

        if c.mating_keepout is not None and len(c.mating_keepout) >= 3:
            for other in components:
                if other is c or other.ref == c.ref:
                    continue
                if not _same_side(c.side, other.side):
                    continue
                if _explicit_overlap_allowed(c, other):
                    continue
                o_box = _comp_courtyard_obb(other)
                if _is_enclosing_exempt(c, other, box, o_box):
                    continue
                if _polygon_overlaps_polygon(_obb_corners(*o_box), c.mating_keepout, tol=EPS):
                    findings.append(
                        Finding(
                            check="connector_mating_access",
                            severity="ERROR",
                            net="MECHANICAL",
                            layer=c.side,
                            message=(
                                f"Component {other.ref} ({other.side}) intrudes into explicit "
                                f"mating keepout zone of connector {c.ref}"
                            ),
                            coords_mm=[_round_pt(o_box[0], o_box[1]), _round_pt(face_x, face_y)],
                            details={
                                "kind": "connector_mating_keepout_violation",
                                "connector": c.ref,
                                "blocking_component": other.ref,
                            },
                        )
                    )
        else:
            corridor_len = max_edge_dist
            if face_inside:
                ray_d = _ray_to_outline_dist(face_x, face_y, ux, uy, outline)
                if ray_d is not None:
                    corridor_len = min(ray_d, max(max_edge_dist, 3.0))
            if corridor_len > 0.25:
                px, py = -uy, ux
                corridor_poly = (
                    (face_x - px * half_perp, face_y - py * half_perp),
                    (face_x + px * half_perp, face_y + py * half_perp),
                    (face_x + ux * corridor_len + px * half_perp, face_y + uy * corridor_len + py * half_perp),
                    (face_x + ux * corridor_len - px * half_perp, face_y + uy * corridor_len - py * half_perp),
                )
                for other in components:
                    if other is c or other.ref == c.ref:
                        continue
                    if not _same_side(c.side, other.side):
                        continue
                    if _explicit_overlap_allowed(c, other):
                        continue
                    o_box = _comp_courtyard_obb(other)
                    if _is_enclosing_exempt(c, other, box, o_box):
                        continue
                    if _polygon_overlaps_polygon(_obb_corners(*o_box), corridor_poly, tol=EPS):
                        findings.append(
                            Finding(
                                check="connector_mating_access",
                                severity="WARN",
                                net="MECHANICAL",
                                layer=c.side,
                                message=(
                                    f"Component {other.ref} ({other.side}) blocks the mating corridor "
                                    f"in front of connector {c.ref}"
                                ),
                                coords_mm=[_round_pt(o_box[0], o_box[1]), _round_pt(face_x, face_y)],
                                details={
                                    "kind": "connector_mating_corridor_blocked",
                                    "connector": c.ref,
                                    "blocking_component": other.ref,
                                },
                            )
                        )

    return findings


def check_th_opposite_side_clearance(
    components: list[Component],
    pads: list[Pad],
    config: CheckConfig,
) -> list[Finding]:
    """Check TH pads against foreign component bodies/courtyards on the opposite outer side."""
    del config  # fixed 0.30 mm threshold per spec
    warn_gap = 0.30
    if not components or not pads:
        return []
    pad_map = _build_comp_pad_map(pads)
    comp_by_ref = {c.ref: c for c in components}
    comp_by_id = {c.comp_id: c for c in components if c.comp_id}

    active_comps: list[tuple[Component, OBB, tuple[float, float, float, float]]] = []
    for c in components:
        if _is_dummy_footprint(c, pad_map):
            continue
        box = _comp_body_obb(c)
        if box[2] <= 0 or box[3] <= 0:
            continue
        active_comps.append((c, box, _obb_aabb(*box)))

    findings: list[Finding] = []
    for p in pads:
        if not p.is_through_hole:
            continue
        owner = (comp_by_id.get(p.comp_id) if p.comp_id else None) or comp_by_ref.get(p.comp)
        if owner is not None and owner.side == "top":
            opp_sides = {"bottom"}
        elif owner is not None and owner.side == "bottom":
            opp_sides = {"top"}
        else:
            opp_sides = {"top", "bottom"}

        p_obb = _pad_obb(p)
        p_aabb = _obb_aabb(*p_obb)
        pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id

        for c, c_box, c_aabb in active_comps:
            if _pad_belongs_to_comp(p, c):
                continue
            if c.side not in opp_sides and c.side != "both":
                continue
            if _aabb_gap_exceeds(p_aabb, c_aabb, warn_gap + 0.05):
                continue
            if owner is not None:
                if _is_enclosing_exempt(c, owner, c_box, _comp_body_obb(owner)):
                    continue
            elif _is_enclosure_like(c) and _point_to_obb_dist(p.x, p.y, *c_box) < 0:
                continue
            gap = _obb_to_obb_gap(p_obb, c_box)
            if gap >= warn_gap - EPS:
                continue
            sev = "ERROR" if gap <= EPS else "WARN"
            kind = "th_opposite_side_collision" if gap <= EPS else "th_opposite_side_tight"
            findings.append(
                Finding(
                    check="th_opposite_side_clearance",
                    severity=sev,
                    net=p.net or "UNASSIGNED",
                    layer=c.side,
                    message=(
                        f"Through-hole pad {pad_label} (net {p.net or 'UNASSIGNED'}) "
                        f"{'overlaps' if gap <= EPS else f'is only {gap:.3f} mm from'} "
                        f"opposite-side component {c.ref} ({c.side})"
                    ),
                    coords_mm=[_round_pt(p.x, p.y), _round_pt(c_box[0], c_box[1])],
                    details={
                        "kind": kind,
                        "pad_id": p.pad_id,
                        "pad_label": pad_label,
                        "foreign_comp": c.ref,
                        "opposite_side": c.side,
                        "gap_mm": round(gap, 4),
                        "threshold_mm": warn_gap,
                    },
                )
            )
    return findings


def _estimate_comp_min_pitch(c: Component, pad_map: dict[str, list[Pad]]) -> float | None:
    seen: set[int] = set()
    cpads: list[Pad] = []
    for key in (c.ref, c.comp_id):
        if key:
            for p in pad_map.get(key, ()):
                if id(p) not in seen:
                    seen.add(id(p))
                    cpads.append(p)
    if len(cpads) < 2:
        return None
    best = float("inf")
    for i in range(len(cpads)):
        pi = cpads[i]
        nearest = float("inf")
        for j in range(len(cpads)):
            if i == j:
                continue
            pj = cpads[j]
            d = math.hypot(pi.x - pj.x, pi.y - pj.y)
            if d > 1e-4 and d < nearest:
                nearest = d
        if nearest < best:
            best = nearest
    return best if math.isfinite(best) else None


def check_tall_component_rework_clearance(
    components: list[Component],
    pads: list[Pad],
    config: CheckConfig,
) -> list[Finding]:
    """Metadata-gated check: flag tall parts (>= 5.0 mm) too close to fine-pitch/BGA/QFN ICs."""
    if not any(c.height_mm is not None for c in components):
        return []

    pad_map = _build_comp_pad_map(pads)
    rework_gap = config.rework_gap_mm
    tall_comps = [c for c in components if c.height_mm is not None and c.height_mm >= 5.0]
    if not tall_comps:
        return []

    fine_targets: list[tuple[Component, str, OBB, tuple[float, float, float, float]]] = []
    for c in components:
        if _is_dummy_footprint(c, pad_map):
            continue
        hay = f"{c.package} {c.comp_type}"
        is_bga_qfn = bool(_BGA_QFN_RE.search(hay))
        pitch = _estimate_comp_min_pitch(c, pad_map)
        is_fine_pitch = pitch is not None and pitch <= 0.50 + EPS
        if is_bga_qfn or is_fine_pitch:
            reason = "BGA/QFN" if is_bga_qfn else f"fine-pitch ({pitch:.2f} mm)"
            box = _comp_body_obb(c)
            fine_targets.append((c, reason, box, _obb_aabb(*box)))

    if not fine_targets:
        return []

    findings: list[Finding] = []
    for tall in tall_comps:
        t_box = _comp_body_obb(tall)
        t_aabb = _obb_aabb(*t_box)
        for target, reason, tgt_box, tgt_aabb in fine_targets:
            if target is tall or target.ref == tall.ref:
                continue
            if not _same_side(tall.side, target.side):
                continue
            if _aabb_gap_exceeds(t_aabb, tgt_aabb, rework_gap + 0.05):
                continue
            if _is_enclosing_exempt(tall, target, t_box, tgt_box):
                continue
            gap = _obb_to_obb_gap(t_box, tgt_box)
            if gap >= rework_gap - EPS:
                continue
            findings.append(
                Finding(
                    check="tall_component_rework_clearance",
                    severity="WARN",
                    net="MECHANICAL",
                    layer=tall.side,
                    message=(
                        f"Tall component {tall.ref} (height={tall.height_mm:.1f} mm) is only {gap:.3f} mm "
                        f"from {reason} component {target.ref} (min rework gap {rework_gap:.2f} mm)"
                    ),
                    coords_mm=[_round_pt(t_box[0], t_box[1]), _round_pt(tgt_box[0], tgt_box[1])],
                    details={
                        "kind": "tall_rework_clearance",
                        "tall_component": tall.ref,
                        "tall_height_mm": tall.height_mm,
                        "target_component": target.ref,
                        "target_reason": reason,
                        "gap_mm": round(gap, 4),
                        "threshold_mm": rework_gap,
                    },
                )
            )
    return findings
