"""KiCad pcbnew adapter for applying a DeltaPatch JSON to a .kicad_pcb file.

Uses an optional `pcbnew` import so the package stays pure Python stdlib when
KiCad's Python bindings are not installed.
"""

from __future__ import annotations

import json
import os
from typing import Any, Dict, List, Optional, Tuple

try:
    import pcbnew  # type: ignore
except ImportError:  # pragma: no cover - optional runtime dependency
    pcbnew = None  # type: ignore

DEFAULT_MATCH_TOL = 0.02


def _mm_vec(x: float, y: float) -> Any:
    if hasattr(pcbnew, "VECTOR2I"):
        return pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))
    return pcbnew.wxPointMM(x, y)


def _track_matches(ki_track: Any, spec: Dict[str, Any], tol: float = DEFAULT_MATCH_TOL) -> bool:
    if ki_track.Type() != pcbnew.PCB_TRACE_T:
        return False
    if ki_track.GetNetname() != spec.get("net", ""):
        return False
    if ki_track.GetLayerName() != spec.get("layer", ""):
        return False
    start = ki_track.GetStart()
    end = ki_track.GetEnd()
    sx, sy = pcbnew.ToMM(start.x), pcbnew.ToMM(start.y)
    ex, ey = pcbnew.ToMM(end.x), pcbnew.ToMM(end.y)
    x1, y1 = float(spec["x1"]), float(spec["y1"])
    x2, y2 = float(spec["x2"]), float(spec["y2"])
    fwd = (
        abs(sx - x1) <= tol
        and abs(sy - y1) <= tol
        and abs(ex - x2) <= tol
        and abs(ey - y2) <= tol
    )
    rev = (
        abs(sx - x2) <= tol
        and abs(sy - y2) <= tol
        and abs(ex - x1) <= tol
        and abs(ey - y1) <= tol
    )
    return fwd or rev


def _via_matches(ki_via: Any, spec: Dict[str, Any], tol: float = DEFAULT_MATCH_TOL) -> bool:
    if ki_via.Type() != pcbnew.PCB_VIA_T:
        return False
    if ki_via.GetNetname() != spec.get("net", ""):
        return False
    pos = ki_via.GetPosition()
    vx, vy = pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y)
    return abs(vx - float(spec["x"])) <= tol and abs(vy - float(spec["y"])) <= tol


def _get_or_find_net(board: Any, net_name: str) -> Any:
    netinfo = board.FindNet(net_name)
    if netinfo is not None:
        return netinfo
    return None


def _track_spec_matches(a: Dict[str, Any], b: Dict[str, Any], tol: float = DEFAULT_MATCH_TOL) -> bool:
    if a.get("net", "") != b.get("net", "") or a.get("layer", "") != b.get("layer", ""):
        return False
    ax1, ay1, ax2, ay2 = float(a["x1"]), float(a["y1"]), float(a["x2"]), float(a["y2"])
    bx1, by1, bx2, by2 = float(b["x1"]), float(b["y1"]), float(b["x2"]), float(b["y2"])
    fwd = (
        abs(ax1 - bx1) <= tol
        and abs(ay1 - by1) <= tol
        and abs(ax2 - bx2) <= tol
        and abs(ay2 - by2) <= tol
    )
    rev = (
        abs(ax1 - bx2) <= tol
        and abs(ay1 - by2) <= tol
        and abs(ax2 - bx1) <= tol
        and abs(ay2 - by1) <= tol
    )
    return fwd or rev


def _via_spec_matches(a: Dict[str, Any], b: Dict[str, Any], tol: float = DEFAULT_MATCH_TOL) -> bool:
    if a.get("net", "") != b.get("net", ""):
        return False
    return (
        abs(float(a["x"]) - float(b["x"])) <= tol
        and abs(float(a["y"]) - float(b["y"])) <= tol
    )


def _consolidate_patch(
    patch_data: Dict[str, Any], tol: float = DEFAULT_MATCH_TOL
) -> Dict[str, Any]:
    """Cancel intermediate cross-pass add/remove pairs and collapse chained move_vias."""
    rem_tracks = list(patch_data.get("remove_tracks", []))
    add_tracks = list(patch_data.get("add_tracks", []))
    rem_vias = list(patch_data.get("remove_vias", []))
    add_vias = list(patch_data.get("add_vias", []))
    move_vias = list(patch_data.get("move_vias", []))
    modify_widths = list(patch_data.get("modify_widths", []))

    # Cancel matching add_tracks <-> remove_tracks pairs
    kept_rem_t: List[Dict[str, Any]] = []
    used_add_t: set[int] = set()
    for rspec in rem_tracks:
        matched_idx: Optional[int] = None
        for ai, aspec in enumerate(add_tracks):
            if ai in used_add_t:
                continue
            if _track_spec_matches(rspec, aspec, tol=tol):
                matched_idx = ai
                break
        if matched_idx is not None:
            used_add_t.add(matched_idx)
        else:
            kept_rem_t.append(rspec)
    kept_add_t = [a for ai, a in enumerate(add_tracks) if ai not in used_add_t]

    # Cancel matching add_vias <-> remove_vias pairs
    kept_rem_v: List[Dict[str, Any]] = []
    used_add_v: set[int] = set()
    for rspec in rem_vias:
        matched_idx = None
        for ai, aspec in enumerate(add_vias):
            if ai in used_add_v:
                continue
            if _via_spec_matches(rspec, aspec, tol=tol):
                matched_idx = ai
                break
        if matched_idx is not None:
            used_add_v.add(matched_idx)
        else:
            kept_rem_v.append(rspec)
    kept_add_v = [a for ai, a in enumerate(add_vias) if ai not in used_add_v]

    # Collapse chained move_vias: A -> B followed by B -> C becomes A -> C
    chains: List[Dict[str, Any]] = []
    for entry in move_vias:
        f_spec = entry["from"]
        t_spec = entry["to"]
        extended = False
        for ch in chains:
            if _via_spec_matches(ch["to"], f_spec, tol=tol):
                ch["to"] = t_spec
                extended = True
                break
        if not extended:
            chains.append({"from": f_spec, "to": t_spec})
    kept_move_v = [
        ch for ch in chains if not _via_spec_matches(ch["from"], ch["to"], tol=tol)
    ]

    # Drop modify_widths entries for tracks that were subsequently removed,
    # and collapse multiple width modifications on the same track to the latest value.
    kept_mod_w: List[Dict[str, Any]] = []
    for entry in modify_widths:
        tspec = entry.get("track", {})
        if any(_track_spec_matches(tspec, rspec, tol=tol) for rspec in kept_rem_t):
            continue
        replaced = False
        for existing in kept_mod_w:
            if _track_spec_matches(existing.get("track", {}), tspec, tol=tol):
                existing["new_width"] = entry["new_width"]
                replaced = True
                break
        if not replaced:
            kept_mod_w.append(dict(entry))

    return {
        "remove_tracks": kept_rem_t,
        "add_tracks": kept_add_t,
        "move_vias": kept_move_v,
        "remove_vias": kept_rem_v,
        "add_vias": kept_add_v,
        "modify_widths": kept_mod_w,
        "metadata": patch_data.get("metadata", {}),
    }


def apply_patch_to_kicad(
    pcb_path: str,
    patch_data: Dict[str, Any],
    out_path: Optional[str] = None,
    tol: float = DEFAULT_MATCH_TOL,
) -> Dict[str, Any]:
    """Apply a DeltaPatch dict to a `.kicad_pcb` via `pcbnew`, refill zones, and save.

    Snapshots all existing tracks and vias ONCE before any board.Remove() / board.Add()
    calls (required for KiCad 10 safety) and consolidates intermediate cross-pass pairs.
    """
    if pcbnew is None:
        raise RuntimeError(
            "pcbnew is not available in this Python environment. "
            "Run with KiCad's bundled Python to apply patches to .kicad_pcb files."
        )

    consolidated = _consolidate_patch(patch_data, tol=tol)
    board = pcbnew.LoadBoard(pcb_path)
    counts = {
        "removed_tracks": 0,
        "added_tracks": 0,
        "moved_vias": 0,
        "removed_vias": 0,
        "added_vias": 0,
        "modified_widths": 0,
        "unmatched": 0,
    }

    # Snapshot all tracks and vias ONCE before any mutation (KiCad 10 iterator safety)
    all_items = list(board.GetTracks())
    snap_tracks: List[Any] = [it for it in all_items if it.Type() == pcbnew.PCB_TRACE_T]
    snap_vias: List[Any] = [it for it in all_items if it.Type() == pcbnew.PCB_VIA_T]
    removed_track_ids: set[int] = set()
    removed_via_ids: set[int] = set()

    # 1. Remove tracks
    for spec in consolidated.get("remove_tracks", []):
        matched = None
        for item in snap_tracks:
            if id(item) in removed_track_ids:
                continue
            if _track_matches(item, spec, tol=tol):
                matched = item
                break
        if matched is not None:
            removed_track_ids.add(id(matched))
            board.Remove(matched)
            counts["removed_tracks"] += 1
        else:
            counts["unmatched"] += 1

    # 2. Modify track widths
    for entry in consolidated.get("modify_widths", []):
        spec = entry.get("track", {})
        new_w = float(entry["new_width"])
        matched = None
        for item in snap_tracks:
            if id(item) in removed_track_ids:
                continue
            if _track_matches(item, spec, tol=tol):
                matched = item
                break
        if matched is not None:
            matched.SetWidth(pcbnew.FromMM(new_w))
            counts["modified_widths"] += 1
        else:
            counts["unmatched"] += 1

    # 3. Move vias
    for entry in consolidated.get("move_vias", []):
        from_spec = entry["from"]
        to_spec = entry["to"]
        matched = None
        for item in snap_vias:
            if id(item) in removed_via_ids:
                continue
            if _via_matches(item, from_spec, tol=tol):
                matched = item
                break
        if matched is not None:
            matched.SetPosition(_mm_vec(float(to_spec["x"]), float(to_spec["y"])))
            counts["moved_vias"] += 1
        else:
            counts["unmatched"] += 1

    # 4. Remove vias
    for spec in consolidated.get("remove_vias", []):
        matched = None
        for item in snap_vias:
            if id(item) in removed_via_ids:
                continue
            if _via_matches(item, spec, tol=tol):
                matched = item
                break
        if matched is not None:
            removed_via_ids.add(id(matched))
            board.Remove(matched)
            counts["removed_vias"] += 1
        else:
            counts["unmatched"] += 1

    # 5. Add tracks
    for spec in consolidated.get("add_tracks", []):
        trk = pcbnew.PCB_TRACK(board)
        trk.SetStart(_mm_vec(float(spec["x1"]), float(spec["y1"])))
        trk.SetEnd(_mm_vec(float(spec["x2"]), float(spec["y2"])))
        trk.SetWidth(pcbnew.FromMM(float(spec["width"])))
        layer_id = board.GetLayerID(spec["layer"])
        trk.SetLayer(layer_id)
        netinfo = _get_or_find_net(board, spec["net"])
        if netinfo is not None:
            trk.SetNet(netinfo)
        board.Add(trk)
        counts["added_tracks"] += 1

    # 6. Add vias
    for spec in consolidated.get("add_vias", []):
        via = pcbnew.PCB_VIA(board)
        via.SetPosition(_mm_vec(float(spec["x"]), float(spec["y"])))
        via.SetWidth(pcbnew.FromMM(float(spec["diameter"])))
        via.SetDrill(pcbnew.FromMM(float(spec["drill"])))
        layers: List[str] = list(spec.get("layers", ["F.Cu", "B.Cu"]))
        if len(layers) >= 2:
            via.SetLayerPair(board.GetLayerID(layers[0]), board.GetLayerID(layers[-1]))
        netinfo = _get_or_find_net(board, spec["net"])
        if netinfo is not None:
            via.SetNet(netinfo)
        board.Add(via)
        counts["added_vias"] += 1

    # 7. Refill all copper zones
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())

    # 8. Save safely
    target = out_path or pcb_path
    os.makedirs(os.path.dirname(os.path.abspath(target)), exist_ok=True)
    pcbnew.SaveBoard(target, board)

    return {
        "pcb_in": pcb_path,
        "pcb_out": target,
        "counts": counts,
    }


def apply_patch_file(
    pcb_path: str,
    patch_json_path: str,
    out_path: Optional[str] = None,
    tol: float = DEFAULT_MATCH_TOL,
) -> Dict[str, Any]:
    """Load a DeltaPatch JSON file and apply it to a `.kicad_pcb` board."""
    with open(patch_json_path, "r", encoding="utf-8") as fh:
        patch_data = json.load(fh)
    return apply_patch_to_kicad(pcb_path, patch_data, out_path=out_path, tol=tol)
