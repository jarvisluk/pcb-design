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


def apply_patch_to_kicad(
    pcb_path: str,
    patch_data: Dict[str, Any],
    out_path: Optional[str] = None,
    tol: float = DEFAULT_MATCH_TOL,
) -> Dict[str, Any]:
    """Apply a DeltaPatch dict to a `.kicad_pcb` via `pcbnew`, refill zones, and save."""
    if pcbnew is None:
        raise RuntimeError(
            "pcbnew is not available in this Python environment. "
            "Run with KiCad's bundled Python to apply patches to .kicad_pcb files."
        )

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

    # 1. Remove tracks
    for spec in patch_data.get("remove_tracks", []):
        matched = None
        for item in list(board.GetTracks()):
            if _track_matches(item, spec, tol=tol):
                matched = item
                break
        if matched is not None:
            board.Remove(matched)
            counts["removed_tracks"] += 1
        else:
            counts["unmatched"] += 1

    # 2. Modify track widths
    for entry in patch_data.get("modify_widths", []):
        spec = entry.get("track", {})
        new_w = float(entry["new_width"])
        matched = None
        for item in board.GetTracks():
            if _track_matches(item, spec, tol=tol):
                matched = item
                break
        if matched is not None:
            matched.SetWidth(pcbnew.FromMM(new_w))
            counts["modified_widths"] += 1
        else:
            counts["unmatched"] += 1

    # 3. Move vias
    for entry in patch_data.get("move_vias", []):
        from_spec = entry["from"]
        to_spec = entry["to"]
        matched = None
        for item in board.GetTracks():
            if _via_matches(item, from_spec, tol=tol):
                matched = item
                break
        if matched is not None:
            matched.SetPosition(_mm_vec(float(to_spec["x"]), float(to_spec["y"])))
            counts["moved_vias"] += 1
        else:
            counts["unmatched"] += 1

    # 4. Remove vias
    for spec in patch_data.get("remove_vias", []):
        matched = None
        for item in list(board.GetTracks()):
            if _via_matches(item, spec, tol=tol):
                matched = item
                break
        if matched is not None:
            board.Remove(matched)
            counts["removed_vias"] += 1
        else:
            counts["unmatched"] += 1

    # 5. Add tracks
    for spec in patch_data.get("add_tracks", []):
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
    for spec in patch_data.get("add_vias", []):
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
