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


def _coords_match(
    sx: float, sy: float, ex: float, ey: float,
    x1: float, y1: float, x2: float, y2: float,
    tol: float = DEFAULT_MATCH_TOL,
) -> bool:
    fwd = (
        abs(sx - x1) <= tol and abs(sy - y1) <= tol
        and abs(ex - x2) <= tol and abs(ey - y2) <= tol
    )
    rev = (
        abs(sx - x2) <= tol and abs(sy - y2) <= tol
        and abs(ex - x1) <= tol and abs(ey - y1) <= tol
    )
    return fwd or rev


def _track_spec_matches(a: Dict[str, Any], b: Dict[str, Any], tol: float = DEFAULT_MATCH_TOL) -> bool:
    if a.get("net", "") != b.get("net", ""):
        return False
    if a.get("layer", "") != b.get("layer", ""):
        return False
    return _coords_match(
        float(a["x1"]), float(a["y1"]), float(a["x2"]), float(a["y2"]),
        float(b["x1"]), float(b["y1"]), float(b["x2"]), float(b["y2"]),
        tol=tol,
    )


def _get_or_find_net(board: Any, net_name: str) -> Any:
    return board.FindNet(net_name)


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
        "cancelled_intermediate_tracks": 0,
        "moved_vias": 0,
        "removed_vias": 0,
        "added_vias": 0,
        "modified_widths": 0,
        "unmatched": 0,
    }

    # Snapshot all tracks and vias ONCE before any board.Remove() to avoid
    # KiCad 10 SWIG GetStart() invalidation and O(N*M) re-traversal.
    track_snap: List[Tuple[Any, str, str, float, float, float, float]] = []
    via_snap: List[Tuple[Any, str, float, float]] = []
    for item in board.GetTracks():
        if isinstance(item, pcbnew.PCB_VIA):
            pos = item.GetPosition()
            via_snap.append((
                item,
                item.GetNetname(),
                pcbnew.ToMM(pos.x),
                pcbnew.ToMM(pos.y),
            ))
        elif isinstance(item, pcbnew.PCB_TRACK):
            s = item.GetStart()
            e = item.GetEnd()
            track_snap.append((
                item,
                item.GetNetname(),
                board.GetLayerName(item.GetLayer()),
                pcbnew.ToMM(s.x),
                pcbnew.ToMM(s.y),
                pcbnew.ToMM(e.x),
                pcbnew.ToMM(e.y),
            ))

    pending_adds: List[Dict[str, Any]] = list(patch_data.get("add_tracks", []))
    used_track_idxs = set()
    to_remove_tracks: List[Any] = []

    # 1. Match tracks to remove (cancel against pending_adds if produced by an earlier pass)
    for spec in patch_data.get("remove_tracks", []):
        net = spec.get("net", "")
        layer = spec.get("layer", "")
        x1, y1, x2, y2 = float(spec["x1"]), float(spec["y1"]), float(spec["x2"]), float(spec["y2"])
        matched_idx = None
        for idx, (item, n, l, sx, sy, ex, ey) in enumerate(track_snap):
            if idx in used_track_idxs or n != net or l != layer:
                continue
            if _coords_match(sx, sy, ex, ey, x1, y1, x2, y2, tol=tol):
                matched_idx = idx
                break
        if matched_idx is not None:
            used_track_idxs.add(matched_idx)
            to_remove_tracks.append(track_snap[matched_idx][0])
            counts["removed_tracks"] += 1
        else:
            cancel_idx = None
            for a_idx, add_spec in enumerate(pending_adds):
                if _track_spec_matches(add_spec, spec, tol=tol):
                    cancel_idx = a_idx
                    break
            if cancel_idx is not None:
                pending_adds.pop(cancel_idx)
                counts["cancelled_intermediate_tracks"] += 1
            else:
                counts["unmatched"] += 1

    # 2. Modify track widths
    for entry in patch_data.get("modify_widths", []):
        spec = entry.get("track", {})
        new_w = float(entry["new_width"])
        net = spec.get("net", "")
        layer = spec.get("layer", "")
        x1, y1, x2, y2 = float(spec["x1"]), float(spec["y1"]), float(spec["x2"]), float(spec["y2"])
        matched_item = None
        for idx, (item, n, l, sx, sy, ex, ey) in enumerate(track_snap):
            if idx in used_track_idxs or n != net or l != layer:
                continue
            if _coords_match(sx, sy, ex, ey, x1, y1, x2, y2, tol=tol):
                matched_item = item
                break
        if matched_item is not None:
            matched_item.SetWidth(pcbnew.FromMM(new_w))
            counts["modified_widths"] += 1
        else:
            counts["unmatched"] += 1

    # 3. Move vias (update snapshot coords so chained moves resolve cleanly)
    removed_via_idxs = set()
    for entry in patch_data.get("move_vias", []):
        from_spec = entry["from"]
        to_spec = entry["to"]
        net = from_spec.get("net", "")
        fx, fy = float(from_spec["x"]), float(from_spec["y"])
        tx, ty = float(to_spec["x"]), float(to_spec["y"])
        matched_idx = None
        for idx, (item, n, vx, vy) in enumerate(via_snap):
            if idx in removed_via_idxs or n != net:
                continue
            if abs(vx - fx) <= tol and abs(vy - fy) <= tol:
                matched_idx = idx
                break
        if matched_idx is not None:
            item = via_snap[matched_idx][0]
            item.SetPosition(_mm_vec(tx, ty))
            via_snap[matched_idx] = (item, net, tx, ty)
            counts["moved_vias"] += 1
        else:
            counts["unmatched"] += 1

    # 4. Match vias to remove
    to_remove_vias: List[Any] = []
    for spec in patch_data.get("remove_vias", []):
        net = spec.get("net", "")
        vx0, vy0 = float(spec["x"]), float(spec["y"])
        matched_idx = None
        for idx, (item, n, vx, vy) in enumerate(via_snap):
            if idx in removed_via_idxs or n != net:
                continue
            if abs(vx - vx0) <= tol and abs(vy - vy0) <= tol:
                matched_idx = idx
                break
        if matched_idx is not None:
            removed_via_idxs.add(matched_idx)
            to_remove_vias.append(via_snap[matched_idx][0])
            counts["removed_vias"] += 1
        else:
            counts["unmatched"] += 1

    # Execute board removals after all matching is complete
    for item in to_remove_tracks:
        board.Remove(item)
    for item in to_remove_vias:
        board.Remove(item)

    # 5. Add tracks
    for spec in pending_adds:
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
