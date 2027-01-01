"""Part 4: Differential-Pair Coupling & Via Symmetry (TI SLLA414 / USB 3.x)."""

from __future__ import annotations

import math
from collections import defaultdict
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from .geometry import point_to_segment_distance
from .models import BoardData, DiffPair, Finding, Pad, Point, SIConfig, Track, Via


def _match_vias_nearest_neighbor(
    vias_p: Sequence[Via],
    vias_n: Sequence[Via],
) -> Tuple[List[float], List[Tuple[Via, Via, float]]]:
    """One-to-one nearest-neighbor matching between equal-length P/N via lists."""
    pairs: List[Tuple[float, int, int]] = []
    for i, vp in enumerate(vias_p):
        for j, vn in enumerate(vias_n):
            pairs.append((math.hypot(vp.x - vn.x, vp.y - vn.y), i, j))
    pairs.sort(key=lambda item: (item[0], item[1], item[2]))
    used_p: Set[int] = set()
    used_n: Set[int] = set()
    dists: List[float] = []
    matched: List[Tuple[Via, Via, float]] = []
    for d, i, j in pairs:
        if i in used_p or j in used_n:
            continue
        used_p.add(i)
        used_n.add(j)
        dists.append(d)
        matched.append((vias_p[i], vias_n[j], d))
    return dists, matched


def _sample_tracks_for_coupling(
    own_tracks: Sequence[Track],
    partner_tracks: Sequence[Track],
    excl_pads: Sequence[Pad],
    dp: DiffPair,
    cfg: SIConfig,
) -> Dict[str, Any]:
    """Sample own_tracks uniformly and measure separation/layer match against partner_tracks."""
    step = max(cfg.diff_pair_sample_step_mm, 1e-3)
    excl_r = max(cfg.diff_pair_fanout_excl_mm, 0.0)
    default_sep = cfg.diff_pair_default_sep_mm

    partner_by_layer: Dict[str, List[Track]] = defaultdict(list)
    for pt in partner_tracks:
        partner_by_layer[pt.layer].append(pt)

    total_len = 0.0
    coupled_len = 0.0
    uncoupled_len = 0.0
    layer_mismatch_len = 0.0
    raw_max_sep = 0.0
    body_max_sep = 0.0
    body_worst_pt: Optional[Point] = None
    raw_worst_pt: Optional[Point] = None
    has_body_sample = False

    for tr in own_tracks:
        seg_len = tr.length
        if seg_len <= 1e-6:
            continue
        n_steps = max(1, int(math.ceil(seg_len / step)))
        ds = seg_len / n_steps

        if dp.spacing_mm is not None:
            w_ref = dp.width_mm if dp.width_mm is not None else tr.width
            sep_thresh = max(default_sep, 2.5 * (w_ref + dp.spacing_mm))
        else:
            sep_thresh = default_sep

        same_layer_partner = partner_by_layer.get(tr.layer, ())

        for i in range(n_steps):
            frac = (i + 0.5) / n_steps
            px = tr.sx + (tr.ex - tr.sx) * frac
            py = tr.sy + (tr.ey - tr.sy) * frac
            pt = (px, py)

            # Closest same-layer partner distance
            d_same = math.inf
            for p_tr in same_layer_partner:
                d = point_to_segment_distance(pt, p_tr.start, p_tr.end)
                if d < d_same:
                    d_same = d

            # Closest any-layer partner distance
            d_any = d_same
            closest_layer_diff = False
            for p_tr in partner_tracks:
                if p_tr.layer == tr.layer:
                    continue
                d = point_to_segment_distance(pt, p_tr.start, p_tr.end)
                if d < d_any - 1e-6:
                    d_any = d
                    closest_layer_diff = True

            if not math.isfinite(d_same) and math.isfinite(d_any):
                closest_layer_diff = True

            is_coupled = d_same <= sep_thresh
            total_len += ds
            if is_coupled:
                coupled_len += ds
            else:
                uncoupled_len += ds
            if closest_layer_diff and not is_coupled:
                layer_mismatch_len += ds

            sep_val = d_any if math.isfinite(d_any) else d_same
            if math.isfinite(sep_val):
                if sep_val > raw_max_sep:
                    raw_max_sep = sep_val
                    raw_worst_pt = pt

            in_fanout = False
            if excl_r > 0.0 and excl_pads:
                for pad in excl_pads:
                    if math.hypot(px - pad.x, py - pad.y) <= excl_r:
                        in_fanout = True
                        break

            if not in_fanout:
                has_body_sample = True
                if math.isfinite(sep_val) and sep_val > body_max_sep:
                    body_max_sep = sep_val
                    body_worst_pt = pt

    return {
        "total_len": total_len,
        "coupled_len": coupled_len,
        "uncoupled_len": uncoupled_len,
        "layer_mismatch_len": layer_mismatch_len,
        "raw_max_sep": raw_max_sep,
        "body_max_sep": body_max_sep,
        "has_body_sample": has_body_sample,
        "body_worst_pt": body_worst_pt,
        "raw_worst_pt": raw_worst_pt,
    }


def analyze_diff_pair_coupling_and_vias(
    board: BoardData,
    cfg: Optional[SIConfig] = None,
) -> List[Dict[str, Any]]:
    """Measure coupling metrics and via symmetry for every differential pair on board."""
    config = cfg or SIConfig()
    if not board.diff_pairs:
        return []

    tracks_by_net: Dict[str, List[Track]] = defaultdict(list)
    for t in board.tracks:
        tracks_by_net[t.net].append(t)

    vias_by_net: Dict[str, List[Via]] = defaultdict(list)
    for v in board.vias:
        vias_by_net[v.net].append(v)

    pads_by_net: Dict[str, List[Pad]] = defaultdict(list)
    for p in board.pads:
        pads_by_net[p.net].append(p)

    results: List[Dict[str, Any]] = []
    for dp in sorted(board.diff_pairs, key=lambda d: (d.name, d.pos_net, d.neg_net)):
        p_tracks = tracks_by_net.get(dp.pos_net, [])
        n_tracks = tracks_by_net.get(dp.neg_net, [])
        p_vias = vias_by_net.get(dp.pos_net, [])
        n_vias = vias_by_net.get(dp.neg_net, [])
        excl_pads = list(pads_by_net.get(dp.pos_net, ())) + list(pads_by_net.get(dp.neg_net, ()))

        len_p = sum(t.length for t in p_tracks)
        len_n = sum(t.length for t in n_tracks)
        max_len = max(len_p, len_n)
        skew_mm = abs(len_p - len_n)

        layers_p = sorted({t.layer for t in p_tracks})
        layers_n = sorted({t.layer for t in n_tracks})
        all_layers = sorted(set(layers_p) | set(layers_n))

        # Symmetric coupling sampling over P->N and N->P
        if p_tracks and n_tracks:
            mp = _sample_tracks_for_coupling(p_tracks, n_tracks, excl_pads, dp, config)
            mn = _sample_tracks_for_coupling(n_tracks, p_tracks, excl_pads, dp, config)
            tot_both = mp["total_len"] + mn["total_len"]
            coupled_ratio = ((mp["coupled_len"] + mn["coupled_len"]) / tot_both) if tot_both > 1e-6 else 0.0
            uncoupled_len_mm = 0.5 * (mp["uncoupled_len"] + mn["uncoupled_len"])
            layer_mismatch_len_mm = 0.5 * (mp["layer_mismatch_len"] + mn["layer_mismatch_len"])
            raw_max_sep_mm = max(mp["raw_max_sep"], mn["raw_max_sep"])
            if mp["has_body_sample"] or mn["has_body_sample"]:
                if mp["body_max_sep"] >= mn["body_max_sep"]:
                    body_max_sep_mm = mp["body_max_sep"]
                    worst_pt = mp["body_worst_pt"] or mn["body_worst_pt"] or mp["raw_worst_pt"]
                else:
                    body_max_sep_mm = mn["body_max_sep"]
                    worst_pt = mn["body_worst_pt"] or mp["body_worst_pt"] or mn["raw_worst_pt"]
            else:
                body_max_sep_mm = 0.0
                worst_pt = mp["raw_worst_pt"] or mn["raw_worst_pt"]
        else:
            coupled_ratio = 0.0
            uncoupled_len_mm = max_len
            layer_mismatch_len_mm = 0.0
            raw_max_sep_mm = 0.0
            body_max_sep_mm = 0.0
            worst_pt = None

        # Via symmetry
        vias_p_count = len(p_vias)
        vias_n_count = len(n_vias)
        max_via_pair_dist_mm: Optional[float] = None
        via_worst_pt: Optional[Point] = None
        via_status = "PASS"
        if vias_p_count != vias_n_count:
            via_status = "ERROR"
            if p_vias:
                via_worst_pt = (p_vias[0].x, p_vias[0].y)
            elif n_vias:
                via_worst_pt = (n_vias[0].x, n_vias[0].y)
        elif vias_p_count > 0:
            dists, matched = _match_vias_nearest_neighbor(p_vias, n_vias)
            max_via_pair_dist_mm = max(dists) if dists else 0.0
            if matched:
                vp_w, vn_w, d_w = max(matched, key=lambda item: item[2])
                via_worst_pt = ((vp_w.x + vn_w.x) * 0.5, (vp_w.y + vn_w.y) * 0.5)
                if d_w > config.diff_pair_via_dist_error_mm:
                    via_status = "ERROR"
                elif d_w > config.diff_pair_via_dist_warn_mm:
                    via_status = "WARN"

        # Coupling status (skip very short direct connects < diff_pair_min_len_mm)
        coupling_status = "PASS"
        if max_len >= config.diff_pair_min_len_mm and p_tracks and n_tracks:
            if (
                coupled_ratio < config.diff_pair_coupled_ratio_error
                or body_max_sep_mm > config.diff_pair_body_max_sep_error_mm
                or uncoupled_len_mm > config.diff_pair_uncoupled_len_error_mm
            ):
                coupling_status = "ERROR"
            elif (
                coupled_ratio < config.diff_pair_coupled_ratio_warn
                or body_max_sep_mm > config.diff_pair_body_max_sep_warn_mm
            ):
                coupling_status = "WARN"

        # Combined status
        sev_rank = {"ERROR": 0, "WARN": 1, "PASS": 2}
        overall_status = min((coupling_status, via_status), key=lambda s: sev_rank[s])

        if dp.spacing_mm is not None:
            w_list = [t.width for t in p_tracks] + [t.width for t in n_tracks]
            w_ref = dp.width_mm if dp.width_mm is not None else (sum(w_list) / len(w_list) if w_list else 0.15)
            sep_threshold_mm = max(config.diff_pair_default_sep_mm, 2.5 * (w_ref + dp.spacing_mm))
        else:
            sep_threshold_mm = config.diff_pair_default_sep_mm

        results.append({
            "name": dp.name,
            "pos_net": dp.pos_net,
            "neg_net": dp.neg_net,
            "len_p_mm": round(len_p, 4),
            "len_n_mm": round(len_n, 4),
            "skew_mm": round(skew_mm, 4),
            "layers": all_layers,
            "layers_p": layers_p,
            "layers_n": layers_n,
            "sep_threshold_mm": round(sep_threshold_mm, 4),
            "coupled_ratio": round(coupled_ratio, 4),
            "uncoupled_len_mm": round(uncoupled_len_mm, 4),
            "layer_mismatch_len_mm": round(layer_mismatch_len_mm, 4),
            "body_max_sep_mm": round(body_max_sep_mm, 4),
            "raw_max_sep_mm": round(raw_max_sep_mm, 4),
            "worst_pt": [round(worst_pt[0], 4), round(worst_pt[1], 4)] if worst_pt else None,
            "vias_p": vias_p_count,
            "vias_n": vias_n_count,
            "max_via_pair_dist_mm": round(max_via_pair_dist_mm, 4) if max_via_pair_dist_mm is not None else None,
            "via_worst_pt": [round(via_worst_pt[0], 4), round(via_worst_pt[1], 4)] if via_worst_pt else None,
            "coupling_status": coupling_status,
            "via_status": via_status,
            "status": overall_status,
        })

    return results


def _check_diff_pair_coupling_and_vias(
    board: BoardData,
    cfg: SIConfig,
    enabled: Set[str],
) -> List[Finding]:
    findings: List[Finding] = []
    for m in analyze_diff_pair_coupling_and_vias(board, cfg):
        pair_label = m["name"] or f"{m['pos_net']}/{m['neg_net']}"
        net_field = f"{m['pos_net']},{m['neg_net']}"
        layer_field = ",".join(m["layers"]) if m["layers"] else "ALL"

        # Coupling findings
        c_status = m["coupling_status"]
        if c_status == "ERROR" and "diff_pair_uncoupled" in enabled:
            coords = [m["worst_pt"]] if m["worst_pt"] else []
            findings.append(
                Finding(
                    check="diff_pair_uncoupled",
                    severity="ERROR",
                    net=net_field,
                    layer=layer_field,
                    message=(
                        f"Pair {pair_label}: uncoupled/diverged (coupled_ratio={m['coupled_ratio']*100:.1f}%, "
                        f"body_max_sep={m['body_max_sep_mm']:.2f} mm, uncoupled_len={m['uncoupled_len_mm']:.2f} mm, "
                        f"layer_mismatch={m['layer_mismatch_len_mm']:.2f} mm)"
                    ),
                    coords_mm=coords,
                    details=dict(m),
                )
            )
        elif c_status == "WARN" and "diff_pair_coupling_loose" in enabled:
            coords = [m["worst_pt"]] if m["worst_pt"] else []
            findings.append(
                Finding(
                    check="diff_pair_coupling_loose",
                    severity="WARN",
                    net=net_field,
                    layer=layer_field,
                    message=(
                        f"Pair {pair_label}: loose coupling (coupled_ratio={m['coupled_ratio']*100:.1f}%, "
                        f"body_max_sep={m['body_max_sep_mm']:.2f} mm, uncoupled_len={m['uncoupled_len_mm']:.2f} mm, "
                        f"layer_mismatch={m['layer_mismatch_len_mm']:.2f} mm)"
                    ),
                    coords_mm=coords,
                    details=dict(m),
                )
            )

        # Via symmetry findings
        v_status = m["via_status"]
        if v_status in ("ERROR", "WARN") and "diff_pair_via_asymmetry" in enabled:
            coords = [m["via_worst_pt"]] if m["via_worst_pt"] else []
            if m["vias_p"] != m["vias_n"]:
                msg = f"Pair {pair_label}: asymmetric via count (P={m['vias_p']}, N={m['vias_n']})"
            else:
                msg = (
                    f"Pair {pair_label}: asymmetric via pair spacing "
                    f"(max_via_pair_dist={m['max_via_pair_dist_mm']:.2f} mm, "
                    f"P={m['vias_p']}, N={m['vias_n']})"
                )
            findings.append(
                Finding(
                    check="diff_pair_via_asymmetry",
                    severity=v_status,
                    net=net_field,
                    layer=layer_field,
                    message=msg,
                    coords_mm=coords,
                    details=dict(m),
                )
            )

    return findings
