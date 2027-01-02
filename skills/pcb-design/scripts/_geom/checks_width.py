"""All-net trace width uniformity, neck-down, and teardrop checks."""

from __future__ import annotations

import fnmatch
import math
import re
from collections import defaultdict
from typing import Any, Iterable

from .geometry import (
    _group_connected_segments,
    _pt_in_same_net_pour,
    _pt_near_pad,
    _pt_near_via,
    _pt_to_seg_dist_sq,
    _round_pt,
    _run_terminal_endpoints,
    _via_near_any_pad,
)
from .models import CheckConfig, EPS, Finding, Pad, Pour, Segment, Via
from .nets import _manifest_net_classes, is_gnd_net, is_high_speed_or_rf, is_power_net


def _is_pad_neckdown_run(
    run_segs: list[Segment],
    layer: str,
    net_pads: list[Pad],
    max_len_mm: float,
    snap: float,
) -> bool:
    total_len = sum(s.length for s in run_segs)
    if total_len > max_len_mm:
        return False
    for s in run_segs:
        if _pt_near_pad(s.sx, s.sy, layer, net_pads, snap * 4.0) or _pt_near_pad(
            s.ex, s.ey, layer, net_pads, snap * 4.0
        ):
            return True
    return False


def _is_fanout_via(
    via: Via,
    net_pads: list[Pad],
    all_vias: list[Via],
    config: CheckConfig,
) -> bool:
    # Require actual proximity to a component pad; crowd of vias alone far from pads
    # must not qualify as a component fanout via.
    return _via_near_any_pad(via, net_pads, config.via_fanout_pad_radius_mm)


_VOLT_WATT_RE = re.compile(
    r"(\d+(?:\.\d+)?)V.*?(\d+(?:\.\d+)?)W(?:$|[^A-Za-z])",
    re.IGNORECASE,
)
_AMPS_RE = re.compile(
    r"(?:^|[^0-9A-Za-z])(\d+(?:\.\d+)?)A(?:$|[^A-Za-z])",
    re.IGNORECASE,
)
HIGH_POWER_NET_RE = re.compile(
    r"^(?:VBUS|VBAT|VIN)(?:$|[_-]|[0-9])|^PWR_.*W(?:$|[_-]|[0-9])",
    re.IGNORECASE,
)
_SENSE_NET_TOKENS = ("SENSE", "KELVIN", "VSNS", "_FB", "FB_")


def infer_current_from_label(label: str) -> float | None:
    r"""Infer current in Amps from a net or netclass label.

    Supports:
      - ``(\d+(?:\.\d+)?)V.*?(\d+(?:\.\d+)?)W`` -> ``W / V`` (e.g. PWR_20V_65W -> 3.25 A)
      - ``(\d+(?:\.\d+)?)A`` -> ``A`` (e.g. PWR_5V_3A -> 3.0 A)
    """
    if not label:
        return None
    m_vw = _VOLT_WATT_RE.search(label)
    if m_vw:
        try:
            volts = float(m_vw.group(1))
            watts = float(m_vw.group(2))
            if volts > 0 and watts > 0:
                return round(watts / volts, 4)
        except (TypeError, ValueError):
            pass
    m_a = _AMPS_RE.search(label)
    if m_a:
        try:
            amps = float(m_a.group(1))
            if amps > 0:
                return round(amps, 4)
        except (TypeError, ValueError):
            pass
    return None


def is_high_power_net_name(net: str) -> bool:
    """Return True when net name matches high-power conventions (VBUS*/VBAT*/VIN*/PWR_*W)."""
    return bool(net and HIGH_POWER_NET_RE.search(net.strip()))


def _extract_netclass_labels(raw: dict[str, Any]) -> dict[str, list[str]]:
    """Extract mapping of net_name -> list of netclass labels from raw board JSON."""
    out: dict[str, list[str]] = defaultdict(list)
    if not isinstance(raw, dict):
        return out
    for key in ("net_classes", "netClasses", "netclasses", "netclass_map"):
        src = raw.get(key)
        if not isinstance(src, dict):
            continue
        for k, v in src.items():
            if isinstance(v, list):
                cls_name = str(k).strip()
                for net in v:
                    net_s = str(net).strip()
                    if net_s and cls_name:
                        out[net_s].append(cls_name)
            elif isinstance(v, str):
                net_s = str(k).strip()
                cls_name = v.strip()
                if net_s and cls_name:
                    out[net_s].append(cls_name)
            elif isinstance(v, dict):
                cls_name = str(v.get("name") or v.get("class") or v.get("netclass") or k).strip()
                members = v.get("nets") or v.get("members")
                if isinstance(members, list):
                    for net in members:
                        net_s = str(net).strip()
                        if net_s and cls_name:
                            out[net_s].append(cls_name)
                else:
                    net_s = str(k).strip()
                    if net_s and cls_name:
                        out[net_s].append(cls_name)
    return out


def resolve_rail_currents(
    raw: dict[str, Any] | None,
    nets: Iterable[str] = (),
) -> tuple[dict[str, float], set[str]]:
    """Resolve rail currents from explicit `rail_currents_a` plus net/netclass inference.

    Explicit `rail_currents_a` / `railCurrentsA` entries always take priority.
    Returns ``(currents_by_net, inferred_nets)``.
    """
    currents: dict[str, float] = {}
    inferred: set[str] = set()
    if not isinstance(raw, dict):
        return currents, inferred

    explicit = raw.get("rail_currents_a") or raw.get("railCurrentsA")
    if isinstance(explicit, dict):
        for net, raw_amps in explicit.items():
            try:
                amps = float(raw_amps)
            except (TypeError, ValueError):
                continue
            if amps > 0:
                currents[str(net).strip()] = amps

    nc_labels = _extract_netclass_labels(raw)
    all_nets: set[str] = {str(n).strip() for n in nets if str(n).strip()}
    all_nets.update(nc_labels.keys())

    for net in sorted(all_nets):
        if net in currents:
            continue
        upper_net = net.upper()
        if any(tok in upper_net for tok in _SENSE_NET_TOKENS):
            continue
        # Try netclass labels first, then the net name itself
        inferred_val: float | None = None
        for cls_label in nc_labels.get(net, ()):
            inferred_val = infer_current_from_label(cls_label)
            if inferred_val is not None:
                break
        if inferred_val is None:
            inferred_val = infer_current_from_label(net)
        if inferred_val is not None and inferred_val > 0:
            currents[net] = inferred_val
            inferred.add(net)

    return currents, inferred


def _is_teardrop_step_run(
    run_segs: list[Segment],
    layer: str,
    net_pads: list[Pad],
    net_vias: list[Via],
    max_len_mm: float,
    snap: float,
    *,
    net_segs: list[Segment] | None = None,
    nominal_w: float = 0.0,
    wtol: float = 0.02,
) -> bool:
    if max_len_mm <= 0 or not run_segs:
        return False
    if sum(s.length for s in run_segs) > max_len_mm:
        return False
    matched = False
    for x, y in _run_terminal_endpoints(run_segs, snap):
        if _pt_near_pad(x, y, layer, net_pads, snap * 4.0):
            matched = True
            continue
        for v in net_vias:
            if not _pt_near_via(x, y, v, snap * 4.0):
                continue
            # Guard against cross-layer width step: if opposite-layer same-net track
            # at this via continues wider than nominal_w + wtol, do not exempt as teardrop.
            if net_segs and nominal_w > 0:
                v_tol2 = max(snap * 2.0, v.diameter * 0.5 + 0.05) ** 2
                for s in net_segs:
                    if s.layer == layer:
                        continue
                    if s.width > nominal_w + wtol:
                        d2, _, _, _ = _pt_to_seg_dist_sq(v.x, v.y, s)
                        if d2 <= v_tol2:
                            return False
            matched = True
    return matched


def _is_via_fanout_neckdown_run(
    run_segs: list[Segment],
    w_val: float,
    nominal_w: float,
    layer_nominal_w: dict[str, float],
    net_segs: list[Segment],
    net_pads: list[Pad],
    net_vias: list[Via],
    all_vias: list[Via],
    max_via_len_mm: float,
    config: CheckConfig,
    snap: float,
) -> bool:
    if max_via_len_mm <= 0 or not run_segs or not net_vias or nominal_w <= 0:
        return False
    if config.via_neckdown_min_ratio > 0 and w_val < nominal_w * config.via_neckdown_min_ratio - 1e-9:
        return False
    if sum(s.length for s in run_segs) > max_via_len_mm:
        return False

    terminals = _run_terminal_endpoints(run_segs, snap)
    touching_via_indices: list[int] = []
    for idx, v in enumerate(net_vias):
        if any(_pt_near_via(x, y, v, snap * 4.0) for x, y in terminals):
            if _is_fanout_via(v, net_pads, all_vias, config):
                touching_via_indices.append(idx)
    if not touching_via_indices:
        return False

    wtol = config.width_tol_mm

    def _eff_nom(layer: str) -> float:
        return layer_nominal_w.get(layer, nominal_w)

    def _is_narrow_seg(seg: Segment) -> bool:
        return seg.width < _eff_nom(seg.layer) - wtol

    seg_by_id: dict[int, int] = {id(s): i for i, s in enumerate(net_segs)}
    segs_by_layer: dict[str, list[int]] = defaultdict(list)
    for i, s in enumerate(net_segs):
        segs_by_layer[s.layer].append(i)

    visited_segs: set[int] = set()
    visited_vias: set[int] = set()
    seg_queue: list[int] = []
    total_narrow_len = 0.0
    found_anchor_pad = False
    found_normal_trunk = False

    for s in run_segs:
        si = seg_by_id.get(id(s))
        if si is not None and si not in visited_segs:
            visited_segs.add(si)
            total_narrow_len += s.length
            seg_queue.append(si)
    if total_narrow_len > max_via_len_mm:
        return False

    def _visit_via(v_idx: int) -> bool:
        nonlocal total_narrow_len, found_anchor_pad, found_normal_trunk
        if v_idx in visited_vias:
            return True
        visited_vias.add(v_idx)
        v = net_vias[v_idx]
        if _via_near_any_pad(v, net_pads, config.via_fanout_pad_radius_mm):
            found_anchor_pad = True
        for i, s in enumerate(net_segs):
            if _pt_near_via(s.sx, s.sy, v, snap * 4.0) or _pt_near_via(s.ex, s.ey, v, snap * 4.0):
                if s.width >= _eff_nom(s.layer) - wtol:
                    found_normal_trunk = True
                elif i not in visited_segs:
                    visited_segs.add(i)
                    total_narrow_len += s.length
                    if total_narrow_len > max_via_len_mm:
                        return False
                    seg_queue.append(i)
        return True

    for vi in touching_via_indices:
        if not _visit_via(vi):
            return False

    while seg_queue:
        curr_idx = seg_queue.pop(0)
        curr = net_segs[curr_idx]
        for px, py in ((curr.sx, curr.sy), (curr.ex, curr.ey)):
            for other_idx in segs_by_layer.get(curr.layer, ()):
                if other_idx in visited_segs:
                    continue
                other = net_segs[other_idx]
                if (
                    math.hypot(px - other.sx, py - other.sy) <= snap
                    or math.hypot(px - other.ex, py - other.ey) <= snap
                ):
                    if not _is_narrow_seg(other):
                        found_normal_trunk = True
                        continue
                    visited_segs.add(other_idx)
                    total_narrow_len += other.length
                    if total_narrow_len > max_via_len_mm:
                        return False
                    seg_queue.append(other_idx)
            for vi, v in enumerate(net_vias):
                if vi in visited_vias:
                    continue
                if _pt_near_via(px, py, v, snap * 4.0) and not _visit_via(vi):
                    return False

    if total_narrow_len > max_via_len_mm:
        return False
    if not found_anchor_pad and not found_normal_trunk:
        return False
    return True


def _is_power_tree_branch_stepdown_run(
    run_segs: list[Segment],
    w_val: float,
    layer: str,
    net_segs: list[Segment],
    net_vias: list[Via],
    wtol: float,
    snap: float,
) -> bool:
    """Return True when ``run_segs`` is a clean monotonic power tree-branch step-down:
    taps off a continuing wider upstream trunk at exactly ONE junction (interior T-tap
    or >= 2 wider segments meeting at the tap node, on the same layer or via a same-net
    via) and never reconnects to any wider copper downstream.

    Rejects:
      - Mid-trunk bottlenecks (wide -> narrow -> wide: >= 2 wider contact points).
      - Inline width drops where the wider trunk ends at a degree-2 joint (only 1 wider
        segment terminating at the tap point, no continuing trunk).
      - Re-merged narrow branches forming a loop back onto wider copper.
    """
    if not run_segs:
        return False

    run_ids = {id(s) for s in run_segs}
    wider_segs = [s for s in net_segs if id(s) not in run_ids and s.width > w_val + wtol]
    if not wider_segs:
        return False

    pts: list[tuple[float, float]] = []
    for s in run_segs:
        for px, py in ((s.sx, s.sy), (s.ex, s.ey)):
            if not any(math.hypot(px - ux, py - uy) <= snap for ux, uy in pts):
                pts.append((px, py))

    contacts: list[list[object]] = []
    cluster_tol = max(snap * 4.0, 0.20)

    def _record_contact(cx: float, cy: float, continuing: bool) -> None:
        for c in contacts:
            if math.hypot(cx - float(c[0]), cy - float(c[1])) <= cluster_tol:
                if continuing:
                    c[2] = True
                return
        contacts.append([cx, cy, continuing])

    def _wider_hits_at_point(
        px: float,
        py: float,
        target_layer: str | None,
        tol: float,
    ) -> tuple[int, bool]:
        hit_count = 0
        has_interior = False
        tol2 = tol * tol
        for ws in wider_segs:
            if target_layer is not None and ws.layer != target_layer:
                continue
            d2, _, _, t = _pt_to_seg_dist_sq(px, py, ws)
            if d2 <= tol2:
                hit_count += 1
                if t * ws.length > tol and (1.0 - t) * ws.length > tol:
                    has_interior = True
        return hit_count, has_interior

    seg_tol = max(snap * 2.0, 0.05)
    for px, py in pts:
        cnt, interior = _wider_hits_at_point(px, py, layer, seg_tol)
        if cnt > 0:
            _record_contact(px, py, interior or cnt >= 2)
            continue
        for v in net_vias:
            if _pt_near_via(px, py, v, snap * 4.0):
                v_tol = max(snap * 2.0, v.diameter * 0.5 + 0.05)
                vcnt, vinterior = _wider_hits_at_point(v.x, v.y, None, v_tol)
                if vcnt > 0:
                    _record_contact(v.x, v.y, vinterior or vcnt >= 2)
                    break

    if len(contacts) != 1:
        return False
    return bool(contacts[0][2])


def check_trace_width_uniformity(
    segments_by_net: dict[str, list[Segment]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
    vias_by_net: dict[str, list[Via]] | None = None,
    all_vias: list[Via] | None = None,
) -> list[Finding]:
    findings: list[Finding] = []
    snap = config.snap_tol_mm
    wtol = config.width_tol_mm
    if all_vias is None:
        all_vias_resolved: list[Via] = (
            [v for vs in vias_by_net.values() for v in vs] if vias_by_net else []
        )
    else:
        all_vias_resolved = list(all_vias)

    for net, net_segs in sorted(segments_by_net.items()):
        valid_segs = [s for s in net_segs if s.width > 0]
        if not valid_segs:
            continue

        net_pads = pads_by_net.get(net, [])
        net_vias = (vias_by_net or {}).get(net, [])
        net_classes = _manifest_net_classes(config)
        is_pwr = is_power_net(net, config.power_net_patterns, net_classes.get("signal")) or is_gnd_net(net, net_classes.get("gnd"))
        is_hs = is_high_speed_or_rf(net, diff_net_set)
        is_critical = is_pwr or is_hs

        # Determine explicit minimum width rule if any
        explicit_min_w: float | None = None
        for pat, min_w in config.min_width_rules:
            if fnmatch.fnmatchcase(net.upper(), pat.upper()):
                explicit_min_w = max(explicit_min_w or 0.0, min_w)

        # Decide whether to evaluate per-layer or whole-net
        per_layer = (
            config.allow_power_layer_width_change
            if is_pwr
            else config.allow_layer_width_change
        )

        scopes: list[tuple[str, list[Segment]]] = []
        if per_layer:
            by_l: dict[str, list[Segment]] = defaultdict(list)
            for s in valid_segs:
                by_l[s.layer].append(s)
            scopes = sorted(by_l.items())
        else:
            scopes = [("ALL", valid_segs)]

        # Precompute per-layer nominal widths so cross-via BFS knows nominal width on other layers
        layer_nominal_w: dict[str, float] = {}
        scope_nominals: list[tuple[str, list[Segment], float]] = []
        for scope_label, scope_segs in scopes:
            width_bins: dict[int, list[Segment]] = defaultdict(list)
            for s in scope_segs:
                b = int(round(s.width / max(wtol, 0.005)))
                width_bins[b].append(s)
            dom_bin = max(
                width_bins.items(),
                key=lambda kv: sum(seg.length for seg in kv[1]),
            )[0]
            dom_segs = width_bins[dom_bin]
            nom = sum(s.width * s.length for s in dom_segs) / max(
                sum(s.length for s in dom_segs), 1e-9
            )
            scope_nominals.append((scope_label, scope_segs, nom))
            if per_layer:
                layer_nominal_w[scope_label] = nom
            else:
                for s in scope_segs:
                    layer_nominal_w[s.layer] = nom

        via_max_len = (
            config.power_via_neckdown_max_len_mm
            if is_pwr
            else (config.hs_via_neckdown_max_len_mm if is_hs else config.via_neckdown_max_len_mm)
        )

        for scope_label, scope_segs, nominal_w in scope_nominals:
            # Collect anomalous segments (deviating from nominal_w or below explicit_min_w)
            anomalies_by_layer_and_width: dict[tuple[str, float], list[Segment]] = defaultdict(list)
            for s in scope_segs:
                below_min = explicit_min_w is not None and (s.width + wtol < explicit_min_w)
                differs_nom = abs(s.width - nominal_w) > wtol
                if below_min or differs_nom:
                    anomalies_by_layer_and_width[(s.layer, round(s.width, 3))].append(s)

            for (layer, w_val), anom_segs in sorted(anomalies_by_layer_and_width.items()):
                # Group connected anomalous segments so a multi-segment neck-down is measured as one run
                for run in _group_connected_segments(anom_segs, snap):
                    run_len = sum(s.length for s in run)
                    max_neckdown_len = (
                        config.power_neckdown_max_len_mm
                        if is_pwr
                        else config.neckdown_max_len_mm
                    )
                    below_min = explicit_min_w is not None and (w_val + wtol < explicit_min_w)

                    exempt_reason: str | None = None
                    if not below_min:
                        if w_val < nominal_w:
                            if not config.strict_width and _is_pad_neckdown_run(run, layer, net_pads, max_neckdown_len, snap):
                                exempt_reason = "pad_neckdown"
                            elif (
                                is_pwr
                                and not config.strict_width
                                and config.allow_power_tree_branch_stepdown
                                and _is_power_tree_branch_stepdown_run(
                                    run_segs=run,
                                    w_val=w_val,
                                    layer=layer,
                                    net_segs=valid_segs,
                                    net_vias=net_vias,
                                    wtol=wtol,
                                    snap=snap,
                                )
                            ):
                                exempt_reason = "power_tree_branch_stepdown"
                            elif (
                                not config.strict_width
                                and via_max_len > 0
                                and _is_via_fanout_neckdown_run(
                                    run_segs=run,
                                    w_val=w_val,
                                    nominal_w=nominal_w,
                                    layer_nominal_w=layer_nominal_w,
                                    net_segs=valid_segs,
                                    net_pads=net_pads,
                                    net_vias=net_vias,
                                    all_vias=all_vias_resolved,
                                    max_via_len_mm=via_max_len,
                                    config=config,
                                    snap=snap,
                                )
                            ):
                                exempt_reason = "via_fanout_neckdown"
                        elif w_val > nominal_w:
                            ratio_ok = (
                                config.teardrop_max_ratio <= 0
                                or nominal_w <= 0
                                or w_val <= nominal_w * config.teardrop_max_ratio + 1e-9
                            )
                            if (
                                not config.strict_width
                                and config.teardrop_max_len_mm > 0
                                and ratio_ok
                                and _is_teardrop_step_run(
                                    run_segs=run,
                                    layer=layer,
                                    net_pads=net_pads,
                                    net_vias=net_vias,
                                    max_len_mm=config.teardrop_max_len_mm,
                                    snap=snap,
                                    net_segs=valid_segs,
                                    nominal_w=nominal_w,
                                    wtol=wtol,
                                )
                            ):
                                exempt_reason = "teardrop_step"

                    if exempt_reason is not None:
                        if config.report_info:
                            findings.append(
                                Finding(
                                    check="trace_width_uniformity",
                                    severity="INFO",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"Exempt {exempt_reason} on net {net} layer {layer}: "
                                        f"{w_val:.3f} mm vs nominal {nominal_w:.3f} mm (len {run_len:.2f} mm)"
                                    ),
                                    coords_mm=[_round_pt(run[0].sx, run[0].sy), _round_pt(run[-1].ex, run[-1].ey)],
                                    details={
                                        "nominal_width_mm": round(nominal_w, 4),
                                        "segment_width_mm": round(w_val, 4),
                                        "run_length_mm": round(run_len, 3),
                                        "exempt_reason": exempt_reason,
                                    },
                                )
                            )
                        continue

                    if below_min:
                        sev = "ERROR"
                        reason = f"below min-width rule {explicit_min_w:.3f} mm"
                    elif is_critical or config.strict_width:
                        sev = "ERROR"
                        reason = "width drop" if w_val < nominal_w else "width step"
                    else:
                        sev = "WARN"
                        reason = "width drop" if w_val < nominal_w else "width step"

                    findings.append(
                        Finding(
                            check="trace_width_uniformity",
                            severity=sev,
                            net=net,
                            layer=layer,
                            message=(
                                f"Trace {reason} on net {net} layer {layer}: "
                                f"{w_val:.3f} mm vs nominal {nominal_w:.3f} mm "
                                f"(run length {run_len:.2f} mm, {len(run)} segs)"
                            ),
                            coords_mm=[
                                _round_pt(run[0].sx, run[0].sy),
                                _round_pt(run[-1].ex, run[-1].ey),
                            ],
                            details={
                                "net_class": "power" if is_pwr else ("high_speed" if is_hs else "signal"),
                                "scope": scope_label,
                                "nominal_width_mm": round(nominal_w, 4),
                                "segment_width_mm": round(w_val, 4),
                                "delta_mm": round(w_val - nominal_w, 4),
                                "width_ratio": round(max(w_val, nominal_w) / max(min(w_val, nominal_w), 1e-9), 3),
                                "run_length_mm": round(run_len, 3),
                                "severity_score": round(abs(w_val - nominal_w) * run_len, 4),
                                "segment_count": len(run),
                                "segment_ids": [s.seg_id for s in run],
                                "explicit_min_width_mm": explicit_min_w,
                            },
                        )
                    )

    # Rank severe long neck-downs (|delta_mm| * run_length_mm) at the top.
    findings.sort(
        key=lambda f: (
            -(abs(float(f.details.get("delta_mm", 0.0))) * float(f.details.get("run_length_mm", 0.0))),
            {"ERROR": 0, "WARN": 1, "INFO": 2}.get(f.severity, 3),
            f.net,
        )
    )
    return findings


def check_power_trace_ampacity_ipc2152(
    segments_by_net: dict[str, list[Segment]],
    pads_by_net: dict[str, list[Pad]],
    pours: list[Pour],
    raw: dict[str, object],
    config: CheckConfig,
) -> list[Finding]:
    """Verify routed power trace width meets 0.38 * current_a / copper_oz mm baseline when `rail_currents_a` is present or inferred."""
    if not isinstance(raw, dict):
        return []
    rail_currents, inferred_nets = resolve_rail_currents(raw, segments_by_net.keys())
    findings: list[Finding] = []
    if not rail_currents:
        missing_hp = sorted(n for n in segments_by_net if is_high_power_net_name(n))
        if config.report_info and missing_hp:
            findings.append(
                Finding(
                    check="power_trace_ampacity_ipc2152",
                    severity="INFO",
                    net="ALL",
                    layer="ALL",
                    message=(
                        f"rail_currents_a missing for high-power net(s) {', '.join(missing_hp)}; "
                        f"IPC-2152 trace ampacity check skipped"
                    ),
                    details={
                        "kind": "rail_currents_missing",
                        "missing_nets": missing_hp,
                    },
                )
            )
        return findings

    if config.report_info:
        uncovered_hp = sorted(
            n for n in segments_by_net if is_high_power_net_name(n) and n not in rail_currents
        )
        if uncovered_hp:
            findings.append(
                Finding(
                    check="power_trace_ampacity_ipc2152",
                    severity="INFO",
                    net="ALL",
                    layer="ALL",
                    message=(
                        f"rail_currents_a missing for high-power net(s) {', '.join(uncovered_hp)}; "
                        f"skipped IPC-2152 check on those nets"
                    ),
                    details={
                        "kind": "rail_currents_missing",
                        "missing_nets": uncovered_hp,
                    },
                )
            )

    copper_oz = config.copper_weight_oz if config.copper_weight_oz > 0 else 1.0
    for k in ("copper_weight_oz", "copperWeightOz", "copper_oz", "copperOz"):
        if raw.get(k) is not None:
            try:
                v = float(raw[k])
                if v > 0:
                    copper_oz = v
                    break
            except (TypeError, ValueError):
                pass

    pours_by_net: dict[str, list[Pour]] = defaultdict(list)
    for pr in pours:
        pours_by_net[pr.net].append(pr)

    for net, amps in sorted(rail_currents.items()):
        upper_net = net.upper()
        if any(tok in upper_net for tok in _SENSE_NET_TOKENS):
            continue
        if amps <= 0:
            continue
        current_source = "inferred" if net in inferred_nets else "explicit"
        min_w = 0.38 * amps / max(copper_oz, 0.25)
        net_segs = segments_by_net.get(net, [])
        net_pads = pads_by_net.get(net, [])
        net_pours = pours_by_net.get(net, [])
        for s in net_segs:
            if s.width <= 0 or s.width + EPS >= min_w:
                continue
            # Exempt <= 0.8 mm pad fanouts
            if s.length <= 0.8 + EPS and (
                _pt_near_pad(s.sx, s.sy, s.layer, net_pads, config.snap_tol_mm * 4.0)
                or _pt_near_pad(s.ex, s.ey, s.layer, net_pads, config.snap_tol_mm * 4.0)
            ):
                continue
            # Exempt segments backed by a same-net pour on the same layer
            mx, my = 0.5 * (s.sx + s.ex), 0.5 * (s.sy + s.ey)
            if net_pours and _pt_in_same_net_pour(mx, my, s.layer, net_pours, 0.05):
                continue
            findings.append(
                Finding(
                    check="power_trace_ampacity_ipc2152",
                    severity="ERROR",
                    net=net,
                    layer=s.layer,
                    message=(
                        f"Power trace {s.seg_id} on {net} ({amps:.2f} A, {copper_oz:g} oz) "
                        f"width {s.width:.3f} mm < IPC-2152 baseline {min_w:.3f} mm"
                    ),
                    coords_mm=[_round_pt(s.sx, s.sy), _round_pt(s.ex, s.ey)],
                    details={
                        "segment_id": s.seg_id,
                        "current_a": amps,
                        "current_source": current_source,
                        "copper_weight_oz": copper_oz,
                        "width_mm": round(s.width, 4),
                        "min_width_mm": round(min_w, 4),
                    },
                )
            )
    return findings


def check_power_neckdown(
    segments_by_net: dict[str, list[Segment]],
    pads_by_net: dict[str, list[Pad]],
    vias_by_net: dict[str, list[Via]] | None = None,
    config: CheckConfig = CheckConfig(),
) -> list[Finding]:
    """Detect severe power-trunk neck-downs and abnormally thin signal traces.

    Rules:
      - Non-GND power nets (matched by ``is_power_net``): any connected same-layer
        run of segments with width ``< min(power_neckdown_abs_min_mm,
        power_neckdown_ratio * net_max_width)`` and total length
        ``>= power_neckdown_min_run_mm`` (default 1.5 mm, i.e. beyond a short
        pad-escape fanout) is reported as ``ERROR``.
      - Non-GND, non-power signal nets: any connected same-layer run with width
        ``< signal_min_width_warn_mm`` (default 0.12 mm) and below the board's
        median signal trace width is reported as ``WARN`` (or ``ERROR`` when
        width ``< 0.10 mm``).
    """
    findings: list[Finding] = []
    snap = config.snap_tol_mm
    net_classes = _manifest_net_classes(config)

    # Compute board-wide median signal trace width (length-weighted median of
    # segment widths on non-GND, non-power nets).
    sig_width_lens: list[tuple[float, float]] = []
    for net, net_segs in segments_by_net.items():
        if is_gnd_net(net, net_classes.get("gnd")) or is_power_net(
            net, config.power_net_patterns, net_classes.get("signal")
        ):
            continue
        for s in net_segs:
            if s.width > 0 and s.length > EPS:
                sig_width_lens.append((s.width, s.length))
    median_sig_w: float | None = None
    if sig_width_lens:
        sig_width_lens.sort(key=lambda item: item[0])
        total_len = sum(l for _, l in sig_width_lens)
        half = total_len * 0.5
        acc = 0.0
        for w, l in sig_width_lens:
            acc += l
            if acc >= half:
                median_sig_w = w
                break
        if median_sig_w is None:
            median_sig_w = sig_width_lens[-1][0]

    for net, net_segs in sorted(segments_by_net.items()):
        valid_segs = [s for s in net_segs if s.width > 0 and s.length > EPS]
        if not valid_segs:
            continue
        if is_gnd_net(net, net_classes.get("gnd")):
            continue

        is_pwr = is_power_net(net, config.power_net_patterns, net_classes.get("signal"))
        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in valid_segs:
            segs_by_layer[s.layer].append(s)

        if is_pwr:
            net_max_w = max(s.width for s in valid_segs)
            thresh_w = min(config.power_neckdown_abs_min_mm, config.power_neckdown_ratio * net_max_w)
            if thresh_w <= EPS:
                continue
            for layer, layer_segs in sorted(segs_by_layer.items()):
                narrow_segs = [s for s in layer_segs if s.width < thresh_w - EPS]
                if not narrow_segs:
                    continue
                for run in _group_connected_segments(narrow_segs, snap):
                    run_len = sum(s.length for s in run)
                    if run_len < config.power_neckdown_min_run_mm - EPS:
                        continue
                    min_w = min(s.width for s in run)
                    avg_w = sum(s.width * s.length for s in run) / max(run_len, EPS)
                    findings.append(
                        Finding(
                            check="power_neckdown",
                            severity="ERROR",
                            net=net,
                            layer=layer,
                            message=(
                                f"Power neckdown on net {net} layer {layer}: "
                                f"width {min_w:.3f} mm (< {thresh_w:.3f} mm, net max {net_max_w:.3f} mm) "
                                f"for {run_len:.2f} mm ({len(run)} segs)"
                            ),
                            coords_mm=[
                                _round_pt(run[0].sx, run[0].sy),
                                _round_pt(run[-1].ex, run[-1].ey),
                            ],
                            details={
                                "kind": "power_trunk_neckdown",
                                "net_class": "power",
                                "net_max_width_mm": round(net_max_w, 4),
                                "threshold_mm": round(thresh_w, 4),
                                "min_width_mm": round(min_w, 4),
                                "avg_width_mm": round(avg_w, 4),
                                "run_length_mm": round(run_len, 3),
                                "min_run_threshold_mm": round(config.power_neckdown_min_run_mm, 3),
                                "segment_count": len(run),
                                "segment_ids": [s.seg_id for s in run],
                            },
                        )
                    )
        else:
            sig_thresh = config.signal_min_width_warn_mm
            if median_sig_w is not None:
                sig_thresh = min(sig_thresh, median_sig_w)
            for layer, layer_segs in sorted(segs_by_layer.items()):
                thin_segs = [s for s in layer_segs if s.width < sig_thresh - EPS]
                if not thin_segs:
                    continue
                for run in _group_connected_segments(thin_segs, snap):
                    run_len = sum(s.length for s in run)
                    min_w = min(s.width for s in run)
                    sev = "ERROR" if min_w < 0.10 - EPS else "WARN"
                    med_str = f", board median {median_sig_w:.3f} mm" if median_sig_w is not None else ""
                    findings.append(
                        Finding(
                            check="power_neckdown",
                            severity=sev,
                            net=net,
                            layer=layer,
                            message=(
                                f"Abnormally thin signal trace on net {net} layer {layer}: "
                                f"width {min_w:.4f} mm (< {config.signal_min_width_warn_mm:.3f} mm{med_str}) "
                                f"for {run_len:.2f} mm ({len(run)} segs)"
                            ),
                            coords_mm=[
                                _round_pt(run[0].sx, run[0].sy),
                                _round_pt(run[-1].ex, run[-1].ey),
                            ],
                            details={
                                "kind": "thin_signal_trace",
                                "net_class": "signal",
                                "threshold_mm": round(config.signal_min_width_warn_mm, 4),
                                "median_signal_width_mm": round(median_sig_w, 4) if median_sig_w is not None else None,
                                "min_width_mm": round(min_w, 4),
                                "run_length_mm": round(run_len, 3),
                                "segment_count": len(run),
                                "segment_ids": [s.seg_id for s in run],
                            },
                        )
                    )

    findings.sort(
        key=lambda f: (
            {"ERROR": 0, "WARN": 1, "INFO": 2}.get(f.severity, 3),
            -float(f.details.get("run_length_mm", 0.0)),
            f.net,
        )
    )
    return findings
