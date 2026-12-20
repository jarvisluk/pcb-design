#!/usr/bin/env python3
"""EDA-agnostic PCB trace geometry and topology audit script.

Zero third-party dependencies (Python 3 standard library only). Reads an
EDA-exported PCB JSON snapshot (tracks/lines, vias, pads, diffPairs, optional
pours/planes, mounting_holes/holes, components) and runs twenty-one deterministic
geometry and topology checks:

1. closed_loop               -- Closed loops / redundant parallel branches (same-layer trace-only on ALL nets incl. GND/power; multi-layer via/pad loops on signal/diff-pair nets)
2. bad_angle                 -- 90-degree, acute (<90 deg), and non-45-degree trace bends
3. diff_pair_uncoupled       -- Differential-pair uncoupled segments (> 2*(W+S)) and layer mismatches
4. narrow_serpentine         -- Tight same-net parallel/serpentine self-coupling (< 3W edge gap)
5. trace_width_uniformity    -- Mid-run trace width jumps / mixed widths across ALL nets
6. close_redundant_via       -- Same-net close or redundant vias on signal/diff-pair nets
7. diff_pair_via_asymmetry   -- Differential-pair P vs N via count mismatch, spacing asymmetry, and layer-transition mismatch
8. signal_via_count_limit    -- Per-net signal via count limits by protocol/net-name rules (e.g. USB 3.x <= 2, USB 2.0 <= 4)
9. gnd_stitching_via_distance -- Distance from signal/high-speed/diff-pair vias to nearest GND return via (ERROR > 200 mil, WARN > 100 mil on HS/diff)
10. single_layer_via_stub    -- Signal vias touching tracks on only one copper layer without an opposite-side pad
11. power_plane_via_transition -- Optional (when pours/planes present): warn when diff-pair/high-speed vias transition onto a non-GND/mixed power layer
12. micro_segment_staircase  -- Consecutive micro-segments (< max(1.5*W, 0.35 mm)) outside pad/via fanout
13. diff_pair_skew           -- Physical P vs N length mismatch against protocol skew limits
14. diff_pair_length_limit   -- Diff-pair leg total length against protocol max length limits
15. via_pad_clearance        -- Ordinary signal via copper-to-pad clearance and unintentional via-in-pad
16. via_dfm_limits           -- Via drill, outer diameter, annular ring, and thermal via drill DFM limits
17. crystal_layout_check     -- Passive crystal/oscillator nets: 0 vias and short routed length
18. sw_bst_via_check         -- Switching-power SW/BST nets: single-layer and 0 vias
19. same_net_overlap         -- Same-net same-layer overlapping/duplicate copper traces across ALL nets (incl. power & GND)
20. mounting_hole_screw_head_clearance -- Mounting hole / screw-head & washer 3D keepout vs. exposed pads, outer-layer traces, and component bodies
21. dangling_trace_stub      -- Unconnected dead-end trace stubs (T/X-junction overshoots and unanchored trace ends)
"""

from __future__ import annotations

import argparse
import fnmatch
import json
import math
import re
import statistics
import sys
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import _audit_output

MIL_TO_MM = 0.0254
EPS = 1e-6

ALL_CHECKS = (
    "closed_loop",
    "bad_angle",
    "diff_pair_uncoupled",
    "narrow_serpentine",
    "trace_width_uniformity",
    "close_redundant_via",
    "diff_pair_via_asymmetry",
    "signal_via_count_limit",
    "gnd_stitching_via_distance",
    "single_layer_via_stub",
    "power_plane_via_transition",
    "micro_segment_staircase",
    "diff_pair_skew",
    "diff_pair_length_limit",
    "via_pad_clearance",
    "via_dfm_limits",
    "crystal_layout_check",
    "sw_bst_via_check",
    "same_net_overlap",
    "mounting_hole_screw_head_clearance",
    "dangling_trace_stub",
)

CHECK_GROUPS: dict[str, tuple[str, ...]] = {
    "power": (
        "trace_width_uniformity",
        "closed_loop",
        "sw_bst_via_check",
        "power_plane_via_transition",
        "same_net_overlap",
    ),
    "overlap": ("same_net_overlap",),
    "diff_pair": (
        "diff_pair_uncoupled",
        "diff_pair_via_asymmetry",
        "diff_pair_skew",
        "diff_pair_length_limit",
        "narrow_serpentine",
    ),
    "via": (
        "close_redundant_via",
        "diff_pair_via_asymmetry",
        "signal_via_count_limit",
        "gnd_stitching_via_distance",
        "single_layer_via_stub",
        "power_plane_via_transition",
        "via_pad_clearance",
        "via_dfm_limits",
    ),
    "dfm": (
        "via_dfm_limits",
        "via_pad_clearance",
        "bad_angle",
        "same_net_overlap",
        "mounting_hole_screw_head_clearance",
        "dangling_trace_stub",
    ),
    "mechanical": ("mounting_hole_screw_head_clearance",),
    "geometry": (
        "closed_loop",
        "bad_angle",
        "narrow_serpentine",
        "trace_width_uniformity",
        "micro_segment_staircase",
        "same_net_overlap",
        "dangling_trace_stub",
    ),
    "crystal": ("crystal_layout_check",),
}

# Prefixes that are NOT USB3/PCIe/SATA/HDMI SuperSpeed differential pairs even if
# they contain TX1/TX2/RX1/RX2 (e.g. 13.56 MHz NFC reader antenna drivers CI522_TX1/TX2).
NON_USB3_DIFF_RE = re.compile(
    r"(?:^|[_-])(?:CI522|RC522|MFRC\d*|FM175\d*|PN53\d|NFC|RFID|HF[_-]?COIL|UART\d*|USART\d*|RS485|RS232|CAN\d*|I2S|BLE|ANT|LORA|SUBG)(?:$|[_-]|[0-9])",
    re.IGNORECASE,
)
EXPLICIT_SUPERSPEED_RE = re.compile(
    r"(?:^|[_-])(?:SSTX|SSRX|PCIE|SATA|HDMI|TMDS|USB3)(?:$|[_-]|[PMN0-9])",
    re.IGNORECASE,
)

# Built-in named diff-pair classes usable from --rules-manifest (skew_max_mm, length_max_mm, max_vias)
NAMED_DIFF_CLASSES: dict[str, dict[str, float | int | None]] = {
    "usb3_pcie_sata_hdmi": {"skew_max_mm": 0.127, "length_max_mm": 139.7, "max_vias": 2},
    "hdmi": {"skew_max_mm": 0.127, "length_max_mm": 101.6, "max_vias": 2},
    "usb2": {"skew_max_mm": 1.27, "length_max_mm": 304.8, "max_vias": 4},
    "mipi": {"skew_max_mm": 0.5, "length_max_mm": 254.0, "max_vias": 2},
    "nfc_13m56": {"skew_max_mm": 5.0, "length_max_mm": None, "max_vias": None},
    "rf_antenna": {"skew_max_mm": None, "length_max_mm": None, "max_vias": None},
}

DEFAULT_RF_EXEMPT_CHECKS: tuple[str, ...] = (
    "narrow_serpentine",
    "bad_angle",
    "micro_segment_staircase",
    "gnd_stitching_via_distance",
    "dangling_trace_stub",
)

DEFAULT_KEEPOUT_EXEMPT_CHECKS: tuple[str, ...] = (
    "narrow_serpentine",
    "bad_angle",
    "micro_segment_staircase",
    "gnd_stitching_via_distance",
    "closed_loop",
    "dangling_trace_stub",
)

# Default protocol-aligned diff-pair skew & length limits (references/protocol-profiles.md)
DEFAULT_DIFF_SKEW_RULES: tuple[tuple[str, re.Pattern[str], float], ...] = (
    (
        "usb3_pcie_sata_hdmi",
        re.compile(r"(?:^|[_-])(?:SSTX|SSRX|TX[12]|RX[12]|PCIE|SATA|HDMI|TMDS|USB3)(?:$|[_-]|[PMN0-9])", re.IGNORECASE),
        0.127,  # 5 mil
    ),
    (
        "usb2",
        re.compile(r"(?:^|[_-])(?:USB2|D_P|D_N|DP|DM)(?:$|[_-]|[0-9])", re.IGNORECASE),
        1.27,  # 50 mil
    ),
)

DEFAULT_DIFF_LENGTH_RULES: tuple[tuple[str, re.Pattern[str], float], ...] = (
    ("hdmi", re.compile(r"(?:HDMI|TMDS)", re.IGNORECASE), 101.6),  # 4000 mil
    ("usb3_pcie_sata", re.compile(r"(?:USB3|SSTX|SSRX|PCIE|SATA)", re.IGNORECASE), 139.7),  # 5500 mil
    ("mipi", re.compile(r"(?:MIPI|CSI|DSI)", re.IGNORECASE), 254.0),  # 10 in
    ("usb2", re.compile(r"(?:USB2|D_P|D_N|DP|DM)", re.IGNORECASE), 304.8),  # 12000 mil
)

CRYSTAL_NET_RE = re.compile(
    r"(?:^|[_-])(?:XTAL|OSC|HSE|LSE|XIN|XOUT|X_IN|X_OUT)(?:$|[_-]|[0-9]|IN|OUT)",
    re.IGNORECASE,
)

SW_BST_NET_RE = re.compile(
    r"^(?:SW|LX|PHASE|BST|BOOT|BUCK_SW)\d*(?:[_-].*)?$",
    re.IGNORECASE,
)

# Default protocol-aligned via count limits (TI SPRAAR7 / references/protocol-profiles.md)
DEFAULT_VIA_COUNT_RULES: tuple[tuple[str, re.Pattern[str], int], ...] = (
    (
        "usb3_pcie_hdmi_mipi",
        re.compile(
            r"(?:^|[_-])(?:SSTX|SSRX|TX[12]|RX[12]|PCIE|HDMI|TMDS|MIPI|USB3)(?:$|[_-]|[PMN]|[0-9])",
            re.IGNORECASE,
        ),
        2,
    ),
    (
        "usb2",
        re.compile(
            r"(?:^|[_-])(?:USB2|D_P|D_N|DP|DM)(?:$|[_-]|[0-9])",
            re.IGNORECASE,
        ),
        4,
    ),
)

GND_NET_RE = re.compile(
    r"^(?:[ADPSC]|CHASSIS|SHIELD|POWER|EARTH)?_?(?:GND|VSS|AGND|DGND|PGND|SGND)\d*(?:[_-].*)?$",
    re.IGNORECASE,
)

POWER_NET_RE = re.compile(
    r"^(?:"
    r"[+-]?\d+(?:\.\d+)?V\d*(?:[_-].*)?"
    r"|[+-]?V(?:BUS|BAT|CC|DD|DDA|DDD|IN|OUT|SYS|REG|CORE|IO|BST|SW|REF|PWR)(?:\d+(?:\.\d+)?V?)?(?:[+-]|[_-].*)?"
    r"|(?:AVDD|DVDD|PVDD|CVDD|BAT|BATT|PWR|POWER|BUCK_SW|LDO_OUT)(?:\d+(?:\.\d+)?V?)?(?:[+-]|[_-].*)?"
    r"|[A-Z0-9_]+_(?:PWR|POWER|VCC|VDD|VBAT|VBUS|VIN|VOUT)(?:\d+(?:\.\d+)?V?)?(?:[+-]|[_-].*)?"
    r")$",
    re.IGNORECASE,
)

HIGH_SPEED_NET_RE = re.compile(
    r"(?:USB|SSTX|SSRX|PCIE|HDMI|TMDS|MIPI|LVDS|CLK|CLOCK|XTAL|OSC|RF_|_RF|ANT_|_ANT|ETH|RGMII|MDIO|SDIO|QSPI|DDR|DQS|SCLK|MCLK|BCLK|DP$|DM$)",
    re.IGNORECASE,
)

# Intentional open-ended PCB antennas, coils, or RF tuning stubs exempt from dangling_trace_stub
RF_ANTENNA_STUB_EXEMPT_RE = re.compile(
    r"(?:^|[_-])(?:ANT|ANTENNA|PCB_ANT|BLE_ANT|WIFI_ANT|GPS_ANT|GNSS_ANT|NFC_ANT|LF_ANT|HF_ANT|COIL|NFC_COIL|HF_COIL|LOOP_ANT|OPEN_STUB|TUNING_STUB)(?:$|[_-]|[0-9])",
    re.IGNORECASE,
)


@dataclass(frozen=True)
class Segment:
    seg_id: str
    net: str
    layer: str
    sx: float
    sy: float
    ex: float
    ey: float
    width: float

    @property
    def length(self) -> float:
        return math.hypot(self.ex - self.sx, self.ey - self.sy)

    @property
    def dx(self) -> float:
        return self.ex - self.sx

    @property
    def dy(self) -> float:
        return self.ey - self.sy


@dataclass(frozen=True)
class Via:
    via_id: str
    net: str
    x: float
    y: float
    diameter: float
    hole: float
    layer_span: str = "through"


@dataclass(frozen=True)
class Pad:
    pad_id: str
    net: str
    layer: str
    x: float
    y: float
    width: float
    height: float
    is_through_hole: bool
    comp: str = ""
    num: str = ""


@dataclass(frozen=True)
class Pour:
    pour_id: str
    net: str
    layer: str
    name: str = ""
    bbox: tuple[float, float, float, float] | None = None
    polygon: tuple[tuple[float, float], ...] | None = None


@dataclass(frozen=True)
class DiffPair:
    name: str
    pos_net: str
    neg_net: str
    spacing_mm: float | None = None
    width_mm: float | None = None


@dataclass(frozen=True)
class MountingHole:
    hole_id: str
    x: float
    y: float
    drill_mm: float
    pad_diameter_mm: float
    head_diameter_mm: float
    screw_size: str
    net: str = ""
    plated: bool = False
    sides: str = "both"  # "both", "top", "bottom"
    comp: str = ""
    source: str = "explicit"  # "explicit", "hole_array", "auto_pad"


@dataclass
class Finding:
    check: str
    severity: str  # ERROR, WARN, INFO
    net: str
    layer: str
    message: str
    coords_mm: list[list[float]] = field(default_factory=list)
    details: dict[str, Any] = field(default_factory=dict)


@dataclass
class CheckConfig:
    units: str = "auto"
    angle_tol_deg: float = 2.0
    near_straight_angle_deg: float = 172.0
    angle_fanout_mm: float = 0.6
    strict_angles: bool = False
    allow_fiber_weave_angles: bool = True
    weave_angle_min_deg: float = 7.0
    weave_angle_max_deg: float = 35.0
    weave_min_bend_angle_deg: float = 110.0
    min_angle_seg_mm: float = 0.05
    snap_tol_mm: float = 0.025
    min_loop_perimeter_mm: float = 0.2
    include_power_loops: bool = False
    strict_power_loops: bool = False
    pad_fanout_mm: float = 1.5
    diff_via_fanout_mm: float = 1.0
    diff_sample_step_mm: float = 0.2
    diff_spacing_mm: float | None = None
    diff_max_dist_mm: float | None = None
    extra_diff_pairs: list[tuple[str, str, str]] = field(default_factory=list)
    serpentine_min_gap_w: float = 3.0
    serpentine_parallel_deg: float = 15.0
    neckdown_max_len_mm: float = 1.5
    power_neckdown_max_len_mm: float = 0.8
    via_neckdown_max_len_mm: float = 1.5
    power_via_neckdown_max_len_mm: float = 0.0
    hs_via_neckdown_max_len_mm: float = 0.0
    via_fanout_pad_radius_mm: float = 2.0
    via_fanout_crowd_radius_mm: float = 1.5
    via_fanout_min_neighbors: int = 2
    via_neckdown_min_ratio: float = 0.75
    teardrop_max_len_mm: float = 0.8
    overlap_angle_deg: float = 5.0
    width_tol_mm: float = 0.02
    strict_width: bool = False
    allow_layer_width_change: bool = True
    allow_power_layer_width_change: bool = False
    power_net_patterns: list[str] = field(default_factory=list)
    min_width_rules: list[tuple[str, float]] = field(default_factory=list)
    via_dup_dist_mm: float = 1.5
    thermal_pad_min_dim_mm: float = 1.5
    allow_multi_via_patterns: list[str] = field(default_factory=list)
    diff_via_pair_max_dist_mm: float = 2.0
    diff_via_pair_usb2_max_dist_mm: float = 3.5
    via_count_limits: list[tuple[str, int]] = field(default_factory=list)
    gnd_stitch_error_mm: float = 5.08  # 200 mil baseline (TI SPRAAR7)
    gnd_stitch_hs_warn_mm: float = 2.54  # 100 mil HS/diff target
    gnd_stitch_exempt_patterns: list[str] = field(default_factory=list)
    micro_seg_min_mm: float = 0.35
    micro_seg_w_mult: float = 1.5
    micro_seg_run_len: int = 2
    diff_skew_max_mm: float | None = None
    diff_length_max_mm: float | None = None
    via_pad_clearance_mm: float = 0.15
    min_via_drill_mm: float = 0.15
    min_via_pad_mm: float = 0.25
    min_annular_ring_mm: float = 0.10
    annular_ring_tol_mm: float = 0.002
    max_thermal_via_drill_mm: float = 0.30
    crystal_max_len_mm: float = 8.0
    screw_head_pad_clearance_mm: float = 0.50
    screw_head_trace_clearance_mm: float = 0.30
    screw_include_washer: bool = False
    screw_head_scale: float = 1.9
    mounting_hole_min_drill_mm: float = 1.80
    dangling_stub_hs_error_mm: float = 0.25
    dangling_stub_normal_error_mm: float = 1.5
    dangling_stub_min_warn_mm: float = 0.05
    dangling_stub_exempt_patterns: list[str] = field(default_factory=list)
    report_info: bool = False
    enabled_checks: tuple[str, ...] = ALL_CHECKS
    rules_manifest: dict[str, Any] | None = None


def _to_float(val: Any, default: float = 0.0) -> float:
    if val is None:
        return default
    try:
        num = float(val)
        return num if math.isfinite(num) else default
    except (TypeError, ValueError):
        return default


def _first_present(obj: dict[str, Any], keys: tuple[str, ...], default: Any = None) -> Any:
    for k in keys:
        if k in obj and obj[k] is not None:
            return obj[k]
    return default


def _norm_layer(layer: Any) -> str:
    if layer is None:
        return "UNKNOWN"
    return str(layer).strip()


def _detect_units(raw: dict[str, Any], requested: str) -> str:
    if requested in ("mm", "mil"):
        return requested
    explicit = str(raw.get("units") or raw.get("unit") or "").strip().lower()
    if explicit in ("mm", "millimeter", "millimeters"):
        return "mm"
    if explicit in ("mil", "mils", "thou"):
        return "mil"

    tracks = raw.get("tracks") or raw.get("lines") or []
    widths = []
    for t in tracks[:500]:
        if isinstance(t, dict):
            w = _to_float(_first_present(t, ("w", "width", "lineWidth", "line_width")), 0.0)
            if w > 0:
                widths.append(w)
    vias = raw.get("vias") or []
    via_ds = []
    for v in vias[:200]:
        if isinstance(v, dict):
            d = _to_float(_first_present(v, ("d", "diameter", "outerDiameter")), 0.0)
            if d > 0:
                via_ds.append(d)

    if widths:
        med_w = statistics.median(widths)
        if med_w >= 2.5:
            return "mil"
        if via_ds and statistics.median(via_ds) >= 8.0:
            return "mil"
        return "mm"
    if via_ds:
        return "mil" if statistics.median(via_ds) >= 8.0 else "mm"
    return "mm"


def _extract_pad_dims(raw_pad: dict[str, Any], scale: float) -> tuple[float, float, bool]:
    w = _to_float(_first_present(raw_pad, ("width", "w", "sizeX")), 0.0)
    h = _to_float(_first_present(raw_pad, ("height", "h", "sizeY")), 0.0)
    pad_spec = raw_pad.get("pad")
    if isinstance(pad_spec, list) and len(pad_spec) >= 3:
        w = _to_float(pad_spec[1], w)
        h = _to_float(pad_spec[2], h)
    elif isinstance(pad_spec, list) and len(pad_spec) == 2:
        w = _to_float(pad_spec[1], w)
        h = w

    hole = raw_pad.get("hole")
    is_th = False
    if isinstance(hole, list) and len(hole) >= 2 and _to_float(hole[1], 0.0) > 0:
        is_th = True
    elif isinstance(hole, (int, float)) and float(hole) > 0:
        is_th = True
    elif _to_float(_first_present(raw_pad, ("holeDiameter", "drill")), 0.0) > 0:
        is_th = True
    layer_str = _norm_layer(raw_pad.get("layer")).lower()
    if layer_str in ("12", "multi", "multilayer", "all", "through", "*.cu"):
        is_th = True

    return w * scale, h * scale, is_th


def parse_board(
    raw: dict[str, Any], config: CheckConfig
) -> tuple[list[Segment], list[Via], list[Pad], list[DiffPair], str]:
    units = _detect_units(raw, config.units)
    scale = MIL_TO_MM if units == "mil" else 1.0

    raw_tracks = raw.get("tracks")
    if raw_tracks is None:
        raw_tracks = raw.get("lines") or []
    if isinstance(raw_tracks, dict) and isinstance(raw_tracks.get("result"), list):
        raw_tracks = raw_tracks["result"]

    segments: list[Segment] = []
    for idx, t in enumerate(raw_tracks):
        if not isinstance(t, dict):
            continue
        net = str(t.get("net") or "").strip()
        if not net:
            continue
        sx = _to_float(_first_present(t, ("sx", "startX", "x1"))) * scale
        sy = _to_float(_first_present(t, ("sy", "startY", "y1"))) * scale
        ex = _to_float(_first_present(t, ("ex", "endX", "x2"))) * scale
        ey = _to_float(_first_present(t, ("ey", "endY", "y2"))) * scale
        w = _to_float(_first_present(t, ("w", "width", "lineWidth", "line_width"))) * scale
        if math.hypot(ex - sx, ey - sy) < 1e-5:
            continue
        segments.append(
            Segment(
                seg_id=str(t.get("id") or f"seg_{idx}"),
                net=net,
                layer=_norm_layer(t.get("layer")),
                sx=sx,
                sy=sy,
                ex=ex,
                ey=ey,
                width=w,
            )
        )

    raw_vias = raw.get("vias") or []
    if isinstance(raw_vias, dict) and isinstance(raw_vias.get("result"), list):
        raw_vias = raw_vias["result"]
    vias: list[Via] = []
    for idx, v in enumerate(raw_vias):
        if not isinstance(v, dict):
            continue
        net = str(v.get("net") or "").strip()
        if not net:
            continue
        x = _to_float(_first_present(v, ("x", "centerX", "cx"))) * scale
        y = _to_float(_first_present(v, ("y", "centerY", "cy"))) * scale
        d = _to_float(_first_present(v, ("d", "diameter", "outerDiameter")), 0.5 / scale) * scale
        hole = _to_float(_first_present(v, ("hole", "holeDiameter", "drill")), 0.3 / scale) * scale
        start_l = _first_present(v, ("startLayer", "start_layer", "fromLayer"))
        end_l = _first_present(v, ("endLayer", "end_layer", "toLayer"))
        layers_field = v.get("layers")
        if start_l is not None and end_l is not None:
            span = f"{start_l}->{end_l}"
        elif isinstance(layers_field, list) and layers_field:
            span = "->".join(str(x) for x in layers_field)
        else:
            span = str(v.get("viaType") or "through")
        vias.append(
            Via(
                via_id=str(v.get("id") or f"via_{idx}"),
                net=net,
                x=x,
                y=y,
                diameter=d,
                hole=hole,
                layer_span=span,
            )
        )

    raw_pads = raw.get("pads") or []
    if isinstance(raw_pads, dict) and isinstance(raw_pads.get("result"), list):
        raw_pads = raw_pads["result"]
    pads: list[Pad] = []
    for idx, p in enumerate(raw_pads):
        if not isinstance(p, dict):
            continue
        net = str(p.get("net") or "").strip()
        if not net:
            continue
        x = _to_float(_first_present(p, ("x", "centerX", "cx"))) * scale
        y = _to_float(_first_present(p, ("y", "centerY", "cy"))) * scale
        pw, ph, is_th = _extract_pad_dims(p, scale)
        pads.append(
            Pad(
                pad_id=str(p.get("id") or f"pad_{idx}"),
                net=net,
                layer=_norm_layer(p.get("layer")),
                x=x,
                y=y,
                width=pw,
                height=ph,
                is_through_hole=is_th,
                comp=str(p.get("comp") or p.get("component") or ""),
                num=str(p.get("num") or p.get("number") or ""),
            )
        )

    raw_dp = raw.get("diffPairs")
    if raw_dp is None:
        raw_dp = raw.get("diff_pairs") or []
    if isinstance(raw_dp, dict) and isinstance(raw_dp.get("result"), list):
        raw_dp = raw_dp["result"]

    diff_pairs: list[DiffPair] = []
    seen_pairs: set[tuple[str, str]] = set()
    for idx, dp in enumerate(raw_dp if isinstance(raw_dp, list) else []):
        if not isinstance(dp, dict):
            continue
        pos = str(_first_present(dp, ("positiveNet", "posNet", "pos", "p", "positive"), "")).strip()
        neg = str(_first_present(dp, ("negativeNet", "negNet", "neg", "n", "m", "negative"), "")).strip()
        if not pos or not neg:
            continue
        key = (pos, neg)
        if key in seen_pairs:
            continue
        seen_pairs.add(key)
        spacing_raw = _first_present(dp, ("spacing", "gap", "spacing_mm"))
        width_raw = _first_present(dp, ("width", "lineWidth", "width_mm"))
        spacing_mm = (
            _to_float(spacing_raw) * (1.0 if "spacing_mm" in dp else scale)
            if spacing_raw is not None
            else None
        )
        width_mm = (
            _to_float(width_raw) * (1.0 if "width_mm" in dp else scale)
            if width_raw is not None
            else None
        )
        diff_pairs.append(
            DiffPair(
                name=str(dp.get("name") or f"DP_{idx}"),
                pos_net=pos,
                neg_net=neg,
                spacing_mm=spacing_mm,
                width_mm=width_mm,
            )
        )

    for name, pos, neg in config.extra_diff_pairs:
        if (pos, neg) not in seen_pairs:
            seen_pairs.add((pos, neg))
            diff_pairs.append(DiffPair(name=name, pos_net=pos, neg_net=neg))

    return segments, vias, pads, diff_pairs, units


# ---------------------------------------------------------------------------
# Net classification helpers
# ---------------------------------------------------------------------------

def _matches_any_glob(name: str, patterns: list[str] | tuple[str, ...]) -> bool:
    upper = name.strip().upper()
    for pat in patterns:
        if pat and fnmatch.fnmatchcase(upper, str(pat).strip().upper()):
            return True
    return False


def _manifest_net_classes(config: CheckConfig | None) -> dict[str, list[str]]:
    if not config or not config.rules_manifest:
        return {}
    nc = config.rules_manifest.get("net_classes")
    if not isinstance(nc, dict):
        return {}
    return {
        str(k).strip().lower(): [str(p).strip() for p in v if str(p).strip()]
        for k, v in nc.items()
        if isinstance(v, list)
    }


def _extract_net_tokens(net: str) -> list[str]:
    """Extract base net name and any diff-pair leg names from 'PAIR (P/N)'."""
    s = net.strip()
    tokens = [s]
    if "(" in s and s.endswith(")"):
        prefix, rest = s.split("(", 1)
        if prefix.strip():
            tokens.append(prefix.strip())
        inner = rest[:-1]
        for part in inner.split("/"):
            if part.strip():
                tokens.append(part.strip())
    return tokens


def _match_manifest_diff_rule(
    probe_names: list[str],
    config: CheckConfig,
) -> tuple[str | None, dict[str, Any] | None]:
    manifest = config.rules_manifest or {}
    diff_rules = manifest.get("diff_pairs")
    if not isinstance(diff_rules, dict):
        return None, None
    for pat, raw_rule in diff_rules.items():
        pat_str = str(pat).strip()
        if not pat_str:
            continue
        if any(fnmatch.fnmatchcase(n.upper(), pat_str.upper()) for n in probe_names if n):
            if isinstance(raw_rule, str):
                cls_name = raw_rule.strip()
                base = dict(NAMED_DIFF_CLASSES.get(cls_name.lower(), {}))
                base["class"] = cls_name
                return pat_str, base
            if isinstance(raw_rule, dict):
                cls_name = str(raw_rule.get("class") or "").strip()
                merged = dict(NAMED_DIFF_CLASSES.get(cls_name.lower(), {})) if cls_name else {}
                merged.update(raw_rule)
                return pat_str, merged
    return None, None


def load_rules_manifest(path: str | Path) -> dict[str, Any]:
    p = Path(path)
    data = json.loads(p.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Rules manifest must be a JSON object: {path}")
    return data


def _apply_manifest_to_config(cfg: CheckConfig) -> CheckConfig:
    manifest = cfg.rules_manifest
    if not isinstance(manifest, dict):
        return cfg
    nc = _manifest_net_classes(cfg)
    exemptions = manifest.get("exemptions") if isinstance(manifest.get("exemptions"), dict) else {}

    extra_power = [p for p in nc.get("power", []) if p not in cfg.power_net_patterns]
    extra_gnd_stitch = [
        str(p).strip()
        for p in (exemptions.get("gnd_stitching") or [])
        if str(p).strip() and str(p).strip() not in cfg.gnd_stitch_exempt_patterns
    ]
    extra_multi_via = [
        str(p).strip()
        for p in (exemptions.get("multi_via") or [])
        if str(p).strip() and str(p).strip() not in cfg.allow_multi_via_patterns
    ]
    if not (extra_power or extra_gnd_stitch or extra_multi_via):
        return cfg
    return CheckConfig(
        **{
            **{f: getattr(cfg, f) for f in cfg.__dataclass_fields__},
            "power_net_patterns": list(cfg.power_net_patterns) + extra_power,
            "gnd_stitch_exempt_patterns": list(cfg.gnd_stitch_exempt_patterns) + extra_gnd_stitch,
            "allow_multi_via_patterns": list(cfg.allow_multi_via_patterns) + extra_multi_via,
        }
    )


def _match_keepout_zone(
    finding: Finding,
    zones: list[dict[str, Any]],
) -> str | None:
    net_tokens = _extract_net_tokens(finding.net)
    for zone in zones:
        if not isinstance(zone, dict):
            continue
        exempt_checks = zone.get("exempt_checks")
        if exempt_checks is None:
            allowed = set(DEFAULT_KEEPOUT_EXEMPT_CHECKS)
        elif isinstance(exempt_checks, list):
            allowed = {str(c).strip() for c in exempt_checks if str(c).strip()}
        else:
            allowed = set(DEFAULT_KEEPOUT_EXEMPT_CHECKS)
        if "*" not in allowed and finding.check not in allowed:
            continue

        z_nets = zone.get("nets")
        if isinstance(z_nets, list) and z_nets:
            if not any(_matches_any_glob(tok, [str(p) for p in z_nets]) for tok in net_tokens):
                continue

        z_layers = zone.get("layers")
        if isinstance(z_layers, list) and z_layers:
            layer_pats = [str(l).strip().upper() for l in z_layers if str(l).strip()]
            if "ALL" not in layer_pats and not _matches_any_glob(finding.layer, layer_pats):
                continue

        bbox = zone.get("bbox_mm")
        if isinstance(bbox, list) and len(bbox) == 4 and finding.coords_mm:
            x0, y0, x1, y1 = (float(bbox[0]), float(bbox[1]), float(bbox[2]), float(bbox[3]))
            xmin, xmax = min(x0, x1), max(x0, x1)
            ymin, ymax = min(y0, y1), max(y0, y1)
            in_box = any(
                len(pt) >= 2 and xmin - EPS <= float(pt[0]) <= xmax + EPS and ymin - EPS <= float(pt[1]) <= ymax + EPS
                for pt in finding.coords_mm
            )
            if not in_box:
                continue

        return str(zone.get("name") or zone.get("kind") or "keepout_zone")
    return None


def _apply_manifest_exemptions(findings: list[Finding], config: CheckConfig) -> list[Finding]:
    manifest = config.rules_manifest
    if not isinstance(manifest, dict):
        return findings
    exemptions = manifest.get("exemptions")
    if not isinstance(exemptions, dict):
        return findings

    rf_nets = [str(p).strip() for p in (exemptions.get("rf_nets") or []) if str(p).strip()]
    zones = exemptions.get("keepout_zones") if isinstance(exemptions.get("keepout_zones"), list) else []
    by_check = exemptions.get("by_check") if isinstance(exemptions.get("by_check"), dict) else {}

    out: list[Finding] = []
    for f in findings:
        reason: str | None = None
        net_tokens = _extract_net_tokens(f.net)

        if f.check in by_check and isinstance(by_check[f.check], list):
            pats = [str(p).strip() for p in by_check[f.check] if str(p).strip()]
            if any(_matches_any_glob(tok, pats) for tok in net_tokens):
                reason = f"manifest:exemptions.by_check.{f.check}"

        if reason is None and rf_nets and f.check in DEFAULT_RF_EXEMPT_CHECKS:
            if any(_matches_any_glob(tok, rf_nets) for tok in net_tokens):
                reason = "manifest:exemptions.rf_nets"

        if reason is None and zones:
            zone_name = _match_keepout_zone(f, zones)
            if zone_name:
                reason = f"manifest:keepout:{zone_name}"

        if reason is not None:
            if config.report_info:
                f.severity = "INFO"
                f.details = {**f.details, "exempted_by": reason}
                out.append(f)
            continue
        out.append(f)
    return out


def is_gnd_net(net: str, extra_patterns: list[str] | None = None) -> bool:
    name = net.strip()
    if GND_NET_RE.match(name):
        return True
    if extra_patterns and _matches_any_glob(name, extra_patterns):
        return True
    return False


def is_power_net(
    net: str,
    extra_patterns: list[str],
    signal_patterns: list[str] | None = None,
) -> bool:
    name = net.strip()
    if is_gnd_net(name):
        return False
    if signal_patterns and _matches_any_glob(name, signal_patterns):
        return False
    if extra_patterns and _matches_any_glob(name, extra_patterns):
        return True
    if POWER_NET_RE.match(name):
        return True
    return False


def is_high_speed_or_rf(
    net: str,
    diff_net_set: set[str],
    extra_hs_patterns: list[str] | None = None,
) -> bool:
    if net in diff_net_set:
        return True
    if extra_hs_patterns and _matches_any_glob(net, extra_hs_patterns):
        return True
    return bool(HIGH_SPEED_NET_RE.search(net))


# ---------------------------------------------------------------------------
# Geometry primitives
# ---------------------------------------------------------------------------

def _pt_to_seg_dist_sq(px: float, py: float, s: Segment) -> tuple[float, float, float, float]:
    """Return (dist_sq, proj_x, proj_y, t_clamped)."""
    vx = s.ex - s.sx
    vy = s.ey - s.sy
    l2 = vx * vx + vy * vy
    if l2 <= 1e-12:
        dx = px - s.sx
        dy = py - s.sy
        return dx * dx + dy * dy, s.sx, s.sy, 0.0
    t = ((px - s.sx) * vx + (py - s.sy) * vy) / l2
    t_c = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    qx = s.sx + t_c * vx
    qy = s.sy + t_c * vy
    dx = px - qx
    dy = py - qy
    return dx * dx + dy * dy, qx, qy, t_c


def _seg_to_seg_dist(s1: Segment, s2: Segment) -> float:
    if _segments_intersect(s1, s2):
        return 0.0
    d2 = min(
        _pt_to_seg_dist_sq(s1.sx, s1.sy, s2)[0],
        _pt_to_seg_dist_sq(s1.ex, s1.ey, s2)[0],
        _pt_to_seg_dist_sq(s2.sx, s2.sy, s1)[0],
        _pt_to_seg_dist_sq(s2.ex, s2.ey, s1)[0],
    )
    return math.sqrt(d2)


def _orient(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> float:
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def _on_segment(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> bool:
    return (
        min(ax, bx) - EPS <= cx <= max(ax, bx) + EPS
        and min(ay, by) - EPS <= cy <= max(ay, by) + EPS
    )


def _segments_intersect(s1: Segment, s2: Segment) -> bool:
    o1 = _orient(s1.sx, s1.sy, s1.ex, s1.ey, s2.sx, s2.sy)
    o2 = _orient(s1.sx, s1.sy, s1.ex, s1.ey, s2.ex, s2.ey)
    o3 = _orient(s2.sx, s2.sy, s2.ex, s2.ey, s1.sx, s1.sy)
    o4 = _orient(s2.sx, s2.sy, s2.ex, s2.ey, s1.ex, s1.ey)
    if (o1 > EPS and o2 < -EPS or o1 < -EPS and o2 > EPS) and (
        o3 > EPS and o4 < -EPS or o3 < -EPS and o4 > EPS
    ):
        return True
    if abs(o1) <= EPS and _on_segment(s1.sx, s1.sy, s1.ex, s1.ey, s2.sx, s2.sy):
        return True
    if abs(o2) <= EPS and _on_segment(s1.sx, s1.sy, s1.ex, s1.ey, s2.ex, s2.ey):
        return True
    if abs(o3) <= EPS and _on_segment(s2.sx, s2.sy, s2.ex, s2.ey, s1.sx, s1.sy):
        return True
    if abs(o4) <= EPS and _on_segment(s2.sx, s2.sy, s2.ex, s2.ey, s1.ex, s1.ey):
        return True
    return False


def _pt_near_pad(x: float, y: float, layer: str | None, pads: list[Pad], margin: float) -> bool:
    for p in pads:
        if layer is not None and not p.is_through_hole and p.layer != layer:
            continue
        rx = max(p.width * 0.5, 0.15) + margin
        ry = max(p.height * 0.5, 0.15) + margin
        if abs(x - p.x) <= rx and abs(y - p.y) <= ry:
            if math.hypot(x - p.x, y - p.y) <= max(rx, ry):
                return True
    return False


def _round_pt(x: float, y: float) -> list[float]:
    return [round(x, 3), round(y, 3)]


def _split_t_junctions(segs: list[Segment], tol: float) -> list[Segment]:
    """Split segments where another same-layer segment endpoint lands on their interior."""
    if len(segs) <= 1:
        return segs
    tol2 = tol * tol
    split_params: dict[int, list[float]] = defaultdict(list)

    # Spatial grid for fast endpoint lookup
    cell = max(tol * 20.0, 1.0)
    pts: list[tuple[float, float]] = []
    for s in segs:
        pts.append((s.sx, s.sy))
        pts.append((s.ex, s.ey))

    grid: dict[tuple[int, int], list[int]] = defaultdict(list)
    for idx, s in enumerate(segs):
        x0 = int(math.floor((min(s.sx, s.ex) - tol) / cell))
        x1 = int(math.floor((max(s.sx, s.ex) + tol) / cell))
        y0 = int(math.floor((min(s.sy, s.ey) - tol) / cell))
        y1 = int(math.floor((max(s.sy, s.ey) + tol) / cell))
        for gx in range(x0, x1 + 1):
            for gy in range(y0, y1 + 1):
                grid[(gx, gy)].append(idx)

    for px, py in pts:
        key = (int(math.floor(px / cell)), int(math.floor(py / cell)))
        for s_idx in grid.get(key, ()):
            s = segs[s_idx]
            d2, _, _, t = _pt_to_seg_dist_sq(px, py, s)
            if d2 <= tol2 and 0.0 < t < 1.0:
                if t * s.length > tol and (1.0 - t) * s.length > tol:
                    split_params[s_idx].append(t)

    if not split_params:
        return segs

    out: list[Segment] = []
    for idx, s in enumerate(segs):
        ts = split_params.get(idx)
        if not ts:
            out.append(s)
            continue
        ts_sorted = sorted(ts)
        dedup_ts: list[float] = []
        for t in ts_sorted:
            if not dedup_ts or (t - dedup_ts[-1]) * s.length > tol:
                dedup_ts.append(t)
        prev_t = 0.0
        for sub_i, t in enumerate(dedup_ts + [1.0]):
            x1 = s.sx + prev_t * s.dx
            y1 = s.sy + prev_t * s.dy
            x2 = s.sx + t * s.dx
            y2 = s.sy + t * s.dy
            if math.hypot(x2 - x1, y2 - y1) > 1e-4:
                out.append(
                    Segment(
                        seg_id=f"{s.seg_id}_p{sub_i}",
                        net=s.net,
                        layer=s.layer,
                        sx=x1,
                        sy=y1,
                        ex=x2,
                        ey=y2,
                        width=s.width,
                    )
                )
            prev_t = t
    return out


# ---------------------------------------------------------------------------
# Check 1: Closed loops / redundant parallel branches
# ---------------------------------------------------------------------------

def _extract_fundamental_cycles(
    edges_list: list[tuple[int, int, Segment]],
    node_coords: list[tuple[str, float, float]],
    min_perimeter: float,
) -> list[tuple[list[Segment], list[list[float]], float]]:
    """Extract fundamental cycles from an undirected multigraph using BFS spanning tree."""
    adj: dict[int, list[tuple[int, int, Segment]]] = defaultdict(list)
    for eid, (u, v, s) in enumerate(edges_list):
        adj[u].append((v, eid, s))
        adj[v].append((u, eid, s))

    visited: set[int] = set()
    tree_parent: dict[int, tuple[int | None, int | None]] = {}
    depth: dict[int, int] = {}
    tree_edges: set[int] = set()

    for start in list(adj.keys()):
        if start in visited:
            continue
        queue = [start]
        visited.add(start)
        tree_parent[start] = (None, None)
        depth[start] = 0
        qi = 0
        while qi < len(queue):
            cur = queue[qi]
            qi += 1
            for nxt, eid, _ in adj[cur]:
                if nxt not in visited:
                    visited.add(nxt)
                    tree_parent[nxt] = (cur, eid)
                    depth[nxt] = depth[cur] + 1
                    tree_edges.add(eid)
                    queue.append(nxt)

    cycles: list[tuple[list[Segment], list[list[float]], float]] = []
    for eid, (u, v, _) in enumerate(edges_list):
        if eid in tree_edges:
            continue
        path_u: list[tuple[int, int]] = []
        path_v: list[tuple[int, int]] = []
        a, b = u, v
        while depth[a] > depth[b]:
            pa, peid = tree_parent[a]
            assert pa is not None and peid is not None
            path_u.append((a, peid))
            a = pa
        while depth[b] > depth[a]:
            pb, peid = tree_parent[b]
            assert pb is not None and peid is not None
            path_v.append((b, peid))
            b = pb
        while a != b:
            pa, peid_a = tree_parent[a]
            pb, peid_b = tree_parent[b]
            assert pa is not None and peid_a is not None
            assert pb is not None and peid_b is not None
            path_u.append((a, peid_a))
            path_v.append((b, peid_b))
            a, b = pa, pb

        cycle_eids = [eid] + [e for _, e in path_u] + [e for _, e in reversed(path_v)]
        cycle_segs = [edges_list[e][2] for e in cycle_eids]
        perimeter = sum(cs.length for cs in cycle_segs)
        if perimeter < min_perimeter:
            continue
        cycle_nodes = [u] + [n for n, _ in path_u] + [a] + [n for n, _ in reversed(path_v)]
        coords = [_round_pt(node_coords[n][1], node_coords[n][2]) for n in cycle_nodes]
        cycles.append((cycle_segs, coords, perimeter))

    return cycles


def check_closed_loops(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    snap = config.snap_tol_mm

    for net, raw_segs in sorted(segments_by_net.items()):
        if len(raw_segs) < 2:
            continue

        net_classes = _manifest_net_classes(config)
        net_is_gnd = is_gnd_net(net, net_classes.get("gnd"))
        net_is_pwr = is_power_net(net, config.power_net_patterns, net_classes.get("signal"))
        net_class = "gnd" if net_is_gnd else ("power" if net_is_pwr else "signal")

        # Split T-junctions per layer once for both passes
        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in raw_segs:
            segs_by_layer[s.layer].append(s)
        split_by_layer: dict[str, list[Segment]] = {
            layer: _split_t_junctions(layer_segs, snap)
            for layer, layer_segs in segs_by_layer.items()
        }

        # ------------------------------------------------------------------
        # Pass A: Pure same-layer trace-only closed loops on ALL nets
        # (including GND & power; ignores copper pours, vias, and pads)
        # ------------------------------------------------------------------
        same_layer_cycle_seg_sets: set[frozenset[str]] = set()
        for layer, layer_segs in sorted(split_by_layer.items()):
            if len(layer_segs) < 2:
                continue
            l_nodes: list[tuple[str, float, float]] = []
            l_buckets: dict[tuple[int, int], list[int]] = defaultdict(list)

            def get_layer_node(x: float, y: float) -> int:
                gx = int(round(x / snap))
                gy = int(round(y / snap))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for nid in l_buckets.get((gx + dx, gy + dy), ()):
                            _, nx, ny = l_nodes[nid]
                            if math.hypot(nx - x, ny - y) <= snap:
                                return nid
                nid = len(l_nodes)
                l_nodes.append((layer, x, y))
                l_buckets[(gx, gy)].append(nid)
                return nid

            l_edges: list[tuple[int, int, Segment]] = []
            for s in layer_segs:
                u = get_layer_node(s.sx, s.sy)
                v = get_layer_node(s.ex, s.ey)
                if u != v:
                    l_edges.append((u, v, s))

            for cycle_segs, coords, perimeter in _extract_fundamental_cycles(
                l_edges, l_nodes, config.min_loop_perimeter_mm
            ):
                same_layer_cycle_seg_sets.add(frozenset(cs.seg_id for cs in cycle_segs))
                if net_class == "signal" or config.strict_power_loops:
                    sev = "ERROR"
                else:
                    sev = "WARN"
                findings.append(
                    Finding(
                        check="closed_loop",
                        severity=sev,
                        net=net,
                        layer=layer,
                        message=(
                            f"Same-layer trace-only closed loop on {net_class} net {net} "
                            f"layer {layer} ({len(cycle_segs)} segments, perimeter {perimeter:.2f} mm)"
                        ),
                        coords_mm=coords,
                        details={
                            "loop_type": "same_layer_trace_loop",
                            "net_class": net_class,
                            "segment_count": len(cycle_segs),
                            "perimeter_mm": round(perimeter, 3),
                            "layers": [layer],
                            "segment_ids": [cs.seg_id for cs in cycle_segs],
                        },
                    )
                )

        # ------------------------------------------------------------------
        # Pass B: Multi-layer via-bridged / pad-bridged closed loops
        # (Signal & diff-pair nets by default; excludes GND so stitching
        #  arrays never false-alarm. For power nets when --include-power-loops
        #  is off, still detect 2-node via-bridged parallel power loops with
        #  narrow/wide branch mismatch while keeping stitching arrays exempt.)
        # ------------------------------------------------------------------
        if net_is_gnd:
            continue
        pwr_mismatch_only = net_is_pwr and not config.include_power_loops

        net_segs: list[Segment] = []
        for layer_segs in split_by_layer.values():
            net_segs.extend(layer_segs)

        node_coords: list[tuple[str, float, float]] = []
        layer_buckets: dict[tuple[str, int, int], list[int]] = defaultdict(list)

        def get_node(layer: str, x: float, y: float) -> int:
            gx = int(round(x / snap))
            gy = int(round(y / snap))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for nid in layer_buckets.get((layer, gx + dx, gy + dy), ()):
                        _, nx, ny = node_coords[nid]
                        if math.hypot(nx - x, ny - y) <= snap:
                            return nid
            nid = len(node_coords)
            node_coords.append((layer, x, y))
            layer_buckets[(layer, gx, gy)].append(nid)
            return nid

        parent: list[int] = []

        def ensure_uf() -> None:
            while len(parent) < len(node_coords):
                parent.append(len(parent))

        def find(a: int) -> int:
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def union(a: int, b: int) -> None:
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[rb] = ra

        raw_edges: list[tuple[int, int, Segment]] = []
        for s in net_segs:
            u = get_node(s.layer, s.sx, s.sy)
            v = get_node(s.layer, s.ex, s.ey)
            if u != v:
                raw_edges.append((u, v, s))
        ensure_uf()

        # Connect nodes across layers at via locations
        via_bridge_roots_raw: list[int] = []
        for via in vias_by_net.get(net, []):
            via_tol = max(snap * 2.0, via.diameter * 0.5)
            matched: list[int] = []
            for nid, (_, nx, ny) in enumerate(node_coords):
                if math.hypot(nx - via.x, ny - via.y) <= via_tol:
                    matched.append(nid)
            if len(matched) >= 2:
                via_bridge_roots_raw.append(matched[0])
            for other in matched[1:]:
                union(matched[0], other)

        # Connect nodes landing on the same pad (catches pad-bridged loops)
        for pad in pads_by_net.get(net, []):
            rx = max(pad.width * 0.5, 0.15) + snap
            ry = max(pad.height * 0.5, 0.15) + snap
            matched = []
            for nid, (nlayer, nx, ny) in enumerate(node_coords):
                if not pad.is_through_hole and nlayer != pad.layer:
                    continue
                if abs(nx - pad.x) <= rx and abs(ny - pad.y) <= ry:
                    matched.append(nid)
            for other in matched[1:]:
                union(matched[0], other)

        via_bridge_roots = {find(nid) for nid in via_bridge_roots_raw}
        edges_list: list[tuple[int, int, Segment]] = []
        for u, v, s in raw_edges:
            ru, rv = find(u), find(v)
            if ru == rv:
                continue
            edges_list.append((ru, rv, s))

        # Precompute connected-component via-bridge counts so 3+-via stitching meshes stay exempt
        comp_parent: dict[int, int] = {}

        def comp_find(x: int) -> int:
            comp_parent.setdefault(x, x)
            while comp_parent[x] != x:
                comp_parent[x] = comp_parent[comp_parent[x]]
                x = comp_parent[x]
            return x

        for ru, rv, _ in edges_list:
            ra, rb = comp_find(ru), comp_find(rv)
            if ra != rb:
                comp_parent[rb] = ra

        bridges_by_comp: dict[int, set[int]] = defaultdict(set)
        for br in via_bridge_roots:
            bridges_by_comp[comp_find(br)].add(br)

        # Compute length-weighted nominal width for power net mismatch check
        net_valid_segs = [s for s in raw_segs if s.width > 0]
        pwr_nominal_w = _weighted_median_width(net_valid_segs) if (pwr_mismatch_only and net_valid_segs) else 0.0

        for cycle_segs, coords, perimeter in _extract_fundamental_cycles(
            edges_list, node_coords, config.min_loop_perimeter_mm
        ):
            seg_set = frozenset(cs.seg_id for cs in cycle_segs)
            if seg_set in same_layer_cycle_seg_sets:
                continue
            cycle_layers = sorted({cs.layer for cs in cycle_segs})
            # Skip single-layer cycles already covered by Pass A
            if len(cycle_layers) == 1 and any(
                prev <= seg_set or seg_set <= prev for prev in same_layer_cycle_seg_sets
            ):
                continue

            if pwr_mismatch_only:
                # Only flag 2-node via-bridged multi-layer parallel power loops
                # with a narrow/wide branch width mismatch (stitching arrays stay exempt).
                if len(cycle_layers) < 2:
                    continue
                # Find unique union-find roots touching via bridges in this cycle
                cycle_seg_ids = seg_set
                cycle_roots: set[int] = set()
                for ru, rv, s in edges_list:
                    if s.seg_id in cycle_seg_ids:
                        cycle_roots.add(ru)
                        cycle_roots.add(rv)
                bridge_roots_in_cycle = cycle_roots & via_bridge_roots
                if len(bridge_roots_in_cycle) != 2:
                    continue
                comp_id = comp_find(next(iter(bridge_roots_in_cycle)))
                if len(bridges_by_comp.get(comp_id, set())) > 2:
                    continue
                # Group cycle segments by layer and compare branch widths
                by_layer_w: dict[str, list[Segment]] = defaultdict(list)
                for cs in cycle_segs:
                    if cs.width > 0:
                        by_layer_w[cs.layer].append(cs)
                if len(by_layer_w) < 2:
                    continue
                branch_min_w: dict[str, float] = {
                    ly: min(s.width for s in lsegs) for ly, lsegs in by_layer_w.items()
                }
                branch_avg_w: dict[str, float] = {
                    ly: sum(s.width * s.length for s in lsegs) / max(sum(s.length for s in lsegs), 1e-9)
                    for ly, lsegs in by_layer_w.items()
                }
                w_min = min(branch_min_w.values())
                w_max = max(branch_avg_w.values())
                below_ratio = w_max > 0 and w_min < 0.85 * w_max
                below_nominal = pwr_nominal_w > 0 and (w_min + config.width_tol_mm < pwr_nominal_w)
                if not (below_ratio or below_nominal):
                    continue
                findings.append(
                    Finding(
                        check="closed_loop",
                        severity="WARN",
                        net=net,
                        layer=",".join(cycle_layers),
                        message=(
                            f"Parallel power width mismatch loop on {net} "
                            f"(layers {','.join(cycle_layers)}, min branch {w_min:.3f} mm vs "
                            f"max branch {w_max:.3f} mm, nominal {pwr_nominal_w:.3f} mm, "
                            f"perimeter {perimeter:.2f} mm)"
                        ),
                        coords_mm=coords,
                        details={
                            "loop_type": "parallel_power_width_mismatch_loop",
                            "net_class": net_class,
                            "segment_count": len(cycle_segs),
                            "perimeter_mm": round(perimeter, 3),
                            "layers": cycle_layers,
                            "min_branch_width_mm": round(w_min, 4),
                            "max_branch_width_mm": round(w_max, 4),
                            "nominal_width_mm": round(pwr_nominal_w, 4),
                            "width_ratio": round(w_min / max(w_max, 1e-9), 4),
                            "branch_min_widths_mm": {k: round(v, 4) for k, v in sorted(branch_min_w.items())},
                            "segment_ids": [cs.seg_id for cs in cycle_segs],
                        },
                    )
                )
                continue

            findings.append(
                Finding(
                    check="closed_loop",
                    severity="ERROR",
                    net=net,
                    layer=",".join(cycle_layers),
                    message=(
                        f"Multi-layer/pad-bridged closed loop on {net_class} net {net} "
                        f"({len(cycle_segs)} segments, perimeter {perimeter:.2f} mm, "
                        f"layers {','.join(cycle_layers)})"
                    ),
                    coords_mm=coords,
                    details={
                        "loop_type": "multilayer_or_pad_loop",
                        "net_class": net_class,
                        "segment_count": len(cycle_segs),
                        "perimeter_mm": round(perimeter, 3),
                        "layers": cycle_layers,
                        "segment_ids": [cs.seg_id for cs in cycle_segs],
                    },
                )
            )

    return findings


# ---------------------------------------------------------------------------
# Check 2: 90-degree / acute / non-45-degree bends
# ---------------------------------------------------------------------------

def _seg_axis_deviation_deg(s: Segment) -> float:
    """Angle in [0, 45] deg from the nearest orthogonal (0/90 deg) axis."""
    ang = abs(math.degrees(math.atan2(s.ey - s.sy, s.ex - s.sx))) % 90.0
    return min(ang, 90.0 - ang)


def _is_fiber_weave_mitigation_bend(
    s1: Segment,
    s2: Segment,
    angle_deg: float,
    is_critical: bool,
    config: CheckConfig,
) -> bool:
    if not (config.allow_fiber_weave_angles and is_critical):
        return False
    if angle_deg < config.weave_min_bend_angle_deg - EPS:
        return False
    a1 = _seg_axis_deviation_deg(s1)
    a2 = _seg_axis_deviation_deg(s2)
    w_min = config.weave_angle_min_deg - config.angle_tol_deg
    w_max = config.weave_angle_max_deg + config.angle_tol_deg
    in_weave_1 = w_min <= a1 <= w_max
    in_weave_2 = w_min <= a2 <= w_max
    if not (in_weave_1 or in_weave_2):
        return False
    # Allow zig-zag (both in weave band) or transition from/to orthogonal/45 deg
    def _ok_partner(a: float) -> bool:
        return (w_min <= a <= w_max) or (a <= config.angle_tol_deg) or (abs(a - 45.0) <= config.angle_tol_deg)

    return _ok_partner(a1) and _ok_partner(a2)


def check_bad_angles(
    segments_by_net: dict[str, list[Segment]],
    diff_net_set: set[str],
    config: CheckConfig,
    pads_by_net: dict[str, list[Pad]] | None = None,
    vias_by_net: dict[str, list[Via]] | None = None,
) -> list[Finding]:
    findings: list[Finding] = []
    snap = config.snap_tol_mm
    tol = config.angle_tol_deg
    net_classes = _manifest_net_classes(config)

    for net, raw_segs in sorted(segments_by_net.items()):
        is_critical = is_high_speed_or_rf(net, diff_net_set)
        is_dc_or_gnd = is_gnd_net(net, net_classes.get("gnd")) or is_power_net(
            net, config.power_net_patterns, net_classes.get("signal")
        )
        net_pads = (pads_by_net or {}).get(net, [])
        net_vias = (vias_by_net or {}).get(net, [])
        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in raw_segs:
            if s.length > 1e-5:
                segs_by_layer[s.layer].append(s)

        for layer, segs in sorted(segs_by_layer.items()):
            # Group endpoints into vertices using ALL segments first so short segments
            # don't distort a 3-way T-junction into a false 2-way bend.
            nodes: list[tuple[float, float]] = []
            node_vecs: list[list[tuple[float, float, Segment]]] = []
            buckets: dict[tuple[int, int], list[int]] = defaultdict(list)

            def add_endpoint(x: float, y: float, vx: float, vy: float, seg: Segment) -> None:
                gx = int(round(x / snap))
                gy = int(round(y / snap))
                target = -1
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for nid in buckets.get((gx + dx, gy + dy), ()):
                            nx, ny = nodes[nid]
                            if math.hypot(nx - x, ny - y) <= snap:
                                target = nid
                                break
                        if target >= 0:
                            break
                    if target >= 0:
                        break
                if target < 0:
                    target = len(nodes)
                    nodes.append((x, y))
                    node_vecs.append([])
                    buckets[(gx, gy)].append(target)
                mag = math.hypot(vx, vy)
                if mag > 1e-9:
                    node_vecs[target].append((vx / mag, vy / mag, seg))

            for s in segs:
                add_endpoint(s.sx, s.sy, s.ex - s.sx, s.ey - s.sy, s)
                add_endpoint(s.ex, s.ey, s.sx - s.ex, s.sy - s.ey, s)

            for nid, vecs in enumerate(node_vecs):
                if len(vecs) < 2:
                    continue
                nx, ny = nodes[nid]

                if len(vecs) == 2:
                    (u1x, u1y, s1), (u2x, u2y, s2) = vecs
                    if s1.length < config.min_angle_seg_mm or s2.length < config.min_angle_seg_mm:
                        continue
                    dot = max(-1.0, min(1.0, u1x * u2x + u1y * u2y))
                    angle = math.degrees(math.acos(dot))
                    if abs(angle - 180.0) <= tol or abs(angle - 135.0) <= tol:
                        continue
                    if not config.strict_angles and angle >= config.near_straight_angle_deg - EPS:
                        if config.report_info:
                            findings.append(
                                Finding(
                                    check="bad_angle",
                                    severity="INFO",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"near_straight_bend ({angle:.1f} deg) on net {net} "
                                        f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm (exempt)"
                                    ),
                                    coords_mm=[_round_pt(nx, ny)],
                                    details={
                                        "angle_deg": round(angle, 2),
                                        "kind": "near_straight_bend",
                                        "exempt_reason": "near_straight_angle",
                                        "is_critical_net": is_critical,
                                        "segment_ids": [s1.seg_id, s2.seg_id],
                                    },
                                )
                            )
                        continue
                    if _is_fiber_weave_mitigation_bend(s1, s2, angle, is_critical, config):
                        if config.report_info:
                            findings.append(
                                Finding(
                                    check="bad_angle",
                                    severity="INFO",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"fiber_weave_mitigation_angle ({angle:.1f} deg) on net {net} "
                                        f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm (exempt)"
                                    ),
                                    coords_mm=[_round_pt(nx, ny)],
                                    details={
                                        "angle_deg": round(angle, 2),
                                        "kind": "fiber_weave_mitigation_angle",
                                        "exempt_reason": "fiber_weave_mitigation",
                                        "is_critical_net": is_critical,
                                        "segment_ids": [s1.seg_id, s2.seg_id],
                                    },
                                )
                            )
                        continue
                    # Exempt non-acute off-grid pad/via entry jogs inside angle_fanout_mm
                    near_fanout_via = any(
                        math.hypot(nx - v.x, ny - v.y) <= max(v.diameter * 0.5, config.angle_fanout_mm)
                        for v in net_vias
                    )
                    if (
                        not config.strict_angles
                        and angle >= 90.0 - tol
                        and config.angle_fanout_mm > 0
                        and (
                            _pt_near_pad(nx, ny, layer, net_pads, config.angle_fanout_mm)
                            or near_fanout_via
                        )
                    ):
                        if config.report_info:
                            findings.append(
                                Finding(
                                    check="bad_angle",
                                    severity="INFO",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"fanout_angle_jog ({angle:.1f} deg) on net {net} "
                                        f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm (exempt)"
                                    ),
                                    coords_mm=[_round_pt(nx, ny)],
                                    details={
                                        "angle_deg": round(angle, 2),
                                        "kind": "fanout_angle_jog",
                                        "exempt_reason": "pad_or_via_fanout",
                                        "is_critical_net": is_critical,
                                        "segment_ids": [s1.seg_id, s2.seg_id],
                                    },
                                )
                            )
                        continue
                    if angle < 90.0 - tol:
                        kind = "acute_angle"
                        sev = "ERROR"
                    elif abs(angle - 90.0) <= tol:
                        if is_dc_or_gnd and not config.strict_angles:
                            if config.report_info:
                                findings.append(
                                    Finding(
                                        check="bad_angle",
                                        severity="INFO",
                                        net=net,
                                        layer=layer,
                                        message=(
                                            f"dc_gnd_right_angle_90 ({angle:.1f} deg) on net {net} "
                                            f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm (exempt)"
                                        ),
                                        coords_mm=[_round_pt(nx, ny)],
                                        details={
                                            "angle_deg": round(angle, 2),
                                            "kind": "right_angle_90",
                                            "exempt_reason": "dc_or_gnd_net",
                                            "is_critical_net": is_critical,
                                            "segment_ids": [s1.seg_id, s2.seg_id],
                                        },
                                    )
                                )
                            continue
                        kind = "right_angle_90"
                        sev = "ERROR" if (is_critical or config.strict_angles) else "WARN"
                    else:
                        kind = "non_45_bend"
                        sev = "ERROR" if (is_critical or config.strict_angles) else "WARN"
                    findings.append(
                        Finding(
                            check="bad_angle",
                            severity=sev,
                            net=net,
                            layer=layer,
                            message=(
                                f"{kind} ({angle:.1f} deg) on net {net} layer {layer} "
                                f"at ({nx:.2f}, {ny:.2f}) mm"
                            ),
                            coords_mm=[_round_pt(nx, ny)],
                            details={
                                "angle_deg": round(angle, 2),
                                "kind": kind,
                                "is_critical_net": is_critical,
                                "segment_ids": [s1.seg_id, s2.seg_id],
                            },
                        )
                    )
                else:
                    # Multi-way junction (T-junction or star): check cyclic adjacent pairs.
                    # Allow clean 90-degree T-taps when a collinear 180-deg trunk exists.
                    valid_vecs = [v for v in vecs if v[2].length >= config.min_angle_seg_mm]
                    if len(valid_vecs) < 2:
                        continue
                    ordered = sorted(valid_vecs, key=lambda item: math.atan2(item[1], item[0]))
                    has_collinear = False
                    for i in range(len(ordered)):
                        for j in range(i + 1, len(ordered)):
                            d = max(-1.0, min(1.0, ordered[i][0] * ordered[j][0] + ordered[i][1] * ordered[j][1]))
                            if abs(math.degrees(math.acos(d)) - 180.0) <= tol:
                                has_collinear = True
                                break
                        if has_collinear:
                            break
                    for i in range(len(ordered)):
                        u1x, u1y, s1 = ordered[i]
                        u2x, u2y, s2 = ordered[(i + 1) % len(ordered)]
                        a1 = math.atan2(u1y, u1x)
                        a2 = math.atan2(u2y, u2x)
                        diff = math.degrees((a2 - a1) % (2.0 * math.pi))
                        if diff < 90.0 - tol and diff > 1.0:
                            findings.append(
                                Finding(
                                    check="bad_angle",
                                    severity="ERROR",
                                    net=net,
                                    layer=layer,
                                    message=(
                                        f"acute_junction ({diff:.1f} deg) on net {net} "
                                        f"layer {layer} at ({nx:.2f}, {ny:.2f}) mm"
                                    ),
                                    coords_mm=[_round_pt(nx, ny)],
                                    details={
                                        "angle_deg": round(diff, 2),
                                        "kind": "acute_junction",
                                        "is_critical_net": is_critical,
                                        "has_collinear_trunk": has_collinear,
                                        "segment_ids": [s1.seg_id, s2.seg_id],
                                    },
                                )
                            )

    return findings


# ---------------------------------------------------------------------------
# Check 3: Differential pair uncoupled / layer mismatch
# ---------------------------------------------------------------------------

def _weighted_median_width(segs: list[Segment]) -> float:
    pairs = sorted((s.width, s.length) for s in segs if s.width > 0 and s.length > 0)
    if not pairs:
        return 0.15
    total = sum(l for _, l in pairs)
    acc = 0.0
    for w, l in pairs:
        acc += l
        if acc >= total * 0.5:
            return w
    return pairs[-1][0]


def check_diff_pairs(
    segments_by_net: dict[str, list[Segment]],
    pads_by_net: dict[str, list[Pad]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
    vias_by_net: dict[str, list[Via]] | None = None,
) -> list[Finding]:
    findings: list[Finding] = []
    step = max(config.diff_sample_step_mm, 0.05)

    for dp in diff_pairs:
        p_segs = segments_by_net.get(dp.pos_net, [])
        m_segs = segments_by_net.get(dp.neg_net, [])
        if not p_segs or not m_segs:
            continue

        pair_pads = pads_by_net.get(dp.pos_net, []) + pads_by_net.get(dp.neg_net, [])
        pair_vias = (vias_by_net or {}).get(dp.pos_net, []) + (vias_by_net or {}).get(dp.neg_net, [])
        m_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for ms in m_segs:
            m_by_layer[ms.layer].append(ms)

        w_nom = dp.width_mm if dp.width_mm else _weighted_median_width(p_segs + m_segs)
        p_total_len = sum(s.length for s in p_segs)
        m_total_len = sum(s.length for s in m_segs)
        pair_skew_mm = abs(p_total_len - m_total_len)
        skew_limit_mm: float | None = None
        if config.diff_skew_max_mm is not None:
            skew_limit_mm = config.diff_skew_max_mm
        else:
            _, manifest_rule = _match_manifest_diff_rule([dp.name, dp.pos_net, dp.neg_net], config)
            if manifest_rule is not None and ("skew_max_mm" in manifest_rule or manifest_rule.get("exempt")):
                if not manifest_rule.get("exempt") and manifest_rule.get("skew_max_mm") is not None:
                    skew_limit_mm = float(manifest_rule["skew_max_mm"])
            else:
                skew_limit_mm, _ = _match_diff_rule(
                    f"{dp.name} {dp.pos_net} {dp.neg_net}", DEFAULT_DIFF_SKEW_RULES
                )
        if skew_limit_mm is None:
            skew_limit_mm = 1.27
        pair_skew_ok = pair_skew_mm <= skew_limit_mm + EPS

        # Sample all P segments outside pad/via fanout
        samples: list[tuple[Segment, float, float, float, float, str | None]] = []
        same_layer_dists: list[float] = []

        for ps in p_segs:
            n_steps = max(1, int(math.ceil(ps.length / step)))
            for k in range(n_steps + 1):
                t = k / n_steps
                px = ps.sx + t * ps.dx
                py = ps.sy + t * ps.dy
                if _pt_near_pad(px, py, ps.layer, pair_pads, config.pad_fanout_mm):
                    continue
                if (
                    config.diff_via_fanout_mm > 0
                    and pair_vias
                    and _pt_near_any_via(px, py, pair_vias, config.diff_via_fanout_mm)
                ):
                    continue
                same_candidates = m_by_layer.get(ps.layer, [])
                best_same = math.inf
                for ms in same_candidates:
                    d2 = _pt_to_seg_dist_sq(px, py, ms)[0]
                    if d2 < best_same:
                        best_same = d2
                best_same_d = math.sqrt(best_same) if math.isfinite(best_same) else math.inf

                best_any = best_same
                best_any_layer: str | None = ps.layer if math.isfinite(best_same) else None
                for ml, ms_list in m_by_layer.items():
                    if ml == ps.layer:
                        continue
                    for ms in ms_list:
                        d2 = _pt_to_seg_dist_sq(px, py, ms)[0]
                        if d2 < best_any:
                            best_any = d2
                            best_any_layer = ml
                best_any_d = math.sqrt(best_any) if math.isfinite(best_any) else math.inf

                samples.append((ps, px, py, best_same_d, best_any_d, best_any_layer))
                if math.isfinite(best_same_d):
                    same_layer_dists.append(best_same_d)

        if not samples:
            continue

        # Determine center-to-center threshold = 2 * (W + S)
        if config.diff_max_dist_mm is not None:
            max_dist = config.diff_max_dist_mm
            nom_pitch = max_dist * 0.5
        elif config.diff_spacing_mm is not None:
            nom_pitch = w_nom + config.diff_spacing_mm
            max_dist = 2.0 * nom_pitch
        elif dp.spacing_mm is not None:
            nom_pitch = w_nom + dp.spacing_mm
            max_dist = 2.0 * nom_pitch
        elif same_layer_dists:
            sorted_d = sorted(same_layer_dists)
            # Use 25th percentile as nominal coupled pitch so partial uncoupling doesn't inflate threshold
            p25 = sorted_d[int(len(sorted_d) * 0.25)]
            nom_pitch = max(w_nom * 1.2, min(p25, w_nom * 4.5))
            max_dist = 2.0 * nom_pitch
        else:
            nom_pitch = 2.0 * w_nom
            max_dist = 2.0 * nom_pitch

        # Group contiguous failing samples per segment/run
        runs: list[dict[str, Any]] = []
        current_run: dict[str, Any] | None = None

        for ps, px, py, same_d, any_d, any_layer in samples:
            if same_d <= max_dist:
                if current_run is not None:
                    runs.append(current_run)
                    current_run = None
                continue

            if any_layer is not None and any_layer != ps.layer and any_d <= max_dist * 1.5:
                kind = "layer_mismatch"
                other_layer = any_layer
            else:
                kind = "uncoupled_spacing"
                other_layer = ps.layer if math.isfinite(same_d) else (any_layer or "NONE")

            if (
                current_run is not None
                and current_run["layer"] == ps.layer
                and current_run["kind"] == kind
                and math.hypot(px - current_run["end"][0], py - current_run["end"][1]) <= step * 2.5
            ):
                current_run["end"] = (px, py)
                current_run["length"] += math.hypot(
                    px - current_run["prev"][0], py - current_run["prev"][1]
                )
                current_run["prev"] = (px, py)
                current_run["dists"].append(same_d if math.isfinite(same_d) else any_d)
                current_run["other_layers"].add(other_layer)
                current_run["seg_ids"].add(ps.seg_id)
            else:
                if current_run is not None:
                    runs.append(current_run)
                current_run = {
                    "layer": ps.layer,
                    "kind": kind,
                    "start": (px, py),
                    "end": (px, py),
                    "prev": (px, py),
                    "length": step,
                    "dists": [same_d if math.isfinite(same_d) else any_d],
                    "other_layers": {other_layer},
                    "seg_ids": {ps.seg_id},
                }

        if current_run is not None:
            runs.append(current_run)

        # Aggregate fragmented runs per (layer, kind) so one uncoupled route does not
        # inflate into dozens of separate ERRORs across pad/via/step gaps.
        grouped_runs: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
        for run in runs:
            if run["length"] < step * 1.5:
                continue
            grouped_runs[(run["layer"], run["kind"])].append(run)

        for (layer, kind), grp in sorted(grouped_runs.items()):
            total_len = sum(r["length"] for r in grp)
            all_dists = [d for r in grp for d in r["dists"]]
            max_d = max(all_dists)
            mean_d = sum(all_dists) / len(all_dists)
            other_ls = sorted({ol for r in grp for ol in r["other_layers"]})
            worst_run = max(grp, key=lambda r: (max(r["dists"]), r["length"]))
            all_seg_ids = {sid for r in grp for sid in r["seg_ids"]}

            eff_kind = kind
            sev = "ERROR"
            if (
                kind == "uncoupled_spacing"
                and pair_skew_ok
                and total_len <= 6.0
                and max_d <= max(6.0 * nom_pitch, max_dist * 2.5)
                and len(all_seg_ids) >= 2
            ):
                eff_kind = "length_tuning_meander"
                sev = "WARN"

            run_note = f", {len(grp)} runs" if len(grp) > 1 else ""
            run_summaries = [
                {
                    "start_mm": _round_pt(*r["start"]),
                    "end_mm": _round_pt(*r["end"]),
                    "length_mm": round(r["length"], 3),
                    "max_dist_mm": round(max(r["dists"]), 3),
                }
                for r in grp[:20]
            ]
            findings.append(
                Finding(
                    check="diff_pair_uncoupled",
                    severity=sev,
                    net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                    layer=layer,
                    message=(
                        f"Diff pair {dp.name} {eff_kind} on layer {layer} "
                        f"(M on {','.join(other_ls)}): total length {total_len:.2f} mm{run_note}, "
                        f"max dist {max_d:.2f} mm > limit {max_dist:.2f} mm"
                    ),
                    coords_mm=[_round_pt(*worst_run["start"]), _round_pt(*worst_run["end"])],
                    details={
                        "pair_name": dp.name,
                        "pos_net": dp.pos_net,
                        "neg_net": dp.neg_net,
                        "kind": eff_kind,
                        "p_layer": layer,
                        "m_layers": other_ls,
                        "run_count": len(grp),
                        "runs": run_summaries,
                        "run_length_mm": round(total_len, 3),
                        "max_dist_mm": round(max_d, 3),
                        "mean_dist_mm": round(mean_d, 3),
                        "threshold_mm": round(max_dist, 3),
                        "nominal_pitch_mm": round(nom_pitch, 3),
                    },
                )
            )

    return findings


# ---------------------------------------------------------------------------
# Check 4: Narrow serpentine / same-net self-coupling (< 3W edge-to-edge)
# ---------------------------------------------------------------------------

def check_narrow_serpentine(
    segments_by_net: dict[str, list[Segment]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    cos_limit = math.cos(math.radians(config.serpentine_parallel_deg))
    snap = config.snap_tol_mm

    for net, raw_segs in sorted(segments_by_net.items()):
        if is_gnd_net(net) or is_power_net(net, config.power_net_patterns):
            continue
        is_critical = is_high_speed_or_rf(net, diff_net_set)
        net_pads = pads_by_net.get(net, [])

        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in raw_segs:
            if s.length >= 0.15:
                segs_by_layer[s.layer].append(s)

        for layer, segs in sorted(segs_by_layer.items()):
            if len(segs) < 2:
                continue
            # Build simple adjacency (segments sharing an endpoint)
            adj_pairs: set[tuple[int, int]] = set()
            for i in range(len(segs)):
                si = segs[i]
                for j in range(i + 1, len(segs)):
                    sj = segs[j]
                    if (
                        math.hypot(si.sx - sj.sx, si.sy - sj.sy) <= snap
                        or math.hypot(si.sx - sj.ex, si.sy - sj.ey) <= snap
                        or math.hypot(si.ex - sj.sx, si.ey - sj.sy) <= snap
                        or math.hypot(si.ex - sj.ex, si.ey - sj.ey) <= snap
                    ):
                        adj_pairs.add((i, j))

            for i in range(len(segs)):
                si = segs[i]
                li = si.length
                uix, uiy = si.dx / li, si.dy / li
                for j in range(i + 1, len(segs)):
                    if (i, j) in adj_pairs:
                        continue
                    sj = segs[j]
                    lj = sj.length
                    ujx, ujy = sj.dx / lj, sj.dy / lj
                    # Parallel or anti-parallel check
                    if abs(uix * ujx + uiy * ujy) < cos_limit:
                        continue

                    w_avg = 0.5 * (si.width + sj.width) if (si.width > 0 and sj.width > 0) else max(si.width, sj.width, 0.12)
                    max_center = (config.serpentine_min_gap_w + 1.0) * w_avg

                    # Quick bounding-box reject
                    if (
                        max(si.sx, si.ex) + max_center < min(sj.sx, sj.ex)
                        or max(sj.sx, sj.ex) + max_center < min(si.sx, si.ex)
                        or max(si.sy, si.ey) + max_center < min(sj.sy, sj.ey)
                        or max(sj.sy, sj.ey) + max_center < min(si.sy, si.ey)
                    ):
                        continue

                    # Compute longitudinal overlap along si direction
                    p1 = (sj.sx - si.sx) * uix + (sj.sy - si.sy) * uiy
                    p2 = (sj.ex - si.sx) * uix + (sj.ey - si.sy) * uiy
                    ov_lo = max(0.0, min(p1, p2))
                    ov_hi = min(li, max(p1, p2))
                    overlap = ov_hi - ov_lo
                    if overlap < max(0.25, 1.5 * w_avg):
                        continue

                    center_dist = _seg_to_seg_dist(si, sj)
                    edge_gap = center_dist - w_avg
                    min_gap_mm = config.serpentine_min_gap_w * w_avg
                    if edge_gap >= min_gap_mm:
                        continue

                    # Skip if both segments are entirely inside pad fanout zone
                    mid_ix, mid_iy = 0.5 * (si.sx + si.ex), 0.5 * (si.sy + si.ey)
                    mid_jx, mid_jy = 0.5 * (sj.sx + sj.ex), 0.5 * (sj.sy + sj.ey)
                    if _pt_near_pad(mid_ix, mid_iy, layer, net_pads, config.pad_fanout_mm) and _pt_near_pad(
                        mid_jx, mid_jy, layer, net_pads, config.pad_fanout_mm
                    ):
                        continue

                    sev = "ERROR" if is_critical else "WARN"
                    findings.append(
                        Finding(
                            check="narrow_serpentine",
                            severity=sev,
                            net=net,
                            layer=layer,
                            message=(
                                f"Tight same-net parallel/serpentine coupling on net {net} layer {layer}: "
                                f"edge gap {edge_gap:.3f} mm (< {config.serpentine_min_gap_w:g}W = {min_gap_mm:.3f} mm, "
                                f"overlap {overlap:.2f} mm)"
                            ),
                            coords_mm=[_round_pt(mid_ix, mid_iy), _round_pt(mid_jx, mid_jy)],
                            details={
                                "edge_gap_mm": round(edge_gap, 4),
                                "center_dist_mm": round(center_dist, 4),
                                "trace_width_mm": round(w_avg, 4),
                                "min_gap_mm": round(min_gap_mm, 4),
                                "overlap_mm": round(overlap, 3),
                                "segment_ids": [si.seg_id, sj.seg_id],
                            },
                        )
                    )

    return findings


# ---------------------------------------------------------------------------
# Check 5: Trace width uniformity across ALL nets
# ---------------------------------------------------------------------------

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


def _group_connected_segments(segs: list[Segment], snap: float) -> list[list[Segment]]:
    if not segs:
        return []
    n = len(segs)
    visited = [False] * n
    groups: list[list[Segment]] = []
    for i in range(n):
        if visited[i]:
            continue
        comp = [segs[i]]
        visited[i] = True
        queue = [i]
        qi = 0
        while qi < len(queue):
            cur = segs[queue[qi]]
            qi += 1
            for j in range(n):
                if visited[j]:
                    continue
                nxt = segs[j]
                if (
                    math.hypot(cur.sx - nxt.sx, cur.sy - nxt.sy) <= snap
                    or math.hypot(cur.sx - nxt.ex, cur.sy - nxt.ey) <= snap
                    or math.hypot(cur.ex - nxt.sx, cur.ey - nxt.sy) <= snap
                    or math.hypot(cur.ex - nxt.ex, cur.ey - nxt.ey) <= snap
                ):
                    visited[j] = True
                    queue.append(j)
                    comp.append(nxt)
        groups.append(comp)
    return groups


def _pt_near_via(x: float, y: float, via: Via, snap: float) -> bool:
    tol = max(snap, (via.diameter / 2.0 if via.diameter > 0 else 0.0) + snap)
    return math.hypot(x - via.x, y - via.y) <= tol


def _quantize_pt(x: float, y: float, snap: float) -> tuple[int, int]:
    scale = max(snap, 1e-4)
    return (round(x / scale), round(y / scale))


def _run_terminal_endpoints(
    run_segs: list[Segment],
    snap: float,
) -> list[tuple[float, float]]:
    if not run_segs:
        return []
    counts: dict[tuple[int, int], list[tuple[float, float]]] = {}
    for s in run_segs:
        for pt in ((s.sx, s.sy), (s.ex, s.ey)):
            key = _quantize_pt(pt[0], pt[1], snap)
            counts.setdefault(key, []).append(pt)
    terminals = [pts[0] for pts in counts.values() if len(pts) == 1]
    if terminals:
        return terminals
    return [(run_segs[0].sx, run_segs[0].sy), (run_segs[-1].ex, run_segs[-1].ey)]


def _via_near_any_pad(via: Via, net_pads: list[Pad], pad_radius_mm: float) -> bool:
    if pad_radius_mm <= 0 or not net_pads:
        return False
    for p in net_pads:
        if math.hypot(via.x - p.x, via.y - p.y) <= pad_radius_mm:
            return True
    return False


def _is_fanout_via(
    via: Via,
    net_pads: list[Pad],
    all_vias: list[Via],
    config: CheckConfig,
) -> bool:
    if _via_near_any_pad(via, net_pads, config.via_fanout_pad_radius_mm):
        return True
    crowd_r = config.via_fanout_crowd_radius_mm
    min_neighbors = config.via_fanout_min_neighbors
    if crowd_r > 0 and min_neighbors > 0 and all_vias:
        neighbors = 0
        for other in all_vias:
            if other is via:
                continue
            dist = math.hypot(other.x - via.x, other.y - via.y)
            if dist <= 1e-9:
                continue
            if dist <= crowd_r:
                neighbors += 1
                if neighbors >= min_neighbors:
                    return True
    return False


def _is_teardrop_step_run(
    run_segs: list[Segment],
    layer: str,
    net_pads: list[Pad],
    net_vias: list[Via],
    max_len_mm: float,
    snap: float,
) -> bool:
    if max_len_mm <= 0 or not run_segs:
        return False
    if sum(s.length for s in run_segs) > max_len_mm:
        return False
    for x, y in _run_terminal_endpoints(run_segs, snap):
        if _pt_near_pad(x, y, layer, net_pads, snap * 4.0):
            return True
        if any(_pt_near_via(x, y, v, snap * 4.0) for v in net_vias):
            return True
    return False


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
                            if _is_pad_neckdown_run(run, layer, net_pads, max_neckdown_len, snap):
                                exempt_reason = "pad_neckdown"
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
                            if (
                                not config.strict_width
                                and config.teardrop_max_len_mm > 0
                                and _is_teardrop_step_run(
                                    run_segs=run,
                                    layer=layer,
                                    net_pads=net_pads,
                                    net_vias=net_vias,
                                    max_len_mm=config.teardrop_max_len_mm,
                                    snap=snap,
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


# ---------------------------------------------------------------------------
# Check 6: Same-net close / redundant vias
# ---------------------------------------------------------------------------

def _via_on_thermal_pad(via: Via, pads: list[Pad], min_dim_mm: float) -> bool:
    for p in pads:
        if max(p.width, p.height) < min_dim_mm and (p.width * p.height) < (min_dim_mm * min_dim_mm):
            continue
        rx = p.width * 0.5 + 0.2
        ry = p.height * 0.5 + 0.2
        if abs(via.x - p.x) <= rx and abs(via.y - p.y) <= ry:
            return True
    return False


def check_close_redundant_vias(
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    thresh = config.via_dup_dist_mm

    for net, vias in sorted(vias_by_net.items()):
        if len(vias) < 2:
            continue

        is_gnd = is_gnd_net(net)
        is_pwr = is_power_net(net, config.power_net_patterns)
        is_allowed_multi = any(
            fnmatch.fnmatchcase(net.upper(), pat.upper())
            for pat in config.allow_multi_via_patterns
        )
        is_critical = is_high_speed_or_rf(net, diff_net_set)
        net_pads = pads_by_net.get(net, [])

        for i in range(len(vias)):
            v1 = vias[i]
            for j in range(i + 1, len(vias)):
                v2 = vias[j]
                dist = math.hypot(v1.x - v2.x, v1.y - v2.y)
                if dist >= thresh:
                    continue

                exempt_reason: str | None = None
                if is_gnd:
                    exempt_reason = "gnd_stitching"
                elif is_pwr or is_allowed_multi:
                    exempt_reason = "power_via_array"
                elif _via_on_thermal_pad(v1, net_pads, config.thermal_pad_min_dim_mm) or _via_on_thermal_pad(
                    v2, net_pads, config.thermal_pad_min_dim_mm
                ):
                    exempt_reason = "thermal_pad_via_array"

                if exempt_reason is not None:
                    if config.report_info:
                        findings.append(
                            Finding(
                                check="close_redundant_via",
                                severity="INFO",
                                net=net,
                                layer=f"{v1.layer_span}|{v2.layer_span}",
                                message=(
                                    f"Intentional multi-via ({exempt_reason}) on net {net}: "
                                    f"dist {dist:.3f} mm"
                                ),
                                coords_mm=[_round_pt(v1.x, v1.y), _round_pt(v2.x, v2.y)],
                                details={
                                    "distance_mm": round(dist, 4),
                                    "via_ids": [v1.via_id, v2.via_id],
                                    "exempt_reason": exempt_reason,
                                },
                            )
                        )
                    continue

                same_span = v1.layer_span == v2.layer_span
                if is_critical or dist < 0.8:
                    sev = "ERROR"
                else:
                    sev = "WARN"

                findings.append(
                    Finding(
                        check="close_redundant_via",
                        severity=sev,
                        net=net,
                        layer=v1.layer_span if same_span else f"{v1.layer_span}|{v2.layer_span}",
                        message=(
                            f"Close/redundant same-net vias on net {net}: "
                            f"dist {dist:.3f} mm (< {thresh:.2f} mm), "
                            f"spans ({v1.layer_span}, {v2.layer_span}) "
                            f"at ({v1.x:.2f}, {v1.y:.2f}) & ({v2.x:.2f}, {v2.y:.2f}) mm"
                        ),
                        coords_mm=[_round_pt(v1.x, v1.y), _round_pt(v2.x, v2.y)],
                        details={
                            "distance_mm": round(dist, 4),
                            "threshold_mm": thresh,
                            "same_layer_span": same_span,
                            "layer_spans": [v1.layer_span, v2.layer_span],
                            "via_ids": [v1.via_id, v2.via_id],
                            "is_critical_net": is_critical,
                        },
                    )
                )

    return findings


def _parse_pour_polygon(raw_pts: Any, scale: float) -> tuple[tuple[float, float], ...] | None:
    if not isinstance(raw_pts, list) or len(raw_pts) < 3:
        return None
    pts: list[tuple[float, float]] = []
    for pt in raw_pts:
        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
            pts.append((_to_float(pt[0]) * scale, _to_float(pt[1]) * scale))
        elif isinstance(pt, dict) and "x" in pt and "y" in pt:
            pts.append((_to_float(pt.get("x")) * scale, _to_float(pt.get("y")) * scale))
    return tuple(pts) if len(pts) >= 3 else None


def _parse_pour_bbox(raw_bbox: Any, scale: float) -> tuple[float, float, float, float] | None:
    if isinstance(raw_bbox, (list, tuple)) and len(raw_bbox) >= 4:
        x0, y0, x1, y1 = (
            _to_float(raw_bbox[0]) * scale,
            _to_float(raw_bbox[1]) * scale,
            _to_float(raw_bbox[2]) * scale,
            _to_float(raw_bbox[3]) * scale,
        )
        return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
    if isinstance(raw_bbox, dict):
        xmin = _first_present(raw_bbox, ("xmin", "x0", "minX", "left"))
        ymin = _first_present(raw_bbox, ("ymin", "y0", "minY", "bottom"))
        xmax = _first_present(raw_bbox, ("xmax", "x1", "maxX", "right"))
        ymax = _first_present(raw_bbox, ("ymax", "y1", "maxY", "top"))
        if xmin is not None and ymin is not None and xmax is not None and ymax is not None:
            x0, y0 = _to_float(xmin) * scale, _to_float(ymin) * scale
            x1, y1 = _to_float(xmax) * scale, _to_float(ymax) * scale
            return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
    return None


def parse_pours(raw: dict[str, Any], scale: float = 1.0) -> list[Pour]:
    """Parse optional pours/planes entries from an exported PCB JSON snapshot."""
    raw_pours = raw.get("pours")
    if raw_pours is None:
        raw_pours = raw.get("planes") or []
    if isinstance(raw_pours, dict) and isinstance(raw_pours.get("result"), list):
        raw_pours = raw_pours["result"]
    pours: list[Pour] = []
    for idx, pr in enumerate(raw_pours if isinstance(raw_pours, list) else []):
        if not isinstance(pr, dict):
            continue
        net = str(pr.get("net") or "").strip()
        if not net:
            continue
        poly = _parse_pour_polygon(
            _first_present(pr, ("polygon", "points", "outline")),
            scale,
        )
        bbox = _parse_pour_bbox(pr.get("bbox"), scale)
        if bbox is None and poly is not None:
            xs = [pt[0] for pt in poly]
            ys = [pt[1] for pt in poly]
            bbox = (min(xs), min(ys), max(xs), max(ys))
        pours.append(
            Pour(
                pour_id=str(pr.get("id") or f"pour_{idx}"),
                net=net,
                layer=_norm_layer(pr.get("layer")),
                name=str(pr.get("name") or ""),
                bbox=bbox,
                polygon=poly,
            )
        )
    return pours


def _via_connected_track_layers(
    via: Via,
    net_segs: list[Segment],
    snap: float,
) -> set[str]:
    """Return copper layers where same-net tracks touch or pass through via center."""
    tol = max(snap * 2.0, via.diameter * 0.5 + 0.05)
    tol2 = tol * tol
    layers: set[str] = set()
    for s in net_segs:
        d2, _, _, _ = _pt_to_seg_dist_sq(via.x, via.y, s)
        if d2 <= tol2:
            layers.add(s.layer)
    return layers


def _via_connected_pads(
    via: Via,
    net_pads: list[Pad],
    snap: float,
) -> list[Pad]:
    """Return same-net pads overlapping or touching via center."""
    margin = max(snap * 2.0, via.diameter * 0.5 + 0.05)
    matched: list[Pad] = []
    for p in net_pads:
        rx = max(p.width * 0.5, 0.15) + margin
        ry = max(p.height * 0.5, 0.15) + margin
        if abs(via.x - p.x) <= rx and abs(via.y - p.y) <= ry:
            matched.append(p)
    return matched


# ---------------------------------------------------------------------------
# Check 7: Differential-pair via asymmetry (count, spacing, layer transition)
# ---------------------------------------------------------------------------

def check_diff_pair_via_asymmetry(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    snap = config.snap_tol_mm

    for dp in diff_pairs:
        p_vias = vias_by_net.get(dp.pos_net, [])
        n_vias = vias_by_net.get(dp.neg_net, [])
        if not p_vias and not n_vias:
            continue

        probe = f"{dp.name} {dp.pos_net} {dp.neg_net}"
        _, manifest_rule = _match_manifest_diff_rule([dp.name, dp.pos_net, dp.neg_net], config)
        manifest_cls = str((manifest_rule or {}).get("class") or "").strip().lower()
        _, skew_rule = _match_diff_rule(probe, DEFAULT_DIFF_SKEW_RULES)
        is_usb2 = (manifest_cls == "usb2") if manifest_cls else (skew_rule == "usb2")
        # Respect an explicit tighter --diff-via-pair-max-dist-mm (< 2.0 default) even on USB 2.0
        if is_usb2 and config.diff_via_pair_max_dist_mm >= 2.0 - EPS:
            max_dist = config.diff_via_pair_usb2_max_dist_mm
        else:
            max_dist = config.diff_via_pair_max_dist_mm

        # 1. Via count mismatch
        if len(p_vias) != len(n_vias):
            all_coords = [_round_pt(v.x, v.y) for v in (p_vias + n_vias)]
            findings.append(
                Finding(
                    check="diff_pair_via_asymmetry",
                    severity="ERROR",
                    net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                    layer="ALL",
                    message=(
                        f"Diff pair {dp.name} via count mismatch: "
                        f"{dp.pos_net}={len(p_vias)}, {dp.neg_net}={len(n_vias)}"
                    ),
                    coords_mm=all_coords,
                    details={
                        "kind": "via_count_mismatch",
                        "pair_name": dp.name,
                        "pos_net": dp.pos_net,
                        "neg_net": dp.neg_net,
                        "pos_via_count": len(p_vias),
                        "neg_via_count": len(n_vias),
                        "pos_via_ids": [v.via_id for v in p_vias],
                        "neg_via_ids": [v.via_id for v in n_vias],
                    },
                )
            )

        if not p_vias or not n_vias:
            continue

        # 2. Greedy nearest-neighbor pairing by Euclidean distance
        candidates: list[tuple[float, int, int]] = []
        for i, vp in enumerate(p_vias):
            for j, vn in enumerate(n_vias):
                candidates.append((math.hypot(vp.x - vn.x, vp.y - vn.y), i, j))
        candidates.sort(key=lambda item: item[0])

        used_p: set[int] = set()
        used_n: set[int] = set()
        p_segs = segments_by_net.get(dp.pos_net, [])
        n_segs = segments_by_net.get(dp.neg_net, [])

        for dist, i, j in candidates:
            if i in used_p or j in used_n:
                continue
            used_p.add(i)
            used_n.add(j)
            vp = p_vias[i]
            vn = n_vias[j]

            if dist > max_dist:
                findings.append(
                    Finding(
                        check="diff_pair_via_asymmetry",
                        severity="ERROR",
                        net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                        layer=vp.layer_span if vp.layer_span == vn.layer_span else f"{vp.layer_span}|{vn.layer_span}",
                        message=(
                            f"Diff pair {dp.name} unmatched/asymmetric vias: "
                            f"{dp.pos_net} ({vp.via_id}) and {dp.neg_net} ({vn.via_id}) "
                            f"are {dist:.2f} mm ({dist / MIL_TO_MM:.1f} mil) apart "
                            f"(> {max_dist:.2f} mm limit)"
                        ),
                        coords_mm=[_round_pt(vp.x, vp.y), _round_pt(vn.x, vn.y)],
                        details={
                            "kind": "unmatched_via_distance",
                            "pair_name": dp.name,
                            "pos_net": dp.pos_net,
                            "neg_net": dp.neg_net,
                            "distance_mm": round(dist, 4),
                            "distance_mil": round(dist / MIL_TO_MM, 2),
                            "threshold_mm": max_dist,
                            "pos_via_id": vp.via_id,
                            "neg_via_id": vn.via_id,
                        },
                    )
                )
            else:
                # Check paired layer transition parity
                p_layers = sorted(_via_connected_track_layers(vp, p_segs, snap))
                n_layers = sorted(_via_connected_track_layers(vn, n_segs, snap))
                span_mismatch = vp.layer_span != vn.layer_span
                track_layer_mismatch = bool(p_layers and n_layers and p_layers != n_layers)
                if span_mismatch or track_layer_mismatch:
                    findings.append(
                        Finding(
                            check="diff_pair_via_asymmetry",
                            severity="ERROR",
                            net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                            layer=f"{','.join(p_layers) or vp.layer_span}|{','.join(n_layers) or vn.layer_span}",
                            message=(
                                f"Diff pair {dp.name} paired via layer transition mismatch: "
                                f"{dp.pos_net} ({vp.via_id}: span={vp.layer_span}, layers={p_layers}) vs "
                                f"{dp.neg_net} ({vn.via_id}: span={vn.layer_span}, layers={n_layers})"
                            ),
                            coords_mm=[_round_pt(vp.x, vp.y), _round_pt(vn.x, vn.y)],
                            details={
                                "kind": "layer_transition_mismatch",
                                "pair_name": dp.name,
                                "pos_net": dp.pos_net,
                                "neg_net": dp.neg_net,
                                "distance_mm": round(dist, 4),
                                "pos_layer_span": vp.layer_span,
                                "neg_layer_span": vn.layer_span,
                                "pos_track_layers": p_layers,
                                "neg_track_layers": n_layers,
                                "pos_via_id": vp.via_id,
                                "neg_via_id": vn.via_id,
                            },
                        )
                    )

    return findings


# ---------------------------------------------------------------------------
# Check 8: Signal via count limits (protocol / net-name rules)
# ---------------------------------------------------------------------------

def _match_via_count_limit(net: str, config: CheckConfig) -> tuple[int | None, str | None]:
    """Return (max_vias, matched_rule_name) for net, with user overrides taking precedence."""
    for pat, max_vias in config.via_count_limits:
        if fnmatch.fnmatchcase(net.upper(), pat.upper()):
            return max_vias, f"override:{pat}"
    pat_str, manifest_rule = _match_manifest_diff_rule([net], config)
    if manifest_rule is not None and "max_vias" in manifest_rule:
        mv = manifest_rule.get("max_vias")
        if mv is None:
            return None, f"manifest:{manifest_rule.get('class') or pat_str}"
        return int(mv), f"manifest:{manifest_rule.get('class') or pat_str}"
    is_non_usb3 = bool(NON_USB3_DIFF_RE.search(net)) and not bool(EXPLICIT_SUPERSPEED_RE.search(net))
    for rule_name, pattern, max_vias in DEFAULT_VIA_COUNT_RULES:
        if rule_name.startswith("usb3") and is_non_usb3:
            continue
        if pattern.search(net):
            return max_vias, rule_name
    return None, None


def check_signal_via_count_limit(
    vias_by_net: dict[str, list[Via]],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    for net, vias in sorted(vias_by_net.items()):
        if not vias or is_gnd_net(net) or is_power_net(net, config.power_net_patterns):
            continue
        limit, rule_name = _match_via_count_limit(net, config)
        if limit is None:
            continue
        if len(vias) > limit:
            findings.append(
                Finding(
                    check="signal_via_count_limit",
                    severity="ERROR",
                    net=net,
                    layer="ALL",
                    message=(
                        f"Net {net} has {len(vias)} vias, exceeding limit of {limit} "
                        f"(rule={rule_name})"
                    ),
                    coords_mm=[_round_pt(v.x, v.y) for v in vias],
                    details={
                        "via_count": len(vias),
                        "max_vias": limit,
                        "rule": rule_name,
                        "via_ids": [v.via_id for v in vias],
                    },
                )
            )
    return findings


# ---------------------------------------------------------------------------
# Check 9: GND stitching/return via distance from signal vias
# ---------------------------------------------------------------------------

def check_gnd_stitching_via_distance(
    vias: list[Via],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    gnd_vias = [v for v in vias if is_gnd_net(v.net)]
    if not gnd_vias:
        if config.report_info and vias:
            findings.append(
                Finding(
                    check="gnd_stitching_via_distance",
                    severity="INFO",
                    net="ALL",
                    layer="ALL",
                    message="Skipped gnd_stitching_via_distance: no GND vias present in board export",
                )
            )
        return findings

    err_mm = config.gnd_stitch_error_mm
    warn_mm = config.gnd_stitch_hs_warn_mm

    for v in sorted(vias, key=lambda item: (item.net, item.via_id)):
        if is_gnd_net(v.net) or is_power_net(v.net, config.power_net_patterns):
            continue
        if any(
            fnmatch.fnmatchcase(v.net.upper(), pat.upper())
            for pat in config.gnd_stitch_exempt_patterns
        ):
            continue

        nearest_gnd = min(gnd_vias, key=lambda gv: math.hypot(v.x - gv.x, v.y - gv.y))
        dist_mm = math.hypot(v.x - nearest_gnd.x, v.y - nearest_gnd.y)
        dist_mil = dist_mm / MIL_TO_MM
        is_hs = is_high_speed_or_rf(v.net, diff_net_set)

        if dist_mm > err_mm:
            sev = "ERROR"
            limit_mm = err_mm
        elif is_hs and dist_mm > warn_mm:
            sev = "WARN"
            limit_mm = warn_mm
        else:
            continue

        findings.append(
            Finding(
                check="gnd_stitching_via_distance",
                severity=sev,
                net=v.net,
                layer=v.layer_span,
                message=(
                    f"Signal via {v.via_id} on net {v.net} is {dist_mm:.2f} mm "
                    f"({dist_mil:.1f} mil) from nearest GND via {nearest_gnd.via_id} "
                    f"(> {limit_mm:.2f} mm / {limit_mm / MIL_TO_MM:.1f} mil"
                    f"{', high-speed/diff-pair' if is_hs else ''})"
                ),
                coords_mm=[_round_pt(v.x, v.y), _round_pt(nearest_gnd.x, nearest_gnd.y)],
                details={
                    "via_id": v.via_id,
                    "nearest_gnd_via_id": nearest_gnd.via_id,
                    "nearest_gnd_net": nearest_gnd.net,
                    "distance_mm": round(dist_mm, 4),
                    "distance_mil": round(dist_mil, 2),
                    "threshold_mm": limit_mm,
                    "threshold_mil": round(limit_mm / MIL_TO_MM, 1),
                    "is_high_speed_or_diff": is_hs,
                },
            )
        )
    return findings


# ---------------------------------------------------------------------------
# Check 10: Single-layer via stub / unrouted transition
# ---------------------------------------------------------------------------

def check_single_layer_via_stub(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    snap = config.snap_tol_mm

    for net, net_vias in sorted(vias_by_net.items()):
        if not net_vias or is_gnd_net(net) or is_power_net(net, config.power_net_patterns):
            continue
        net_segs = segments_by_net.get(net, [])
        net_pads = pads_by_net.get(net, [])
        is_hs = is_high_speed_or_rf(net, diff_net_set)

        for v in net_vias:
            track_layers = _via_connected_track_layers(v, net_segs, snap)
            if len(track_layers) != 1:
                continue
            only_layer = next(iter(track_layers))
            touching_pads = _via_connected_pads(v, net_pads, snap)
            # Exempt if clearly connected to an opposite/different-layer pad or through-hole pad
            if any(p.is_through_hole or p.layer != only_layer for p in touching_pads):
                continue
            findings.append(
                Finding(
                    check="single_layer_via_stub",
                    severity="WARN",
                    net=net,
                    layer=only_layer,
                    message=(
                        f"Suspected stub/unrouted via {v.via_id} on net {net}: "
                        f"touches tracks on only layer {only_layer} with no opposite-side pad "
                        f"at ({v.x:.2f}, {v.y:.2f}) mm"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={
                        "via_id": v.via_id,
                        "layer": only_layer,
                        "layer_span": v.layer_span,
                        "is_high_speed_or_diff": is_hs,
                        "same_layer_pad_ids": [p.pad_id for p in touching_pads],
                    },
                )
            )
    return findings


# ---------------------------------------------------------------------------
# Check 11 (optional): Power-plane / mixed-layer via transition
# ---------------------------------------------------------------------------

def check_power_plane_via_transition(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    pours: list[Pour],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    if not pours:
        return []

    net_classes = _manifest_net_classes(config)
    non_gnd_pours_by_layer: dict[str, list[Pour]] = defaultdict(list)
    for pr in pours:
        if not is_gnd_net(pr.net, net_classes.get("gnd")):
            non_gnd_pours_by_layer[pr.layer].append(pr)
    if not non_gnd_pours_by_layer:
        return []

    findings: list[Finding] = []
    snap = config.snap_tol_mm

    for net, net_vias in sorted(vias_by_net.items()):
        if not net_vias or is_gnd_net(net, net_classes.get("gnd")) or is_power_net(
            net, config.power_net_patterns, net_classes.get("signal")
        ):
            continue
        if not is_high_speed_or_rf(net, diff_net_set):
            continue
        net_segs = segments_by_net.get(net, [])
        net_pads = pads_by_net.get(net, [])
        for v in net_vias:
            connected_layers = _via_connected_track_layers(v, net_segs, snap)
            for p in _via_connected_pads(v, net_pads, snap):
                if not p.is_through_hole:
                    connected_layers.add(p.layer)
            via_tol = max(snap, v.diameter * 0.5 + 0.15)
            hit_layers: list[str] = []
            hit_pours: list[Pour] = []
            for l in sorted(connected_layers):
                layer_pours = non_gnd_pours_by_layer.get(l, [])
                matched = [
                    pr for pr in layer_pours
                    if _pt_in_same_net_pour(v.x, v.y, l, [pr], via_tol)
                ]
                if matched:
                    hit_layers.append(l)
                    hit_pours.extend(matched)
            if not hit_layers:
                continue
            pour_nets = sorted({pr.net for pr in hit_pours})
            has_geom = any(pr.polygon is not None or pr.bbox is not None for pr in hit_pours)
            findings.append(
                Finding(
                    check="power_plane_via_transition",
                    severity="WARN",
                    net=net,
                    layer=",".join(hit_layers),
                    message=(
                        f"High-speed/diff-pair via {v.via_id} on net {net} transitions onto "
                        f"non-GND/mixed power layer(s) {','.join(hit_layers)} "
                        f"(pours: {','.join(pour_nets)})"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={
                        "via_id": v.via_id,
                        "layers": hit_layers,
                        "power_pour_nets": pour_nets,
                        "pour_geometry_present": has_geom,
                    },
                )
            )
    return findings


# ---------------------------------------------------------------------------
# Check 12: Consecutive micro-segments / staircase routing
# ---------------------------------------------------------------------------

def _pt_near_any_via(x: float, y: float, vias: list[Via], margin: float) -> bool:
    for v in vias:
        if math.hypot(x - v.x, y - v.y) <= v.diameter * 0.5 + margin:
            return True
    return False


def _merge_collinear_segments(
    segs: list[Segment],
    snap: float,
    angle_tol_deg: float,
    width_tol_mm: float,
) -> list[Segment]:
    """Merge consecutive collinear same-width segments sharing degree-2 vertices."""
    if len(segs) < 2:
        return segs
    cos_collinear = math.cos(math.radians(max(angle_tol_deg, 1.0)))
    working = list(segs)
    changed = True
    while changed:
        changed = False
        nodes: list[tuple[float, float]] = []
        buckets: dict[tuple[int, int], list[int]] = defaultdict(list)
        adj: dict[int, list[tuple[int, int]]] = defaultdict(list)  # nid -> [(seg_idx, end_flag 0=s,1=e)]

        def get_node(x: float, y: float) -> int:
            gx = int(round(x / snap))
            gy = int(round(y / snap))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for nid in buckets.get((gx + dx, gy + dy), ()):
                        nx, ny = nodes[nid]
                        if math.hypot(nx - x, ny - y) <= snap:
                            return nid
            nid = len(nodes)
            nodes.append((x, y))
            buckets[(gx, gy)].append(nid)
            return nid

        for idx, s in enumerate(working):
            u = get_node(s.sx, s.sy)
            v = get_node(s.ex, s.ey)
            if u == v:
                continue
            adj[u].append((idx, 0))
            adj[v].append((idx, 1))

        merged_indices: set[int] = set()
        new_segs: list[Segment] = []
        for nid, inc in adj.items():
            if len(inc) != 2:
                continue
            (i1, e1), (i2, e2) = inc
            if i1 == i2 or i1 in merged_indices or i2 in merged_indices:
                continue
            s1, s2 = working[i1], working[i2]
            if abs(s1.width - s2.width) > width_tol_mm:
                continue
            # Far endpoints relative to shared vertex nid
            p1x, p1y = (s1.ex, s1.ey) if e1 == 0 else (s1.sx, s1.sy)
            p2x, p2y = (s2.ex, s2.ey) if e2 == 0 else (s2.sx, s2.sy)
            nx, ny = nodes[nid]
            v1x, v1y = p1x - nx, p1y - ny
            v2x, v2y = p2x - nx, p2y - ny
            l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
            if l1 <= 1e-9 or l2 <= 1e-9:
                continue
            # Opposing unit vectors from shared vertex => 180 deg straight line
            dot = (v1x * v2x + v1y * v2y) / (l1 * l2)
            if dot <= -cos_collinear:
                merged_indices.add(i1)
                merged_indices.add(i2)
                new_segs.append(
                    Segment(
                        seg_id=s1.seg_id,
                        net=s1.net,
                        layer=s1.layer,
                        sx=p1x,
                        sy=p1y,
                        ex=p2x,
                        ey=p2y,
                        width=0.5 * (s1.width + s2.width),
                    )
                )
                changed = True

        if changed:
            for idx, s in enumerate(working):
                if idx not in merged_indices:
                    new_segs.append(s)
            working = new_segs
    return working


def _is_clean_45_bevel_group(
    group: list[Segment],
    all_layer_segs: list[Segment],
    snap: float,
    angle_tol_deg: float,
    thresh_fn,
) -> bool:
    """Return True if a short <=3-segment group is a clean 135-deg chamfer/bump flanked by long trunks."""
    if len(group) > 3:
        return False
    group_ids = {id(s) for s in group}
    long_segs = [s for s in all_layer_segs if id(s) not in group_ids and s.length >= thresh_fn(s)]
    if not long_segs:
        return False

    # Check both terminal endpoints of the micro-group touch a long trunk segment
    # AND join smoothly (135 deg or 180 deg, never 90 deg or acute).
    terminals = _run_terminal_endpoints(group, snap)
    if len(terminals) != 2:
        return False
    ang_tol = max(angle_tol_deg, 3.0)
    for tx, ty in terminals:
        group_seg = next(
            (
                s for s in group
                if math.hypot(tx - s.sx, ty - s.sy) <= snap or math.hypot(tx - s.ex, ty - s.ey) <= snap
            ),
            None,
        )
        if group_seg is None:
            return False
        g_far = (group_seg.ex, group_seg.ey) if math.hypot(tx - group_seg.sx, ty - group_seg.sy) <= snap else (group_seg.sx, group_seg.sy)
        gvx, gvy = g_far[0] - tx, g_far[1] - ty
        gl = math.hypot(gvx, gvy)
        if gl <= 1e-9:
            return False
        matched_smooth_trunk = False
        for ls in long_segs:
            if math.hypot(tx - ls.sx, ty - ls.sy) <= snap:
                l_far = (ls.ex, ls.ey)
            elif math.hypot(tx - ls.ex, ty - ls.ey) <= snap:
                l_far = (ls.sx, ls.sy)
            else:
                continue
            lvx, lvy = l_far[0] - tx, l_far[1] - ty
            ll = math.hypot(lvx, lvy)
            if ll <= 1e-9:
                continue
            dot = max(-1.0, min(1.0, (gvx * lvx + gvy * lvy) / (gl * ll)))
            join_ang = math.degrees(math.acos(dot))
            if abs(join_ang - 135.0) <= ang_tol or abs(join_ang - 180.0) <= ang_tol:
                matched_smooth_trunk = True
                break
        if not matched_smooth_trunk:
            return False

    # Verify all internal bends in the group are smooth 135-deg bends with consistent turn sign
    turn_signs: list[int] = []
    for i in range(len(group)):
        s1 = group[i]
        for j in range(i + 1, len(group)):
            s2 = group[j]
            shared: tuple[float, float] | None = None
            if math.hypot(s1.sx - s2.sx, s1.sy - s2.sy) <= snap:
                shared, p1, p2 = (s1.sx, s1.sy), (s1.ex, s1.ey), (s2.ex, s2.ey)
            elif math.hypot(s1.sx - s2.ex, s1.sy - s2.ey) <= snap:
                shared, p1, p2 = (s1.sx, s1.sy), (s1.ex, s1.ey), (s2.sx, s2.sy)
            elif math.hypot(s1.ex - s2.sx, s1.ey - s2.sy) <= snap:
                shared, p1, p2 = (s1.ex, s1.ey), (s1.sx, s1.sy), (s2.ex, s2.ey)
            elif math.hypot(s1.ex - s2.ex, s1.ey - s2.ey) <= snap:
                shared, p1, p2 = (s1.ex, s1.ey), (s1.sx, s1.sy), (s2.sx, s2.sy)
            else:
                continue
            v1x, v1y = p1[0] - shared[0], p1[1] - shared[1]
            v2x, v2y = p2[0] - shared[0], p2[1] - shared[1]
            l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
            if l1 <= 1e-9 or l2 <= 1e-9:
                return False
            dot = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (l1 * l2)))
            ang = math.degrees(math.acos(dot))
            if abs(ang - 135.0) > max(angle_tol_deg, 3.0):
                return False
            cross = v1x * v2y - v1y * v2x
            if abs(cross) > 1e-9:
                turn_signs.append(1 if cross > 0 else -1)

    if len(turn_signs) >= 2 and len(set(turn_signs)) > 1:
        return False
    return True


def check_micro_segment_staircase(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    snap = config.snap_tol_mm
    min_run = max(2, config.micro_seg_run_len)

    def _seg_thresh(s: Segment) -> float:
        return max(config.micro_seg_min_mm, config.micro_seg_w_mult * s.width)

    for net, net_segs in sorted(segments_by_net.items()):
        if is_gnd_net(net):
            continue
        is_critical = is_high_speed_or_rf(net, diff_net_set)
        net_pads = pads_by_net.get(net, [])
        net_vias = vias_by_net.get(net, [])

        by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in net_segs:
            by_layer[s.layer].append(s)

        for layer, raw_layer_segs in sorted(by_layer.items()):
            layer_segs = _merge_collinear_segments(
                raw_layer_segs, snap, config.angle_tol_deg, config.width_tol_mm
            )
            micros: list[Segment] = []
            for s in layer_segs:
                thresh = _seg_thresh(s)
                if s.length >= thresh:
                    continue
                mx, my = 0.5 * (s.sx + s.ex), 0.5 * (s.sy + s.ey)
                if _pt_near_pad(mx, my, layer, net_pads, config.pad_fanout_mm):
                    continue
                if _pt_near_any_via(mx, my, net_vias, config.pad_fanout_mm * 0.5):
                    continue
                micros.append(s)

            if len(micros) < min_run:
                continue

            for group in _group_connected_segments(micros, snap):
                if len(group) < min_run:
                    continue
                if _is_clean_45_bevel_group(
                    group, layer_segs, snap, config.angle_tol_deg, _seg_thresh
                ):
                    continue
                total_len = sum(s.length for s in group)
                sev = "ERROR" if is_critical else "WARN"
                findings.append(
                    Finding(
                        check="micro_segment_staircase",
                        severity=sev,
                        net=net,
                        layer=layer,
                        message=(
                            f"Staircase/micro-segment run on net {net} layer {layer}: "
                            f"{len(group)} consecutive segments (total {total_len:.2f} mm)"
                        ),
                        coords_mm=[
                            _round_pt(group[0].sx, group[0].sy),
                            _round_pt(group[-1].ex, group[-1].ey),
                        ],
                        details={
                            "segment_count": len(group),
                            "total_length_mm": round(total_len, 3),
                            "segment_lengths_mm": [round(s.length, 3) for s in group],
                            "segment_ids": [s.seg_id for s in group],
                            "is_critical_net": is_critical,
                        },
                    )
                )
    return findings


# ---------------------------------------------------------------------------
# Check 13: Differential-pair physical length skew
# ---------------------------------------------------------------------------

def _match_diff_rule(name: str, rules: tuple[tuple[str, re.Pattern[str], float], ...]) -> tuple[float | None, str | None]:
    is_non_usb3 = bool(NON_USB3_DIFF_RE.search(name)) and not bool(EXPLICIT_SUPERSPEED_RE.search(name))
    for rule_name, pat, val in rules:
        if rule_name.startswith("usb3") and is_non_usb3:
            continue
        if pat.search(name):
            return val, rule_name
    return None, None


def check_diff_pair_skew(
    segments_by_net: dict[str, list[Segment]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    for dp in diff_pairs:
        p_segs = segments_by_net.get(dp.pos_net, [])
        n_segs = segments_by_net.get(dp.neg_net, [])
        if not p_segs or not n_segs:
            continue
        p_len = sum(s.length for s in p_segs)
        n_len = sum(s.length for s in n_segs)
        skew = abs(p_len - n_len)

        if config.diff_skew_max_mm is not None:
            limit_mm, rule_name = config.diff_skew_max_mm, "cli_override"
        else:
            pat_str, manifest_rule = _match_manifest_diff_rule([dp.name, dp.pos_net, dp.neg_net], config)
            if manifest_rule is not None and ("skew_max_mm" in manifest_rule or manifest_rule.get("exempt")):
                if manifest_rule.get("exempt") or manifest_rule.get("skew_max_mm") is None:
                    continue
                limit_mm = float(manifest_rule["skew_max_mm"])
                rule_name = f"manifest:{manifest_rule.get('class') or pat_str}"
            else:
                probe = f"{dp.name} {dp.pos_net} {dp.neg_net}"
                limit_mm, rule_name = _match_diff_rule(probe, DEFAULT_DIFF_SKEW_RULES)
                if limit_mm is None:
                    limit_mm, rule_name = 1.27, "default_50mil"

        if skew > limit_mm + EPS:
            findings.append(
                Finding(
                    check="diff_pair_skew",
                    severity="ERROR",
                    net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                    layer="ALL",
                    message=(
                        f"Diff pair {dp.name} length skew {skew:.3f} mm ({skew / MIL_TO_MM:.1f} mil) "
                        f"exceeds limit {limit_mm:.3f} mm ({limit_mm / MIL_TO_MM:.1f} mil, rule={rule_name}): "
                        f"{dp.pos_net}={p_len:.2f} mm vs {dp.neg_net}={n_len:.2f} mm"
                    ),
                    details={
                        "pair_name": dp.name,
                        "pos_net": dp.pos_net,
                        "neg_net": dp.neg_net,
                        "pos_length_mm": round(p_len, 3),
                        "neg_length_mm": round(n_len, 3),
                        "skew_mm": round(skew, 4),
                        "skew_mil": round(skew / MIL_TO_MM, 2),
                        "limit_mm": limit_mm,
                        "rule": rule_name,
                    },
                )
            )
    return findings


# ---------------------------------------------------------------------------
# Check 14: Differential-pair max routed length
# ---------------------------------------------------------------------------

def check_diff_pair_length_limit(
    segments_by_net: dict[str, list[Segment]],
    diff_pairs: list[DiffPair],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    for dp in diff_pairs:
        p_segs = segments_by_net.get(dp.pos_net, [])
        n_segs = segments_by_net.get(dp.neg_net, [])
        if not p_segs and not n_segs:
            continue
        p_len = sum(s.length for s in p_segs)
        n_len = sum(s.length for s in n_segs)
        max_len = max(p_len, n_len)

        if config.diff_length_max_mm is not None:
            limit_mm, rule_name = config.diff_length_max_mm, "cli_override"
        else:
            pat_str, manifest_rule = _match_manifest_diff_rule([dp.name, dp.pos_net, dp.neg_net], config)
            if manifest_rule is not None and ("length_max_mm" in manifest_rule or manifest_rule.get("exempt")):
                if manifest_rule.get("exempt") or manifest_rule.get("length_max_mm") is None:
                    continue
                limit_mm = float(manifest_rule["length_max_mm"])
                rule_name = f"manifest:{manifest_rule.get('class') or pat_str}"
            else:
                probe = f"{dp.name} {dp.pos_net} {dp.neg_net}"
                limit_mm, rule_name = _match_diff_rule(probe, DEFAULT_DIFF_LENGTH_RULES)
                if limit_mm is None:
                    continue

        if max_len > limit_mm + EPS:
            findings.append(
                Finding(
                    check="diff_pair_length_limit",
                    severity="WARN",
                    net=f"{dp.name} ({dp.pos_net}/{dp.neg_net})",
                    layer="ALL",
                    message=(
                        f"Diff pair {dp.name} max leg length {max_len:.2f} mm ({max_len / MIL_TO_MM:.0f} mil) "
                        f"exceeds protocol limit {limit_mm:.2f} mm ({limit_mm / MIL_TO_MM:.0f} mil, rule={rule_name})"
                    ),
                    details={
                        "pair_name": dp.name,
                        "pos_length_mm": round(p_len, 3),
                        "neg_length_mm": round(n_len, 3),
                        "max_length_mm": round(max_len, 3),
                        "limit_mm": limit_mm,
                        "rule": rule_name,
                    },
                )
            )
    return findings


# ---------------------------------------------------------------------------
# Check 15: Ordinary via copper-to-pad clearance & unintentional via-in-pad
# ---------------------------------------------------------------------------

def _circle_to_rect_edge_dist(cx: float, cy: float, r: float, px: float, py: float, pw: float, ph: float) -> float:
    dx = max(abs(cx - px) - pw * 0.5, 0.0)
    dy = max(abs(cy - py) - ph * 0.5, 0.0)
    return math.hypot(dx, dy) - r


def check_via_pad_clearance(
    vias: list[Via],
    pads: list[Pad],
    config: CheckConfig,
) -> list[Finding]:
    if not vias or not pads:
        return []
    findings: list[Finding] = []
    clr = config.via_pad_clearance_mm

    for v in vias:
        if is_gnd_net(v.net) or is_power_net(v.net, config.power_net_patterns):
            continue
        vr = v.diameter * 0.5
        hr = v.hole * 0.5
        for p in pads:
            # Quick bbox reject
            if (
                abs(v.x - p.x) > p.width * 0.5 + vr + clr
                or abs(v.y - p.y) > p.height * 0.5 + vr + clr
            ):
                continue
            # Exempt intentional thermal-pad via arrays on same net
            if (
                v.net == p.net
                and max(p.width, p.height) >= config.thermal_pad_min_dim_mm
                and (p.width * p.height) >= (config.thermal_pad_min_dim_mm ** 2)
            ):
                continue
            copper_gap = _circle_to_rect_edge_dist(v.x, v.y, vr, p.x, p.y, p.width, p.height)
            if copper_gap >= clr - EPS:
                continue
            drill_gap = _circle_to_rect_edge_dist(v.x, v.y, hr, p.x, p.y, p.width, p.height)
            same_net = v.net == p.net
            pad_label = f"{p.comp}.{p.num}" if (p.comp and p.num) else p.pad_id
            if drill_gap < 0.0:
                sev = "ERROR"
                kind = "drill_in_pad" if same_net else "drill_intrusion_foreign_pad"
            else:
                sev = "WARN"
                kind = "same_net_via_in_pad" if same_net else "via_to_pad_clearance"
            findings.append(
                Finding(
                    check="via_pad_clearance",
                    severity=sev,
                    net=v.net,
                    layer=p.layer,
                    message=(
                        f"{kind} for via {v.via_id} (net {v.net}) vs pad {pad_label} (net {p.net}): "
                        f"copper gap {copper_gap:.3f} mm (< {clr:.2f} mm), drill gap {drill_gap:.3f} mm"
                    ),
                    coords_mm=[_round_pt(v.x, v.y), _round_pt(p.x, p.y)],
                    details={
                        "kind": kind,
                        "via_id": v.via_id,
                        "pad_id": p.pad_id,
                        "pad_net": p.net,
                        "same_net": same_net,
                        "copper_gap_mm": round(copper_gap, 4),
                        "drill_gap_mm": round(drill_gap, 4),
                        "threshold_mm": clr,
                    },
                )
            )
    return findings


# ---------------------------------------------------------------------------
# Check 16: Via DFM limits (drill, pad, annular ring, thermal via drill)
# ---------------------------------------------------------------------------

def check_via_dfm_limits(
    vias: list[Via],
    pads_by_net: dict[str, list[Pad]],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    for v in vias:
        if v.hole > 0 and v.hole + EPS < config.min_via_drill_mm:
            findings.append(
                Finding(
                    check="via_dfm_limits",
                    severity="ERROR",
                    net=v.net,
                    layer=v.layer_span,
                    message=(
                        f"Via {v.via_id} drill {v.hole:.3f} mm < min {config.min_via_drill_mm:.2f} mm"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={"metric": "drill", "via_id": v.via_id, "value_mm": round(v.hole, 4), "min_mm": config.min_via_drill_mm},
                )
            )
        if v.diameter > 0 and v.diameter + EPS < config.min_via_pad_mm:
            findings.append(
                Finding(
                    check="via_dfm_limits",
                    severity="ERROR",
                    net=v.net,
                    layer=v.layer_span,
                    message=(
                        f"Via {v.via_id} outer pad {v.diameter:.3f} mm < min {config.min_via_pad_mm:.2f} mm"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={"metric": "outer_diameter", "via_id": v.via_id, "value_mm": round(v.diameter, 4), "min_mm": config.min_via_pad_mm},
                )
            )
        annular = 0.5 * (v.diameter - v.hole)
        if v.diameter > 0 and v.hole > 0 and annular + config.annular_ring_tol_mm < config.min_annular_ring_mm:
            findings.append(
                Finding(
                    check="via_dfm_limits",
                    severity="ERROR",
                    net=v.net,
                    layer=v.layer_span,
                    message=(
                        f"Via {v.via_id} annular ring {annular:.3f} mm < min {config.min_annular_ring_mm:.2f} mm"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={"metric": "annular_ring", "via_id": v.via_id, "value_mm": round(annular, 4), "min_mm": config.min_annular_ring_mm},
                )
            )
        if (
            v.hole > config.max_thermal_via_drill_mm + EPS
            and _via_on_thermal_pad(v, pads_by_net.get(v.net, []), config.thermal_pad_min_dim_mm)
        ):
            findings.append(
                Finding(
                    check="via_dfm_limits",
                    severity="WARN",
                    net=v.net,
                    layer=v.layer_span,
                    message=(
                        f"Thermal-pad via {v.via_id} drill {v.hole:.3f} mm > {config.max_thermal_via_drill_mm:.2f} mm "
                        f"(solder-wicking risk unless POFV filled/capped)"
                    ),
                    coords_mm=[_round_pt(v.x, v.y)],
                    details={"metric": "thermal_via_drill", "via_id": v.via_id, "value_mm": round(v.hole, 4), "max_mm": config.max_thermal_via_drill_mm},
                )
            )
    return findings


# ---------------------------------------------------------------------------
# Check 17: Passive crystal / oscillator layout (0 vias, short length)
# ---------------------------------------------------------------------------

def check_crystal_layout(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    config: CheckConfig,
) -> list[Finding]:
    findings: list[Finding] = []
    all_nets = sorted(set(segments_by_net.keys()) | set(vias_by_net.keys()))
    for net in all_nets:
        if is_gnd_net(net) or is_power_net(net, config.power_net_patterns):
            continue
        if not CRYSTAL_NET_RE.search(net):
            continue
        net_vias = vias_by_net.get(net, [])
        if net_vias:
            findings.append(
                Finding(
                    check="crystal_layout_check",
                    severity="ERROR",
                    net=net,
                    layer="ALL",
                    message=f"Crystal/oscillator net {net} has {len(net_vias)} via(s) (must be 0 vias)",
                    coords_mm=[_round_pt(v.x, v.y) for v in net_vias],
                    details={"kind": "crystal_via", "via_count": len(net_vias), "via_ids": [v.via_id for v in net_vias]},
                )
            )
        net_segs = segments_by_net.get(net, [])
        total_len = sum(s.length for s in net_segs)
        if total_len > config.crystal_max_len_mm + EPS:
            findings.append(
                Finding(
                    check="crystal_layout_check",
                    severity="WARN",
                    net=net,
                    layer="ALL",
                    message=(
                        f"Crystal/oscillator net {net} total length {total_len:.2f} mm "
                        f"> {config.crystal_max_len_mm:.2f} mm limit"
                    ),
                    details={"kind": "crystal_length", "total_length_mm": round(total_len, 3), "limit_mm": config.crystal_max_len_mm},
                )
            )
    return findings


# ---------------------------------------------------------------------------
# Check 18: Switching-power SW / BST single-layer & zero-via check
# ---------------------------------------------------------------------------

def check_sw_bst_vias(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
) -> list[Finding]:
    findings: list[Finding] = []
    all_nets = sorted(set(segments_by_net.keys()) | set(vias_by_net.keys()))
    for net in all_nets:
        if not SW_BST_NET_RE.match(net.strip()):
            continue
        net_vias = vias_by_net.get(net, [])
        if net_vias:
            findings.append(
                Finding(
                    check="sw_bst_via_check",
                    severity="WARN",
                    net=net,
                    layer="ALL",
                    message=f"Switching node/bootstrap net {net} has {len(net_vias)} via(s) (keep single-layer, 0 vias)",
                    coords_mm=[_round_pt(v.x, v.y) for v in net_vias],
                    details={"kind": "sw_bst_via", "via_count": len(net_vias), "via_ids": [v.via_id for v in net_vias]},
                )
            )
        layers = sorted({s.layer for s in segments_by_net.get(net, [])})
        if len(layers) > 1:
            findings.append(
                Finding(
                    check="sw_bst_via_check",
                    severity="WARN",
                    net=net,
                    layer=",".join(layers),
                    message=f"Switching node/bootstrap net {net} spans multiple layers: {','.join(layers)}",
                    details={"kind": "sw_bst_multilayer", "layers": layers},
                )
            )
    return findings


# ---------------------------------------------------------------------------
# Check 19: Same-net same-layer overlapping / duplicate copper traces
# ---------------------------------------------------------------------------

def check_same_net_overlap(
    segments_by_net: dict[str, list[Segment]],
    config: CheckConfig,
) -> list[Finding]:
    """Detect non-identical same-net same-layer overlapping copper segments.

    Runs across ALL nets including power and GND (only skips zero-length or
    identical-ID artifacts). Classifies hits into:
      - subsumed_narrow_under_wide (ERROR): narrow trace copper lies fully inside wide trace span
      - collinear_duplicate        (ERROR): near-zero offset, equal width duplicate copper
      - partial_parallel_overlap   (WARN):  overlapping copper edges side-by-side
    """
    findings: list[Finding] = []
    cos_limit = math.cos(math.radians(config.overlap_angle_deg))
    wtol = config.width_tol_mm

    for net, raw_segs in sorted(segments_by_net.items()):
        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in raw_segs:
            if s.length > 1e-5:
                segs_by_layer[s.layer].append(s)

        for layer, segs in sorted(segs_by_layer.items()):
            n = len(segs)
            if n < 2:
                continue

            for i in range(n):
                si = segs[i]
                li = si.length
                for j in range(i + 1, n):
                    sj = segs[j]
                    if si.seg_id == sj.seg_id:
                        continue
                    lj = sj.length

                    # Use the longer segment as projection axis for stability
                    if li >= lj:
                        s_ref, l_ref, s_oth = si, li, sj
                    else:
                        s_ref, l_ref, s_oth = sj, lj, si

                    w_wide = max(si.width, sj.width)
                    w_narrow = min(si.width, sj.width)
                    max_center = 0.5 * (w_wide + w_narrow)

                    # Quick bounding-box reject
                    if (
                        max(si.sx, si.ex) + max_center < min(sj.sx, sj.ex) - EPS
                        or max(sj.sx, sj.ex) + max_center < min(si.sx, si.ex) - EPS
                        or max(si.sy, si.ey) + max_center < min(sj.sy, sj.ey) - EPS
                        or max(sj.sy, sj.ey) + max_center < min(si.sy, si.ey) - EPS
                    ):
                        continue

                    urx, ury = s_ref.dx / l_ref, s_ref.dy / l_ref
                    uox, uoy = s_oth.dx / s_oth.length, s_oth.dy / s_oth.length

                    # Near-parallel / collinear check (angle diff <= overlap_angle_deg)
                    if abs(urx * uox + ury * uoy) < cos_limit:
                        continue

                    # Longitudinal overlap along reference segment axis
                    p1 = (s_oth.sx - s_ref.sx) * urx + (s_oth.sy - s_ref.sy) * ury
                    p2 = (s_oth.ex - s_ref.sx) * urx + (s_oth.ey - s_ref.sy) * ury
                    ov_lo = max(0.0, min(p1, p2))
                    ov_hi = min(l_ref, max(p1, p2))
                    overlap = ov_hi - ov_lo
                    if overlap <= EPS:
                        continue
                    if overlap < 0.2 and (w_narrow <= 0.0 or overlap < 1.0 * w_narrow):
                        continue

                    # Centerline distance measured at midpoint of overlap interval
                    t_mid = 0.5 * (ov_lo + ov_hi)
                    mx = s_ref.sx + t_mid * urx
                    my = s_ref.sy + t_mid * ury
                    d2, qx, qy, _ = _pt_to_seg_dist_sq(mx, my, s_oth)
                    center_dist = math.sqrt(d2)

                    if center_dist > max_center + EPS:
                        continue

                    # Classify overlap defect
                    width_diff = w_wide - w_narrow
                    if width_diff > wtol and (center_dist + 0.5 * w_narrow <= 0.5 * w_wide + EPS):
                        kind = "subsumed_narrow_under_wide"
                        sev = "ERROR"
                    elif width_diff <= wtol and center_dist <= max(0.05, 0.25 * w_narrow):
                        kind = "collinear_duplicate"
                        sev = "ERROR"
                    else:
                        kind = "partial_parallel_overlap"
                        sev = "WARN"

                    mid_x = 0.5 * (mx + qx)
                    mid_y = 0.5 * (my + qy)
                    findings.append(
                        Finding(
                            check="same_net_overlap",
                            severity=sev,
                            net=net,
                            layer=layer,
                            message=(
                                f"Same-net overlap ({kind}) on net {net} layer {layer}: "
                                f"{si.seg_id} (w={si.width:.3f} mm) & {sj.seg_id} (w={sj.width:.3f} mm), "
                                f"overlap={overlap:.2f} mm, center_dist={center_dist:.3f} mm"
                            ),
                            coords_mm=[_round_pt(mid_x, mid_y)],
                            details={
                                "kind": kind,
                                "segment_ids": [si.seg_id, sj.seg_id],
                                "w_wide_mm": round(w_wide, 4),
                                "w_narrow_mm": round(w_narrow, 4),
                                "overlap_mm": round(overlap, 3),
                                "center_dist_mm": round(center_dist, 4),
                                "max_center_dist_mm": round(max_center, 4),
                            },
                        )
                    )

    return findings


# ---------------------------------------------------------------------------
# Check 20: Mounting hole screw-head / washer clearance vs. pads, traces & bodies
# ---------------------------------------------------------------------------

# Standard ISO 7045 / DIN 7985 pan-head & ISO 7089 / DIN 125 flat-washer outer diameters (mm)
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
    if s in ("1", "top", "toplayer", "top_layer", "f.cu", "gtl", "l1", "layer1"):
        return "top"
    if s in ("2", "bottom", "bottomlayer", "bottom_layer", "b.cu", "gbl"):
        return "bottom"
    if s in ("12", "multi", "multilayer", "all", "through", "*.cu", "both"):
        return "both"
    return "inner"


def _point_to_seg_dist(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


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
            )
        )
    return out


def check_mounting_hole_screw_head_clearance(
    raw: dict[str, Any],
    segments: list[Segment],
    scale: float,
    config: CheckConfig,
) -> tuple[list[Finding], int]:
    """Check clearance from tightened screw head / washer envelope to pads, outer traces & bodies."""
    mounting_holes = parse_mounting_holes(raw, scale, config)
    if not mounting_holes:
        return [], 0

    all_pads = _parse_all_pads_for_mechanical(raw, scale)
    findings: list[Finding] = []
    pad_clr = config.screw_head_pad_clearance_mm
    trace_clr = config.screw_head_trace_clearance_mm

    # Optional component courtyards / bodies
    raw_comps = raw.get("components") or raw.get("footprints") or []
    if isinstance(raw_comps, dict) and isinstance(raw_comps.get("result"), list):
        raw_comps = raw_comps["result"]
    comp_boxes: list[tuple[str, str, float, float, float, float]] = []
    for idx, c in enumerate(raw_comps if isinstance(raw_comps, list) else []):
        if not isinstance(c, dict):
            continue
        ref = str(c.get("ref") or c.get("designator") or c.get("id") or f"comp_{idx}").strip()
        side = _outer_layer_side(_norm_layer(c.get("layer") or c.get("side") or "Top"))
        bbox = c.get("bbox") or c.get("courtyard")
        if isinstance(bbox, list) and len(bbox) == 4:
            x0, y0, x1, y1 = [_to_float(v) * scale for v in bbox]
            comp_boxes.append((ref, side, 0.5 * (x0 + x1), 0.5 * (y0 + y1), abs(x1 - x0), abs(y1 - y0)))
        elif c.get("width") is not None and c.get("height") is not None:
            cx = _to_float(_first_present(c, ("x", "centerX", "cx"))) * scale
            cy = _to_float(_first_present(c, ("y", "centerY", "cy"))) * scale
            cw = _to_float(_first_present(c, ("width", "w"))) * scale
            ch = _to_float(_first_present(c, ("height", "h"))) * scale
            if cw > 0 and ch > 0:
                comp_boxes.append((ref, side, cx, cy, cw, ch))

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
            if (
                abs(mh.x - p.x) > p.width * 0.5 + head_r + pad_clr + 0.05
                or abs(mh.y - p.y) > p.height * 0.5 + head_r + pad_clr + 0.05
            ):
                continue
            edge_gap = _circle_to_rect_edge_dist(mh.x, mh.y, head_r, p.x, p.y, p.width, p.height)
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

        # 3. Check optional component bodies/courtyards on active side(s)
        for ref, c_side, cx, cy, cw, ch in comp_boxes:
            if mh.comp and ref == mh.comp:
                continue
            if _MOUNTING_HOLE_REF_RE.search(ref) and math.hypot(cx - mh.x, cy - mh.y) < 0.5:
                continue
            if c_side not in active_sides and c_side != "both":
                continue
            edge_gap = _circle_to_rect_edge_dist(mh.x, mh.y, head_r, cx, cy, cw, ch)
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


# ---------------------------------------------------------------------------
# Check 21: Dangling trace stubs (dead-end branches / unanchored trace ends)
# ---------------------------------------------------------------------------

def _pt_in_polygon(x: float, y: float, poly: tuple[tuple[float, float], ...]) -> bool:
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > y) != (yj > y)) and (
            x < (xj - xi) * (y - yi) / ((yj - yi) if abs(yj - yi) > 1e-12 else 1e-12) + xi
        ):
            inside = not inside
        j = i
    return inside


def _pt_in_same_net_pour(
    x: float,
    y: float,
    layer: str,
    net_pours: list[Pour],
    tol: float,
) -> bool:
    for pr in net_pours:
        if pr.layer != layer:
            continue
        if pr.polygon is not None:
            if pr.bbox is not None:
                x0, y0, x1, y1 = pr.bbox
                if x < x0 - tol or x > x1 + tol or y < y0 - tol or y > y1 + tol:
                    continue
            if _pt_in_polygon(x, y, pr.polygon):
                return True
            # Also accept endpoints touching the polygon boundary within tol
            n = len(pr.polygon)
            for i in range(n):
                ax, ay = pr.polygon[i]
                bx, by = pr.polygon[(i + 1) % n]
                if _point_to_seg_dist(x, y, ax, ay, bx, by) <= tol:
                    return True
        elif pr.bbox is not None:
            x0, y0, x1, y1 = pr.bbox
            if x0 - tol <= x <= x1 + tol and y0 - tol <= y <= y1 + tol:
                return True
        else:
            # Whole-layer plane declaration without explicit geometry
            return True
    return False


def _split_segments_t_and_x(
    segs: list[Segment],
    tol: float,
) -> list[tuple[Segment, str]]:
    """Split same-net same-layer segments at both T-junctions and interior X-crossings.

    Returns ``(sub_segment, original_seg_id)`` tuples so findings report original EDA IDs.
    """
    if len(segs) <= 1:
        return [(s, s.seg_id) for s in segs]

    tol2 = tol * tol
    split_params: dict[int, list[float]] = defaultdict(list)

    cell = max(tol * 20.0, 1.0)
    grid: dict[tuple[int, int], list[int]] = defaultdict(list)
    bboxes: list[tuple[float, float, float, float]] = []
    for idx, s in enumerate(segs):
        x0 = min(s.sx, s.ex) - tol
        x1 = max(s.sx, s.ex) + tol
        y0 = min(s.sy, s.ey) - tol
        y1 = max(s.sy, s.ey) + tol
        bboxes.append((x0, y0, x1, y1))
        for gx in range(int(math.floor(x0 / cell)), int(math.floor(x1 / cell)) + 1):
            for gy in range(int(math.floor(y0 / cell)), int(math.floor(y1 / cell)) + 1):
                grid[(gx, gy)].append(idx)

    # Pass 1: T-junction splits (endpoint of one segment landing on interior of another)
    for idx, s in enumerate(segs):
        for px, py in ((s.sx, s.sy), (s.ex, s.ey)):
            key = (int(math.floor(px / cell)), int(math.floor(py / cell)))
            for other_idx in grid.get(key, ()):
                if other_idx == idx:
                    continue
                other = segs[other_idx]
                d2, _, _, t = _pt_to_seg_dist_sq(px, py, other)
                if d2 <= tol2 and 0.0 < t < 1.0:
                    if t * other.length > tol and (1.0 - t) * other.length > tol:
                        split_params[other_idx].append(t)

    # Pass 2: X-crossing splits (strict interior-to-interior intersection)
    checked_pairs: set[tuple[int, int]] = set()
    for bucket in grid.values():
        if len(bucket) < 2:
            continue
        for i_pos in range(len(bucket)):
            i = bucket[i_pos]
            ax0, ay0, ax1, ay1 = bboxes[i]
            s1 = segs[i]
            for j_pos in range(i_pos + 1, len(bucket)):
                j = bucket[j_pos]
                pair = (i, j) if i < j else (j, i)
                if pair in checked_pairs:
                    continue
                checked_pairs.add(pair)
                bx0, by0, bx1, by1 = bboxes[j]
                if ax1 < bx0 or bx1 < ax0 or ay1 < by0 or by1 < ay0:
                    continue
                s2 = segs[j]
                denom = s1.dx * s2.dy - s1.dy * s2.dx
                if abs(denom) <= 1e-9:
                    continue
                rx = s2.sx - s1.sx
                ry = s2.sy - s1.sy
                t1 = (rx * s2.dy - ry * s2.dx) / denom
                t2 = (rx * s1.dy - ry * s1.dx) / denom
                if 0.0 < t1 < 1.0 and 0.0 < t2 < 1.0:
                    if (
                        t1 * s1.length > tol
                        and (1.0 - t1) * s1.length > tol
                        and t2 * s2.length > tol
                        and (1.0 - t2) * s2.length > tol
                    ):
                        split_params[i].append(t1)
                        split_params[j].append(t2)

    if not split_params:
        return [(s, s.seg_id) for s in segs]

    out: list[tuple[Segment, str]] = []
    for idx, s in enumerate(segs):
        ts = split_params.get(idx)
        if not ts:
            out.append((s, s.seg_id))
            continue
        dedup_ts: list[float] = []
        for t in sorted(ts):
            if not dedup_ts or (t - dedup_ts[-1]) * s.length > tol:
                dedup_ts.append(t)
        prev_t = 0.0
        for sub_i, t in enumerate(dedup_ts + [1.0]):
            x1 = s.sx + prev_t * s.dx
            y1 = s.sy + prev_t * s.dy
            x2 = s.sx + t * s.dx
            y2 = s.sy + t * s.dy
            if math.hypot(x2 - x1, y2 - y1) > 1e-4:
                out.append(
                    (
                        Segment(
                            seg_id=f"{s.seg_id}_p{sub_i}",
                            net=s.net,
                            layer=s.layer,
                            sx=x1,
                            sy=y1,
                            ex=x2,
                            ey=y2,
                            width=s.width,
                        ),
                        s.seg_id,
                    )
                )
            prev_t = t
    return out


def _is_dangling_stub_exempt_net(net: str, config: CheckConfig) -> bool:
    if RF_ANTENNA_STUB_EXEMPT_RE.search(net):
        return True
    for pat in config.dangling_stub_exempt_patterns:
        if fnmatch.fnmatch(net.lower(), pat.lower()):
            return True
    return False


def _node_anchor_type(
    x: float,
    y: float,
    seg_w: float,
    layer: str,
    net_pads: list[Pad],
    net_vias: list[Via],
    net_pours: list[Pour],
    snap: float,
) -> str | None:
    """Return anchor kind ('pad', 'via', 'pour') if (x, y) on `layer` terminates legally."""
    tol = max(snap, seg_w * 0.5, 0.05)
    for p in net_pads:
        if not p.is_through_hole and p.layer != layer:
            continue
        default_half = 0.25 if (p.width <= 0.0 and p.height <= 0.0) else 0.15
        rx = max(p.width * 0.5, default_half) + tol
        ry = max(p.height * 0.5, default_half) + tol
        if abs(x - p.x) <= rx and abs(y - p.y) <= ry:
            return "pad"
    for v in net_vias:
        r = max(v.diameter * 0.5, 0.15) + tol
        if math.hypot(x - v.x, y - v.y) <= r:
            return "via"
    if net_pours and _pt_in_same_net_pour(x, y, layer, net_pours, tol):
        return "pour"
    return None


def check_dangling_trace_stub(
    segments_by_net: dict[str, list[Segment]],
    vias_by_net: dict[str, list[Via]],
    pads_by_net: dict[str, list[Pad]],
    pours: list[Pour],
    diff_net_set: set[str],
    config: CheckConfig,
) -> list[Finding]:
    """Detect dead-end dangling trace stubs (T/X-junction overshoots and unanchored ends)."""
    findings: list[Finding] = []
    snap = config.snap_tol_mm
    split_tol = max(snap, 0.025)

    pours_by_net: dict[str, list[Pour]] = defaultdict(list)
    for pr in pours:
        pours_by_net[pr.net].append(pr)

    has_board_anchors = bool(
        any(pads_by_net.values()) or any(vias_by_net.values()) or pours
    )
    geometryless_pour_layers = {
        pr.layer for pr in pours if pr.polygon is None and pr.bbox is None
    }
    geometryless_pour_nets = {
        pr.net for pr in pours if pr.polygon is None and pr.bbox is None
    }
    net_classes = _manifest_net_classes(config)

    for net, net_segs in sorted(segments_by_net.items()):
        if not net_segs or _is_dangling_stub_exempt_net(net, config):
            continue

        is_crit = is_high_speed_or_rf(net, diff_net_set)
        is_pwr_or_gnd = is_gnd_net(net, net_classes.get("gnd")) or is_power_net(
            net, config.power_net_patterns, net_classes.get("signal")
        )
        net_pads = pads_by_net.get(net, [])
        net_vias = vias_by_net.get(net, [])
        net_pours = pours_by_net.get(net, [])

        segs_by_layer: dict[str, list[Segment]] = defaultdict(list)
        for s in net_segs:
            if s.length > 1e-4:
                segs_by_layer[s.layer].append(s)

        for layer, layer_segs in sorted(segs_by_layer.items()):
            split_items = _split_segments_t_and_x(layer_segs, split_tol)
            if not split_items:
                continue

            # Cluster endpoints into graph nodes
            nodes: list[tuple[float, float]] = []
            node_max_w: list[float] = []
            buckets: dict[tuple[int, int], list[int]] = defaultdict(list)
            adj: dict[int, list[tuple[int, int, Segment, str]]] = defaultdict(list)

            def get_node(x: float, y: float, w: float) -> int:
                gx = int(round(x / snap))
                gy = int(round(y / snap))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for nid in buckets.get((gx + dx, gy + dy), ()):
                            nx, ny = nodes[nid]
                            if math.hypot(nx - x, ny - y) <= snap:
                                if w > node_max_w[nid]:
                                    node_max_w[nid] = w
                                return nid
                nid = len(nodes)
                nodes.append((x, y))
                node_max_w.append(w)
                buckets[(gx, gy)].append(nid)
                return nid

            for eid, (seg, orig_id) in enumerate(split_items):
                u = get_node(seg.sx, seg.sy, seg.width)
                v = get_node(seg.ex, seg.ey, seg.width)
                if u == v:
                    continue
                adj[u].append((v, eid, seg, orig_id))
                adj[v].append((u, eid, seg, orig_id))

            # Precompute anchor status per node
            anchors: list[str | None] = [
                _node_anchor_type(
                    nodes[nid][0],
                    nodes[nid][1],
                    node_max_w[nid],
                    layer,
                    net_pads,
                    net_vias,
                    net_pours,
                    snap,
                )
                for nid in range(len(nodes))
            ]

            visited_eids: set[int] = set()
            for tip_nid in range(len(nodes)):
                if len(adj[tip_nid]) != 1:
                    continue
                if anchors[tip_nid] is not None:
                    continue
                _, first_eid, _, _ = adj[tip_nid][0]
                if first_eid in visited_eids:
                    continue

                # Walk back along degree-2 chain until hitting a junction, anchor, or other end
                cur = tip_nid
                prev_eid = -1
                stub_len = 0.0
                orig_ids: list[str] = []
                seen_orig: set[str] = set()
                chain_eids: list[int] = []
                stopped_at = "floating"
                root_nid = tip_nid

                while True:
                    next_edge = None
                    for nxt, eid, seg, orig_id in adj[cur]:
                        if eid == prev_eid:
                            continue
                        next_edge = (nxt, eid, seg, orig_id)
                        break
                    if next_edge is None:
                        stopped_at = "floating"
                        root_nid = cur
                        break

                    nxt, eid, seg, orig_id = next_edge
                    if eid in visited_eids:
                        stopped_at = "junction"
                        root_nid = cur
                        break
                    chain_eids.append(eid)
                    visited_eids.add(eid)
                    stub_len += seg.length
                    if orig_id not in seen_orig:
                        seen_orig.add(orig_id)
                        orig_ids.append(orig_id)

                    root_nid = nxt
                    if anchors[nxt] is not None:
                        stopped_at = f"anchor_{anchors[nxt]}"
                        break
                    deg_nxt = len(adj[nxt])
                    if deg_nxt >= 3:
                        stopped_at = "junction"
                        break
                    if deg_nxt == 1:
                        stopped_at = "floating"
                        break
                    cur = nxt
                    prev_eid = eid

                # In tracks-only boards (no pads/vias/pours), only report provable T/X-junction stubs
                if not has_board_anchors and stopped_at == "floating":
                    continue
                if stub_len < config.dangling_stub_min_warn_mm:
                    continue

                if stopped_at == "junction":
                    kind = "dangling_branch_stub"
                elif stopped_at.startswith("anchor_"):
                    kind = "dangling_end_stub"
                else:
                    kind = "floating_isolated_trace"

                possible_unexported_pour = (
                    is_pwr_or_gnd
                    and not is_crit
                    and stopped_at != "floating"
                    and (layer in geometryless_pour_layers or net in geometryless_pour_nets)
                    and not any(pr.layer == layer for pr in net_pours)
                )
                if is_crit:
                    sev = "ERROR" if stub_len > config.dangling_stub_hs_error_mm else "WARN"
                    threshold = config.dangling_stub_hs_error_mm
                elif possible_unexported_pour:
                    sev = "WARN"
                    threshold = config.dangling_stub_normal_error_mm
                else:
                    sev = "ERROR" if stub_len >= config.dangling_stub_normal_error_mm else "WARN"
                    threshold = config.dangling_stub_normal_error_mm

                tx, ty = nodes[tip_nid]
                rx, ry = nodes[root_nid]
                details_obj: dict[str, Any] = {
                    "kind": kind,
                    "stub_length_mm": round(stub_len, 4),
                    "tip_mm": _round_pt(tx, ty),
                    "root_mm": _round_pt(rx, ry),
                    "stopped_at": stopped_at,
                    "is_critical_net": is_crit,
                    "error_threshold_mm": threshold,
                    "segment_ids": orig_ids,
                }
                if possible_unexported_pour:
                    details_obj["possible_unexported_pour_anchor"] = True
                findings.append(
                    Finding(
                        check="dangling_trace_stub",
                        severity=sev,
                        net=net,
                        layer=layer,
                        message=(
                            f"Dangling trace stub ({kind}) on net {net} layer {layer}: "
                            f"length={stub_len:.2f} mm, dead-end tip at ({tx:.2f}, {ty:.2f}) mm "
                            f"(root at ({rx:.2f}, {ry:.2f}) mm, {len(orig_ids)} seg(s))"
                        ),
                        coords_mm=[_round_pt(tx, ty), _round_pt(rx, ry)],
                        details=details_obj,
                    )
                )

    return findings


# ---------------------------------------------------------------------------
# Orchestration & CLI
# ---------------------------------------------------------------------------

def _parse_via_count_limits_json(raw: dict[str, Any]) -> list[tuple[str, int]]:
    obj = raw.get("via_count_limits")
    if obj is None:
        obj = raw.get("viaCountLimits")
    if not isinstance(obj, dict):
        return []
    out: list[tuple[str, int]] = []
    for pat, val in obj.items():
        try:
            limit = int(val)
        except (TypeError, ValueError):
            continue
        if limit >= 0:
            out.append((str(pat).strip(), limit))
    return out


def run_audit(raw: dict[str, Any], config: CheckConfig | None = None) -> dict[str, Any]:
    cfg = _apply_manifest_to_config(config or CheckConfig())
    segments, vias, pads, diff_pairs, units = parse_board(raw, cfg)
    scale = MIL_TO_MM if units == "mil" else 1.0
    pours = parse_pours(raw, scale=scale)

    # Merge JSON via_count_limits (CLI overrides take precedence over JSON)
    json_limits = _parse_via_count_limits_json(raw)
    if json_limits:
        cfg = CheckConfig(
            **{
                **{f: getattr(cfg, f) for f in cfg.__dataclass_fields__},
                "via_count_limits": list(cfg.via_count_limits) + json_limits,
            }
        )

    segments_by_net: dict[str, list[Segment]] = defaultdict(list)
    for s in segments:
        segments_by_net[s.net].append(s)

    vias_by_net: dict[str, list[Via]] = defaultdict(list)
    for v in vias:
        vias_by_net[v.net].append(v)

    pads_by_net: dict[str, list[Pad]] = defaultdict(list)
    for p in pads:
        pads_by_net[p.net].append(p)

    diff_net_set: set[str] = set()
    for dp in diff_pairs:
        diff_net_set.add(dp.pos_net)
        diff_net_set.add(dp.neg_net)

    findings: list[Finding] = []
    enabled = set(cfg.enabled_checks)

    if "closed_loop" in enabled:
        findings.extend(check_closed_loops(segments_by_net, vias_by_net, pads_by_net, cfg))
    if "bad_angle" in enabled:
        findings.extend(
            check_bad_angles(
                segments_by_net,
                diff_net_set,
                cfg,
                pads_by_net=pads_by_net,
                vias_by_net=vias_by_net,
            )
        )
    if "diff_pair_uncoupled" in enabled:
        findings.extend(
            check_diff_pairs(
                segments_by_net,
                pads_by_net,
                diff_pairs,
                cfg,
                vias_by_net=vias_by_net,
            )
        )
    if "narrow_serpentine" in enabled:
        findings.extend(check_narrow_serpentine(segments_by_net, pads_by_net, diff_net_set, cfg))
    if "trace_width_uniformity" in enabled:
        findings.extend(
            check_trace_width_uniformity(
                segments_by_net,
                pads_by_net,
                diff_net_set,
                cfg,
                vias_by_net=vias_by_net,
                all_vias=vias,
            )
        )
    if "close_redundant_via" in enabled:
        findings.extend(check_close_redundant_vias(vias_by_net, pads_by_net, diff_net_set, cfg))
    if "diff_pair_via_asymmetry" in enabled:
        findings.extend(check_diff_pair_via_asymmetry(segments_by_net, vias_by_net, diff_pairs, cfg))
    if "signal_via_count_limit" in enabled:
        findings.extend(check_signal_via_count_limit(vias_by_net, cfg))
    if "gnd_stitching_via_distance" in enabled:
        findings.extend(check_gnd_stitching_via_distance(vias, diff_net_set, cfg))
    if "single_layer_via_stub" in enabled:
        findings.extend(check_single_layer_via_stub(segments_by_net, vias_by_net, pads_by_net, diff_net_set, cfg))
    if "power_plane_via_transition" in enabled:
        findings.extend(
            check_power_plane_via_transition(segments_by_net, vias_by_net, pads_by_net, pours, diff_net_set, cfg)
        )
    if "micro_segment_staircase" in enabled:
        findings.extend(check_micro_segment_staircase(segments_by_net, vias_by_net, pads_by_net, diff_net_set, cfg))
    if "diff_pair_skew" in enabled:
        findings.extend(check_diff_pair_skew(segments_by_net, diff_pairs, cfg))
    if "diff_pair_length_limit" in enabled:
        findings.extend(check_diff_pair_length_limit(segments_by_net, diff_pairs, cfg))
    if "via_pad_clearance" in enabled:
        findings.extend(check_via_pad_clearance(vias, pads, cfg))
    if "via_dfm_limits" in enabled:
        findings.extend(check_via_dfm_limits(vias, pads_by_net, cfg))
    if "crystal_layout_check" in enabled:
        findings.extend(check_crystal_layout(segments_by_net, vias_by_net, cfg))
    if "sw_bst_via_check" in enabled:
        findings.extend(check_sw_bst_vias(segments_by_net, vias_by_net))
    if "same_net_overlap" in enabled:
        findings.extend(check_same_net_overlap(segments_by_net, cfg))
    mounting_hole_count = 0
    if "mounting_hole_screw_head_clearance" in enabled:
        mh_findings, mounting_hole_count = check_mounting_hole_screw_head_clearance(
            raw, segments, scale, cfg
        )
        findings.extend(mh_findings)
    if "dangling_trace_stub" in enabled:
        findings.extend(
            check_dangling_trace_stub(
                segments_by_net, vias_by_net, pads_by_net, pours, diff_net_set, cfg
            )
        )

    findings = _apply_manifest_exemptions(findings, cfg)

    by_check: dict[str, dict[str, int]] = {
        c: {"ERROR": 0, "WARN": 0, "INFO": 0} for c in ALL_CHECKS
    }
    totals = {"ERROR": 0, "WARN": 0, "INFO": 0}
    for f in findings:
        by_check.setdefault(f.check, {"ERROR": 0, "WARN": 0, "INFO": 0})[f.severity] += 1
        totals[f.severity] += 1

    return {
        "units_detected": units,
        "stats": {
            "tracks": len(segments),
            "vias": len(vias),
            "pads": len(pads),
            "diff_pairs": len(diff_pairs),
            "nets": len(segments_by_net),
            "pours": len(pours),
            "mounting_holes": mounting_hole_count,
        },
        "summary": {
            "totals": totals,
            "by_check": by_check,
            "passed": totals["ERROR"] == 0,
        },
        "findings": [asdict(f) for f in findings],
    }


def _parse_min_width_rule(raw_rule: str) -> tuple[str, float]:
    if "=" not in raw_rule:
        raise argparse.ArgumentTypeError(f"Expected PATTERN=WIDTH_MM, got: {raw_rule}")
    pat, val = raw_rule.split("=", 1)
    width = float(val)
    if width <= 0:
        raise argparse.ArgumentTypeError("Min width must be positive")
    return pat.strip(), width


def _parse_via_count_limit_rule(raw_rule: str) -> tuple[str, int]:
    if "=" not in raw_rule:
        raise argparse.ArgumentTypeError(f"Expected PATTERN=MAX_VIAS, got: {raw_rule}")
    pat, val = raw_rule.split("=", 1)
    limit = int(val)
    if limit < 0:
        raise argparse.ArgumentTypeError("Max via count must be non-negative")
    return pat.strip(), limit


def _parse_diff_pair_spec(raw_spec: str) -> tuple[str, str, str]:
    parts = [p.strip() for p in raw_spec.split(":")]
    if len(parts) != 3 or not all(parts):
        raise argparse.ArgumentTypeError(f"Expected NAME:POS_NET:NEG_NET, got: {raw_spec}")
    return parts[0], parts[1], parts[2]


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="EDA-agnostic PCB trace geometry and topology audit tool."
    )
    p.add_argument("input", help="Path to PCB export JSON file (or '-' for stdin)")
    p.add_argument("--units", choices=("auto", "mm", "mil"), default="auto")
    p.add_argument("--json", action="store_true", help="Output full untruncated machine-readable JSON report to stdout")
    p.add_argument("--out-json", default=None, help="Write full untruncated JSON report to this file path")
    p.add_argument("--fail-on-warn", action="store_true", help="Exit non-zero on WARN as well as ERROR")
    p.add_argument("--report-info", action="store_true", help="Include INFO/exempt items in report")
    p.add_argument("--rules-manifest", default=None, help="Path to unified per-board JSON rules manifest")
    p.add_argument("--checks", default=",".join(ALL_CHECKS), help="Comma-separated checks to run")
    p.add_argument("--group", default="", help=f"Comma-separated check groups to run ({', '.join(CHECK_GROUPS.keys())})")
    p.add_argument("--only", default="", help="Comma-separated exact check names to run (overrides --checks)")
    p.add_argument("--angle-tol-deg", type=float, default=2.0)
    p.add_argument("--near-straight-angle-deg", type=float, default=172.0, help="Exempt nearly-straight bends >= this angle from non_45_bend unless --strict-angles (default 172.0 deg)")
    p.add_argument("--angle-fanout-mm", type=float, default=0.6, help="Exempt non-acute pad/via entry jogs within this radius unless --strict-angles (default 0.6 mm)")
    p.add_argument("--strict-angles", action="store_true")
    p.add_argument("--no-fiber-weave-angle-exempt", action="store_true", help="Disable exemption for 7-35 deg fiber-weave zig-zag bends on high-speed/diff-pair nets")
    p.add_argument("--pad-fanout-mm", type=float, default=1.5)
    p.add_argument("--diff-via-fanout-mm", type=float, default=1.0, help="Exempt diff-pair uncoupled samples within this radius of pair vias (default 1.0 mm)")
    p.add_argument("--diff-sample-step-mm", type=float, default=0.2)
    p.add_argument("--diff-spacing-mm", type=float, default=None)
    p.add_argument("--diff-max-dist-mm", type=float, default=None)
    p.add_argument("--diff-pairs", action="append", default=[], type=_parse_diff_pair_spec)
    p.add_argument("--serpentine-min-gap-w", type=float, default=3.0)
    p.add_argument("--neckdown-max-len-mm", type=float, default=1.5)
    p.add_argument("--power-neckdown-max-len-mm", type=float, default=0.8, help="Max pad neck-down length exempt on power/GND nets (default 0.8 mm / ~31 mil)")
    p.add_argument("--via-neckdown-max-len-mm", type=float, default=1.5, help="Max cumulative fanout-via neck-down length for non-critical signals (0 disables; default 1.5 mm)")
    p.add_argument("--power-via-neckdown-max-len-mm", type=float, default=0.0, help="Max cumulative fanout-via neck-down length for power/GND nets (default 0.0 mm, disabled)")
    p.add_argument("--hs-via-neckdown-max-len-mm", type=float, default=0.0, help="Max cumulative fanout-via neck-down length for HS/RF/diff nets (default 0.0 mm, disabled)")
    p.add_argument("--via-fanout-pad-radius-mm", type=float, default=2.0, help="Cross-layer same-net pad anchor radius for fanout via detection (default 2.0 mm)")
    p.add_argument("--via-fanout-crowd-radius-mm", type=float, default=1.5, help="Radius for dense via field detection (default 1.5 mm)")
    p.add_argument("--via-fanout-min-neighbors", type=int, default=2, help="Min other vias within crowd radius to qualify as dense via field (default 2)")
    p.add_argument("--via-neckdown-min-ratio", type=float, default=0.75, help="Min width/nominal ratio allowed for via_fanout_neckdown exemption (default 0.75)")
    p.add_argument("--teardrop-max-len-mm", type=float, default=0.8, help="Max short pad/via widening teardrop step length to exempt (0 disables; default 0.8 mm)")
    p.add_argument("--overlap-angle-deg", type=float, default=5.0, help="Max angle difference for same_net_overlap near-parallel detection (default 5.0 deg)")
    p.add_argument("--width-tol-mm", type=float, default=0.02)
    p.add_argument("--strict-width", action="store_true")
    p.add_argument("--no-layer-width-change", action="store_true", help="Disallow width changes across layers on signal nets")
    p.add_argument("--allow-power-layer-width-change", action="store_true")
    p.add_argument("--power-nets", default="", help="Comma-separated extra power net glob patterns")
    p.add_argument("--min-width-mm", action="append", default=[], type=_parse_min_width_rule)
    p.add_argument("--via-dup-dist-mm", type=float, default=1.5)
    p.add_argument("--allow-multi-via-nets", default="", help="Comma-separated net glob patterns allowed close multi-vias")
    p.add_argument("--diff-via-pair-max-dist-mm", type=float, default=2.0, help="Max center-to-center distance between paired P/N diff-pair vias (SuperSpeed/default)")
    p.add_argument("--diff-via-pair-usb2-max-dist-mm", type=float, default=3.5, help="Max center-to-center distance between paired P/N USB 2.0 diff-pair vias (default 3.5 mm)")
    p.add_argument("--via-count-limit", action="append", default=[], type=_parse_via_count_limit_rule, help="Override max via count as PATTERN=MAX_VIAS")
    p.add_argument("--gnd-stitch-error-mm", type=float, default=5.08, help="Max distance from signal via to nearest GND via before ERROR (default 5.08 mm / 200 mil)")
    p.add_argument("--gnd-stitch-hs-warn-mm", type=float, default=2.54, help="Max distance from HS/diff-pair via to nearest GND via before WARN (default 2.54 mm / 100 mil)")
    p.add_argument("--gnd-stitch-exempt-nets", default="", help="Comma-separated net glob patterns exempt from GND stitching via distance check")
    p.add_argument("--micro-seg-min-mm", type=float, default=0.35, help="Min segment length floor for micro-segment staircase check (default 0.35 mm)")
    p.add_argument("--micro-seg-w-mult", type=float, default=1.5, help="Width multiplier for micro-segment staircase check (default 1.5x W)")
    p.add_argument("--micro-seg-run-len", type=int, default=2, help="Consecutive micro-segments before flagging (default 2)")
    p.add_argument("--diff-skew-max-mm", type=float, default=None, help="Override max diff-pair P/N length skew in mm")
    p.add_argument("--diff-length-max-mm", type=float, default=None, help="Override max diff-pair leg length in mm")
    p.add_argument("--via-pad-clearance-mm", type=float, default=0.15, help="Min ordinary via copper-to-pad clearance in mm (default 0.15 mm)")
    p.add_argument("--min-via-drill-mm", type=float, default=0.15, help="Min via finished drill in mm (default 0.15 mm)")
    p.add_argument("--min-via-pad-mm", type=float, default=0.25, help="Min via outer pad diameter in mm (default 0.25 mm)")
    p.add_argument("--min-annular-ring-mm", type=float, default=0.10, help="Min via annular ring in mm (default 0.10 mm)")
    p.add_argument("--annular-ring-tol-mm", type=float, default=0.002, help="Rounding tolerance for annular ring check in mm (default 0.002 mm to avoid false ERRORs on imperial-to-metric rounding)")
    p.add_argument("--max-thermal-via-drill-mm", type=float, default=0.30, help="Max thermal-pad via drill before WARN (default 0.30 mm)")
    p.add_argument("--crystal-max-len-mm", type=float, default=8.0, help="Max passive crystal net length before WARN (default 8.0 mm)")
    p.add_argument("--screw-head-pad-clearance-mm", type=float, default=0.50, help="Min clearance from tightened screw head/washer outer edge to exposed pads/bodies in mm (default 0.50 mm)")
    p.add_argument("--screw-head-trace-clearance-mm", type=float, default=0.30, help="Min clearance from tightened screw head/washer outer edge to outer-layer traces in mm (default 0.30 mm)")
    p.add_argument("--screw-include-washer", action="store_true", help="Use ISO 7089 / DIN 125 flat-washer outer diameter instead of bare pan-head diameter")
    p.add_argument("--screw-head-scale", type=float, default=1.9, help="Fallback screw-head-to-drill diameter ratio for non-standard hole sizes (default 1.9)")
    p.add_argument("--mounting-hole-min-drill-mm", type=float, default=1.80, help="Min drill diameter in mm to auto-detect unlabelled mounting holes from pads/holes (default 1.80 mm)")
    p.add_argument("--dangling-stub-hs-error-mm", type=float, default=0.25, help="Max dangling trace stub length on high-speed/clock/diff/RF nets before ERROR (default 0.25 mm)")
    p.add_argument("--dangling-stub-normal-error-mm", type=float, default=1.5, help="Max dangling trace stub length on normal signal/power nets before ERROR (default 1.5 mm; shorter stubs report WARN)")
    p.add_argument("--dangling-stub-exempt-nets", default="", help="Comma-separated net glob patterns exempt from dangling_trace_stub check (e.g. open RF tuning stubs)")
    p.add_argument("--include-power-loops", action="store_true", help="Also check multi-layer via/pad-bridged loops on power nets")
    p.add_argument("--strict-power-loops", action="store_true", help="Promote GND/power same-layer trace-only loops from WARN to ERROR")
    p.add_argument("--max-per-check", type=int, default=0, help="Max findings printed per check in grouped text mode (default 0 = unlimited)")
    p.add_argument("--max-print", type=int, default=0, help="Legacy flat global cap in text mode (default 0 = unlimited)")
    _audit_output.add_output_filter_args(p)
    return p


def _finding_sort_key(f: dict[str, Any]) -> tuple[int, int, float, str]:
    sev_rank = {"ERROR": 0, "WARN": 1, "INFO": 2}.get(f.get("severity", ""), 3)
    is_pwr_width = (
        f.get("check") == "trace_width_uniformity"
        and f.get("details", {}).get("net_class") == "power"
    )
    if sev_rank == 0 and is_pwr_width:
        sub_rank = 0
    elif sev_rank == 0 and f.get("check") == "same_net_overlap":
        sub_rank = 1
    elif sev_rank == 0:
        sub_rank = 2
    else:
        sub_rank = 3
    details = f.get("details") or {}
    if f.get("check") == "trace_width_uniformity":
        impact = abs(float(details.get("delta_mm", 0.0))) * float(details.get("run_length_mm", 0.0))
    else:
        impact = 0.0
    return (sev_rank, sub_rank, -impact, f.get("check", ""))


def format_text_report(
    report: dict[str, Any],
    max_print: int = 0,
    max_per_check: int = 0,
    *,
    summary_only: bool = False,
    min_severity: str = "",
    net_patterns: tuple[str, ...] = (),
    layer_patterns: tuple[str, ...] = (),
    out_json_path: str | None = None,
) -> str:
    stats = report["stats"]
    totals = report["summary"]["totals"]
    lines = [
        f"PCB Geometry & Topology Audit (units={report['units_detected']})",
        f"Stats: tracks={stats['tracks']}, vias={stats['vias']}, pads={stats['pads']}, "
        f"diff_pairs={stats['diff_pairs']}, nets={stats['nets']}",
        f"Summary: ERROR={totals['ERROR']}, WARN={totals['WARN']}, INFO={totals['INFO']} "
        f"[{'PASS' if report['summary']['passed'] else 'FAIL'}]",
        "",
        "By check:",
    ]
    for cname, counts in report["summary"]["by_check"].items():
        lines.append(
            f"  - {cname:<28} ERROR={counts['ERROR']:<4} WARN={counts['WARN']:<4} INFO={counts['INFO']}"
        )

    all_findings = report["findings"]
    if out_json_path:
        lines.append("")
        lines.append(f"Full untruncated JSON written to: {out_json_path}")

    if all_findings and (summary_only or len(all_findings) >= 10):
        lines.append("")
        lines.extend(_audit_output.format_root_cause_groups(all_findings, top_k=10, primary_key="net"))

    if summary_only:
        return "\n".join(lines)

    findings, active_filters = _audit_output.filter_findings_for_display(
        all_findings,
        min_severity=min_severity,
        net_patterns=net_patterns,
        layer_patterns=layer_patterns,
    )
    if active_filters:
        lines.append("")
        lines.append(
            _audit_output.format_display_filter_banner(
                len(findings), len(all_findings), active_filters, totals
            )
        )

    if findings:
        if max_print > 0:
            ordered = sorted(findings, key=_finding_sort_key)
            lines.append("")
            shown = ordered[:max_print]
            lines.append(f"Findings ({len(shown)}/{len(findings)} shown):")
            for f in shown:
                lines.append(f"  [{f['severity']}] [{f['check']}] {f['message']}")
            if len(findings) > max_print:
                lines.append(
                    f"  ... ({len(findings) - max_print} more findings; pass --max-print 0, --max-per-check 0, or --out-json <path>)"
                )
        else:
            grouped: dict[str, list[dict[str, Any]]] = defaultdict(list)
            for f in findings:
                grouped[f.get("check", "unknown")].append(f)

            def _group_order(item: tuple[str, list[dict[str, Any]]]) -> tuple[int, int, str]:
                cname, flist = item
                has_err = any(f.get("severity") == "ERROR" for f in flist)
                has_warn = any(f.get("severity") == "WARN" for f in flist)
                return (0 if has_err else (1 if has_warn else 2), 0 if cname == "trace_width_uniformity" else 1, cname)

            total_shown = 0
            section_lines: list[str] = []
            for cname, flist in sorted(grouped.items(), key=_group_order):
                ordered_group = sorted(flist, key=_finding_sort_key)
                shown_group = ordered_group if max_per_check <= 0 else ordered_group[:max_per_check]
                total_shown += len(shown_group)
                section_lines.append(f"  [{cname}] ({len(shown_group)}/{len(flist)} shown):")
                for f in shown_group:
                    section_lines.append(f"    [{f['severity']}] [{f['check']}] {f['message']}")
                if max_per_check > 0 and len(flist) > max_per_check:
                    section_lines.append(
                        f"    ... ({len(flist) - max_per_check} more in {cname}; pass --max-per-check 0 or --out-json <path>)"
                    )

            lines.append("")
            lines.append(f"Findings by check ({total_shown}/{len(findings)} shown):")
            lines.extend(section_lines)
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.input == "-":
        raw = json.load(sys.stdin)
    else:
        raw = json.loads(Path(args.input).read_text(encoding="utf-8"))

    selected: list[str] = []
    if args.group.strip() or args.only.strip():
        if args.group.strip():
            for g in (x.strip() for x in args.group.split(",") if x.strip()):
                if g not in CHECK_GROUPS:
                    print(
                        f"Unknown group(s): {g} (valid: {', '.join(CHECK_GROUPS.keys())})",
                        file=sys.stderr,
                    )
                    return 2
                for c in CHECK_GROUPS[g]:
                    if c not in selected:
                        selected.append(c)
        if args.only.strip():
            for c in (x.strip() for x in args.only.split(",") if x.strip()):
                if c not in ALL_CHECKS:
                    print(f"Unknown check(s): {c}", file=sys.stderr)
                    return 2
                if c not in selected:
                    selected.append(c)
        enabled = tuple(selected)
    else:
        enabled = tuple(c.strip() for c in args.checks.split(",") if c.strip())
        unknown = [c for c in enabled if c not in ALL_CHECKS]
        if unknown:
            print(f"Unknown check(s): {', '.join(unknown)}", file=sys.stderr)
            return 2

    manifest_data: dict[str, Any] | None = None
    if args.rules_manifest:
        manifest_data = load_rules_manifest(args.rules_manifest)

    cfg = CheckConfig(
        units=args.units,
        angle_tol_deg=args.angle_tol_deg,
        near_straight_angle_deg=args.near_straight_angle_deg,
        angle_fanout_mm=args.angle_fanout_mm,
        strict_angles=args.strict_angles,
        allow_fiber_weave_angles=not args.no_fiber_weave_angle_exempt,
        pad_fanout_mm=args.pad_fanout_mm,
        diff_via_fanout_mm=args.diff_via_fanout_mm,
        diff_sample_step_mm=args.diff_sample_step_mm,
        diff_spacing_mm=args.diff_spacing_mm,
        diff_max_dist_mm=args.diff_max_dist_mm,
        extra_diff_pairs=args.diff_pairs,
        serpentine_min_gap_w=args.serpentine_min_gap_w,
        neckdown_max_len_mm=args.neckdown_max_len_mm,
        power_neckdown_max_len_mm=args.power_neckdown_max_len_mm,
        via_neckdown_max_len_mm=args.via_neckdown_max_len_mm,
        power_via_neckdown_max_len_mm=args.power_via_neckdown_max_len_mm,
        hs_via_neckdown_max_len_mm=args.hs_via_neckdown_max_len_mm,
        via_fanout_pad_radius_mm=args.via_fanout_pad_radius_mm,
        via_fanout_crowd_radius_mm=args.via_fanout_crowd_radius_mm,
        via_fanout_min_neighbors=args.via_fanout_min_neighbors,
        via_neckdown_min_ratio=args.via_neckdown_min_ratio,
        teardrop_max_len_mm=args.teardrop_max_len_mm,
        overlap_angle_deg=args.overlap_angle_deg,
        width_tol_mm=args.width_tol_mm,
        strict_width=args.strict_width,
        allow_layer_width_change=not args.no_layer_width_change,
        allow_power_layer_width_change=args.allow_power_layer_width_change,
        power_net_patterns=[x.strip() for x in args.power_nets.split(",") if x.strip()],
        min_width_rules=args.min_width_mm,
        via_dup_dist_mm=args.via_dup_dist_mm,
        allow_multi_via_patterns=[
            x.strip() for x in args.allow_multi_via_nets.split(",") if x.strip()
        ],
        diff_via_pair_max_dist_mm=args.diff_via_pair_max_dist_mm,
        diff_via_pair_usb2_max_dist_mm=args.diff_via_pair_usb2_max_dist_mm,
        via_count_limits=args.via_count_limit,
        gnd_stitch_error_mm=args.gnd_stitch_error_mm,
        gnd_stitch_hs_warn_mm=args.gnd_stitch_hs_warn_mm,
        gnd_stitch_exempt_patterns=[
            x.strip() for x in args.gnd_stitch_exempt_nets.split(",") if x.strip()
        ],
        micro_seg_min_mm=args.micro_seg_min_mm,
        micro_seg_w_mult=args.micro_seg_w_mult,
        micro_seg_run_len=args.micro_seg_run_len,
        diff_skew_max_mm=args.diff_skew_max_mm,
        diff_length_max_mm=args.diff_length_max_mm,
        via_pad_clearance_mm=args.via_pad_clearance_mm,
        min_via_drill_mm=args.min_via_drill_mm,
        min_via_pad_mm=args.min_via_pad_mm,
        min_annular_ring_mm=args.min_annular_ring_mm,
        annular_ring_tol_mm=args.annular_ring_tol_mm,
        max_thermal_via_drill_mm=args.max_thermal_via_drill_mm,
        crystal_max_len_mm=args.crystal_max_len_mm,
        screw_head_pad_clearance_mm=args.screw_head_pad_clearance_mm,
        screw_head_trace_clearance_mm=args.screw_head_trace_clearance_mm,
        screw_include_washer=args.screw_include_washer,
        screw_head_scale=args.screw_head_scale,
        mounting_hole_min_drill_mm=args.mounting_hole_min_drill_mm,
        dangling_stub_hs_error_mm=args.dangling_stub_hs_error_mm,
        dangling_stub_normal_error_mm=args.dangling_stub_normal_error_mm,
        dangling_stub_exempt_patterns=[
            x.strip() for x in args.dangling_stub_exempt_nets.split(",") if x.strip()
        ],
        report_info=args.report_info,
        enabled_checks=enabled,
        include_power_loops=args.include_power_loops,
        strict_power_loops=args.strict_power_loops,
        rules_manifest=manifest_data,
    )

    report = run_audit(raw, cfg)
    if args.out_json:
        _audit_output.write_out_json(report, args.out_json)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(
            _audit_output.render_adaptive_text_report(
                report,
                script_name="pcb_geom_check",
                format_fn=format_text_report,
                max_print=args.max_print,
                max_per_check=args.max_per_check,
                summary_only=args.summary_only,
                min_severity=args.min_severity,
                net_patterns=_audit_output.parse_csv_patterns(args.net),
                layer_patterns=_audit_output.parse_csv_patterns(args.layer),
                out_json_path=args.out_json,
                spillover_threshold=args.spillover_threshold,
            )
        )

    if report["summary"]["totals"]["ERROR"] > 0:
        return 1
    if args.fail_on_warn and report["summary"]["totals"]["WARN"] > 0:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
