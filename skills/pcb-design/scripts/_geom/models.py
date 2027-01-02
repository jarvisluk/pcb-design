"""Data models, constants, regex rules, and configuration for pcb_geom_check."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Any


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
    "staircase_routing",
    "diff_pair_skew",
    "diff_pair_length_limit",
    "via_pad_clearance",
    "via_dfm_limits",
    "crystal_layout_check",
    "sw_bst_via_check",
    "same_net_overlap",
    "cross_layer_same_net_overlap",
    "self_crossing",
    "mounting_hole_screw_head_clearance",
    "dangling_trace_stub",
    "same_net_trace_in_pour",
    "component_body_collision",
    "foreign_pad_in_body",
    "board_outline_overhang",
    "connector_mating_access",
    "th_opposite_side_clearance",
    "tall_component_rework_clearance",
    "high_speed_short_via_bridge",
    "diff_pair_via_inline_orientation",
    "meander_in_via_crossing_zone",
    "trace_to_trace_pad_clearance",
    "solder_mask_bridge_web",
    "qfn_stencil_window_pane",
    "drill_to_copper_and_hole_to_hole",
    "bga_vip_without_pofv_and_microvia",
    "qfn_thermal_via_pitch_and_tenting",
    "thermal_via_array_density",
    "power_via_ampacity_count",
    "power_trace_ampacity_ipc2152",
    "power_neckdown",
    "trace_to_board_edge_and_slot_clearance",
    "pad_entry_thermal_symmetry",
    "agnd_pgnd_single_point_tie",
    "micro_jog_kink",
    "highspeed_90deg_bend",
)


CHECK_GROUPS: dict[str, tuple[str, ...]] = {
    "power": (
        "trace_width_uniformity",
        "closed_loop",
        "sw_bst_via_check",
        "power_plane_via_transition",
        "same_net_overlap",
        "cross_layer_same_net_overlap",
        "same_net_trace_in_pour",
        "power_via_ampacity_count",
        "power_trace_ampacity_ipc2152",
        "power_neckdown",
        "agnd_pgnd_single_point_tie",
    ),
    "overlap": ("same_net_overlap", "cross_layer_same_net_overlap", "same_net_trace_in_pour"),
    "diff_pair": (
        "diff_pair_uncoupled",
        "diff_pair_via_asymmetry",
        "diff_pair_skew",
        "diff_pair_length_limit",
        "narrow_serpentine",
        "high_speed_short_via_bridge",
        "diff_pair_via_inline_orientation",
        "meander_in_via_crossing_zone",
        "micro_jog_kink",
        "highspeed_90deg_bend",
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
        "high_speed_short_via_bridge",
        "diff_pair_via_inline_orientation",
        "drill_to_copper_and_hole_to_hole",
        "bga_vip_without_pofv_and_microvia",
        "qfn_thermal_via_pitch_and_tenting",
        "thermal_via_array_density",
        "power_via_ampacity_count",
    ),
    "dfm": (
        "via_dfm_limits",
        "via_pad_clearance",
        "bad_angle",
        "same_net_overlap",
        "cross_layer_same_net_overlap",
        "mounting_hole_screw_head_clearance",
        "dangling_trace_stub",
        "trace_to_trace_pad_clearance",
        "solder_mask_bridge_web",
        "qfn_stencil_window_pane",
        "drill_to_copper_and_hole_to_hole",
        "bga_vip_without_pofv_and_microvia",
        "qfn_thermal_via_pitch_and_tenting",
        "thermal_via_array_density",
        "power_neckdown",
        "trace_to_board_edge_and_slot_clearance",
        "pad_entry_thermal_symmetry",
    ),
    "mechanical": (
        "mounting_hole_screw_head_clearance",
        "component_body_collision",
        "foreign_pad_in_body",
        "board_outline_overhang",
        "connector_mating_access",
        "th_opposite_side_clearance",
        "tall_component_rework_clearance",
        "trace_to_board_edge_and_slot_clearance",
    ),
    "placement": (
        "component_body_collision",
        "foreign_pad_in_body",
        "board_outline_overhang",
        "connector_mating_access",
        "th_opposite_side_clearance",
        "tall_component_rework_clearance",
    ),
    "geometry": (
        "closed_loop",
        "bad_angle",
        "narrow_serpentine",
        "trace_width_uniformity",
        "power_neckdown",
        "micro_segment_staircase",
        "staircase_routing",
        "same_net_overlap",
        "cross_layer_same_net_overlap",
        "self_crossing",
        "dangling_trace_stub",
        "same_net_trace_in_pour",
        "pad_entry_thermal_symmetry",
        "agnd_pgnd_single_point_tie",
        "micro_jog_kink",
        "highspeed_90deg_bend",
    ),
    "crystal": ("crystal_layout_check",),
}


NON_USB3_DIFF_RE = re.compile(
    r"(?:^|[_-])(?:CI522|RC522|MFRC\d*|FM175\d*|PN53\d|NFC|RFID|HF[_-]?COIL|UART\d*|USART\d*|RS485|RS232|CAN\d*|I2S|BLE|ANT|LORA|SUBG)(?:$|[_-]|[0-9])",
    re.IGNORECASE,
)


EXPLICIT_SUPERSPEED_RE = re.compile(
    r"(?:^|[_-])(?:SSTX|SSRX|PCIE|SATA|HDMI|TMDS|USB3)(?:$|[_-]|[PMN0-9])",
    re.IGNORECASE,
)


NAMED_DIFF_CLASSES: dict[str, dict[str, float | int | None]] = {
    "usb3_pcie_sata_hdmi": {"skew_max_mm": 0.127, "length_max_mm": 139.7, "max_vias": 2},
    "hdmi": {"skew_max_mm": 0.127, "length_max_mm": 101.6, "max_vias": 2},
    "usb2": {"skew_max_mm": 1.27, "length_max_mm": 304.8, "max_vias": 4},
    "mipi": {"skew_max_mm": 0.5, "length_max_mm": 254.0, "max_vias": 2},
    "nfc_13m56": {"skew_max_mm": 5.0, "length_max_mm": None, "max_vias": None},
    "rf_antenna": {"skew_max_mm": None, "length_max_mm": None, "max_vias": None},
}


FAB_PRESETS: dict[str, dict[str, float]] = {
    "default": {
        "warn_annular_ring_mm": 0.10,
        "error_annular_ring_mm": 0.10,
    },
    "jlcpcb-4l-std": {
        "warn_annular_ring_mm": 0.10,
        "error_annular_ring_mm": 0.075,
    },
}


DEFAULT_RF_EXEMPT_CHECKS: tuple[str, ...] = (
    "narrow_serpentine",
    "bad_angle",
    "micro_segment_staircase",
    "staircase_routing",
    "gnd_stitching_via_distance",
    "dangling_trace_stub",
    "trace_width_uniformity",
)


DEFAULT_KEEPOUT_EXEMPT_CHECKS: tuple[str, ...] = (
    "narrow_serpentine",
    "bad_angle",
    "micro_segment_staircase",
    "staircase_routing",
    "gnd_stitching_via_distance",
    "closed_loop",
    "dangling_trace_stub",
    "trace_width_uniformity",
)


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
    r"|[A-Z0-9_]+_?(?:PWR|POWER|VCC|VDD|VBAT|VBUS|VIN|VOUT|VSYS|VREG)(?:\d+(?:\.\d+)?V?)?(?:[+-]|[_-].*)?"
    r")$",
    re.IGNORECASE,
)


HIGH_SPEED_NET_RE = re.compile(
    r"(?:USB|SSTX|SSRX|(?:^|(?<!UART)(?<!UART\d)[_-])(?:TX[12]|RX[12])(?:$|[_-]|[PMN0-9])|PCIE|HDMI|TMDS|MIPI|LVDS|CLK|CLOCK|XTAL|OSC|RF_|_RF|ANT_|_ANT|ETH|RGMII|MDIO|SDIO|QSPI|DDR|DQS|SCLK|MCLK|BCLK|DP$|DM$)",
    re.IGNORECASE,
)


RF_ANTENNA_STUB_EXEMPT_RE = re.compile(
    r"(?:^|[_-])(?:ANTENNA|PCB_ANT|BLE_ANT|WIFI_ANT|GPS_ANT|GNSS_ANT|NFC_ANT|LF_ANT|HF_ANT|LOOP_ANT|NFC_COIL|HF_COIL|OPEN_STUB|TUNING_STUB)(?:$|(?![_-](?:SEL|EN|SW|CTRL)(?:$|[_-]|[0-9]))(?:[_-]|[0-9]))",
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
    tented: bool | None = None
    via_fill: str = ""
    plugged: bool | None = None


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
    rotation: float = 0.0
    shape: str = ""
    has_paste: bool | None = None
    is_test_pad: bool = False
    comp_id: str = ""
    castellated: bool = False
    solder_mask_expansion: float | None = None
    paste_apertures: tuple[tuple[float, float, float, float], ...] | None = None
    hole_diameter: float = 0.0
    plated: bool = True
    thermal: bool | None = None


@dataclass(frozen=True)
class Pour:
    pour_id: str
    net: str
    layer: str
    name: str = ""
    bbox: tuple[float, float, float, float] | None = None
    polygon: tuple[tuple[float, float], ...] | None = None
    connect_mode: str = ""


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


@dataclass(frozen=True)
class Component:
    ref: str
    comp_id: str = ""
    side: str = "top"  # "top", "bottom", "both"
    x: float = 0.0
    y: float = 0.0
    width: float = 0.0
    height: float = 0.0
    rotation: float = 0.0
    bbox_source: str = ""
    body_box: tuple[float, float, float, float, float] | None = None
    courtyard_box: tuple[float, float, float, float, float] | None = None
    package: str = ""
    comp_type: str = ""
    height_mm: float | None = None
    edge_overhang: bool = False
    enclosure: bool = False
    allow_overlap_with: tuple[str, ...] = ()
    mating_side: str = ""
    mating_keepout: tuple[tuple[float, float], ...] | None = None
    edge_mount: bool = False


@dataclass(frozen=True)
class BoardGeometry:
    outline_polygon: tuple[tuple[float, float], ...] | None = None
    outline_bbox: tuple[float, float, float, float] | None = None
    cutouts: tuple[tuple[tuple[float, float], ...], ...] = ()
    cutout_plated: tuple[bool, ...] = ()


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
    power_neckdown_abs_min_mm: float = 0.25
    power_neckdown_ratio: float = 0.5
    power_neckdown_min_run_mm: float = 1.5
    signal_min_width_warn_mm: float = 0.12
    via_neckdown_max_len_mm: float = 1.5
    power_via_neckdown_max_len_mm: float = 0.0
    hs_via_neckdown_max_len_mm: float = 0.0
    via_fanout_pad_radius_mm: float = 2.0
    via_fanout_crowd_radius_mm: float = 1.5
    via_fanout_min_neighbors: int = 2
    via_neckdown_min_ratio: float = 0.75
    teardrop_max_len_mm: float = 0.8
    teardrop_max_ratio: float = 2.0
    overlap_angle_deg: float = 5.0
    width_tol_mm: float = 0.02
    strict_width: bool = False
    allow_layer_width_change: bool = True
    allow_power_layer_width_change: bool = False
    allow_power_tree_branch_stepdown: bool = True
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
    staircase_short_seg_mm: float = 0.762  # 30 mil
    staircase_min_run_len: int = 4
    staircase_density_min_short: int = 6
    staircase_density_median_mm: float = 0.635  # 25 mil
    diff_skew_max_mm: float | None = None
    diff_length_max_mm: float | None = None
    hs_bridge_max_len_mm: float = 8.0
    inline_via_angle_deg: float = 35.0
    meander_via_clearance_mm: float = 0.70
    via_pad_clearance_mm: float = 0.15
    min_via_drill_mm: float = 0.15
    min_via_pad_mm: float = 0.25
    fab_preset: str = "default"
    min_annular_ring_mm: float = 0.10
    warn_annular_ring_mm: float = 0.10
    error_annular_ring_mm: float | None = None
    annular_ring_tol_mm: float = 0.002
    max_thermal_via_drill_mm: float = 0.30
    crystal_max_len_mm: float = 8.0
    max_sw_area_mm2: float = 25.0
    copper_weight_oz: float = 1.0
    solder_mask_color: str = ""
    screw_head_pad_clearance_mm: float = 0.50
    screw_head_trace_clearance_mm: float = 0.30
    screw_include_washer: bool = False
    screw_head_scale: float = 1.9
    mounting_hole_min_drill_mm: float = 1.80
    min_body_gap_mm: float = 0.30
    edge_clearance_mm: float = 0.50
    conn_edge_max_mm: float = 3.0
    rework_gap_mm: float = 1.0
    dangling_stub_hs_error_mm: float = 0.25
    dangling_stub_normal_error_mm: float = 1.5
    dangling_stub_min_warn_mm: float = 0.05
    dangling_stub_exempt_patterns: list[str] = field(default_factory=list)
    pour_trace_min_len_mm: float = 0.5
    pour_trace_fanout_mm: float = 1.5
    pour_trace_exempt_patterns: list[str] = field(default_factory=list)
    strict_pour_traces: bool = False
    report_info: bool = False
    enabled_checks: tuple[str, ...] = ALL_CHECKS
    rules_manifest: dict[str, Any] | None = None
    weave_pair_angle_tol_deg: float = 1.0
    weave_min_segments: int = 2
    acute_micro_hook_min_mm: float = 0.015
    angle_fanout_long_leg_mm: float = 0.40
    pad_stub_exempt_max_len_mm: float = 0.25
    long_seg_angle_check_mm: float = 2.0
    long_seg_angle_tol_deg: float = 1.0
    foldback_min_mid_mm: float = 0.50
