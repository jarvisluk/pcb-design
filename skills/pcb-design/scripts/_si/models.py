"""Data models, constants, regex rules, and net classifiers for pcb_si_check."""

from __future__ import annotations

import math
import re
from dataclasses import asdict, dataclass, field
from enum import Enum
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple


Point = Tuple[float, float]


Polygon = List[Point]


MIL_TO_MM = 0.0254


EPS = 1e-9


HS_NET_RE = re.compile(
    r"(?:^|[_\-./\s+])"
    r"(USB|DP|DM|TX|RX|CLK|SCK|SCLK|MCLK|DQS|DQ|MDIO|ETH|HDMI|MIPI|PCIE|SATA|RF|ANT|SWD|QSPI|SDIO)"
    r"(?:[0-9A-Za-z]*|[_\-./\s+\-]|$)",
    re.IGNORECASE,
)


_HS_TOKEN_RE = re.compile(
    r"(?:^|[_\-./\s])"
    r"(USB[0-9]*|DP[0-9]*|DM[0-9]*|TX[0-9DNPM]*|RX[0-9DNPM]*|CLK[0-9PN]*|"
    r"SCK[0-9]*|SCLK[0-9]*|MCLK[0-9]*|DQS[0-9PN]*|DQ[0-9]*|MDIO[0-9]*|"
    r"ETH[0-9]*|HDMI[0-9]*|MIPI[0-9]*|PCIE[0-9]*|SATA[0-9]*|RF[0-9]*|"
    r"ANT[0-9]*|SWD[A-Z0-9]*|QSPI[0-9]*|SDIO[0-9]*)"
    r"(?:$|[_\-./\s+\-])",
    re.IGNORECASE,
)


_GND_RE = re.compile(
    r"^(?:[A-Z]?GND|VSS|0V|EARTH)(?:[_\-0-9]|$)",
    re.IGNORECASE,
)


_PWR_RE = re.compile(
    r"^(?:\+?[0-9]+(?:\.[0-9]+)?V[0-9]*|\+?[0-9]+V[0-9]+|VCC|VDD|VBUS|VBAT|VIN|AVDD|DVDD|PWR|PVDD|VSYS)(?:[_\-0-9A-Z]|$)",
    re.IGNORECASE,
)


_LAYER_CANON = {
    "top": "Top",
    "f.cu": "Top",
    "l1": "Top",
    "layer1": "Top",
    "in1": "In1.Cu",
    "in1.cu": "In1.Cu",
    "inner1": "In1.Cu",
    "l2": "In1.Cu",
    "layer2": "In1.Cu",
    "gnd": "In1.Cu",
    "in2": "In2.Cu",
    "in2.cu": "In2.Cu",
    "inner2": "In2.Cu",
    "l3": "In2.Cu",
    "layer3": "In2.Cu",
    "in3": "In3.Cu",
    "in3.cu": "In3.Cu",
    "inner3": "In3.Cu",
    "in4": "In4.Cu",
    "in4.cu": "In4.Cu",
    "inner4": "In4.Cu",
    "bottom": "Bottom",
    "b.cu": "Bottom",
    "bot": "Bottom",
}


@dataclass(frozen=True)
class StackupLayer:
    name: str
    layer_type: str  # "signal" | "plane" | "mixed"
    index: int
    z_mm: Optional[float] = None
    dielectric_below_mm: Optional[float] = None
    dielectric_above_mm: Optional[float] = None
    er: float = 4.2
    net: Optional[str] = None
    thickness_mm: float = 0.0


@dataclass(frozen=True)
class Track:
    id: str
    net: str
    layer: str
    sx: float
    sy: float
    ex: float
    ey: float
    width: float

    @property
    def start(self) -> Point:
        return (self.sx, self.sy)

    @property
    def end(self) -> Point:
        return (self.ex, self.ey)

    @property
    def midpoint(self) -> Point:
        return ((self.sx + self.ex) * 0.5, (self.sy + self.ey) * 0.5)

    @property
    def length(self) -> float:
        return math.hypot(self.ex - self.sx, self.ey - self.sy)


@dataclass(frozen=True)
class Via:
    id: str
    net: str
    x: float
    y: float
    diameter: float
    drill: float
    antipad_mm: float
    start_layer: Optional[str] = None
    end_layer: Optional[str] = None
    antipad_explicit: bool = False
    has_nfp: Optional[bool] = None
    via_fill: str = ""
    backdrill_depth_mm: Optional[float] = None

    @property
    def center(self) -> Point:
        return (self.x, self.y)

    @property
    def antipad_radius(self) -> float:
        return self.antipad_mm * 0.5


@dataclass(frozen=True)
class Pad:
    id: str
    net: str
    layer: str
    x: float
    y: float
    width: float
    height: float
    is_through_hole: bool = False
    comp: Optional[str] = None

    @property
    def center(self) -> Point:
        return (self.x, self.y)


class NetSpeedTier(str, Enum):
    """3-tier speed classification with fail-closed defaults."""

    HIGH_SPEED = "HIGH_SPEED"
    STANDARD = "STANDARD"
    STATIC_OR_COIL = "STATIC_OR_COIL"


@dataclass(frozen=True)
class DiffPair:
    name: str
    pos_net: str
    neg_net: str
    width_mm: Optional[float] = None
    spacing_mm: Optional[float] = None
    interface: str = ""
    speed_tier: str = ""
    data_rate_gbps: Optional[float] = None
    bus_group: str = ""


@dataclass(frozen=True)
class Pour:
    id: str
    net: str
    layer: str
    polygons: List[Polygon]
    voids: List[Polygon] = field(default_factory=list)


@dataclass(frozen=True)
class Cutout:
    id: str
    polygon: Polygon
    layer: Optional[str] = None


@dataclass(frozen=True)
class Component:
    ref: str
    x: float
    y: float
    layer: str
    comp_type: Optional[str] = None
    value: Optional[str] = None
    nets: Tuple[str, ...] = ()
    package: str = ""
    shielded: Optional[bool] = None
    keepout_layers: Tuple[str, ...] = ()

    @property
    def center(self) -> Point:
        return (self.x, self.y)


@dataclass(frozen=True)
class _P1Finding:
    rule: str
    severity: str  # "ERROR" | "WARN" | "INFO"
    message: str
    net: Optional[str] = None
    layer: Optional[str] = None
    location: Optional[Tuple[float, float]] = None
    details: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        loc = (
            [round(self.location[0], 4), round(self.location[1], 4)]
            if self.location is not None
            else None
        )
        return {
            "rule": self.rule,
            "severity": self.severity,
            "net": self.net,
            "layer": self.layer,
            "location": loc,
            "message": self.message,
            "details": self.details,
        }


@dataclass(frozen=True)
class _P1Config:
    sample_step_mm: float = 0.25
    stitching_cap_radius_mm: float = 2.54
    return_via_warn_mm: float = 2.54
    return_via_error_mm: float = 5.08
    diff_via_pair_max_mm: float = 2.5
    void_gap_width_mult: float = 1.5
    edge_clearance_mm: float = 0.5
    edge_h_mult: float = 3.0
    edge_error_mm: float = 0.25
    default_h_mm: float = 0.18
    antipad_cluster_gap_mm: float = 0.05
    antipad_trace_proximity_mm: float = 0.15
    antipad_cluster_warn_count: int = 3
    antipad_cluster_error_count: int = 4
    antipad_graze_mm: float = 0.48
    antipad_graze_error_mm: float = 0.35
    merged_antipad_pair_max_mm: float = 1.05
    merged_antipad_graze_mm: float = 0.65
    report_info: bool = False
    twenty_h_mult: float = 20.0
    twenty_h_max_inset_mm: float = 1.0


@dataclass
class BoardData:
    units_input: str
    unit_scale: float
    stackup: List[StackupLayer]
    tracks: List[Track]
    vias: List[Via]
    pads: List[Pad]
    diff_pairs: List[DiffPair]
    pours: List[Pour]
    board_outline: Optional[Polygon]
    cutouts: List[Cutout]
    components: List[Component]
    net_speed_tiers: Dict[str, str] = field(default_factory=dict)
    stackup_warnings: List[str] = field(default_factory=list)

    def diff_net_set(self) -> Set[str]:
        nets: Set[str] = set()
        for dp in self.diff_pairs:
            if dp.pos_net:
                nets.add(dp.pos_net)
            if dp.neg_net:
                nets.add(dp.neg_net)
        return nets

    def layer_by_name(self) -> Dict[str, StackupLayer]:
        out: Dict[str, StackupLayer] = {}
        for lyr in self.stackup:
            out[lyr.name] = lyr
            out[canonical_layer_name(lyr.name)] = lyr
        return out


def canonical_layer_name(name: Optional[str], total_layers: Optional[int] = None) -> str:
    if not name:
        return ""
    low = name.strip().lower()
    if total_layers is not None and total_layers <= 2 and low in ("l2", "layer2"):
        return "B.Cu"
    if low in _LAYER_CANON:
        return _LAYER_CANON[low]
    return name.strip()


def is_ground_net(net: Optional[str]) -> bool:
    if not net:
        return False
    return bool(_GND_RE.match(net.strip()))


def is_power_net(net: Optional[str]) -> bool:
    if not net:
        return False
    n = net.strip()
    if is_ground_net(n):
        return False
    return bool(_PWR_RE.match(n))


def is_high_speed_net(net: Optional[str], diff_nets: Optional[Set[str]] = None) -> bool:
    if not net:
        return False
    if diff_nets and net in diff_nets:
        return True
    if is_ground_net(net):
        return False
    return bool(_HS_TOKEN_RE.search(net))


def is_capacitor(comp: Component) -> bool:
    if comp.comp_type and comp.comp_type.strip().lower() in ("capacitor", "cap", "c"):
        return True
    ref = comp.ref.strip()
    return len(ref) >= 2 and ref[0].upper() == "C" and ref[1].isdigit()


def _nets_match(a: Optional[str], b: Optional[str]) -> bool:
    if not a or not b:
        return False
    return a.strip().upper() == b.strip().upper()


SPEED_OF_LIGHT_MM_GHZ = 299.792458  # mm * GHz (i.e. c in m/s * 1e3 / 1e9)


MM_PER_MIL = 0.0254


CLOCK_PERIODIC_RE = re.compile(
    r"(?:^|[^A-Za-z0-9])"
    r"(?:(?:REF)?CLK[0-9]*|SCK[0-9]*|SCLK[0-9]*|MCLK[0-9]*|XTAL[0-9]*|OSC[0-9]*|SW[0-9]*|PWM[0-9]*)"
    r"(?:$|[^A-Za-z0-9])",
    re.IGNORECASE,
)


HIGH_SPEED_NET_RE = re.compile(
    r"(?:^|[^A-Za-z0-9])"
    r"(?:DDR[0-9]*|LPDDR[0-9]*|DQS[0-9]*|DQ[0-9]*|USB[0-9]*|PCIE[0-9]*|HDMI[0-9]*|"
    r"SATA[0-9]*|MIPI[0-9]*|ETH[0-9]*|SDIO[0-9]*|QSPI[0-9]*|RGMII[0-9]*|SGMII[0-9]*|"
    r"SERDES[0-9]*|RF[0-9]*|ANT[0-9]*|TX[0-9]*|RX[0-9]*|TX[PN]|RX[PN]|"
    r"(?:REF)?CLK[0-9]*|SCK[0-9]*|SCLK[0-9]*|MCLK[0-9]*|XTAL[0-9]*|OSC[0-9]*|"
    r"PWM[0-9]*|SW[0-9]*)"
    r"(?:$|[^A-Za-z0-9])",
    re.IGNORECASE,
)


_COIL_NET_RE = re.compile(
    r"(?:^|[^A-Za-z0-9])"
    r"(?:COIL[0-9]*|SOLENOID[0-9]*|NFC_COIL[0-9]*|NFC_ANT[0-9]*|INDUCTOR[0-9]*|MOTOR_COIL[0-9]*)"
    r"(?:$|[^A-Za-z0-9])",
    re.IGNORECASE,
)


_TIER_OVERRIDE_MAP: Dict[str, NetSpeedTier] = {
    "high_speed": NetSpeedTier.HIGH_SPEED,
    "hs": NetSpeedTier.HIGH_SPEED,
    "high-speed": NetSpeedTier.HIGH_SPEED,
    "uhs": NetSpeedTier.HIGH_SPEED,
    "usb3": NetSpeedTier.HIGH_SPEED,
    "usb2_hs": NetSpeedTier.HIGH_SPEED,
    "standard": NetSpeedTier.STANDARD,
    "std": NetSpeedTier.STANDARD,
    "low_speed": NetSpeedTier.STANDARD,
    "ls": NetSpeedTier.STANDARD,
    "usb2_fs": NetSpeedTier.STANDARD,
    "usb_fs": NetSpeedTier.STANDARD,
    "usb2_ls": NetSpeedTier.STANDARD,
    "static_or_coil": NetSpeedTier.STATIC_OR_COIL,
    "static_dc": NetSpeedTier.STATIC_OR_COIL,
    "static": NetSpeedTier.STATIC_OR_COIL,
    "dc": NetSpeedTier.STATIC_OR_COIL,
    "coil": NetSpeedTier.STATIC_OR_COIL,
}


def _parse_speed_tier_override(value: Optional[str]) -> Optional[NetSpeedTier]:
    if not value:
        return None
    norm = value.strip().lower().replace(" ", "_")
    return _TIER_OVERRIDE_MAP.get(norm)


def classify_net_speed_tier(
    net: Optional[str],
    net_speed_tiers: Optional[Dict[str, str]] = None,
    netclass: Optional[str] = None,
    diff_nets: Optional[Set[str]] = None,
) -> NetSpeedTier:
    """Classify net into 3-tier NetSpeedTier with explicit overrides and fail-closed defaults.

    - Unclassified USB (e.g. USB_DP / USB_D_P) stays HIGH_SPEED unless explicitly
      marked USB2_FS / STANDARD in manifest or netclass.
    - LED* stays STANDARD (never STATIC_OR_COIL, since LEDs can be PWM/WS2812)
      unless explicitly marked static DC in manifest.
    - Only explicit STATIC_OR_COIL (manifest/netclass or pure coil net) yields
      STATIC_OR_COIL.
    """
    if not net:
        return NetSpeedTier.STANDARD
    n = net.strip()
    if net_speed_tiers:
        for key in (n, n.upper(), n.lower()):
            if key in net_speed_tiers:
                override = _parse_speed_tier_override(net_speed_tiers[key])
                if override is not None:
                    return override
    if netclass:
        override = _parse_speed_tier_override(netclass)
        if override is not None:
            return override
    if _COIL_NET_RE.search(n):
        return NetSpeedTier.STATIC_OR_COIL
    if diff_nets and n in diff_nets:
        return NetSpeedTier.HIGH_SPEED
    if not is_ground_net(n) and HIGH_SPEED_NET_RE.search(n):
        return NetSpeedTier.HIGH_SPEED
    return NetSpeedTier.STANDARD


STRICT_SKEW_RE = re.compile(
    r"(?:USB3|USB_3|USB-3|SS[TXRX]|PCIE|HDMI|SATA|MIPI|DDR)",
    re.IGNORECASE,
)


POWER_GND_RE = re.compile(
    r"^(?:GND|AGND|DGND|PGND|SGND|VSS|VCC|VDD|VBAT|VBUS|PWR|POWER|"
    r"\+?\d+V\d*|\+?\d+\.\d+V|AVDD|DVDD|AVCC|DVCC|VPP|VEE|VREF|VIN|VOUT)"
    r"(?:$|[_A-Z0-9])",
    re.IGNORECASE,
)


SEVERITY_RANK = {"ERROR": 0, "WARN": 1, "INFO": 2}


@dataclass(frozen=True)
class _P2TrackSegment:
    x1: float
    y1: float
    x2: float
    y2: float
    width_mm: float
    layer: str
    net: str

    @property
    def length_mm(self) -> float:
        return math.hypot(self.x2 - self.x1, self.y2 - self.y1)


@dataclass(frozen=True)
class _P2Pad:
    x: float
    y: float
    layer: str
    net: str
    layers: Tuple[str, ...] = ()

    def on_layer(self, layer: str) -> bool:
        if self.layers:
            return layer in self.layers or "ALL" in self.layers or "*" in self.layers
        return self.layer == layer or self.layer.upper() in ("ALL", "MULTI", "*")


@dataclass(frozen=True)
class _P2Via:
    x: float
    y: float
    net: str
    drill_mm: float = 0.2
    diameter_mm: float = 0.45
    layer_span: str = "through"
    start_layer: str = ""
    end_layer: str = ""
    antipad_mm: Optional[float] = None
    antipad_explicit: bool = False
    has_nfp: Optional[bool] = None
    via_fill: str = ""
    backdrill_depth_mm: Optional[float] = None


@dataclass(frozen=True)
class _P2DiffPair:
    pos_net: str
    neg_net: str
    name: str = ""
    interface: str = ""
    speed_tier: str = ""
    width_mm: Optional[float] = None
    spacing_mm: Optional[float] = None
    data_rate_gbps: Optional[float] = None
    bus_group: str = ""


@dataclass(frozen=True)
class _P2StackupLayer:
    name: str
    z_mm: Optional[float] = None
    thickness_mm: float = 0.0
    dielectric_below_mm: float = 0.0
    er: Optional[float] = None
    layer_type: str = "copper"


@dataclass
class _P2BoardData:
    tracks: List[_P2TrackSegment] = field(default_factory=list)
    pads: List[_P2Pad] = field(default_factory=list)
    vias: List[_P2Via] = field(default_factory=list)
    diff_pairs: List[_P2DiffPair] = field(default_factory=list)
    stackup: List[_P2StackupLayer] = field(default_factory=list)
    pours_nets: Set[str] = field(default_factory=set)
    clock_nets: Set[str] = field(default_factory=set)
    hs_nets: Set[str] = field(default_factory=set)
    rf_nets: Set[str] = field(default_factory=set)
    net_speed_tiers: Dict[str, str] = field(default_factory=dict)


@dataclass
class _P2SIConfig:
    # Check 1: inter_net_crosstalk_spacing
    min_parallel_len_mm: float = 3.0
    pad_fanout_excl_mm: float = 1.5
    parallel_angle_deg: float = 15.0
    grid_cell_mm: float = 2.0
    diff_vs_clock_min_mm: float = 1.27       # 50 mil (TI SLLA414 §4.1)
    diff_vs_clock_error_mm: float = 0.762    # 30 mil
    diff_vs_clock_w_mult: float = 5.0        # 5W
    diff_vs_other_min_mm: float = 0.762      # 30 mil
    diff_vs_other_w_mult: float = 5.0        # 5W
    diff_vs_other_error_w_mult: float = 3.0  # 3W
    se_hs_3w_mult: float = 3.0               # 3W center-to-center => gap >= 2W

    # Check 2: via_stub_length
    stub_warn_mm: float = 0.381              # 15 mil (TI SLLA414 §4.5-4.6)
    stub_error_mm: float = 0.762             # 30 mil
    default_er_eff: float = 4.2
    via_connect_tol_mm: float = 0.05

    # Check 3: diff_pair_local_skew
    local_skew_max_mm: Optional[float] = None
    local_skew_hs_mm: float = 0.50           # USB3/PCIe/HDMI/SATA/MIPI/DDR
    local_skew_generic_mm: float = 2.50      # USB2/generic
    local_skew_sample_step_mm: float = 2.0
    endpoint_snap_mm: float = 0.05

    # Reporting
    report_info: bool = False


@dataclass(frozen=True)
class _P2Finding:
    check: str
    severity: str
    message: str
    nets: Tuple[str, ...] = ()
    layer: str = ""
    coord_mm: Optional[Tuple[float, float]] = None
    metrics: Dict[str, Any] = field(default_factory=dict)
    recommendation: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return {
            "check": self.check,
            "severity": self.severity,
            "message": self.message,
            "nets": list(self.nets),
            "layer": self.layer,
            "coord_mm": (
                [round(self.coord_mm[0], 4), round(self.coord_mm[1], 4)]
                if self.coord_mm is not None
                else None
            ),
            "metrics": self.metrics,
            "recommendation": self.recommendation,
        }


@dataclass
class _P2SIReport:
    findings: List[_P2Finding]
    checks_run: List[str]

    @property
    def summary(self) -> Dict[str, int]:
        counts = {"ERROR": 0, "WARN": 0, "INFO": 0}
        for f in self.findings:
            if f.severity in counts:
                counts[f.severity] += 1
        counts["TOTAL"] = len(self.findings)
        return counts

    def to_dict(self) -> Dict[str, Any]:
        return {
            "checks_run": list(self.checks_run),
            "summary": self.summary,
            "findings": [f.to_dict() for f in self.findings],
        }


def _is_power_or_gnd_net(net: str, board: _P2BoardData) -> bool:
    if not net:
        return True
    if net in board.pours_nets:
        return True
    return bool(POWER_GND_RE.match(net.strip()))


def _is_clock_or_periodic_net(net: str, board: _P2BoardData) -> bool:
    if net in board.clock_nets:
        return True
    return bool(CLOCK_PERIODIC_RE.search(net))


def _diff_pair_map(board: _P2BoardData) -> Dict[str, int]:
    mapping: Dict[str, int] = {}
    for idx, dp in enumerate(board.diff_pairs):
        mapping[dp.pos_net] = idx
        mapping[dp.neg_net] = idx
    return mapping


def _is_hs_or_rf_or_clock_net(net: str, board: _P2BoardData, dp_map: Dict[str, int]) -> bool:
    if net in dp_map:
        return True
    if net in board.clock_nets or net in board.hs_nets or net in board.rf_nets:
        return True
    return bool(HIGH_SPEED_NET_RE.search(net))


ALL_CHECKS: Tuple[str, ...] = (
    "reference_plane_split_crossing",
    "ref_plane_transition_return",
    "plane_edge_clearance",
    "antipad_slot_crossing",
    "via_antipad_grazing",
    "ac_coupling_cap_pad_void_and_placement",
    "diff_pair_via_antipad_and_nfp",
    "ddr4_reference_plane_net_check",
    "dcdc_inductor_copper_keepout",
    "dcdc_hot_loop_l2_gnd_and_cin_vias",
    "inter_net_crosstalk_spacing",
    "inter_layer_broadside_crosstalk",
    "via_stub_length",
    "diff_pair_local_skew",
    "diff_pair_uncoupled",
    "diff_pair_coupling_loose",
    "diff_pair_via_asymmetry",
    "diff_pair_breakout_and_meander_5w",
    "diff_pair_inter_pair_skew",
    "esd_tvs_path_via_and_stub",
    "isolation_barrier_and_hv_clearance",
    "kelvin_sense_noise_crossing",
    "fiber_weave_skew_risk",
)


@dataclass(frozen=True)
class Finding:
    check: str
    severity: str  # ERROR, WARN, INFO
    net: str
    layer: str
    message: str
    coords_mm: List[List[float]] = field(default_factory=list)
    details: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "check": self.check,
            "severity": self.severity,
            "net": self.net,
            "layer": self.layer,
            "message": self.message,
            "coords_mm": self.coords_mm,
            "details": self.details,
        }


@dataclass
class SIConfig:
    # Part 1: Return path & reference plane
    sample_step_mm: float = 0.25
    stitching_cap_radius_mm: float = 2.54
    return_via_warn_mm: float = 2.54
    return_via_error_mm: float = 5.08
    diff_via_pair_max_mm: float = 2.5
    void_gap_width_mult: float = 1.5
    edge_clearance_mm: float = 0.5
    edge_h_mult: float = 3.0
    edge_error_mm: float = 0.25
    default_h_mm: float = 0.18
    antipad_cluster_gap_mm: float = 0.05
    antipad_trace_proximity_mm: float = 0.15
    antipad_cluster_warn_count: int = 3
    antipad_cluster_error_count: int = 4
    antipad_graze_mm: float = 0.48
    antipad_graze_error_mm: float = 0.35
    merged_antipad_pair_max_mm: float = 1.05
    merged_antipad_graze_mm: float = 0.65
    twenty_h_mult: float = 20.0
    twenty_h_max_inset_mm: float = 1.0

    # Part 2: Crosstalk, via stub, local skew
    min_parallel_len_mm: float = 3.0
    pad_fanout_excl_mm: float = 1.5
    parallel_angle_deg: float = 15.0
    grid_cell_mm: float = 2.0
    diff_vs_clock_min_mm: float = 1.27
    diff_vs_clock_error_mm: float = 0.762
    diff_vs_clock_w_mult: float = 5.0
    diff_vs_other_min_mm: float = 0.762
    diff_vs_other_w_mult: float = 5.0
    diff_vs_other_error_w_mult: float = 3.0
    se_hs_3w_mult: float = 3.0
    stub_warn_mm: float = 0.381
    stub_error_mm: float = 0.762
    default_er_eff: float = 4.2
    via_connect_tol_mm: float = 0.05
    local_skew_max_mm: Optional[float] = None
    local_skew_hs_mm: float = 0.50
    local_skew_generic_mm: float = 2.50
    local_skew_sample_step_mm: float = 2.0
    endpoint_snap_mm: float = 0.05

    # Part 3: ESD/TVS, Isolation/HV, Kelvin sense, Fiber weave
    tvs_stub_warn_mm: float = 2.0
    tvs_stub_error_mm: float = 5.0
    kelvin_sw_clearance_mm: float = 1.0
    fiber_weave_min_len_mm: float = 50.0
    fiber_weave_uhs_min_len_mm: float = 25.0
    fiber_weave_min_ratio: float = 0.90
    fiber_weave_ortho_tol_deg: float = 2.0
    fiber_weave_panel_rotation_min_deg: float = 7.0

    # Part 4: Diff-pair coupling & via symmetry
    diff_pair_sample_step_mm: float = 0.25
    diff_pair_fanout_excl_mm: float = 1.0
    diff_pair_min_len_mm: float = 3.0
    diff_pair_default_sep_mm: float = 0.75
    diff_pair_coupled_ratio_error: float = 0.70
    diff_pair_coupled_ratio_warn: float = 0.85
    diff_pair_body_max_sep_error_mm: float = 1.50
    diff_pair_body_max_sep_warn_mm: float = 0.85
    diff_pair_uncoupled_len_error_mm: float = 4.0
    diff_pair_via_dist_warn_mm: float = 1.0
    diff_pair_via_dist_error_mm: float = 2.0

    # General
    report_info: bool = False
    enabled_checks: Tuple[str, ...] = ALL_CHECKS
