#!/usr/bin/env python3
"""EDA-agnostic schematic & pre-layout/post-placement topology audit script.

Zero third-party dependencies (Python 3 standard library only). Reads an
exported JSON snapshot:
  {
    "sch_components": [...],
    "sch_pins": [...],
    "sch_wires": [...],          # optional
    "netlist": {...} | [...],
    "pcb_components": [...],     # optional (omit for schematic-only runs)
    "pcb_pads": [...]            # optional (omit for schematic-only runs)
  }

Runs five deterministic schematic & placement-proximity checks:
1. decoupling_proximity   -- IC power pins have local shunt decoupling caps (C* to GND)
                             with schematic/wire proximity and PCB pad-to-pad distance checks
2. crystal_load_caps      -- X*/Y* crystals have symmetric load caps to GND (value + PCB <= 5.0 mm)
3. rf_matching_network    -- Matching elements between RF pins and antenna/connector (PCB hop <= 3.0 mm)
4. usb_cc_and_esd_order   -- USB-C CC1/CC2 5.1 kOhm Rd pull-downs + ESD/TVS placed between connector and IC
5. dcdc_local_loop        -- Switching regulators with SW/BST/BOOT/FB: local BST cap (<= 3.0 mm) & FB divider proximity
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

ALL_CHECKS = (
    "decoupling_proximity",
    "crystal_load_caps",
    "rf_matching_network",
    "usb_cc_and_esd_order",
    "dcdc_local_loop",
    "sch_erc_floating_and_single_pin",
    "sch_power_rail_conflict_and_net_typo",
    "sch_pullup_i2c_reset_straps",
    "sch_chassis_shield_bond",
    "sch_hs_ac_coupling_and_series_term",
)

CHECK_GROUPS: dict[str, tuple[str, ...]] = {
    "all": ALL_CHECKS,
    "p0": (
        "sch_erc_floating_and_single_pin",
        "sch_power_rail_conflict_and_net_typo",
        "usb_cc_and_esd_order",
    ),
    "p1": (
        "sch_pullup_i2c_reset_straps",
        "decoupling_proximity",
        "dcdc_local_loop",
        "sch_chassis_shield_bond",
        "sch_hs_ac_coupling_and_series_term",
    ),
    "legacy": (
        "decoupling_proximity",
        "crystal_load_caps",
        "rf_matching_network",
        "usb_cc_and_esd_order",
        "dcdc_local_loop",
    ),
}

GND_NET_RE = re.compile(
    r"^(?:[ADPSC]|CHASSIS|SHIELD|POWER|EARTH)?_?(?:GND|VSS|AGND|DGND|PGND|SGND)\d*(?:[_-].*)?$",
    re.IGNORECASE,
)
IC_REF_RE = re.compile(r"^(?:U|IC)\d+", re.IGNORECASE)
CAP_REF_RE = re.compile(r"^C(?:\d+|_)", re.IGNORECASE)
RES_REF_RE = re.compile(r"^R(?:\d+|_)", re.IGNORECASE)
IND_REF_RE = re.compile(r"^L(?:\d+|_)", re.IGNORECASE)
XTAL_REF_RE = re.compile(r"^(?:X|Y)\d+", re.IGNORECASE)
CONN_REF_RE = re.compile(r"^(?:J|CN|CON|USB|P)\d+", re.IGNORECASE)
ANT_REF_RE = re.compile(r"^(?:ANT|AE|A)\d*", re.IGNORECASE)

POWER_PIN_NAME_RE = re.compile(
    r"^(?:VDD|VCC|AVDD|DVDD|PVDD|CVDD|VBUS|VIN|VSYS|VBAT|VDDIO|VDDA|VDDD|DEC\d*|\+?\d+V\d*)(?:[_-].*)?$",
    re.IGNORECASE,
)
POWER_NET_NAME_RE = re.compile(
    r"^(?:[+-]?\d+V\d*(?:[_-].*)?|[+-]?V(?:BUS|BAT|CC|DD|DDA|DDD|IN|OUT|SYS|REG|CORE|IO|REF|PWR)\d*(?:[_-].*)?|(?:AVDD|DVDD|PVDD|CVDD)\d*(?:[_-].*)?)$",
    re.IGNORECASE,
)
RF_PIN_RE = re.compile(r"(?:^|[_-])(?:RF|ANT|RFIO|RFO|RFI|TX_RF|RX_RF)(?:$|[_-]|[0-9])", re.IGNORECASE)
ANT_VALUE_RE = re.compile(r"(?:ANT|ANTENNA|2\.4G|U\.FL|IPEX|SMA|COAX)", re.IGNORECASE)
CC_NET_RE = re.compile(r"(?:^|[_-])CC[12](?:$|[_-])", re.IGNORECASE)
DFP_CC_NET_RE = re.compile(
    r"(?:^|[_-])(?:DN\d+|DFP|DOWNSTREAM|HOST|SRC|SOURCE)(?:$|[_-])",
    re.IGNORECASE,
)
DRP_CC_NET_RE = re.compile(
    r"(?:^|[_-])(?:DRP|DUAL)(?:$|[_-])",
    re.IGNORECASE,
)
USB_SIG_NET_RE = re.compile(
    r"(?:USB|D_?[PNM]|DP|DM|SSTX|SSRX|TX[12][PNM]|RX[12][PNM]|CC[12])",
    re.IGNORECASE,
)
TVS_VALUE_RE = re.compile(r"(?:ESD|TVS|USBLC|SRV05|TPD\d|TPD|PESD|RCLAMP|SMBJ|SMAJ|PTVS|CDSOT|EZD)", re.IGNORECASE)
MIL_TO_MM = 0.0254

SW_PIN_RE = re.compile(r"^(?:SW|LX|PHASE)\d*$", re.IGNORECASE)
BST_PIN_RE = re.compile(r"^(?:BST|BOOT|CBST|CBOOT)\d*$", re.IGNORECASE)
FB_PIN_RE = re.compile(r"^(?:FB|VFB|FEEDBACK)\d*$", re.IGNORECASE)
VIN_PIN_RE = re.compile(r"^(?:VIN|PVIN|AVIN|VSYS)\d*$", re.IGNORECASE)
VOUT_PIN_RE = re.compile(r"^(?:VOUT|OUT)\d*$", re.IGNORECASE)
CMC_REF_RE = re.compile(r"^(?:FL|CM|CMC|FB)\d+", re.IGNORECASE)
CMC_TEXT_RE = re.compile(r"(?:CMC|CHOKE|COMMON[_\-\s]*MODE|CM[_\-\s]*FILTER)", re.IGNORECASE)

CRITICAL_RESET_EN_PIN_RE = re.compile(
    r"^(?:~|/|!)?(?:N?RST|N?RESET|RST_N|RESET_N|EN|ENABLE|N?POR|POR_N)\d*$",
    re.IGNORECASE,
)
TP_FID_MH_REF_RE = re.compile(r"^(?:TP|FID|H|MH)\d*", re.IGNORECASE)
NC_NET_RE = re.compile(r"^(?:NC|N/C|DNC|NO_?CONNECT|UNCONNECTED)(?:$|[_-]\d*)", re.IGNORECASE)
AUTO_NET_RE = re.compile(r"^(?:Net-\(|\$N|unconnected-)", re.IGNORECASE)
I2C_NET_RE = re.compile(r"(?:^|[_-])(?:I2C\d*[_-]?(?:SCL|SDA)|SCL\d*|SDA\d*)(?:$|[_-])", re.IGNORECASE)
RESET_NET_RE = re.compile(r"(?:^|[_-])(?:~|/|!)?(?:N?RST|N?RESET|RST_N|RESET_N)(?:$|[_-]\d*)", re.IGNORECASE)
SUPERVISOR_TEXT_RE = re.compile(
    r"(?:SUPERVISOR|RESET|WATCHDOG|TPS38\d*|MIC8\d*|MAX809|MAX810|APX809|STM6\d*)",
    re.IGNORECASE,
)
LDO_TEXT_RE = re.compile(
    r"(?:\bLDO\b|AMS1117|LM1117|AP2112|MCP1700|ME6211|XC6206|RT9193|TLV755|LP2985|LD39\d*)",
    re.IGNORECASE,
)
CHASSIS_NET_RE = re.compile(r"(?:CHASSIS|SHIELD|EARTH)", re.IGNORECASE)
USB_C_TEXT_RE = re.compile(r"(?:USB[_\-\s]*C|TYPE[_\-\s]*C|USBC)", re.IGNORECASE)
VBUS_NET_RE = re.compile(r"(?:^|[_-])VBUS\d*(?:$|[_-])", re.IGNORECASE)
TVS_OR_OVP_TEXT_RE = re.compile(
    r"(?:TVS|OVP|ESD|DIODE|SCHOTTKY|SMBJ|SMAJ|PESD|RCLAMP|USBLC|SRV05|TPD\d*)",
    re.IGNORECASE,
)
DIODE_REF_RE = re.compile(r"^(?:D|ZD|TVS|ESD|OVP)\d*", re.IGNORECASE)
HS_TX_NET_RE = re.compile(
    r"^(.*?)(?:USB3?[_-]?SSTX|SSTX|PCIE?[_-]?PET|PET|SATA[_-]?TX|USB[_-]?TX|TX)(\d*)[_-]?([PN])(?:$|([_-].*))",
    re.IGNORECASE,
)

_UNIT_MULT = {
    "p": 1e-12,
    "n": 1e-9,
    "u": 1e-6,
    "m": 1e-3,
    "": 1.0,
}


@dataclass(frozen=True)
class SchComponent:
    ref: str
    value: str = ""
    footprint: str = ""
    kind: str = ""
    x: float | None = None
    y: float | None = None
    page: str = ""
    role: str = ""
    vref: float | None = None


@dataclass(frozen=True)
class SchPin:
    comp: str
    num: str
    name: str
    net: str
    x: float | None = None
    y: float | None = None
    page: str = ""
    pin_type: str = ""
    no_connect: bool = False


@dataclass(frozen=True)
class SchWire:
    sx: float
    sy: float
    ex: float
    ey: float
    net: str = ""
    page: str = ""


@dataclass(frozen=True)
class PcbComponent:
    ref: str
    x: float
    y: float
    layer: str = "1"


@dataclass(frozen=True)
class PcbPad:
    comp: str
    num: str
    net: str
    x: float
    y: float
    layer: str = "1"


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
    decap_warn_mm: float = 2.0
    decap_error_mm: float = 3.5
    decap_sch_warn: float = 80.0
    crystal_cap_max_mm: float = 5.0
    rf_hop_max_mm: float = 3.0
    esd_max_mm: float = 5.0
    bst_max_mm: float = 3.0
    fb_max_mm: float = 4.0
    cin_max_mm: float = 3.0
    rd_nominal_ohm: float = 5100.0
    rd_tol_ratio: float = 0.10
    rp_tol_ratio: float = 0.10
    require_dfp_rp: bool = False
    fb_vout_tol_ratio: float = 0.05
    units: str = "auto"
    report_info: bool = False
    enabled_checks: tuple[str, ...] = ALL_CHECKS
    rules_manifest: dict[str, Any] | None = None


def _to_float(val: Any) -> float | None:
    if val is None or isinstance(val, bool):
        return None
    try:
        num = float(val)
        return num if math.isfinite(num) else None
    except (TypeError, ValueError):
        return None


def _first(obj: dict[str, Any], keys: tuple[str, ...], default: Any = None) -> Any:
    for k in keys:
        if k in obj and obj[k] is not None:
            return obj[k]
    return default


def is_gnd_net(net: str) -> bool:
    return bool(GND_NET_RE.match(net.strip()))


def is_power_net(net: str) -> bool:
    name = net.strip()
    if is_gnd_net(name):
        return False
    return bool(POWER_NET_NAME_RE.match(name))


def load_rules_manifest(path: str | Path) -> dict[str, Any]:
    p = Path(path)
    data = json.loads(p.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Rules manifest must be a JSON object: {path}")
    return data


def _normalize_usb_role(raw_role: str | None) -> str | None:
    if not raw_role:
        return None
    r = raw_role.strip().upper()
    if r in ("DFP", "SOURCE", "SRC", "HOST"):
        return "DFP"
    if r in ("UFP", "SINK", "SNK", "DEVICE"):
        return "UFP"
    if r in ("DRP", "DUAL", "DUAL_ROLE"):
        return "DRP"
    return None


def _manifest_usb_port_role(
    net: str,
    members: set[str],
    manifest: dict[str, Any] | None,
) -> str | None:
    if not isinstance(manifest, dict):
        return None
    usb_ports = manifest.get("usb_ports")
    if not isinstance(usb_ports, dict):
        return None
    net_upper = net.strip().upper()
    # 1. Exact/glob match against connector refs in members or port entries with "nets"
    for key, val in usb_ports.items():
        key_str = str(key).strip()
        if not key_str:
            continue
        if isinstance(val, str):
            role = _normalize_usb_role(val)
            nets_list: list[str] = []
        elif isinstance(val, dict):
            role = _normalize_usb_role(str(val.get("role") or ""))
            raw_nets = val.get("nets")
            nets_list = [str(n).strip() for n in raw_nets if str(n).strip()] if isinstance(raw_nets, list) else []
        else:
            continue
        if role is None:
            continue
        if any(fnmatch.fnmatchcase(m.upper(), key_str.upper()) for m in members):
            return role
        if fnmatch.fnmatchcase(net_upper, key_str.upper()):
            return role
        if any(fnmatch.fnmatchcase(net_upper, pat.upper()) for pat in nets_list):
            return role
    return None


def _infer_usb_port_role(
    net: str,
    members: set[str],
    data: DesignData,
    cfg: CheckConfig,
) -> tuple[str, str]:
    """Return (role, source) where role is 'DFP', 'UFP', or 'DRP'."""
    manifest_role = _manifest_usb_port_role(net, members, cfg.rules_manifest)
    if manifest_role is not None:
        return manifest_role, "rules_manifest"

    for r in sorted(members):
        comp = data.sch_comps.get(r)
        if comp:
            comp_role = _normalize_usb_role(comp.role)
            if comp_role is not None:
                return comp_role, f"component_role:{r}"

    if DFP_CC_NET_RE.search(net):
        return "DFP", "inferred:net_name"
    if DRP_CC_NET_RE.search(net):
        return "DRP", "inferred:net_name"

    has_pullup = any(
        _is_res(data.sch_comps.get(r), r) and any(is_power_net(rn) for rn in data.nets_by_comp.get(r, set()))
        for r in members
    )
    has_pulldown = any(
        _is_res(data.sch_comps.get(r), r) and any(is_gnd_net(rn) for rn in data.nets_by_comp.get(r, set()))
        for r in members
    )
    if has_pullup and not has_pulldown:
        return "DFP", "inferred:rp_pullup"

    return "UFP", "default"


def _detect_pcb_units(raw: dict[str, Any], requested: str = "auto") -> str:
    """Detect PCB coordinate units ('mm' or 'mil'), matching _geom heuristics."""
    if requested in ("mm", "mil"):
        return requested
    explicit = str(
        raw.get("units") or raw.get("unit") or raw.get("pcb_units") or raw.get("pcbUnits") or ""
    ).strip().lower()
    if explicit in ("mm", "millimeter", "millimeters"):
        return "mm"
    if explicit in ("mil", "mils", "thou"):
        return "mil"

    tracks = list(raw.get("tracks") or []) + list(raw.get("lines") or [])
    widths: list[float] = []
    for t in tracks[:500]:
        if isinstance(t, dict):
            w = _to_float(_first(t, ("w", "width", "lineWidth", "line_width")))
            if w is not None and w > 0:
                widths.append(w)
    vias = raw.get("vias") or []
    via_ds: list[float] = []
    for v in vias[:200]:
        if isinstance(v, dict):
            d = _to_float(_first(v, ("od", "d", "diameter", "outerDiameter", "outer_diameter")))
            if d is not None and d > 0:
                via_ds.append(d)

    if widths:
        if statistics.median(widths) >= 2.5:
            return "mil"
        if via_ds and statistics.median(via_ds) >= 8.0:
            return "mil"
        return "mm"
    if via_ds:
        return "mil" if statistics.median(via_ds) >= 8.0 else "mm"

    coords: list[float] = []
    for key in ("pcb_components", "pcbComponents", "pcb_pads", "pcbPads"):
        for item in (raw.get(key) or [])[:500]:
            if isinstance(item, dict):
                x = _to_float(_first(item, ("x", "cx", "posX")))
                y = _to_float(_first(item, ("y", "cy", "posY")))
                if x is not None:
                    coords.append(abs(x))
                if y is not None:
                    coords.append(abs(y))
    if coords and max(coords) >= 500.0:
        return "mil"
    return "mm"


def parse_capacitance_pf(value: str) -> float | None:
    if not value:
        return None
    s = value.strip().replace("μ", "u").replace("µ", "u")
    # European infix notation (e.g., 4p7, 2n2, 1u0, 4u7, 100n, 10pF, 4n7F)
    m_euro = re.match(r"^(\d+)([pnum])(\d*)\s*f?(?=$|\s|[^a-zA-Z])", s, re.IGNORECASE)
    if m_euro:
        whole, prefix_raw, frac = m_euro.groups()
        prefix = prefix_raw.lower()
        num = float(f"{whole}.{frac}") if frac else float(whole)
        return num * _UNIT_MULT[prefix] * 1e12
    # Standard decimal notation (e.g., 4.7pF, 0.1uF, 2.2 nF, 10F)
    m = re.match(r"^(\d+(?:\.\d+)?)\s*([pnum]?)\s*f?(?=$|\s|[^a-zA-Z])", s, re.IGNORECASE)
    if not m:
        return None
    num = float(m.group(1))
    prefix = m.group(2).lower()
    if prefix not in ("p", "n", "u", "m"):
        if not re.search(r"f(?=$|\s|[^a-zA-Z])", s, re.IGNORECASE):
            return None
        prefix = ""
    return num * _UNIT_MULT[prefix] * 1e12


def parse_resistance_ohm(value: str) -> float | None:
    if not value:
        return None
    s = value.strip().replace("Ω", "").replace("ohm", "").replace("OHM", "").replace("ohms", "").strip()
    m_short = re.match(r"^(\d+)([rRkKmM])(\d+)$", s)
    if m_short:
        whole, unit, frac = m_short.groups()
        mult = 1e6 if unit == "M" else (1e3 if unit.lower() == "k" else 1.0)
        return float(f"{whole}.{frac}") * mult
    m = re.match(r"^(\d+(?:\.\d+)?)\s*(meg|[kKrRmM]?)$", s)
    if not m:
        return None
    num = float(m.group(1))
    unit = m.group(2)
    if unit.lower() == "meg" or unit == "M":
        mult = 1e6
    elif unit.lower() == "k":
        mult = 1e3
    elif unit.lower() in ("r", ""):
        mult = 1.0
    elif unit == "m":
        mult = 1e-3
    else:
        return None
    return num * mult


def _dist2d(x1: float | None, y1: float | None, x2: float | None, y2: float | None) -> float | None:
    if x1 is None or y1 is None or x2 is None or y2 is None:
        return None
    return math.hypot(x2 - x1, y2 - y1)


def _round_pt(x: float, y: float) -> list[float]:
    return [round(x, 3), round(y, 3)]


def _is_cap(comp: SchComponent | None, ref: str) -> bool:
    return (comp is not None and comp.kind.lower() in ("cap", "capacitor", "c")) or bool(CAP_REF_RE.match(ref))


def _is_res(comp: SchComponent | None, ref: str) -> bool:
    return (comp is not None and comp.kind.lower() in ("res", "resistor", "r")) or bool(RES_REF_RE.match(ref))


def _is_ind(comp: SchComponent | None, ref: str) -> bool:
    return (comp is not None and comp.kind.lower() in ("ind", "inductor", "l", "fb")) or bool(IND_REF_RE.match(ref))


def _is_ic(comp: SchComponent | None, ref: str) -> bool:
    return (comp is not None and comp.kind.lower() in ("ic", "mcu", "soc", "regulator", "pmic")) or bool(IC_REF_RE.match(ref))


def _is_xtal(comp: SchComponent | None, ref: str) -> bool:
    return (comp is not None and comp.kind.lower() in ("xtal", "crystal", "oscillator")) or bool(XTAL_REF_RE.match(ref))


def _is_conn(comp: SchComponent | None, ref: str) -> bool:
    return (comp is not None and comp.kind.lower() in ("conn", "connector", "usb", "jack")) or bool(CONN_REF_RE.match(ref))


def _is_antenna(comp: SchComponent | None, ref: str) -> bool:
    if comp:
        if comp.kind.lower() in ("antenna", "ant") or comp.role.lower() == "antenna":
            return True
        if ANT_VALUE_RE.search(f"{comp.value} {comp.footprint}"):
            return True
    return bool(ANT_REF_RE.match(ref))


def _is_tvs(comp: SchComponent | None, ref: str) -> bool:
    if comp:
        if comp.kind.lower() in ("esd", "tvs") or comp.role.lower() in ("esd", "tvs"):
            return True
        if TVS_VALUE_RE.search(f"{comp.value} {comp.footprint}"):
            return True
    return bool(re.match(r"^(?:TVS|ESD)\d+", ref, re.IGNORECASE))


def _is_two_pin_passive(comp: SchComponent | None, ref: str) -> bool:
    return _is_cap(comp, ref) or _is_res(comp, ref) or _is_ind(comp, ref)


def _is_cmc(comp: SchComponent | None, ref: str) -> bool:
    if comp:
        if comp.kind.lower() in ("cmc", "choke", "common_mode", "filter"):
            return True
        if CMC_TEXT_RE.search(f"{comp.value} {comp.footprint}"):
            return True
    return bool(CMC_REF_RE.match(ref))


def _net_polarity(net: str) -> str | None:
    up = net.strip().upper()
    if re.search(r"(?:^|[_-])(?:DP|D_?P|TXP|RXP|TX\d*P|RX\d*P|PLUS|P)(?:$|[_-])", up):
        return "P"
    if re.search(r"(?:^|[_-])(?:DM|DN|D_?N|D_?M|TXN|RXN|TX\d*N|RX\d*N|MINUS|N|M)(?:$|[_-])", up):
        return "N"
    return None


def _is_ldo(comp: SchComponent | None, ref: str) -> bool:
    if not _is_ic(comp, ref):
        return False
    if comp is None:
        return False
    if comp.kind.lower() == "ldo":
        return True
    return bool(LDO_TEXT_RE.search(f"{comp.value} {comp.kind}"))


def _is_usbc_conn(comp: SchComponent | None, ref: str, data: DesignData) -> bool:
    if not _is_conn(comp, ref):
        return False
    if comp and USB_C_TEXT_RE.search(f"{comp.value} {comp.footprint} {comp.kind}"):
        return True
    if any(CC_NET_RE.search(n) for n in data.nets_by_comp.get(ref, set())):
        return True
    return False


def _is_vbus_protector(comp: SchComponent | None, ref: str) -> bool:
    if _is_tvs(comp, ref):
        return True
    if comp and TVS_OR_OVP_TEXT_RE.search(f"{comp.value} {comp.footprint} {comp.kind} {comp.role}"):
        return True
    return bool(DIODE_REF_RE.match(ref))


def _parse_rail_voltage(name: str) -> float | None:
    """Parse explicit rail voltage from a net or pin name (e.g. +3V3 -> 3.3, 5V -> 5.0)."""
    if not name:
        return None
    s = name.strip()
    m_infix = re.search(r"(?:^|[+_\-\s])(\d+)[vV](\d+)(?:$|[_\-\s])", s)
    if m_infix:
        whole, frac = m_infix.groups()
        val = float(f"{whole}.{frac}")
        return val if 0.1 <= val <= 100.0 else None
    m_dec = re.search(r"(?:^|[+_\-\s])(\d+(?:\.\d+)?)[vV](?:$|[_\-\s])", s)
    if m_dec:
        val = float(m_dec.group(1))
        return val if 0.1 <= val <= 100.0 else None
    return None


def _levenshtein(a: str, b: str) -> int:
    if a == b:
        return 0
    la, lb = len(a), len(b)
    if abs(la - lb) > 1:
        return 2
    if la == lb:
        diffs = sum(1 for x, y in zip(a, b) if x != y)
        return diffs
    if la > lb:
        a, b = b, a
        la, lb = lb, la
    # la + 1 == lb: check single insertion
    i = j = diffs = 0
    while i < la and j < lb:
        if a[i] == b[j]:
            i += 1
            j += 1
        else:
            diffs += 1
            if diffs > 1:
                return 2
            j += 1
    return 1


def _is_exempt_net_pair(n1: str, n2: str) -> bool:
    """Return True if two edit-distance-1 net names are an intentional pair."""
    if is_gnd_net(n1) and is_gnd_net(n2):
        return True
    u1, u2 = n1.strip().upper(), n2.strip().upper()
    if len(u1) == len(u2):
        diffs = [(idx, c1, c2) for idx, (c1, c2) in enumerate(zip(u1, u2)) if c1 != c2]
        if len(diffs) == 1:
            idx, c1, c2 = diffs[0]
            if c1.isdigit() and c2.isdigit():
                return True
            if {c1, c2} in ({"P", "N"}, {"P", "M"}, {"+", "-"}):
                return True
            # Complementary RX/TX signal pairs (e.g. DN1_RX1P vs DN1_TX1P, SSRX vs SSTX)
            if {c1, c2} == {"R", "T"} and idx + 1 < len(u1) and u1[idx + 1] == "X":
                return True
            # Complementary anode/cathode token pairs (e.g. DN1_LED_A vs DN1_LED_K)
            if (
                {c1, c2} == {"A", "K"}
                and (idx == 0 or u1[idx - 1] in "_-.")
                and (idx == len(u1) - 1 or u1[idx + 1] in "_-.")
            ):
                return True
    return False


class DesignData:
    def __init__(self, raw: dict[str, Any], units: str = "auto") -> None:
        self.pcb_units: str = _detect_pcb_units(raw, units)
        pcb_scale: float = MIL_TO_MM if self.pcb_units == "mil" else 1.0
        self.sch_comps: dict[str, SchComponent] = {}
        for item in raw.get("sch_components") or raw.get("schComponents") or []:
            if not isinstance(item, dict):
                continue
            ref = str(_first(item, ("ref", "designator", "id"), "")).strip()
            if not ref:
                continue
            self.sch_comps[ref] = SchComponent(
                ref=ref,
                value=str(_first(item, ("value", "val", "part"), "")).strip(),
                footprint=str(_first(item, ("footprint", "package", "pkg"), "")).strip(),
                kind=str(_first(item, ("kind", "type", "category"), "")).strip(),
                x=_to_float(_first(item, ("x", "cx", "posX"))),
                y=_to_float(_first(item, ("y", "cy", "posY"))),
                page=str(_first(item, ("page", "sheet"), "")).strip(),
                role=str(_first(item, ("role",), "")).strip(),
                vref=_to_float(_first(item, ("vref", "v_ref", "vRef"))),
            )

        self.isolation_barriers: list[Any] = list(raw.get("isolation_barriers") or [])

        self.sch_pins: list[SchPin] = []
        self.pins_by_comp: dict[str, list[SchPin]] = defaultdict(list)
        self.pins_by_net: dict[str, list[SchPin]] = defaultdict(list)
        self.nets_by_comp: dict[str, set[str]] = defaultdict(set)
        self.comps_by_net: dict[str, set[str]] = defaultdict(set)
        self.pin_refs_by_net: dict[str, set[tuple[str, str]]] = defaultdict(set)

        for item in raw.get("sch_pins") or raw.get("schPins") or []:
            if not isinstance(item, dict):
                continue
            comp = str(_first(item, ("comp", "ref", "designator", "component"), "")).strip()
            if not comp:
                continue
            net = str(_first(item, ("net", "netName"), "")).strip()
            num = str(_first(item, ("num", "pin", "number"), "")).strip()
            name = str(_first(item, ("name", "pinName"), "")).strip()
            raw_nc = _first(item, ("no_connect", "noConnect", "nc"), False)
            pin = SchPin(
                comp=comp,
                num=num,
                name=name,
                net=net,
                x=_to_float(_first(item, ("x", "px"))),
                y=_to_float(_first(item, ("y", "py"))),
                page=str(_first(item, ("page", "sheet"), "")).strip(),
                pin_type=str(_first(item, ("pin_type", "pinType", "electrical_type", "electricalType", "type"), "")).strip(),
                no_connect=bool(raw_nc),
            )
            self.sch_pins.append(pin)
            self.pins_by_comp[comp].append(pin)
            if net:
                self.pins_by_net[net].append(pin)
                self.nets_by_comp[comp].add(net)
                self.comps_by_net[net].add(comp)
                self.pin_refs_by_net[net].add((comp, num or name))

        raw_nl = raw.get("netlist") or {}
        self.netlist_nets: set[str] = set(self.pins_by_net.keys())
        if isinstance(raw_nl, dict):
            for net, members in raw_nl.items():
                net_s = str(net).strip()
                if not net_s:
                    continue
                self.netlist_nets.add(net_s)
                if not isinstance(members, list):
                    continue
                for m in members:
                    if isinstance(m, str):
                        parts = m.split(".", 1)
                        ref = parts[0].strip()
                        pnum = parts[1].strip() if len(parts) > 1 else ""
                    elif isinstance(m, dict):
                        ref = str(_first(m, ("comp", "ref", "designator"), "")).strip()
                        pnum = str(_first(m, ("pin", "num", "number"), "")).strip()
                    else:
                        ref, pnum = "", ""
                    if ref:
                        self.nets_by_comp[ref].add(net_s)
                        self.comps_by_net[net_s].add(ref)
                        if pnum or ref not in {pr[0] for pr in self.pin_refs_by_net[net_s]}:
                            self.pin_refs_by_net[net_s].add((ref, pnum))
        elif isinstance(raw_nl, list):
            for entry in raw_nl:
                if not isinstance(entry, dict):
                    continue
                net_s = str(_first(entry, ("net", "name"), "")).strip()
                if not net_s:
                    continue
                self.netlist_nets.add(net_s)
                for m in entry.get("nodes") or entry.get("pins") or entry.get("components") or []:
                    if isinstance(m, str):
                        parts = m.split(".", 1)
                        ref = parts[0].strip()
                        pnum = parts[1].strip() if len(parts) > 1 else ""
                    elif isinstance(m, dict):
                        ref = str(_first(m, ("comp", "ref", "designator"), "")).strip()
                        pnum = str(_first(m, ("pin", "num", "number"), "")).strip()
                    else:
                        ref, pnum = "", ""
                    if ref:
                        self.nets_by_comp[ref].add(net_s)
                        self.comps_by_net[net_s].add(ref)
                        if pnum or ref not in {pr[0] for pr in self.pin_refs_by_net[net_s]}:
                            self.pin_refs_by_net[net_s].add((ref, pnum))

        self.sch_wires: list[SchWire] = []
        for item in raw.get("sch_wires") or raw.get("schWires") or []:
            if not isinstance(item, dict):
                continue
            sx = _to_float(_first(item, ("sx", "x1", "startX")))
            sy = _to_float(_first(item, ("sy", "y1", "startY")))
            ex = _to_float(_first(item, ("ex", "x2", "endX")))
            ey = _to_float(_first(item, ("ey", "y2", "endY")))
            if sx is None or sy is None or ex is None or ey is None:
                continue
            self.sch_wires.append(
                SchWire(sx=sx, sy=sy, ex=ex, ey=ey, net=str(_first(item, ("net",), "")).strip(), page=str(_first(item, ("page", "sheet"), "")).strip())
            )

        self.pcb_comps: dict[str, PcbComponent] = {}
        for item in raw.get("pcb_components") or raw.get("pcbComponents") or []:
            if not isinstance(item, dict):
                continue
            ref = str(_first(item, ("ref", "designator", "id"), "")).strip()
            x = _to_float(_first(item, ("x", "cx", "posX")))
            y = _to_float(_first(item, ("y", "cy", "posY")))
            if ref and x is not None and y is not None:
                self.pcb_comps[ref] = PcbComponent(
                    ref=ref, x=x * pcb_scale, y=y * pcb_scale, layer=str(_first(item, ("layer",), "1")).strip()
                )

        self.pcb_pads: list[PcbPad] = []
        self.pcb_pads_by_comp: dict[str, list[PcbPad]] = defaultdict(list)
        self.pcb_pads_by_comp_net: dict[tuple[str, str], list[PcbPad]] = defaultdict(list)
        for item in raw.get("pcb_pads") or raw.get("pcbPads") or []:
            if not isinstance(item, dict):
                continue
            comp = str(_first(item, ("comp", "ref", "designator", "component"), "")).strip()
            x = _to_float(_first(item, ("x", "cx")))
            y = _to_float(_first(item, ("y", "cy")))
            if comp and x is not None and y is not None:
                net = str(_first(item, ("net",), "")).strip()
                pad = PcbPad(
                    comp=comp,
                    num=str(_first(item, ("num", "pin", "number"), "")).strip(),
                    net=net,
                    x=x * pcb_scale,
                    y=y * pcb_scale,
                    layer=str(_first(item, ("layer",), "1")).strip(),
                )
                self.pcb_pads.append(pad)
                self.pcb_pads_by_comp[comp].append(pad)
                if net:
                    self.pcb_pads_by_comp_net[(comp, net)].append(pad)

    @property
    def has_pcb_coords(self) -> bool:
        return bool(self.pcb_comps or self.pcb_pads)

    def pcb_point_for(self, comp: str, net: str | None = None, pin_num: str | None = None) -> tuple[float, float] | None:
        if pin_num:
            for p in self.pcb_pads_by_comp.get(comp, []):
                if p.num == pin_num:
                    return (p.x, p.y)
        if net:
            pads = self.pcb_pads_by_comp_net.get((comp, net), [])
            if pads:
                return (pads[0].x, pads[0].y)
        c = self.pcb_comps.get(comp)
        if c:
            return (c.x, c.y)
        pads = self.pcb_pads_by_comp.get(comp, [])
        if pads:
            return (sum(p.x for p in pads) / len(pads), sum(p.y for p in pads) / len(pads))
        return None

    def pcb_dist(
        self,
        comp_a: str,
        comp_b: str,
        net_a: str | None = None,
        net_b: str | None = None,
        pin_a: str | None = None,
        pin_b: str | None = None,
    ) -> float | None:
        pads_a = [p for p in self.pcb_pads_by_comp.get(comp_a, []) if p.num == pin_a] if pin_a else []
        if not pads_a and net_a:
            pads_a = list(self.pcb_pads_by_comp_net.get((comp_a, net_a), []))
        pads_b = [p for p in self.pcb_pads_by_comp.get(comp_b, []) if p.num == pin_b] if pin_b else []
        if not pads_b and net_b:
            pads_b = list(self.pcb_pads_by_comp_net.get((comp_b, net_b), []))
        if pads_a and pads_b:
            return min(math.hypot(pa.x - pb.x, pa.y - pb.y) for pa in pads_a for pb in pads_b)
        pa = self.pcb_point_for(comp_a, net=net_a, pin_num=pin_a)
        pb = self.pcb_point_for(comp_b, net=net_b, pin_num=pin_b)
        if pa is None or pb is None:
            return None
        return math.hypot(pa[0] - pb[0], pa[1] - pb[1])

    def sch_dist(self, comp_a: str, comp_b: str, pin_a: SchPin | None = None, pin_b: SchPin | None = None) -> float | None:
        ca = self.sch_comps.get(comp_a)
        cb = self.sch_comps.get(comp_b)
        ax = pin_a.x if (pin_a and pin_a.x is not None) else (ca.x if ca else None)
        ay = pin_a.y if (pin_a and pin_a.y is not None) else (ca.y if ca else None)
        bx = pin_b.x if (pin_b and pin_b.x is not None) else (cb.x if cb else None)
        by = pin_b.y if (pin_b and pin_b.y is not None) else (cb.y if cb else None)
        return _dist2d(ax, ay, bx, by)

    def has_direct_wire(self, net: str, x1: float | None, y1: float | None, x2: float | None, y2: float | None, tol: float = 2.5) -> bool:
        if not self.sch_wires or x1 is None or y1 is None or x2 is None or y2 is None:
            return False
        for w in self.sch_wires:
            if w.net and w.net != net:
                continue
            d1 = min(math.hypot(w.sx - x1, w.sy - y1), math.hypot(w.ex - x1, w.ey - y1))
            d2 = min(math.hypot(w.sx - x2, w.sy - y2), math.hypot(w.ex - x2, w.ey - y2))
            if d1 <= tol and d2 <= tol:
                return True
        return False

    def shunt_caps_on_net(self, net: str) -> list[str]:
        return [
            ref for ref in sorted(self.comps_by_net.get(net, set()))
            if _is_cap(self.sch_comps.get(ref), ref) and any(is_gnd_net(n) for n in self.nets_by_comp.get(ref, set()))
        ]

    def other_net_of_two_pin(self, ref: str, known_net: str) -> str | None:
        nets = [n for n in self.nets_by_comp.get(ref, set()) if n != known_net]
        return nets[0] if nets else None


# ---------------------------------------------------------------------------
# Check 1: decoupling_proximity
# ---------------------------------------------------------------------------

def check_decoupling_proximity(data: DesignData, cfg: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []
    seen_ic_pin: set[tuple[str, str, str]] = set()

    for ref, comp in sorted(data.sch_comps.items()):
        if not _is_ic(comp, ref):
            continue
        pins = data.pins_by_comp.get(ref, [])
        pwr_pins = [
            p for p in pins
            if p.net and not is_gnd_net(p.net) and (
                POWER_PIN_NAME_RE.match(p.name.strip()) or POWER_NET_NAME_RE.match(p.net.strip())
            )
        ]
        for p in pwr_pins:
            # Check every distinct power pin individually (do NOT deduplicate by (ref, net))
            pin_key = (ref, p.num or p.name, p.net)
            if pin_key in seen_ic_pin:
                continue
            seen_ic_pin.add(pin_key)

            caps = data.shunt_caps_on_net(p.net)
            if not caps:
                findings.append(
                    Finding(
                        check="decoupling_proximity",
                        severity="ERROR",
                        net=p.net,
                        layer="SCH",
                        message=(
                            f"Missing decoupling capacitor on {ref}.{p.num or p.name} ({p.name}) "
                            f"net {p.net}: no shunt C* to GND found"
                        ),
                        details={"ic": ref, "pin": p.num, "pin_name": p.name, "kind": "missing_decap"},
                    )
                )
                continue

            if data.has_pcb_coords:
                valid = [
                    (d, c)
                    for c in caps
                    if (d := data.pcb_dist(ref, c, net_a=p.net, net_b=p.net, pin_a=p.num)) is not None
                ]
                if valid:
                    nearest_d, nearest_c = min(valid, key=lambda t: t[0])
                    if nearest_d > cfg.decap_error_mm:
                        sev = "ERROR"
                    elif nearest_d > cfg.decap_warn_mm:
                        sev = "WARN"
                    else:
                        sev = ""
                    # HF vs Bulk order check: HF (<= 1.0 uF) must sit closer than bulk (>= 10 uF)
                    hf_valid: list[tuple[float, str]] = []
                    bulk_valid: list[tuple[float, str]] = []
                    for d_val, c_ref in valid:
                        c_comp = data.sch_comps.get(c_ref)
                        pf = parse_capacitance_pf(c_comp.value) if c_comp else None
                        if pf is not None:
                            if pf <= 1_000_000.0:
                                hf_valid.append((d_val, c_ref))
                            elif pf >= 10_000_000.0:
                                bulk_valid.append((d_val, c_ref))
                    if hf_valid and bulk_valid:
                        min_hf_d, min_hf_c = min(hf_valid, key=lambda t: t[0])
                        min_bulk_d, min_bulk_c = min(bulk_valid, key=lambda t: t[0])
                        if min_bulk_d < min_hf_d:
                            findings.append(
                                Finding(
                                    check="decoupling_proximity",
                                    severity="WARN",
                                    net=p.net,
                                    layer="PCB",
                                    message=(
                                        f"Bulk cap {min_bulk_c} ({min_bulk_d:.2f} mm) is closer than HF cap "
                                        f"{min_hf_c} ({min_hf_d:.2f} mm) to {ref}.{p.num or p.name} on {p.net}; "
                                        f"place HF decoupling cap closest to IC pin"
                                    ),
                                    details={
                                        "ic": ref,
                                        "pin": p.num,
                                        "pin_name": p.name,
                                        "hf_cap": min_hf_c,
                                        "hf_dist_mm": round(min_hf_d, 3),
                                        "bulk_cap": min_bulk_c,
                                        "bulk_dist_mm": round(min_bulk_d, 3),
                                        "kind": "bulk_closer_than_hf",
                                    },
                                )
                            )
                    if sev:
                        pt_ic = data.pcb_point_for(ref, net=p.net, pin_num=p.num)
                        pt_c = data.pcb_point_for(nearest_c, net=p.net)
                        coords = [_round_pt(*pt) for pt in (pt_ic, pt_c) if pt is not None]
                        findings.append(
                            Finding(
                                check="decoupling_proximity",
                                severity=sev,
                                net=p.net,
                                layer="PCB",
                                message=(
                                    f"Distant decoupling cap {nearest_c} for {ref}.{p.num or p.name} "
                                    f"net {p.net}: {nearest_d:.2f} mm "
                                    f"(WARN > {cfg.decap_warn_mm:.1f} mm, ERROR > {cfg.decap_error_mm:.1f} mm)"
                                ),
                                coords_mm=coords,
                                details={
                                    "ic": ref,
                                    "pin": p.num,
                                    "pin_name": p.name,
                                    "nearest_cap": nearest_c,
                                    "distance_mm": round(nearest_d, 3),
                                    "kind": "pcb_decap_distant",
                                },
                            )
                        )
                        continue

            sch_dists: list[tuple[float, str, bool]] = []
            for c in caps:
                c_pin = next((cp for cp in data.pins_by_comp.get(c, []) if cp.net == p.net), None)
                sd = data.sch_dist(ref, c, pin_a=p, pin_b=c_pin)
                if sd is None:
                    continue
                px = p.x if p.x is not None else comp.x
                py = p.y if p.y is not None else comp.y
                cx = c_pin.x if (c_pin and c_pin.x is not None) else (data.sch_comps[c].x if c in data.sch_comps else None)
                cy = c_pin.y if (c_pin and c_pin.y is not None) else (data.sch_comps[c].y if c in data.sch_comps else None)
                direct = data.has_direct_wire(p.net, px, py, cx, cy)
                sch_dists.append((sd, c, direct))
            if sch_dists:
                nearest_sd, nearest_sc, direct = min(sch_dists, key=lambda t: t[0])
                if not direct and nearest_sd > cfg.decap_sch_warn:
                    findings.append(
                        Finding(
                            check="decoupling_proximity",
                            severity="WARN",
                            net=p.net,
                            layer="SCH",
                            message=(
                                f"Schematic decoupling cap {nearest_sc} appears far/unwired from "
                                f"{ref}.{p.num or p.name} net {p.net} (sch_dist={nearest_sd:.1f} > {cfg.decap_sch_warn:.1f})"
                            ),
                            details={
                                "ic": ref,
                                "pin": p.num,
                                "nearest_cap": nearest_sc,
                                "sch_distance": round(nearest_sd, 2),
                                "direct_wire": direct,
                                "kind": "sch_decap_scattered",
                            },
                        )
                    )

        # LDO VOUT/OUT stability capacitor check
        if _is_ldo(comp, ref):
            for p in pins:
                if p.net and not is_gnd_net(p.net) and VOUT_PIN_RE.match(p.name.strip()):
                    if not data.shunt_caps_on_net(p.net):
                        findings.append(
                            Finding(
                                check="decoupling_proximity",
                                severity="WARN",
                                net=p.net,
                                layer="SCH",
                                message=(
                                    f"LDO {ref}.{p.num or p.name} ({p.name}) output net {p.net} "
                                    f"is missing an output stability capacitor to GND"
                                ),
                                details={"ic": ref, "pin": p.num, "pin_name": p.name, "kind": "missing_ldo_vout_cap"},
                            )
                        )

    # Multi-IC schematic-only decoupling cap count check
    if not data.has_pcb_coords:
        ics_by_pwr_net: dict[str, set[str]] = defaultdict(set)
        for ref, comp in sorted(data.sch_comps.items()):
            if not _is_ic(comp, ref):
                continue
            for p in data.pins_by_comp.get(ref, []):
                if p.net and not is_gnd_net(p.net) and (
                    POWER_PIN_NAME_RE.match(p.name.strip()) or POWER_NET_NAME_RE.match(p.net.strip())
                ):
                    ics_by_pwr_net[p.net].add(ref)
        for pnet, ic_set in sorted(ics_by_pwr_net.items()):
            if len(ic_set) >= 2:
                caps = data.shunt_caps_on_net(pnet)
                if 0 < len(caps) < len(ic_set):
                    findings.append(
                        Finding(
                            check="decoupling_proximity",
                            severity="WARN",
                            net=pnet,
                            layer="SCH",
                            message=(
                                f"Power rail {pnet} feeds {len(ic_set)} ICs ({', '.join(sorted(ic_set))}) "
                                f"but has only {len(caps)} decoupling cap(s) ({', '.join(caps)})"
                            ),
                            details={
                                "ics": sorted(ic_set),
                                "caps": caps,
                                "num_ics": len(ic_set),
                                "num_caps": len(caps),
                                "kind": "insufficient_decap_count",
                            },
                        )
                    )
    return findings


# ---------------------------------------------------------------------------
# Check 2: crystal_load_caps
# ---------------------------------------------------------------------------

def check_crystal_load_caps(data: DesignData, cfg: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []
    for ref, comp in sorted(data.sch_comps.items()):
        if not _is_xtal(comp, ref):
            continue
        sig_nets = sorted(n for n in data.nets_by_comp.get(ref, set()) if not is_gnd_net(n))
        if len(sig_nets) < 2:
            continue
        leg_caps: dict[str, list[str]] = {}
        for net in sig_nets[:2]:
            caps = data.shunt_caps_on_net(net)
            leg_caps[net] = caps
            if not caps:
                findings.append(
                    Finding(
                        check="crystal_load_caps",
                        severity="ERROR",
                        net=net,
                        layer="SCH",
                        message=f"Crystal {ref} leg net {net} is missing a load capacitor to GND",
                        details={"crystal": ref, "kind": "missing_load_cap"},
                    )
                )

        if len(leg_caps) == 2 and all(leg_caps.values()):
            n1, n2 = list(leg_caps.keys())
            c1_ref, c2_ref = leg_caps[n1][0], leg_caps[n2][0]
            c1_val = parse_capacitance_pf(data.sch_comps[c1_ref].value) if c1_ref in data.sch_comps else None
            c2_val = parse_capacitance_pf(data.sch_comps[c2_ref].value) if c2_ref in data.sch_comps else None
            if c1_val is not None and c2_val is not None and abs(c1_val - c2_val) > max(0.5, 0.05 * max(c1_val, c2_val)):
                findings.append(
                    Finding(
                        check="crystal_load_caps",
                        severity="WARN",
                        net=f"{n1}/{n2}",
                        layer="SCH",
                        message=(
                            f"Crystal {ref} load caps asymmetric: {c1_ref}={data.sch_comps[c1_ref].value} "
                            f"({c1_val:g} pF) vs {c2_ref}={data.sch_comps[c2_ref].value} ({c2_val:g} pF)"
                        ),
                        details={
                            "crystal": ref,
                            "caps": [c1_ref, c2_ref],
                            "values_pf": [c1_val, c2_val],
                            "kind": "asymmetric_load_caps",
                        },
                    )
                )

        if data.has_pcb_coords:
            for net, caps in leg_caps.items():
                for c_ref in caps:
                    d = data.pcb_dist(ref, c_ref, net_a=net, net_b=net)
                    if d is not None and d > cfg.crystal_cap_max_mm:
                        findings.append(
                            Finding(
                                check="crystal_load_caps",
                                severity="WARN",
                                net=net,
                                layer="PCB",
                                message=(
                                    f"Crystal {ref} load cap {c_ref} distance {d:.2f} mm "
                                    f"> {cfg.crystal_cap_max_mm:.1f} mm limit"
                                ),
                                details={
                                    "crystal": ref,
                                    "cap": c_ref,
                                    "distance_mm": round(d, 3),
                                    "max_mm": cfg.crystal_cap_max_mm,
                                    "kind": "pcb_load_cap_distant",
                                },
                            )
                        )
    return findings


# ---------------------------------------------------------------------------
# Check 3: rf_matching_network
# ---------------------------------------------------------------------------

def check_rf_matching_network(data: DesignData, cfg: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []
    rf_sources: list[tuple[str, str, str]] = []
    for ref, comp in sorted(data.sch_comps.items()):
        if not _is_ic(comp, ref):
            continue
        for p in data.pins_by_comp.get(ref, []):
            if p.net and not is_gnd_net(p.net) and (RF_PIN_RE.search(p.name) or RF_PIN_RE.search(p.net)):
                rf_sources.append((ref, p.name, p.net))

    for ic_ref, pin_name, start_net in rf_sources:
        visited_nets = {start_net}
        visited_parts: set[str] = set()
        queue: list[tuple[str, str, list[tuple[str, str, str]]]] = [(ic_ref, start_net, [])]
        found_chain: list[tuple[str, str, str]] | None = None
        target_ant: str | None = None

        while queue and found_chain is None:
            cur_ref, cur_net, chain = queue.pop(0)
            for nxt_ref in sorted(data.comps_by_net.get(cur_net, set())):
                if nxt_ref == cur_ref or nxt_ref in visited_parts:
                    continue
                nxt_comp = data.sch_comps.get(nxt_ref)
                if _is_antenna(nxt_comp, nxt_ref):
                    found_chain = chain + [(cur_ref, nxt_ref, cur_net)]
                    target_ant = nxt_ref
                    break
                if _is_two_pin_passive(nxt_comp, nxt_ref) and len(chain) < 6:
                    visited_parts.add(nxt_ref)
                    other = data.other_net_of_two_pin(nxt_ref, cur_net)
                    if other and not is_gnd_net(other) and other not in visited_nets:
                        visited_nets.add(other)
                        queue.append((nxt_ref, other, chain + [(cur_ref, nxt_ref, cur_net)]))
                    elif other and is_gnd_net(other):
                        if data.has_pcb_coords:
                            d = data.pcb_dist(cur_ref, nxt_ref, net_a=cur_net, net_b=cur_net)
                            if d is not None and d > cfg.rf_hop_max_mm:
                                findings.append(
                                    Finding(
                                        check="rf_matching_network",
                                        severity="WARN",
                                        net=cur_net,
                                        layer="PCB",
                                        message=(
                                            f"RF shunt matching element {nxt_ref} too far from {cur_ref} "
                                            f"on net {cur_net}: {d:.2f} mm > {cfg.rf_hop_max_mm:.1f} mm"
                                        ),
                                        details={
                                            "rf_ic": ic_ref,
                                            "from": cur_ref,
                                            "to": nxt_ref,
                                            "distance_mm": round(d, 3),
                                            "max_mm": cfg.rf_hop_max_mm,
                                            "kind": "rf_shunt_hop_distant",
                                        },
                                    )
                                )

        if found_chain is None:
            continue

        series_passives = [part for _, part, _ in found_chain if part != target_ant]
        if not series_passives:
            shunt_on_start = [
                r for r in data.comps_by_net.get(start_net, set())
                if _is_two_pin_passive(data.sch_comps.get(r), r)
            ]
            if not shunt_on_start:
                findings.append(
                    Finding(
                        check="rf_matching_network",
                        severity="WARN",
                        net=start_net,
                        layer="SCH",
                        message=(
                            f"RF path from {ic_ref}.{pin_name} to {target_ant} on {start_net} "
                            f"has no detected matching network element"
                        ),
                        details={"rf_ic": ic_ref, "antenna": target_ant, "kind": "missing_rf_matching"},
                    )
                )

        if data.has_pcb_coords:
            for prev_ref, nxt_ref, hop_net in found_chain:
                d = data.pcb_dist(prev_ref, nxt_ref, net_a=hop_net, net_b=hop_net)
                if d is not None and d > cfg.rf_hop_max_mm:
                    findings.append(
                        Finding(
                            check="rf_matching_network",
                            severity="WARN",
                            net=hop_net,
                            layer="PCB",
                            message=(
                                f"RF matching hop {prev_ref} -> {nxt_ref} on net {hop_net} "
                                f"is {d:.2f} mm > {cfg.rf_hop_max_mm:.1f} mm limit"
                            ),
                            details={
                                "rf_ic": ic_ref,
                                "antenna": target_ant,
                                "from": prev_ref,
                                "to": nxt_ref,
                                "distance_mm": round(d, 3),
                                "max_mm": cfg.rf_hop_max_mm,
                                "kind": "rf_hop_distant",
                            },
                        )
                    )
    return findings


# ---------------------------------------------------------------------------
# Check 4: usb_cc_and_esd_order
# ---------------------------------------------------------------------------

def check_usb_cc_and_esd_order(data: DesignData, cfg: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []

    # 1. Catch CC1 == CC2 shorted net on any USB-C connector
    seen_cc_short: set[tuple[str, str]] = set()
    for ref, comp in sorted(data.sch_comps.items()):
        if not _is_conn(comp, ref):
            continue
        cc1_nets = {
            p.net for p in data.pins_by_comp.get(ref, [])
            if p.net and re.match(r"^CC1$", p.name.strip(), re.IGNORECASE)
        }
        cc2_nets = {
            p.net for p in data.pins_by_comp.get(ref, [])
            if p.net and re.match(r"^CC2$", p.name.strip(), re.IGNORECASE)
        }
        for snet in sorted(cc1_nets & cc2_nets):
            seen_cc_short.add((ref, snet))
            findings.append(
                Finding(
                    check="usb_cc_and_esd_order",
                    severity="ERROR",
                    net=snet,
                    layer="SCH",
                    message=f"USB-C connector {ref} has CC1 and CC2 shorted together on net {snet}",
                    details={"connector": ref, "kind": "cc1_cc2_shorted"},
                )
            )
    # Netlist-only fallback: detect A5 and B5 of the same connector on the same net
    for net in sorted(data.netlist_nets):
        if is_gnd_net(net):
            continue
        pins_by_conn: dict[str, set[str]] = defaultdict(set)
        for comp_ref, pin_num in data.pin_refs_by_net.get(net, set()):
            if _is_conn(data.sch_comps.get(comp_ref), comp_ref):
                pins_by_conn[comp_ref].add(pin_num.strip().upper())
        for conn_ref, pnums in sorted(pins_by_conn.items()):
            if {"A5", "B5"}.issubset(pnums) and (conn_ref, net) not in seen_cc_short:
                seen_cc_short.add((conn_ref, net))
                findings.append(
                    Finding(
                        check="usb_cc_and_esd_order",
                        severity="ERROR",
                        net=net,
                        layer="SCH",
                        message=f"USB-C connector {conn_ref} has CC1 (A5) and CC2 (B5) shorted together on net {net}",
                        details={"connector": conn_ref, "kind": "cc1_cc2_shorted"},
                    )
                )

    # 2. Check VBUS TVS/OVP protection presence on USB-C connectors
    seen_vbus: set[tuple[str, str]] = set()
    for ref, comp in sorted(data.sch_comps.items()):
        if not _is_usbc_conn(comp, ref, data):
            continue
        for net in sorted(data.nets_by_comp.get(ref, set())):
            if not VBUS_NET_RE.search(net) or (ref, net) in seen_vbus:
                continue
            seen_vbus.add((ref, net))
            has_prot = any(
                m != ref and _is_vbus_protector(data.sch_comps.get(m), m)
                for m in data.comps_by_net.get(net, set())
            )
            if not has_prot:
                findings.append(
                    Finding(
                        check="usb_cc_and_esd_order",
                        severity="WARN",
                        net=net,
                        layer="SCH",
                        message=f"USB-C connector {ref} VBUS net {net} has no detected TVS/OVP/diode protection",
                        details={"connector": ref, "kind": "missing_vbus_tvs"},
                    )
                )

    # 3. CC1/CC2 Rd (UFP) and Rp (DFP) checks
    cc_nets = sorted(n for n in data.netlist_nets if CC_NET_RE.search(n))
    for net in cc_nets:
        members = data.comps_by_net.get(net, set())
        role, _role_src = _infer_usb_port_role(net, members, data, cfg)
        if not any(_is_conn(data.sch_comps.get(r), r) for r in members):
            continue
        if role == "DRP":
            continue
        if role == "DFP":
            pullups = [
                r for r in sorted(members)
                if _is_res(data.sch_comps.get(r), r) and any(is_power_net(rn) for rn in data.nets_by_comp.get(r, set()))
            ]
            if not pullups:
                if cfg.require_dfp_rp:
                    findings.append(
                        Finding(
                            check="usb_cc_and_esd_order",
                            severity="ERROR",
                            net=net,
                            layer="SCH",
                            message=f"USB-C DFP {net} is missing an Rp pull-up resistor to 5V or 3.3V",
                            details={"kind": "missing_cc_rp", "role_source": _role_src},
                        )
                    )
                continue
            ok_rp = False
            bad_rp: list[str] = []
            for r in pullups:
                val_str = data.sch_comps[r].value if r in data.sch_comps else ""
                ohms = parse_resistance_ohm(val_str)
                pwr_nets = [rn for rn in data.nets_by_comp.get(r, set()) if is_power_net(rn)]
                rail_v = next((v for rn in pwr_nets if (v := _parse_rail_voltage(rn)) is not None), None)
                if rail_v is not None and 2.8 <= rail_v <= 3.8:
                    valid_nominals = (36000.0, 12000.0, 4700.0)
                else:
                    valid_nominals = (56000.0, 22000.0, 10000.0)
                if ohms is not None:
                    if any(abs(ohms - nom) <= nom * cfg.rp_tol_ratio for nom in valid_nominals):
                        ok_rp = True
                        break
                    bad_rp.append(f"{r}={val_str}")
            if not ok_rp and bad_rp:
                findings.append(
                    Finding(
                        check="usb_cc_and_esd_order",
                        severity="ERROR",
                        net=net,
                        layer="SCH",
                        message=(
                            f"USB-C DFP {net} Rp pull-up value is outside standard USB-C tolerance "
                            f"(±{int(cfg.rp_tol_ratio * 100)}%): {', '.join(bad_rp)}"
                        ),
                        details={"kind": "wrong_cc_rp_value", "resistors": bad_rp},
                    )
                )
            continue

        pulldowns = [
            r for r in sorted(members)
            if _is_res(data.sch_comps.get(r), r) and any(is_gnd_net(rn) for rn in data.nets_by_comp.get(r, set()))
        ]
        if not pulldowns:
            findings.append(
                Finding(
                    check="usb_cc_and_esd_order",
                    severity="ERROR",
                    net=net,
                    layer="SCH",
                    message=f"USB-C {net} is missing a 5.1 kOhm Rd pull-down resistor to GND",
                    details={"kind": "missing_cc_rd"},
                )
            )
        else:
            ok_val = False
            bad_vals: list[str] = []
            for r in pulldowns:
                val_str = data.sch_comps[r].value if r in data.sch_comps else ""
                ohms = parse_resistance_ohm(val_str)
                if ohms is not None and abs(ohms - cfg.rd_nominal_ohm) <= cfg.rd_nominal_ohm * cfg.rd_tol_ratio:
                    ok_val = True
                    break
                if ohms is not None:
                    bad_vals.append(f"{r}={val_str}")
            if not ok_val and bad_vals:
                findings.append(
                    Finding(
                        check="usb_cc_and_esd_order",
                        severity="ERROR",
                        net=net,
                        layer="SCH",
                        message=(
                            f"USB-C {net} Rd pull-down value is not 5.1 kOhm (±{int(cfg.rd_tol_ratio * 100)}%): "
                            f"{', '.join(bad_vals)}"
                        ),
                        details={"kind": "wrong_cc_rd_value", "resistors": bad_vals},
                    )
                )

    if data.has_pcb_coords:
        checked_esd_far: set[tuple[str, str, str]] = set()
        checked_esd_order: set[tuple[str, str, str, str]] = set()

        def _next_nets_for_passthrough(part_ref: str, cur_net: str) -> list[str]:
            comp = data.sch_comps.get(part_ref)
            if _is_cmc(comp, part_ref):
                other_nets = sorted(
                    n for n in data.nets_by_comp.get(part_ref, set())
                    if n != cur_net and not is_gnd_net(n)
                )
                if len(other_nets) == 1:
                    return other_nets
                cur_pol = _net_polarity(cur_net)
                if cur_pol is not None:
                    matched = [n for n in other_nets if _net_polarity(n) == cur_pol]
                    if matched:
                        return matched
                return other_nets
            if _is_res(comp, part_ref) or _is_ind(comp, part_ref) or _is_cap(comp, part_ref):
                other_nets = [
                    n for n in data.nets_by_comp.get(part_ref, set())
                    if n != cur_net and not is_gnd_net(n)
                ]
                if len(other_nets) == 1:
                    return other_nets
            return []

        for net in sorted(data.netlist_nets):
            if is_gnd_net(net) or not USB_SIG_NET_RE.search(net):
                continue
            start_members = data.comps_by_net.get(net, set())
            conns = sorted(r for r in start_members if _is_conn(data.sch_comps.get(r), r))
            if not conns:
                continue
            for conn in conns:
                # BFS from (conn, net) through series resistors, CMCs/inductors, and AC coupling caps
                visited_nets: set[str] = {net}
                visited_parts: set[str] = {conn}
                queue: list[tuple[str, tuple[str, ...]]] = [(net, ())]
                found_tvses: list[tuple[str, str, tuple[str, ...]]] = []
                found_ics: list[tuple[str, str, tuple[str, ...]]] = []
                seen_tvs: set[str] = set()
                seen_ic: set[str] = set()

                while queue:
                    cur_net, via_parts = queue.pop(0)
                    for m in sorted(data.comps_by_net.get(cur_net, set())):
                        if m == conn:
                            continue
                        m_comp = data.sch_comps.get(m)
                        if _is_tvs(m_comp, m) and m not in seen_tvs:
                            seen_tvs.add(m)
                            found_tvses.append((m, cur_net, via_parts))
                        elif _is_ic(m_comp, m) and m not in seen_ic:
                            seen_ic.add(m)
                            found_ics.append((m, cur_net, via_parts))
                        elif len(via_parts) < 4 and m not in visited_parts and (
                            _is_res(m_comp, m)
                            or _is_ind(m_comp, m)
                            or _is_cap(m_comp, m)
                            or _is_cmc(m_comp, m)
                        ):
                            next_nets = _next_nets_for_passthrough(m, cur_net)
                            if next_nets:
                                visited_parts.add(m)
                                for nn in next_nets:
                                    if nn not in visited_nets:
                                        visited_nets.add(nn)
                                        queue.append((nn, via_parts + (m,)))

                if not (found_tvses and found_ics):
                    continue
                for tvs, tvs_net, tvs_via in found_tvses:
                    d_conn_tvs = data.pcb_dist(conn, tvs, net_a=net, net_b=tvs_net)
                    if d_conn_tvs is None:
                        continue
                    far_key = (net, conn, tvs)
                    if d_conn_tvs > cfg.esd_max_mm and far_key not in checked_esd_far:
                        checked_esd_far.add(far_key)
                        details_far: dict[str, Any] = {
                            "connector": conn,
                            "tvs": tvs,
                            "dist_conn_esd_mm": round(d_conn_tvs, 3),
                            "max_mm": cfg.esd_max_mm,
                            "kind": "esd_far_from_connector",
                        }
                        if tvs_via:
                            details_far["traced_via"] = list(tvs_via)
                        findings.append(
                            Finding(
                                check="usb_cc_and_esd_order",
                                severity="WARN",
                                net=net,
                                layer="PCB",
                                message=(
                                    f"ESD/TVS {tvs} is {d_conn_tvs:.2f} mm from connector {conn} "
                                    f"on net {net} (> {cfg.esd_max_mm:.1f} mm limit)"
                                ),
                                details=details_far,
                            )
                        )
                    for ic, ic_net, ic_via in found_ics:
                        order_key = (net, conn, tvs, ic)
                        if order_key in checked_esd_order:
                            continue
                        d_conn_ic = data.pcb_dist(conn, ic, net_a=net, net_b=ic_net)
                        if d_conn_ic is not None and d_conn_tvs >= d_conn_ic:
                            checked_esd_order.add(order_key)
                            details_ord: dict[str, Any] = {
                                "connector": conn,
                                "tvs": tvs,
                                "ic": ic,
                                "dist_conn_esd_mm": round(d_conn_tvs, 3),
                                "dist_conn_ic_mm": round(d_conn_ic, 3),
                                "kind": "esd_order_violation",
                            }
                            traced_via = list(dict.fromkeys(tvs_via + ic_via))
                            if traced_via:
                                details_ord["traced_via"] = traced_via
                            findings.append(
                                Finding(
                                    check="usb_cc_and_esd_order",
                                    severity="ERROR",
                                    net=net,
                                    layer="PCB",
                                    message=(
                                        f"ESD/TVS {tvs} is NOT between connector {conn} and IC {ic} "
                                        f"on net {net}: dist(conn, esd)={d_conn_tvs:.2f} mm >= "
                                        f"dist(conn, ic)={d_conn_ic:.2f} mm"
                                    ),
                                    details=details_ord,
                                )
                            )
    return findings


# ---------------------------------------------------------------------------
# Check 5: dcdc_local_loop
# ---------------------------------------------------------------------------

def check_dcdc_local_loop(data: DesignData, cfg: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []
    for ref, comp in sorted(data.sch_comps.items()):
        if not _is_ic(comp, ref):
            continue
        pins = data.pins_by_comp.get(ref, [])
        sw_pins = [p for p in pins if p.net and SW_PIN_RE.match(p.name.strip())]
        bst_pins = [p for p in pins if p.net and BST_PIN_RE.match(p.name.strip())]
        fb_pins = [p for p in pins if p.net and FB_PIN_RE.match(p.name.strip())]

        sw_nets = {p.net for p in sw_pins}

        for bp in bst_pins:
            bst_caps = [
                r for r in sorted(data.comps_by_net.get(bp.net, set()))
                if _is_cap(data.sch_comps.get(r), r) and (data.nets_by_comp.get(r, set()) & sw_nets)
            ]
            if not bst_caps:
                findings.append(
                    Finding(
                        check="dcdc_local_loop",
                        severity="ERROR",
                        net=bp.net,
                        layer="SCH",
                        message=(
                            f"Regulator {ref} bootstrap pin {bp.name} (net {bp.net}) "
                            f"is missing a bootstrap cap tied to SW ({', '.join(sorted(sw_nets)) or 'none'})"
                        ),
                        details={"regulator": ref, "pin": bp.name, "kind": "missing_bst_cap"},
                    )
                )
            elif data.has_pcb_coords:
                for c_ref in bst_caps:
                    d = data.pcb_dist(ref, c_ref, net_a=bp.net, net_b=bp.net, pin_a=bp.num)
                    if d is not None and d > cfg.bst_max_mm:
                        findings.append(
                            Finding(
                                check="dcdc_local_loop",
                                severity="WARN",
                                net=bp.net,
                                layer="PCB",
                                message=(
                                    f"Regulator {ref} bootstrap cap {c_ref} distance {d:.2f} mm "
                                    f"> {cfg.bst_max_mm:.1f} mm limit"
                                ),
                                details={
                                    "regulator": ref,
                                    "cap": c_ref,
                                    "distance_mm": round(d, 3),
                                    "max_mm": cfg.bst_max_mm,
                                    "kind": "bst_cap_distant",
                                },
                            )
                        )

        for fp in fb_pins:
            # Exempt direct FB == VOUT fixed-output regulators
            is_fixed_vout = is_power_net(fp.net) or any(
                p2.net == fp.net and VOUT_PIN_RE.match(p2.name.strip())
                for p2 in data.pins_by_net.get(fp.net, [])
            )
            fb_res = [
                r for r in sorted(data.comps_by_net.get(fp.net, set()))
                if _is_res(data.sch_comps.get(r), r)
            ]
            if not fb_res:
                if not is_fixed_vout:
                    findings.append(
                        Finding(
                            check="dcdc_local_loop",
                            severity="WARN",
                            net=fp.net,
                            layer="SCH",
                            message=f"Regulator {ref} feedback pin {fp.name} (net {fp.net}) has no detected divider resistor",
                            details={"regulator": ref, "pin": fp.name, "kind": "missing_fb_divider"},
                        )
                    )
            else:
                # Topology & Vout math validation when resistors have known second nets
                r_top_candidates: list[tuple[str, str]] = []
                r_bot_candidates: list[str] = []
                has_known_other_net = False
                for r_ref in fb_res:
                    other = data.other_net_of_two_pin(r_ref, fp.net)
                    if other is not None:
                        has_known_other_net = True
                        if is_gnd_net(other):
                            r_bot_candidates.append(r_ref)
                        elif is_power_net(other) or re.search(r"VOUT|OUT", other, re.IGNORECASE):
                            r_top_candidates.append((r_ref, other))
                if not is_fixed_vout and has_known_other_net:
                    if not (r_top_candidates and r_bot_candidates):
                        findings.append(
                            Finding(
                                check="dcdc_local_loop",
                                severity="WARN",
                                net=fp.net,
                                layer="SCH",
                                message=(
                                    f"Regulator {ref} feedback pin {fp.name} (net {fp.net}) has an incomplete "
                                    f"FB divider (requires R_top to VOUT/power and R_bot to GND)"
                                ),
                                details={
                                    "regulator": ref,
                                    "pin": fp.name,
                                    "r_top": [t[0] for t in r_top_candidates],
                                    "r_bot": r_bot_candidates,
                                    "kind": "incomplete_fb_divider",
                                },
                            )
                        )
                    else:
                        vref_map = (cfg.rules_manifest or {}).get("vref_by_ref") if isinstance(cfg.rules_manifest, dict) else None
                        vref = _to_float(vref_map.get(ref)) if isinstance(vref_map, dict) else None
                        if vref is None:
                            vref = comp.vref
                        rt_ref, top_net = r_top_candidates[0]
                        rb_ref = r_bot_candidates[0]
                        rt_ohm = parse_resistance_ohm(data.sch_comps[rt_ref].value) if rt_ref in data.sch_comps else None
                        rb_ohm = parse_resistance_ohm(data.sch_comps[rb_ref].value) if rb_ref in data.sch_comps else None
                        vout_target = _parse_rail_voltage(top_net)
                        if vref and vref > 0 and rt_ohm and rb_ohm and rb_ohm > 0 and vout_target and vout_target > 0:
                            vout_calc = vref * (1.0 + rt_ohm / rb_ohm)
                            err_ratio = abs(vout_calc - vout_target) / vout_target
                            if err_ratio > cfg.fb_vout_tol_ratio:
                                findings.append(
                                    Finding(
                                        check="dcdc_local_loop",
                                        severity="ERROR",
                                        net=fp.net,
                                        layer="SCH",
                                        message=(
                                            f"Regulator {ref} FB divider calculates Vout={vout_calc:.3f} V "
                                            f"(Vref={vref:g} V, {rt_ref}={data.sch_comps[rt_ref].value}, "
                                            f"{rb_ref}={data.sch_comps[rb_ref].value}) vs target rail {top_net} "
                                            f"({vout_target:.3f} V, mismatch={err_ratio * 100:.1f}% > "
                                            f"{cfg.fb_vout_tol_ratio * 100:.0f}%)"
                                        ),
                                        details={
                                            "regulator": ref,
                                            "pin": fp.name,
                                            "vref": vref,
                                            "r_top": rt_ref,
                                            "r_bot": rb_ref,
                                            "vout_calc": round(vout_calc, 4),
                                            "vout_target": vout_target,
                                            "mismatch_pct": round(err_ratio * 100.0, 2),
                                            "kind": "fb_divider_vout_mismatch",
                                        },
                                    )
                                )
                if data.has_pcb_coords:
                    for r_ref in fb_res:
                        d = data.pcb_dist(ref, r_ref, net_a=fp.net, net_b=fp.net, pin_a=fp.num)
                        if d is not None and d > cfg.fb_max_mm:
                            findings.append(
                                Finding(
                                    check="dcdc_local_loop",
                                    severity="WARN",
                                    net=fp.net,
                                    layer="PCB",
                                    message=(
                                        f"Regulator {ref} FB divider resistor {r_ref} distance {d:.2f} mm "
                                        f"> {cfg.fb_max_mm:.1f} mm limit"
                                    ),
                                    details={
                                        "regulator": ref,
                                        "resistor": r_ref,
                                        "distance_mm": round(d, 3),
                                        "max_mm": cfg.fb_max_mm,
                                        "kind": "fb_divider_distant",
                                    },
                                )
                            )

        # CIN (input capacitor) hot-loop proximity check for switching regulators
        if sw_pins or bst_pins or fb_pins:
            vin_pins = [
                p for p in pins
                if p.net and not is_gnd_net(p.net) and VIN_PIN_RE.match(p.name.strip())
            ]
            for vp in vin_pins:
                cin_caps = data.shunt_caps_on_net(vp.net)
                if not cin_caps:
                    findings.append(
                        Finding(
                            check="dcdc_local_loop",
                            severity="ERROR",
                            net=vp.net,
                            layer="SCH",
                            message=(
                                f"Regulator {ref} input pin {vp.name} (net {vp.net}) "
                                f"is missing a local input decoupling capacitor (CIN) to GND"
                            ),
                            details={"regulator": ref, "pin": vp.name, "kind": "missing_cin_cap"},
                        )
                    )
                elif data.has_pcb_coords:
                    valid_cin = [
                        (d, c_ref)
                        for c_ref in cin_caps
                        if (d := data.pcb_dist(ref, c_ref, net_a=vp.net, net_b=vp.net, pin_a=vp.num)) is not None
                    ]
                    if valid_cin:
                        nearest_d, nearest_c = min(valid_cin, key=lambda t: t[0])
                        if nearest_d > cfg.cin_max_mm:
                            findings.append(
                                Finding(
                                    check="dcdc_local_loop",
                                    severity="WARN",
                                    net=vp.net,
                                    layer="PCB",
                                    message=(
                                        f"Regulator {ref} input cap (CIN) {nearest_c} hot-loop distance "
                                        f"{nearest_d:.2f} mm > {cfg.cin_max_mm:.1f} mm limit"
                                    ),
                                    details={
                                        "regulator": ref,
                                        "pin": vp.name,
                                        "cap": nearest_c,
                                        "distance_mm": round(nearest_d, 3),
                                        "max_mm": cfg.cin_max_mm,
                                        "kind": "cin_cap_distant",
                                    },
                                )
                            )
    return findings


# ---------------------------------------------------------------------------
# Check 6: sch_erc_floating_and_single_pin (P0)
# ---------------------------------------------------------------------------

def check_sch_erc_floating_and_single_pin(data: DesignData, cfg: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []
    nc_types = {"nc", "no_connect", "noconnect", "not_connected"}

    # 1. Floating critical pins (RESET/nRST/NRST/EN/ENABLE/POR) and floating input pins on ICs
    for ref, comp in sorted(data.sch_comps.items()):
        if not _is_ic(comp, ref):
            continue
        for p in data.pins_by_comp.get(ref, []):
            if p.no_connect or p.pin_type.lower() in nc_types or NC_NET_RE.match(p.name.strip()):
                continue
            if not p.net:
                if CRITICAL_RESET_EN_PIN_RE.match(p.name.strip()):
                    findings.append(
                        Finding(
                            check="sch_erc_floating_and_single_pin",
                            severity="ERROR",
                            net=f"{ref}.{p.num or p.name}",
                            layer="SCH",
                            message=(
                                f"Critical pin {ref}.{p.num or p.name} ({p.name}) is floating/unconnected"
                            ),
                            details={"comp": ref, "pin": p.num, "pin_name": p.name, "kind": "floating_critical_pin"},
                        )
                    )
                elif p.pin_type.lower() == "input":
                    findings.append(
                        Finding(
                            check="sch_erc_floating_and_single_pin",
                            severity="WARN",
                            net=f"{ref}.{p.num or p.name}",
                            layer="SCH",
                            message=(
                                f"Input pin {ref}.{p.num or p.name} ({p.name}) is floating/unconnected"
                            ),
                            details={"comp": ref, "pin": p.num, "pin_name": p.name, "kind": "floating_input_pin"},
                        )
                    )

    # 2. Single-pin nets (exempting TP*, FID*, H*/MH*, NC pins, no_connect == True)
    for net in sorted(data.netlist_nets):
        if is_gnd_net(net) or NC_NET_RE.match(net.strip()):
            continue
        pin_refs = data.pin_refs_by_net.get(net, set())
        if len(pin_refs) == 1:
            comp_ref, pin_num = next(iter(pin_refs))
            if TP_FID_MH_REF_RE.match(comp_ref):
                continue
            matching_pin = next(
                (p for p in data.pins_by_net.get(net, []) if p.comp == comp_ref and (p.num or p.name) == pin_num),
                None,
            )
            if matching_pin is not None:
                if (
                    matching_pin.no_connect
                    or matching_pin.pin_type.lower() in nc_types
                    or NC_NET_RE.match(matching_pin.name.strip())
                ):
                    continue
            findings.append(
                Finding(
                    check="sch_erc_floating_and_single_pin",
                    severity="WARN",
                    net=net,
                    layer="SCH",
                    message=f"Single-pin net {net} connects only to {comp_ref}.{pin_num or '?'}",
                    details={"comp": comp_ref, "pin": pin_num, "kind": "single_pin_net"},
                )
            )
    return findings


# ---------------------------------------------------------------------------
# Check 7: sch_power_rail_conflict_and_net_typo (P0)
# ---------------------------------------------------------------------------

def check_sch_power_rail_conflict_and_net_typo(data: DesignData, cfg: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []
    pwr_out_types = {"power_out", "pwr_out", "output_power"}

    # 1. Power-rail conflicts
    for net in sorted(data.netlist_nets):
        pins = data.pins_by_net.get(net, [])
        pwr_out_pins = [p for p in pins if p.pin_type.lower() in pwr_out_types]
        if len(pwr_out_pins) >= 2:
            desc = ", ".join(f"{p.comp}.{p.num or p.name}" for p in pwr_out_pins)
            findings.append(
                Finding(
                    check="sch_power_rail_conflict_and_net_typo",
                    severity="ERROR",
                    net=net,
                    layer="SCH",
                    message=f"Multiple power_out pins shorted on net {net}: {desc}",
                    details={"pins": [f"{p.comp}.{p.num or p.name}" for p in pwr_out_pins], "kind": "multiple_power_out"},
                )
            )

        if is_gnd_net(net):
            shorted_pwr_pins = [
                p for p in pins
                if p.name and not is_gnd_net(p.name) and POWER_PIN_NAME_RE.match(p.name.strip())
            ]
            if shorted_pwr_pins:
                desc = ", ".join(f"{p.comp}.{p.name}" for p in shorted_pwr_pins)
                findings.append(
                    Finding(
                        check="sch_power_rail_conflict_and_net_typo",
                        severity="ERROR",
                        net=net,
                        layer="SCH",
                        message=f"Power pin(s) shorted to ground net {net}: {desc}",
                        details={"pins": [f"{p.comp}.{p.name}" for p in shorted_pwr_pins], "kind": "power_gnd_short"},
                    )
                )
        else:
            voltages: set[float] = set()
            nv = _parse_rail_voltage(net)
            if nv is not None:
                voltages.add(round(nv, 2))
            for p in pins:
                pv = _parse_rail_voltage(p.name)
                if pv is not None:
                    voltages.add(round(pv, 2))
            if len(voltages) >= 2:
                v_sorted = sorted(voltages)
                v_min, v_max = v_sorted[0], v_sorted[-1]
                if (v_max - v_min) > max(0.3, 0.1 * v_max):
                    findings.append(
                        Finding(
                            check="sch_power_rail_conflict_and_net_typo",
                            severity="ERROR",
                            net=net,
                            layer="SCH",
                            message=(
                                f"Voltage domain conflict on net {net}: incompatible rail voltages "
                                f"{', '.join(f'{v:g}V' for v in v_sorted)}"
                            ),
                            details={"voltages": v_sorted, "kind": "voltage_domain_conflict"},
                        )
                    )

    # 2. Near-duplicate / typo net names
    candidate_nets = sorted(
        n for n in data.netlist_nets
        if n and not AUTO_NET_RE.match(n.strip()) and not NC_NET_RE.match(n.strip())
    )
    by_canon: dict[str, list[str]] = defaultdict(list)
    for n in candidate_nets:
        canon = re.sub(r"[_\-\s]+", "", n).lower()
        by_canon[canon].append(n)
    reported_pairs: set[tuple[str, str]] = set()
    for canon, group in sorted(by_canon.items()):
        if len(group) >= 2:
            for i in range(len(group)):
                for j in range(i + 1, len(group)):
                    n1, n2 = group[i], group[j]
                    pair = (n1, n2)
                    reported_pairs.add(pair)
                    findings.append(
                        Finding(
                            check="sch_power_rail_conflict_and_net_typo",
                            severity="WARN",
                            net=f"{n1}/{n2}",
                            layer="SCH",
                            message=(
                                f"Near-duplicate net name collision: '{n1}' vs '{n2}' "
                                f"(identical after stripping separators/case)"
                            ),
                            details={"nets": [n1, n2], "kind": "net_name_collision"},
                        )
                    )

    for i in range(len(candidate_nets)):
        n1 = candidate_nets[i]
        if len(n1) < 3:
            continue
        u1 = n1.upper()
        for j in range(i + 1, len(candidate_nets)):
            n2 = candidate_nets[j]
            if len(n2) < 3 or (n1, n2) in reported_pairs:
                continue
            if abs(len(n1) - len(n2)) > 1:
                continue
            if _levenshtein(u1, n2.upper()) == 1:
                if _is_exempt_net_pair(n1, n2):
                    continue
                findings.append(
                    Finding(
                        check="sch_power_rail_conflict_and_net_typo",
                        severity="WARN",
                        net=f"{n1}/{n2}",
                        layer="SCH",
                        message=f"Possible net name typo (edit distance 1): '{n1}' vs '{n2}'",
                        details={"nets": [n1, n2], "kind": "net_name_typo"},
                    )
                )
    return findings


# ---------------------------------------------------------------------------
# Check 8: sch_pullup_i2c_reset_straps (P1)
# ---------------------------------------------------------------------------

def check_sch_pullup_i2c_reset_straps(data: DesignData, cfg: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []
    manifest = cfg.rules_manifest if isinstance(cfg.rules_manifest, dict) else {}
    exempt_raw = manifest.get("i2c_internal_pullup_nets") or []
    i2c_exempt = {str(n).strip().upper() for n in exempt_raw if str(n).strip()}

    for net in sorted(data.netlist_nets):
        if is_gnd_net(net) or NC_NET_RE.match(net.strip()):
            continue
        members = data.comps_by_net.get(net, set())

        # I2C SCL/SDA pull-up resistor check (1 kOhm - 20 kOhm to power rail)
        if I2C_NET_RE.search(net) and net.strip().upper() not in i2c_exempt:
            pullups = [
                r for r in sorted(members)
                if _is_res(data.sch_comps.get(r), r) and any(is_power_net(rn) for rn in data.nets_by_comp.get(r, set()))
            ]
            if not pullups:
                findings.append(
                    Finding(
                        check="sch_pullup_i2c_reset_straps",
                        severity="WARN",
                        net=net,
                        layer="SCH",
                        message=f"I2C net {net} is missing a pull-up resistor (1 kOhm - 20 kOhm) to a power rail",
                        details={"kind": "missing_i2c_pullup"},
                    )
                )
            else:
                in_range = False
                bad_vals: list[str] = []
                for r in pullups:
                    val_str = data.sch_comps[r].value if r in data.sch_comps else ""
                    ohms = parse_resistance_ohm(val_str)
                    if ohms is None or 1000.0 <= ohms <= 20000.0:
                        in_range = True
                        break
                    bad_vals.append(f"{r}={val_str}")
                if not in_range and bad_vals:
                    findings.append(
                        Finding(
                            check="sch_pullup_i2c_reset_straps",
                            severity="WARN",
                            net=net,
                            layer="SCH",
                            message=(
                                f"I2C net {net} pull-up resistor value is outside 1 kOhm - 20 kOhm: "
                                f"{', '.join(bad_vals)}"
                            ),
                            details={"resistors": bad_vals, "kind": "i2c_pullup_out_of_range"},
                        )
                    )

        # RESET / nRST pull-up/pull-down or supervisor IC check
        if RESET_NET_RE.search(net):
            has_supervisor = any(
                (comp := data.sch_comps.get(r)) is not None
                and _is_ic(comp, r)
                and SUPERVISOR_TEXT_RE.search(f"{comp.value} {comp.kind}")
                for r in members
            )
            has_pull = any(
                _is_res(data.sch_comps.get(r), r)
                and any(is_power_net(rn) or is_gnd_net(rn) for rn in data.nets_by_comp.get(r, set()))
                for r in members
            )
            if not has_supervisor and not has_pull:
                findings.append(
                    Finding(
                        check="sch_pullup_i2c_reset_straps",
                        severity="WARN",
                        net=net,
                        layer="SCH",
                        message=f"Reset net {net} has no pull-up/pull-down resistor or reset supervisor IC",
                        details={"kind": "missing_reset_pull"},
                    )
                )
    return findings


# ---------------------------------------------------------------------------
# Check 9: sch_chassis_shield_bond (P1)
# ---------------------------------------------------------------------------

def check_sch_chassis_shield_bond(data: DesignData, cfg: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []
    manifest = cfg.rules_manifest if isinstance(cfg.rules_manifest, dict) else {}
    if data.isolation_barriers or manifest.get("isolation_barriers"):
        return findings

    regular_gnd_nets = {
        n for n in data.netlist_nets
        if is_gnd_net(n) and not CHASSIS_NET_RE.search(n)
    }
    chassis_nets = sorted(n for n in data.netlist_nets if CHASSIS_NET_RE.search(n))
    for cnet in chassis_nets:
        bonded = False
        for m in data.comps_by_net.get(cnet, set()):
            m_comp = data.sch_comps.get(m)
            # Direct tie, resistor, capacitor, inductor/ferrite, or 0R jumper to regular GND
            is_bond_part = (
                _is_two_pin_passive(m_comp, m)
                or bool(re.match(r"^(?:FB|JP|NT|SJ|L|R|C)\d*", m, re.IGNORECASE))
                or (m_comp is not None and m_comp.kind.lower() in ("ferrite", "jumper", "net_tie", "bead"))
            )
            if is_bond_part and (data.nets_by_comp.get(m, set()) & regular_gnd_nets):
                bonded = True
                break
        if not bonded:
            findings.append(
                Finding(
                    check="sch_chassis_shield_bond",
                    severity="WARN",
                    net=cnet,
                    layer="SCH",
                    message=(
                        f"Chassis/shield net {cnet} has no bond (direct, resistor, cap, or ferrite) "
                        f"to GND and no isolation_barriers declared"
                    ),
                    details={"kind": "floating_chassis_shield"},
                )
            )
    return findings


# ---------------------------------------------------------------------------
# Check 10: sch_hs_ac_coupling_and_series_term (P1)
# ---------------------------------------------------------------------------

def _find_series_ac_cap(data: DesignData, net: str) -> tuple[str | None, float | None]:
    best: tuple[str, float | None] | None = None
    for m in sorted(data.comps_by_net.get(net, set())):
        comp = data.sch_comps.get(m)
        if not _is_cap(comp, m):
            continue
        other = data.other_net_of_two_pin(m, net)
        if not other or is_gnd_net(other):
            continue
        pf = parse_capacitance_pf(comp.value) if comp else None
        if pf is not None and 75_000.0 <= pf <= 265_000.0:
            return (m, pf)
        if best is None:
            best = (m, pf)
    return best if best is not None else (None, None)


def check_sch_hs_ac_coupling_and_series_term(data: DesignData, cfg: CheckConfig) -> list[Finding]:
    findings: list[Finding] = []
    grouped: dict[str, dict[str, str]] = defaultdict(dict)
    for net in sorted(data.netlist_nets):
        if is_gnd_net(net):
            continue
        m = HS_TX_NET_RE.match(net.strip())
        if not m:
            continue
        pol = m.group(3).upper()
        p_start, p_end = m.span(3)
        pair_key = (net[:p_start] + "?" + net[p_end:]).upper()
        grouped[pair_key][pol] = net

    for pair_key, legs in sorted(grouped.items()):
        if "P" not in legs or "N" not in legs:
            continue
        net_p, net_n = legs["P"], legs["N"]
        cap_p, pf_p = _find_series_ac_cap(data, net_p)
        cap_n, pf_n = _find_series_ac_cap(data, net_n)
        if (cap_p is None) != (cap_n is None):
            missing_net = net_n if cap_n is None else net_p
            present_cap = cap_p or cap_n
            findings.append(
                Finding(
                    check="sch_hs_ac_coupling_and_series_term",
                    severity="ERROR",
                    net=f"{net_p}/{net_n}",
                    layer="SCH",
                    message=(
                        f"Asymmetric AC-coupling on high-speed TX pair {net_p}/{net_n}: "
                        f"cap {present_cap} present on one leg, missing on {missing_net}"
                    ),
                    details={
                        "net_p": net_p,
                        "net_n": net_n,
                        "cap_p": cap_p,
                        "cap_n": cap_n,
                        "kind": "hs_ac_cap_asymmetric",
                    },
                )
            )
        elif cap_p is None and cap_n is None:
            findings.append(
                Finding(
                    check="sch_hs_ac_coupling_and_series_term",
                    severity="WARN",
                    net=f"{net_p}/{net_n}",
                    layer="SCH",
                    message=(
                        f"High-speed TX pair {net_p}/{net_n} has no series AC-coupling capacitors "
                        f"(expected 75 nF - 265 nF, typically 100 nF or 220 nF)"
                    ),
                    details={"net_p": net_p, "net_n": net_n, "kind": "hs_ac_cap_missing"},
                )
            )
        else:
            out_of_range: list[str] = []
            for leg_net, cap_ref, pf in ((net_p, cap_p, pf_p), (net_n, cap_n, pf_n)):
                if pf is not None and not (75_000.0 <= pf <= 265_000.0):
                    val_str = data.sch_comps[cap_ref].value if cap_ref and cap_ref in data.sch_comps else f"{pf}pF"
                    out_of_range.append(f"{cap_ref}={val_str} on {leg_net}")
            if out_of_range:
                findings.append(
                    Finding(
                        check="sch_hs_ac_coupling_and_series_term",
                        severity="WARN",
                        net=f"{net_p}/{net_n}",
                        layer="SCH",
                        message=(
                            f"High-speed TX pair {net_p}/{net_n} AC-coupling cap outside 75 nF - 265 nF: "
                            f"{', '.join(out_of_range)}"
                        ),
                        details={
                            "net_p": net_p,
                            "net_n": net_n,
                            "caps": out_of_range,
                            "kind": "hs_ac_cap_value_out_of_range",
                        },
                    )
                )
    return findings


# ---------------------------------------------------------------------------
# Orchestration & CLI
# ---------------------------------------------------------------------------

def run_audit(raw: dict[str, Any], config: CheckConfig | None = None) -> dict[str, Any]:
    cfg = config or CheckConfig()
    data = DesignData(raw, units=cfg.units)
    enabled = set(cfg.enabled_checks)
    findings: list[Finding] = []

    if "decoupling_proximity" in enabled:
        findings.extend(check_decoupling_proximity(data, cfg))
    if "crystal_load_caps" in enabled:
        findings.extend(check_crystal_load_caps(data, cfg))
    if "rf_matching_network" in enabled:
        findings.extend(check_rf_matching_network(data, cfg))
    if "usb_cc_and_esd_order" in enabled:
        findings.extend(check_usb_cc_and_esd_order(data, cfg))
    if "dcdc_local_loop" in enabled:
        findings.extend(check_dcdc_local_loop(data, cfg))
    if "sch_erc_floating_and_single_pin" in enabled:
        findings.extend(check_sch_erc_floating_and_single_pin(data, cfg))
    if "sch_power_rail_conflict_and_net_typo" in enabled:
        findings.extend(check_sch_power_rail_conflict_and_net_typo(data, cfg))
    if "sch_pullup_i2c_reset_straps" in enabled:
        findings.extend(check_sch_pullup_i2c_reset_straps(data, cfg))
    if "sch_chassis_shield_bond" in enabled:
        findings.extend(check_sch_chassis_shield_bond(data, cfg))
    if "sch_hs_ac_coupling_and_series_term" in enabled:
        findings.extend(check_sch_hs_ac_coupling_and_series_term(data, cfg))

    by_check: dict[str, dict[str, int]] = {
        c: {"ERROR": 0, "WARN": 0, "INFO": 0} for c in ALL_CHECKS
    }
    totals = {"ERROR": 0, "WARN": 0, "INFO": 0}
    for f in findings:
        by_check.setdefault(f.check, {"ERROR": 0, "WARN": 0, "INFO": 0})[f.severity] += 1
        totals[f.severity] += 1

    return {
        "has_pcb_coords": data.has_pcb_coords,
        "pcb_units": data.pcb_units,
        "stats": {
            "sch_components": len(data.sch_comps),
            "sch_pins": len(data.sch_pins),
            "sch_wires": len(data.sch_wires),
            "netlist_nets": len(data.netlist_nets),
            "pcb_components": len(data.pcb_comps),
            "pcb_pads": len(data.pcb_pads),
        },
        "summary": {
            "totals": totals,
            "by_check": by_check,
            "passed": totals["ERROR"] == 0,
        },
        "findings": [asdict(f) for f in findings],
    }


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
    mode = "schematic+pcb" if report.get("has_pcb_coords") else "schematic-only"
    lines = [
        f"PCB Schematic & Proximity Audit (mode={mode})",
        f"Stats: sch_components={stats['sch_components']}, sch_pins={stats['sch_pins']}, "
        f"netlist_nets={stats['netlist_nets']}, pcb_components={stats['pcb_components']}, pcb_pads={stats['pcb_pads']}",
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

    if summary_only:
        return "\n".join(lines)

    if findings:
        sev_order = {"ERROR": 0, "WARN": 1, "INFO": 2}
        if max_print > 0:
            ordered = sorted(findings, key=lambda f: (sev_order.get(f["severity"], 3), f["check"], f["net"]))
            shown = ordered[:max_print]
            lines.append("")
            lines.append(f"Findings ({len(shown)}/{len(findings)} shown):")
            for f in shown:
                lines.append(f"  [{f['severity']}] [{f['check']}] {f['message']}")
            if len(findings) > max_print:
                lines.append(f"  ... ({len(findings) - max_print} more findings; pass --max-print 0, --max-per-check 0, or --out-json <path>)")
        else:
            grouped: dict[str, list[dict[str, Any]]] = defaultdict(list)
            for f in findings:
                grouped[f["check"]].append(f)
            total_shown = 0
            section_lines: list[str] = []
            for cname in sorted(grouped.keys()):
                flist = sorted(grouped[cname], key=lambda f: (sev_order.get(f["severity"], 3), f["net"]))
                shown_group = flist if max_per_check <= 0 else flist[:max_per_check]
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


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="EDA-agnostic schematic & placement proximity audit tool."
    )
    p.add_argument("input", help="Path to schematic/netlist export JSON file (or '-' for stdin)")
    p.add_argument("--json", action="store_true", help="Output full untruncated JSON report to stdout")
    p.add_argument("--out-json", default=None, help="Write full untruncated JSON report to this file path")
    p.add_argument("--only", default="", help="Comma-separated exact check names to run")
    p.add_argument("--checks", default=",".join(ALL_CHECKS), help="Comma-separated checks to run")
    p.add_argument(
        "--group",
        default="",
        choices=("",) + tuple(CHECK_GROUPS.keys()),
        help="Run a named group of checks (all, p0, p1, legacy)",
    )
    p.add_argument("--max-per-check", type=_audit_output.non_negative_int, default=0, help="Max findings printed per check in grouped text mode (default 0 = unlimited)")
    p.add_argument("--max-print", type=_audit_output.non_negative_int, default=0, help="Legacy flat global cap in text mode (default 0 = unlimited)")
    p.add_argument("--fail-on-warn", action="store_true", help="Exit non-zero on WARN as well as ERROR")
    p.add_argument("--report-info", action="store_true", help="Include INFO items in report")
    p.add_argument("--rules-manifest", default=None, help="Path to unified per-board JSON rules manifest")
    p.add_argument("--decap-warn-mm", type=float, default=2.0)
    p.add_argument("--decap-error-mm", type=float, default=3.5)
    p.add_argument("--decap-sch-warn", type=float, default=80.0)
    p.add_argument("--crystal-cap-max-mm", type=float, default=5.0)
    p.add_argument("--rf-hop-max-mm", type=float, default=3.0)
    p.add_argument("--esd-max-mm", type=float, default=5.0)
    p.add_argument("--bst-max-mm", type=float, default=3.0)
    p.add_argument("--fb-max-mm", type=float, default=4.0)
    p.add_argument("--cin-max-mm", type=float, default=3.0)
    p.add_argument("--units", choices=("auto", "mm", "mil"), default="auto", help="PCB coordinate units (default: auto)")
    _audit_output.add_output_filter_args(p)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.input == "-":
        raw = json.load(sys.stdin)
    else:
        raw = json.loads(Path(args.input).read_text(encoding="utf-8"))

    if args.only.strip():
        enabled = tuple(c.strip() for c in args.only.split(",") if c.strip())
    elif args.group.strip():
        enabled = CHECK_GROUPS[args.group.strip()]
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
        decap_warn_mm=args.decap_warn_mm,
        decap_error_mm=args.decap_error_mm,
        decap_sch_warn=args.decap_sch_warn,
        crystal_cap_max_mm=args.crystal_cap_max_mm,
        rf_hop_max_mm=args.rf_hop_max_mm,
        esd_max_mm=args.esd_max_mm,
        bst_max_mm=args.bst_max_mm,
        fb_max_mm=args.fb_max_mm,
        cin_max_mm=args.cin_max_mm,
        units=args.units,
        report_info=args.report_info,
        enabled_checks=enabled,
        rules_manifest=manifest_data,
    )

    report = run_audit(raw, cfg)
    triage_rc = _audit_output.handle_triage_output(
        report,
        args,
        script_name="pcb_sch_check",
        format_fn=format_text_report,
        max_print=args.max_print,
        max_per_check=args.max_per_check,
        as_json=args.json,
    )
    if triage_rc is not None:
        return triage_rc
    if args.out_json:
        _audit_output.write_out_json(report, args.out_json)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(
            _audit_output.render_adaptive_text_report(
                report,
                script_name="pcb_sch_check",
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
