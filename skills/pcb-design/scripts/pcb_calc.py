#!/usr/bin/env python3
"""Closed-form PCB geometry, timing, resistance, and via screening calculations.

The results are analytical estimates, not field-solver or measurement evidence.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass

C0 = 299_792_458.0
MU0 = 4.0 * math.pi * 1e-7
COPPER_RESISTIVITY_20C_OHM_M = 1.7241e-8
COPPER_TEMP_COEFFICIENT_PER_C = 0.00393


def positive(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("value must be a positive finite number")
    return number


def nonnegative(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise argparse.ArgumentTypeError("value must be a nonnegative finite number")
    return number


@dataclass
class MicrostripResult:
    model: str
    evidence: str
    impedance_ohm: float
    effective_er: float
    delay_ps_per_mm: float
    effective_width_mm: float
    assumptions: list[str]


def _coth(x: float) -> float:
    return math.cosh(x) / math.sinh(x)


def _finite_thickness_u(u: float, t_over_h: float, er: float) -> float:
    if t_over_h <= 0:
        return u
    coth_term = _coth(math.sqrt(6.517 * u))
    delta_u1 = (t_over_h / math.pi) * math.log(
        1.0 + (4.0 * math.e) / (t_over_h * coth_term * coth_term)
    )
    delta_u = delta_u1 * (1.0 + 1.0 / math.cosh(math.sqrt(er - 1.0))) / 2.0
    return u + delta_u


def microstrip(er: float, height_mm: float, width_mm: float, thickness_mm: float) -> MicrostripResult:
    if er <= 1:
        raise ValueError("relative permittivity must be greater than 1")
    if height_mm <= 0 or width_mm <= 0 or thickness_mm < 0:
        raise ValueError("microstrip dimensions must be positive and thickness nonnegative")
    if thickness_mm >= height_mm:
        raise ValueError("copper thickness must be smaller than dielectric height")

    u = width_mm / height_mm
    u_eff = _finite_thickness_u(u, thickness_mm / height_mm, er)

    a = (
        1.0
        + math.log((u_eff**4 + (u_eff / 52.0) ** 2) / (u_eff**4 + 0.432)) / 49.0
        + math.log(1.0 + (u_eff / 18.1) ** 3) / 18.7
    )
    b = 0.564 * ((er - 0.9) / (er + 3.0)) ** 0.053
    effective_er = (er + 1.0) / 2.0 + (er - 1.0) / 2.0 * (1.0 + 10.0 / u_eff) ** (-a * b)
    f_u = 6.0 + (2.0 * math.pi - 6.0) * math.exp(-(30.666 / u_eff) ** 0.7528)
    impedance = (60.0 / math.sqrt(effective_er)) * math.log(
        f_u / u_eff + math.sqrt(1.0 + (2.0 / u_eff) ** 2)
    )
    delay = math.sqrt(effective_er) / C0 * 1e9
    return MicrostripResult(
        model="quasi_static_microstrip",
        evidence="ANALYTICAL_ESTIMATE",
        impedance_ohm=impedance,
        effective_er=effective_er,
        delay_ps_per_mm=delay,
        effective_width_mm=u_eff * height_mm,
        assumptions=[
            "uniform cross-section and continuous reference plane",
            "frequency-independent bulk Dk",
            "no soldermask, copper roughness, weave, or etch compensation",
        ],
    )


def diff_microstrip(
    er: float,
    height_mm: float,
    width_mm: float,
    spacing_mm: float,
    thickness_mm: float,
) -> dict:
    if spacing_mm <= 0:
        raise ValueError("edge-to-edge spacing must be positive")
    single = microstrip(er, height_mm, width_mm, thickness_mm)
    coupling = 0.48 * math.exp(-0.96 * spacing_mm / height_mm)
    z_diff = 2.0 * single.impedance_ohm * (1.0 - coupling)
    return {
        "model": "edge_coupled_microstrip",
        "evidence": "ANALYTICAL_ESTIMATE",
        "differential_impedance_ohm": z_diff,
        "odd_mode_impedance_ohm": z_diff / 2.0,
        "uncoupled_single_ended_impedance_ohm": single.impedance_ohm,
        "effective_er": single.effective_er,
        "delay_ps_per_mm": single.delay_ps_per_mm,
        "effective_width_mm": single.effective_width_mm,
        "assumptions": single.assumptions
        + [
            "identical pair members with constant edge-to-edge spacing",
            "empirical edge-coupling correction; no launch or bend discontinuities",
        ],
    }


def stripline(er: float, plane_spacing_mm: float, width_mm: float, thickness_mm: float) -> dict:
    if er <= 1:
        raise ValueError("relative permittivity must be greater than 1")
    if plane_spacing_mm <= 0 or width_mm <= 0 or thickness_mm < 0:
        raise ValueError("stripline dimensions must be positive and thickness nonnegative")
    if thickness_mm >= plane_spacing_mm / 2:
        raise ValueError("copper thickness must be smaller than the nearest-plane distance")
    denominator = 0.67 * math.pi * (0.8 * width_mm + thickness_mm)
    ratio = 4.0 * plane_spacing_mm / denominator
    if ratio <= 1:
        raise ValueError("geometry is outside the symmetric stripline approximation range")
    impedance = 60.0 / math.sqrt(er) * math.log(ratio)
    delay = math.sqrt(er) / C0 * 1e9
    return {
        "model": "symmetric_stripline",
        "evidence": "ANALYTICAL_ESTIMATE",
        "impedance_ohm": impedance,
        "effective_er": er,
        "delay_ps_per_mm": delay,
        "assumptions": [
            "trace centered between parallel reference planes",
            "uniform isotropic dielectric",
            "no copper roughness, weave, or etch compensation",
        ],
    }


def diff_stripline(
    er: float,
    plane_spacing_mm: float,
    width_mm: float,
    spacing_mm: float,
    thickness_mm: float,
) -> dict:
    if spacing_mm <= 0:
        raise ValueError("edge-to-edge spacing must be positive")
    single = stripline(er, plane_spacing_mm, width_mm, thickness_mm)
    nearest_plane_mm = plane_spacing_mm / 2.0
    coupling = 0.347 * math.exp(-2.9 * spacing_mm / nearest_plane_mm)
    z_diff = 2.0 * single["impedance_ohm"] * (1.0 - coupling)
    return {
        "model": "edge_coupled_symmetric_stripline",
        "evidence": "ANALYTICAL_ESTIMATE",
        "differential_impedance_ohm": z_diff,
        "odd_mode_impedance_ohm": z_diff / 2.0,
        "uncoupled_single_ended_impedance_ohm": single["impedance_ohm"],
        "effective_er": er,
        "delay_ps_per_mm": single["delay_ps_per_mm"],
        "assumptions": single["assumptions"]
        + ["identical pair members and empirical edge-coupling correction"],
    }


def solve_width(function, target_ohm: float, height_mm: float) -> tuple[float, dict]:
    low = height_mm * 0.01
    high = height_mm * 20.0
    low_value = function(low)
    high_value = function(high)
    value_key = (
        "differential_impedance_ohm"
        if "differential_impedance_ohm" in low_value
        else "impedance_ohm"
    )
    if not (high_value[value_key] <= target_ohm <= low_value[value_key]):
        raise ValueError(
            f"target {target_ohm:g} ohm is outside the model range "
            f"[{high_value[value_key]:.3f}, {low_value[value_key]:.3f}]"
        )
    for _ in range(100):
        mid = (low + high) / 2.0
        result = function(mid)
        if result[value_key] > target_ohm:
            low = mid
        else:
            high = mid
    width = (low + high) / 2.0
    return width, function(width)


def via_estimate(
    board_thickness_mm: float,
    drill_mm: float,
    stub_mm: float,
    er: float,
    frequency_ghz: float,
    return_via_distance_mm: float | None,
) -> dict:
    if er <= 1:
        raise ValueError("relative permittivity must be greater than 1")
    if board_thickness_mm <= 0 or drill_mm <= 0 or stub_mm < 0:
        raise ValueError("via dimensions must be positive and stub nonnegative")
    if stub_mm > board_thickness_mm:
        raise ValueError("unused stub cannot exceed the via barrel length")
    if drill_mm >= board_thickness_mm * 4:
        raise ValueError("drill diameter is implausibly large relative to via length")
    if return_via_distance_mm is not None and return_via_distance_mm <= 0:
        raise ValueError("return-via distance must be positive")

    h_in = board_thickness_mm / 25.4
    d_in = drill_mm / 25.4
    barrel_inductance_nh = 5.08 * h_in * (math.log(4.0 * h_in / d_in) + 1.0)
    frequency_hz = frequency_ghz * 1e9
    wavelength_mm = C0 / (frequency_hz * math.sqrt(er)) * 1000.0
    stub_resonance_ghz = None
    if stub_mm > 0:
        stub_resonance_ghz = C0 / (4.0 * stub_mm / 1000.0 * math.sqrt(er)) / 1e9

    result = {
        "model": "via_screening",
        "evidence": "ANALYTICAL_ESTIMATE",
        "barrel_inductance_nh": barrel_inductance_nh,
        "quarter_wave_stub_resonance_ghz": stub_resonance_ghz,
        "dielectric_wavelength_mm": wavelength_mm,
        "assumptions": [
            "straight cylindrical plated through via",
            "uniform dielectric and no pad/antipad capacitance",
            "stub resonance uses a quarter-wave screening approximation",
        ],
    }
    if return_via_distance_mm is not None:
        fraction = return_via_distance_mm / wavelength_mm
        if fraction <= 1 / 20:
            rating = "preferred"
        elif fraction <= 1 / 10:
            rating = "review"
        else:
            rating = "high_risk"
        result["return_via"] = {
            "distance_mm": return_via_distance_mm,
            "wavelength_fraction": fraction,
            "rating": rating,
        }
    return result


def edge_screening(rise_time_ns: float, route_length_mm: float, er: float) -> dict:
    """Screen whether route flight time is material relative to signal rise time."""
    if not all(math.isfinite(value) for value in (rise_time_ns, route_length_mm, er)):
        raise ValueError("edge-screen inputs must be finite")
    if rise_time_ns <= 0 or route_length_mm <= 0:
        raise ValueError("rise time and route length must be positive")
    if er <= 1:
        raise ValueError("relative permittivity must be greater than 1")

    delay_ps = route_length_mm / 1000.0 * math.sqrt(er) / C0 * 1e12
    flight_time_to_rise_time = delay_ps / (rise_time_ns * 1000.0)
    if flight_time_to_rise_time <= 0.1:
        classification = "lumped_screening_candidate"
    elif flight_time_to_rise_time <= 1.0 / 6.0:
        classification = "transition_region"
    else:
        classification = "transmission_line_review"

    return {
        "model": "bulk_dk_edge_rate_screening",
        "evidence": "ANALYTICAL_ESTIMATE",
        "one_way_delay_ps": delay_ps,
        "flight_time_to_rise_time": flight_time_to_rise_time,
        "gaussian_3db_bandwidth_ghz": 0.35 / rise_time_ns,
        "classification": classification,
        "assumptions": [
            "propagation velocity uses bulk Dk rather than geometry-specific effective Dk",
            "bandwidth uses the 0.35/rise-time Gaussian approximation",
            "classification is a screening gate, not permission to ignore return paths or impedance",
        ],
    }


def trace_dc(
    length_mm: float,
    width_mm: float,
    thickness_mm: float,
    temperature_c: float = 20.0,
    current_a: float | None = None,
) -> dict:
    """Estimate uniform rectangular copper-trace DC resistance."""
    values = (length_mm, width_mm, thickness_mm, temperature_c)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("trace inputs must be finite")
    if length_mm <= 0 or width_mm <= 0 or thickness_mm <= 0:
        raise ValueError("trace dimensions must be positive")
    if temperature_c <= -273.15:
        raise ValueError("temperature must be above absolute zero")
    if current_a is not None and (not math.isfinite(current_a) or current_a < 0):
        raise ValueError("current must be a nonnegative finite number")

    resistivity = COPPER_RESISTIVITY_20C_OHM_M * (
        1.0 + COPPER_TEMP_COEFFICIENT_PER_C * (temperature_c - 20.0)
    )
    if resistivity <= 0:
        raise ValueError("temperature is outside the linear copper model range")
    resistance = resistivity * (length_mm / 1000.0) / (
        width_mm / 1000.0 * thickness_mm / 1000.0
    )
    result = {
        "model": "uniform_rectangular_copper_dc",
        "evidence": "ANALYTICAL_ESTIMATE",
        "resistance_ohm": resistance,
        "sheet_resistance_mohm_per_square": (
            resistivity / (thickness_mm / 1000.0) * 1000.0
        ),
        "resistivity_ohm_m": resistivity,
        "assumptions": [
            "reference copper resistivity is 1.7241e-8 ohm-m at 20 C",
            "linear temperature coefficient is 0.00393 per degree C",
            "uniform finished copper cross-section; no plating, etch, neck-down, via, or AC effects",
        ],
    }
    if current_a is not None:
        result["current_a"] = current_a
        result["voltage_drop_v"] = current_a * resistance
        result["power_loss_w"] = current_a * current_a * resistance
    return result


def skin_depth(frequency_ghz: float, conductivity_s_per_m: float = 58e6) -> dict:
    """Estimate classical conductor skin depth for nonmagnetic copper."""
    if frequency_ghz <= 0 or conductivity_s_per_m <= 0:
        raise ValueError("frequency and conductivity must be positive")
    if not math.isfinite(frequency_ghz) or not math.isfinite(conductivity_s_per_m):
        raise ValueError("frequency and conductivity must be finite")

    frequency_hz = frequency_ghz * 1e9
    depth_m = math.sqrt(1.0 / (math.pi * frequency_hz * MU0 * conductivity_s_per_m))
    return {
        "model": "classical_skin_depth",
        "evidence": "ANALYTICAL_ESTIMATE",
        "skin_depth_um": depth_m * 1e6,
        "conductivity_s_per_m": conductivity_s_per_m,
        "assumptions": [
            "nonmagnetic homogeneous conductor",
            "classical smooth-conductor approximation",
            "does not estimate roughness, proximity effect, dielectric loss, or total insertion loss",
        ],
    }


def ipc2152_trace(
    current_a: float | None = None,
    width_mm: float | None = None,
    temp_rise_c: float = 10.0,
    thickness_mm: float = 0.035,
    layer: str = "external",
    adjacent_plane: bool = False,
) -> dict:
    """IPC-2221 baseline trace ampacity / width screening with IPC-2152 plane adjustment."""
    if (current_a is None) == (width_mm is None):
        raise ValueError("provide exactly one of current_a or width_mm")
    if temp_rise_c <= 0 or thickness_mm <= 0:
        raise ValueError("temp_rise_c and thickness_mm must be positive")
    if layer not in ("external", "internal"):
        raise ValueError("layer must be 'external' or 'internal'")

    k = 0.048 if layer == "external" else 0.024
    # IPC-2152: adjacent solid plane boosts external ampacity ~30-40% (use conservative 1.30x).
    plane_factor = 1.30 if (adjacent_plane and layer == "external") else (1.15 if adjacent_plane else 1.0)
    thickness_mil = thickness_mm / 0.0254

    if current_a is not None:
        if current_a <= 0:
            raise ValueError("current_a must be positive")
        effective_i = current_a / plane_factor
        area_mil2 = (effective_i / (k * (temp_rise_c ** 0.44))) ** (1.0 / 0.725)
        solved_w_mil = area_mil2 / thickness_mil
        solved_w_mm = solved_w_mil * 0.0254
        return {
            "model": "ipc2221_with_ipc2152_plane_screening",
            "evidence": "ANALYTICAL_ESTIMATE",
            "mode": "solve_width",
            "layer": layer,
            "adjacent_plane": adjacent_plane,
            "plane_factor": plane_factor,
            "current_a": current_a,
            "temp_rise_c": temp_rise_c,
            "thickness_mm": thickness_mm,
            "required_area_mil2": area_mil2,
            "required_width_mm": solved_w_mm,
            "required_width_mil": solved_w_mil,
            "ti_rule_of_thumb_width_mm": current_a * 0.381,
            "assumptions": [
                "uses IPC-2221 k=0.048 (external) / 0.024 (internal) screening equation",
                "IPC-2152 adjacent-plane multiplier is a conservative estimate (1.30x ext / 1.15x int)",
                "add 15-20% design margin and verify against thermal simulation for high currents",
            ],
        }

    assert width_mm is not None
    if width_mm <= 0:
        raise ValueError("width_mm must be positive")
    width_mil = width_mm / 0.0254
    area_mil2 = width_mil * thickness_mil
    max_i = plane_factor * k * (temp_rise_c ** 0.44) * (area_mil2 ** 0.725)
    return {
        "model": "ipc2221_with_ipc2152_plane_screening",
        "evidence": "ANALYTICAL_ESTIMATE",
        "mode": "solve_current",
        "layer": layer,
        "adjacent_plane": adjacent_plane,
        "plane_factor": plane_factor,
        "width_mm": width_mm,
        "width_mil": width_mil,
        "temp_rise_c": temp_rise_c,
        "thickness_mm": thickness_mm,
        "cross_section_mil2": area_mil2,
        "max_current_a": max_i,
        "derated_current_a_80pct": max_i * 0.80,
        "assumptions": [
            "uses IPC-2221 k=0.048 (external) / 0.024 (internal) screening equation",
            "IPC-2152 adjacent-plane multiplier is a conservative estimate (1.30x ext / 1.15x int)",
            "derated_current_a_80pct applies a 20% engineering margin",
        ],
    }


def via_current_estimate(
    drill_mm: float,
    plating_mm: float = 0.020,
    temp_rise_c: float = 10.0,
    current_a: float | None = None,
) -> dict:
    """Estimate plated-through-hole via current capacity using cylindrical barrel area."""
    if drill_mm <= 0 or plating_mm <= 0 or temp_rise_c <= 0:
        raise ValueError("drill_mm, plating_mm, and temp_rise_c must be positive")
    if current_a is not None and current_a < 0:
        raise ValueError("current_a must be nonnegative")

    # Plated barrel cross-sectional area = pi * (d_drill + t_plating) * t_plating
    area_mm2 = math.pi * (drill_mm + plating_mm) * plating_mm
    area_mil2 = area_mm2 / (0.0254 ** 2)
    max_i = 0.048 * (temp_rise_c ** 0.44) * (area_mil2 ** 0.725)
    result = {
        "model": "ipc2221_via_barrel_ampacity",
        "evidence": "ANALYTICAL_ESTIMATE",
        "drill_mm": drill_mm,
        "plating_mm": plating_mm,
        "temp_rise_c": temp_rise_c,
        "barrel_area_mm2": area_mm2,
        "barrel_area_mil2": area_mil2,
        "max_current_per_via_a": max_i,
        "derated_current_per_via_a_80pct": max_i * 0.80,
        "assumptions": [
            "IPC-6012 Class 2 default average wall plating is 0.020 mm (20 um)",
            "uses IPC-2221 external conductor k=0.048 screening constant",
            "compare against TI SNVA021 conservative rule of thumb (200 mA/via) for power transitions",
        ],
    }
    if current_a is not None and current_a > 0:
        result["requested_current_a"] = current_a
        result["recommended_vias_ipc_80pct"] = max(1, math.ceil(current_a / (max_i * 0.80)))
        result["recommended_vias_ti_200ma"] = max(1, math.ceil(current_a / 0.200))
    return result


def crystal_margin(
    freq_mhz: float,
    cl_pf: float,
    c0_pf: float,
    esr_ohm: float,
    gm_ma_per_v: float,
    cs_pf: float = 3.0,
    r_ext_ohm: float = 0.0,
    dl_max_uw: float | None = None,
) -> dict:
    """ST AN2867 crystal load-capacitor, gain-margin, and drive-level screening."""
    if freq_mhz <= 0 or cl_pf <= 0 or esr_ohm <= 0 or gm_ma_per_v <= 0:
        raise ValueError("freq_mhz, cl_pf, esr_ohm, and gm_ma_per_v must be positive")
    if c0_pf < 0 or cs_pf < 0 or r_ext_ohm < 0:
        raise ValueError("c0_pf, cs_pf, and r_ext_ohm must be nonnegative")
    if cs_pf >= cl_pf:
        raise ValueError("stray capacitance cs_pf must be smaller than cl_pf")
    if dl_max_uw is not None and dl_max_uw <= 0:
        raise ValueError("dl_max_uw must be positive")

    f_hz = freq_mhz * 1e6
    c_load_each_pf = 2.0 * (cl_pf - cs_pf)
    c_tot_f = (c0_pf + cl_pf) * 1e-12
    gm_crit_s = 4.0 * (esr_ohm + r_ext_ohm) * ((2.0 * math.pi * f_hz) ** 2) * (c_tot_f ** 2)
    gm_crit_ma_per_v = gm_crit_s * 1e3
    margin = gm_ma_per_v / gm_crit_ma_per_v
    r_ext_initial_ohm = 1.0 / (2.0 * math.pi * f_hz * (c_load_each_pf * 1e-12))

    result = {
        "model": "st_an2867_crystal_screening",
        "evidence": "ANALYTICAL_ESTIMATE",
        "freq_mhz": freq_mhz,
        "cl_pf": cl_pf,
        "cs_pf": cs_pf,
        "c_load_each_pf": c_load_each_pf,
        "gm_ma_per_v": gm_ma_per_v,
        "gm_crit_ma_per_v": gm_crit_ma_per_v,
        "gain_margin": margin,
        "gain_margin_pass": margin >= 5.0,
        "r_ext_initial_ohm": r_ext_initial_ohm,
        "assumptions": [
            "CL1 = CL2 = 2 * (CL - Cs) assuming symmetric oscillator pins",
            "ST AN2867 mandatory gain margin >= 5 for reliable startup across PVT",
            "R_ext initial estimate should be verified by measuring drive level (set to 0 ohm if DL < DL_max)",
        ],
    }
    if dl_max_uw is not None:
        dl_max_w = dl_max_uw * 1e-6
        iq_max_pp_ma = 2.0 * math.sqrt(2.0 * dl_max_w / esr_ohm) * 1e3
        result["dl_max_uw"] = dl_max_uw
        result["iq_max_pp_ma"] = iq_max_pp_ma
    return result


def pdn_target(
    vdd_v: float,
    i_transient_a: float,
    ripple_pct: float = 5.0,
    l_pkg_nh: float = 0.1,
    esl_nh: float = 1.0,
) -> dict:
    """First-pass PDN target impedance, bulk C floor, and parallel MLCC estimate."""
    if vdd_v <= 0 or i_transient_a <= 0 or ripple_pct <= 0 or l_pkg_nh <= 0 or esl_nh <= 0:
        raise ValueError("all pdn-target parameters must be positive")

    z_target_ohm = vdd_v * (ripple_pct / 100.0) / i_transient_a
    c_bulk_min_uf = 160.0 / z_target_ohm
    f_max_hz = z_target_ohm / (2.0 * math.pi * l_pkg_nh * 1e-9)
    f_max_mhz = f_max_hz / 1e6
    min_mlcc = max(1, math.ceil(2.0 * math.pi * f_max_hz * (esl_nh * 1e-9) / z_target_ohm))

    return {
        "model": "bogatin_intel_an574_pdn_target",
        "evidence": "ANALYTICAL_ESTIMATE",
        "vdd_v": vdd_v,
        "i_transient_a": i_transient_a,
        "ripple_pct": ripple_pct,
        "z_target_ohm": z_target_ohm,
        "c_bulk_min_uf": c_bulk_min_uf,
        "f_max_mhz": f_max_mhz,
        "min_parallel_mlcc_count": min_mlcc,
        "assumptions": [
            "bulk capacitance floor assumes 1 kHz regulator bandwidth: C_bulk > 160 uF / Z_target",
            "effective board-PDN ceiling f_max = Z_target / (2 * pi * L_pkg)",
            "verify anti-resonance peaks with PDN impedance simulation or VNA measurement",
        ],
    }


def thermal_via_estimate(
    p_diss_w: float,
    theta_jc_c_per_w: float = 2.0,
    t_ambient_c: float = 25.0,
    t_j_max_c: float = 125.0,
    num_vias: int | None = None,
    theta_single_via: float = 261.0,
) -> dict:
    """TI SNVA419 / AN-2020 copper-area and thermal-via array screening."""
    if p_diss_w <= 0 or theta_single_via <= 0:
        raise ValueError("p_diss_w and theta_single_via must be positive")
    if theta_jc_c_per_w < 0:
        raise ValueError("theta_jc_c_per_w must be nonnegative")
    if t_j_max_c <= t_ambient_c:
        raise ValueError("t_j_max_c must be greater than t_ambient_c")
    if num_vias is not None and num_vias <= 0:
        raise ValueError("num_vias must be positive")

    theta_ja_target = (t_j_max_c - t_ambient_c) / p_diss_w
    delta_theta = theta_ja_target - theta_jc_c_per_w
    area_rule_in2 = 2.37 * p_diss_w
    area_target_in2 = (77.5 / delta_theta) if delta_theta > 0 else None

    recommended_cu_oz = 1
    if p_diss_w > 6.0:
        recommended_cu_oz = 4
    elif p_diss_w > 3.0:
        recommended_cu_oz = 2

    result = {
        "model": "ti_snva419_thermal_screening",
        "evidence": "ANALYTICAL_ESTIMATE",
        "p_diss_w": p_diss_w,
        "theta_jc_c_per_w": theta_jc_c_per_w,
        "theta_ja_target_c_per_w": theta_ja_target,
        "min_copper_area_in2_rule": area_rule_in2,
        "min_copper_area_in2_target": area_target_in2,
        "recommended_min_copper_oz": recommended_cu_oz,
        "theta_single_via_c_per_w": theta_single_via,
        "assumptions": [
            "natural convection baseline (h = 0.001 W/(cm^2*C)), no forced airflow",
            "default single thermal via: 0.30 mm (12 mil) drill, 65 mil length, 0.5 oz plating (261 C/W)",
            "copper heat-spreading saturates above ~40 in^2 (258 cm^2)",
        ],
    }
    if num_vias is not None:
        theta_array = theta_single_via / num_vias
        result["num_vias"] = num_vias
        result["theta_via_array_c_per_w"] = theta_array
        result["estimated_tj_from_via_only_c"] = t_ambient_c + p_diss_w * (theta_jc_c_per_w + theta_array)
    if delta_theta > 0:
        result["max_vias_to_beat_delta_theta"] = max(1, math.ceil(theta_single_via / delta_theta))
    return result


def rounded(value):
    if isinstance(value, float):
        if value != 0.0 and abs(value) < 1e-6:
            return float(f"{value:.6g}")
        return round(value, 6)
    if isinstance(value, dict):
        return {key: rounded(item) for key, item in value.items()}
    if isinstance(value, list):
        return [rounded(item) for item in value]
    return value


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Analytical PCB geometry, timing, resistance, and via screening calculator"
    )
    sub = parser.add_subparsers(dest="command", required=True)

    def add_microstrip_args(p):
        p.add_argument("--er", type=positive, required=True)
        p.add_argument("--height-mm", type=positive, required=True)
        p.add_argument("--width-mm", type=positive, required=True)
        p.add_argument("--thickness-mm", type=nonnegative, default=0.035)

    p = sub.add_parser("microstrip")
    add_microstrip_args(p)

    p = sub.add_parser("diff-microstrip")
    add_microstrip_args(p)
    p.add_argument("--spacing-mm", type=positive, required=True)

    p = sub.add_parser("solve-microstrip")
    p.add_argument("--er", type=positive, required=True)
    p.add_argument("--height-mm", type=positive, required=True)
    p.add_argument("--target-ohm", type=positive, required=True)
    p.add_argument("--thickness-mm", type=nonnegative, default=0.035)

    p = sub.add_parser("solve-diff-microstrip")
    p.add_argument("--er", type=positive, required=True)
    p.add_argument("--height-mm", type=positive, required=True)
    p.add_argument("--spacing-mm", type=positive, required=True)
    p.add_argument("--target-ohm", type=positive, required=True)
    p.add_argument("--thickness-mm", type=nonnegative, default=0.035)

    p = sub.add_parser("stripline")
    p.add_argument("--er", type=positive, required=True)
    p.add_argument("--plane-spacing-mm", type=positive, required=True)
    p.add_argument("--width-mm", type=positive, required=True)
    p.add_argument("--thickness-mm", type=nonnegative, default=0.035)

    p = sub.add_parser("diff-stripline")
    p.add_argument("--er", type=positive, required=True)
    p.add_argument("--plane-spacing-mm", type=positive, required=True)
    p.add_argument("--width-mm", type=positive, required=True)
    p.add_argument("--spacing-mm", type=positive, required=True)
    p.add_argument("--thickness-mm", type=nonnegative, default=0.035)

    p = sub.add_parser("via")
    p.add_argument("--board-thickness-mm", type=positive, required=True)
    p.add_argument("--drill-mm", type=positive, required=True)
    p.add_argument("--stub-mm", type=nonnegative, default=0.0)
    p.add_argument("--er", type=positive, required=True)
    p.add_argument("--frequency-ghz", type=positive, required=True)
    p.add_argument("--return-via-distance-mm", type=positive)

    p = sub.add_parser("edge-screen")
    p.add_argument("--rise-time-ns", type=positive, required=True)
    p.add_argument("--route-length-mm", type=positive, required=True)
    p.add_argument("--er", type=positive, required=True)

    p = sub.add_parser("trace-dc")
    p.add_argument("--length-mm", type=positive, required=True)
    p.add_argument("--width-mm", type=positive, required=True)
    p.add_argument("--thickness-mm", type=positive, required=True)
    p.add_argument("--temperature-c", type=float, default=20.0)
    p.add_argument("--current-a", type=nonnegative)

    p = sub.add_parser("skin-depth")
    p.add_argument("--frequency-ghz", type=positive, required=True)
    p.add_argument("--conductivity-s-per-m", type=positive, default=58e6)

    p = sub.add_parser("ipc2152")
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument("--current-a", type=positive)
    group.add_argument("--width-mm", type=positive)
    p.add_argument("--temp-rise-c", type=positive, default=10.0)
    p.add_argument("--thickness-mm", type=positive, default=0.035)
    p.add_argument("--layer", choices=("external", "internal"), default="external")
    p.add_argument("--adjacent-plane", action="store_true")

    p = sub.add_parser("via-current")
    p.add_argument("--drill-mm", type=positive, required=True)
    p.add_argument("--plating-mm", type=positive, default=0.020)
    p.add_argument("--temp-rise-c", type=positive, default=10.0)
    p.add_argument("--current-a", type=nonnegative)

    p = sub.add_parser("crystal-margin")
    p.add_argument("--freq-mhz", type=positive, required=True)
    p.add_argument("--cl-pf", type=positive, required=True)
    p.add_argument("--c0-pf", type=nonnegative, required=True)
    p.add_argument("--esr-ohm", type=positive, required=True)
    p.add_argument("--gm-ma-per-v", type=positive, required=True)
    p.add_argument("--cs-pf", type=nonnegative, default=3.0)
    p.add_argument("--r-ext-ohm", type=nonnegative, default=0.0)
    p.add_argument("--dl-max-uw", type=positive)

    p = sub.add_parser("pdn-target")
    p.add_argument("--vdd-v", type=positive, required=True)
    p.add_argument("--i-transient-a", type=positive, required=True)
    p.add_argument("--ripple-pct", type=positive, default=5.0)
    p.add_argument("--l-pkg-nh", type=positive, default=0.1)
    p.add_argument("--esl-nh", type=positive, default=1.0)

    p = sub.add_parser("thermal-via")
    p.add_argument("--p-diss-w", type=positive, required=True)
    p.add_argument("--theta-jc-c-per-w", type=nonnegative, default=2.0)
    p.add_argument("--t-ambient-c", type=float, default=25.0)
    p.add_argument("--t-j-max-c", type=float, default=125.0)
    p.add_argument("--num-vias", type=int)
    p.add_argument("--theta-single-via", type=positive, default=261.0)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        if args.command == "microstrip":
            result = asdict(
                microstrip(args.er, args.height_mm, args.width_mm, args.thickness_mm)
            )
        elif args.command == "diff-microstrip":
            result = diff_microstrip(
                args.er,
                args.height_mm,
                args.width_mm,
                args.spacing_mm,
                args.thickness_mm,
            )
        elif args.command == "solve-microstrip":
            width, result = solve_width(
                lambda w: asdict(
                    microstrip(args.er, args.height_mm, w, args.thickness_mm)
                ),
                args.target_ohm,
                args.height_mm,
            )
            result = {"solved_width_mm": width, **result}
        elif args.command == "solve-diff-microstrip":
            width, result = solve_width(
                lambda w: diff_microstrip(
                    args.er, args.height_mm, w, args.spacing_mm, args.thickness_mm
                ),
                args.target_ohm,
                args.height_mm,
            )
            result = {"solved_width_mm": width, **result}
        elif args.command == "stripline":
            result = stripline(
                args.er, args.plane_spacing_mm, args.width_mm, args.thickness_mm
            )
        elif args.command == "diff-stripline":
            result = diff_stripline(
                args.er,
                args.plane_spacing_mm,
                args.width_mm,
                args.spacing_mm,
                args.thickness_mm,
            )
        elif args.command == "via":
            result = via_estimate(
                args.board_thickness_mm,
                args.drill_mm,
                args.stub_mm,
                args.er,
                args.frequency_ghz,
                args.return_via_distance_mm,
            )
        elif args.command == "edge-screen":
            result = edge_screening(args.rise_time_ns, args.route_length_mm, args.er)
        elif args.command == "trace-dc":
            result = trace_dc(
                args.length_mm,
                args.width_mm,
                args.thickness_mm,
                args.temperature_c,
                args.current_a,
            )
        elif args.command == "skin-depth":
            result = skin_depth(args.frequency_ghz, args.conductivity_s_per_m)
        elif args.command == "ipc2152":
            result = ipc2152_trace(
                current_a=args.current_a,
                width_mm=args.width_mm,
                temp_rise_c=args.temp_rise_c,
                thickness_mm=args.thickness_mm,
                layer=args.layer,
                adjacent_plane=args.adjacent_plane,
            )
        elif args.command == "via-current":
            result = via_current_estimate(
                drill_mm=args.drill_mm,
                plating_mm=args.plating_mm,
                temp_rise_c=args.temp_rise_c,
                current_a=args.current_a,
            )
        elif args.command == "crystal-margin":
            result = crystal_margin(
                freq_mhz=args.freq_mhz,
                cl_pf=args.cl_pf,
                c0_pf=args.c0_pf,
                esr_ohm=args.esr_ohm,
                gm_ma_per_v=args.gm_ma_per_v,
                cs_pf=args.cs_pf,
                r_ext_ohm=args.r_ext_ohm,
                dl_max_uw=args.dl_max_uw,
            )
        elif args.command == "pdn-target":
            result = pdn_target(
                vdd_v=args.vdd_v,
                i_transient_a=args.i_transient_a,
                ripple_pct=args.ripple_pct,
                l_pkg_nh=args.l_pkg_nh,
                esl_nh=args.esl_nh,
            )
        elif args.command == "thermal-via":
            result = thermal_via_estimate(
                p_diss_w=args.p_diss_w,
                theta_jc_c_per_w=args.theta_jc_c_per_w,
                t_ambient_c=args.t_ambient_c,
                t_j_max_c=args.t_j_max_c,
                num_vias=args.num_vias,
                theta_single_via=args.theta_single_via,
            )
        else:
            raise AssertionError("unreachable")
    except ValueError as error:
        print(json.dumps({"error": str(error)}, ensure_ascii=False), file=sys.stderr)
        return 2

    print(json.dumps(rounded(result), ensure_ascii=False, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
