#!/usr/bin/env python3

import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills" / "pcb-design" / "scripts"))

import pcb_calc


class PcbCalcTests(unittest.TestCase):
    def test_microstrip_golden_vector(self):
        result = pcb_calc.microstrip(4.1, 0.18, 0.33, 0.035)
        self.assertAlmostEqual(result.impedance_ohm, 50.287797, places=5)
        self.assertAlmostEqual(result.effective_er, 3.13858, places=5)
        self.assertEqual(result.evidence, "ANALYTICAL_ESTIMATE")

    def test_diff_microstrip_golden_vector(self):
        result = pcb_calc.diff_microstrip(4.1, 0.18, 0.25, 0.18, 0.035)
        self.assertAlmostEqual(result["differential_impedance_ohm"], 95.083989, places=5)
        self.assertAlmostEqual(result["odd_mode_impedance_ohm"], 47.541994, places=5)

    def test_impedance_decreases_as_width_increases(self):
        narrow = pcb_calc.microstrip(4.1, 0.18, 0.15, 0.035)
        wide = pcb_calc.microstrip(4.1, 0.18, 0.35, 0.035)
        self.assertGreater(narrow.impedance_ohm, wide.impedance_ohm)

    def test_diff_impedance_increases_as_pair_spacing_increases(self):
        close = pcb_calc.diff_microstrip(4.1, 0.18, 0.25, 0.1, 0.035)
        far = pcb_calc.diff_microstrip(4.1, 0.18, 0.25, 0.3, 0.035)
        self.assertLess(
            close["differential_impedance_ohm"],
            far["differential_impedance_ohm"],
        )

    def test_width_solver_hits_target(self):
        width, result = pcb_calc.solve_width(
            lambda candidate: vars(
                pcb_calc.microstrip(4.1, 0.18, candidate, 0.035)
            ),
            50,
            0.18,
        )
        self.assertGreater(width, 0)
        self.assertAlmostEqual(result["impedance_ohm"], 50, places=6)

    def test_via_golden_vector(self):
        result = pcb_calc.via_estimate(1.6, 0.3, 1.0, 4.1, 5.0, 1.0)
        self.assertAlmostEqual(result["barrel_inductance_nh"], 1.299287, places=5)
        self.assertAlmostEqual(
            result["quarter_wave_stub_resonance_ghz"],
            37.014235,
            places=5,
        )
        self.assertTrue(math.isfinite(result["dielectric_wavelength_mm"]))

    def test_edge_screening_golden_vector_and_classification(self):
        result = pcb_calc.edge_screening(1.0, 25.0, 4.0)
        self.assertAlmostEqual(result["one_way_delay_ps"], 166.782048, places=5)
        self.assertAlmostEqual(result["gaussian_3db_bandwidth_ghz"], 0.35)
        self.assertEqual(result["classification"], "transmission_line_review")

    def test_edge_screening_shorter_route_reduces_ratio(self):
        short = pcb_calc.edge_screening(1.0, 5.0, 4.0)
        long = pcb_calc.edge_screening(1.0, 25.0, 4.0)
        self.assertLess(
            short["flight_time_to_rise_time"],
            long["flight_time_to_rise_time"],
        )

    def test_trace_dc_golden_vector_and_current_outputs(self):
        result = pcb_calc.trace_dc(100.0, 0.25, 0.035, 20.0, 1.0)
        self.assertAlmostEqual(result["resistance_ohm"], 0.19704, places=5)
        self.assertAlmostEqual(result["voltage_drop_v"], 0.19704, places=5)
        self.assertAlmostEqual(result["power_loss_w"], 0.19704, places=5)

    def test_trace_dc_resistance_increases_with_temperature(self):
        cold = pcb_calc.trace_dc(100.0, 0.25, 0.035, 20.0)
        hot = pcb_calc.trace_dc(100.0, 0.25, 0.035, 80.0)
        self.assertGreater(hot["resistance_ohm"], cold["resistance_ohm"])

    def test_skin_depth_golden_vector_and_frequency_trend(self):
        low = pcb_calc.skin_depth(1.0)
        high = pcb_calc.skin_depth(4.0)
        self.assertAlmostEqual(low["skin_depth_um"], 2.089807, places=5)
        self.assertAlmostEqual(high["skin_depth_um"], low["skin_depth_um"] / 2.0)

    def test_rejects_unphysical_geometry(self):
        with self.assertRaises(ValueError):
            pcb_calc.microstrip(4.1, 0.18, 0.25, 0.18)
        with self.assertRaises(ValueError):
            pcb_calc.stripline(4.1, 0.3, 0.1, 0.15)
        with self.assertRaises(ValueError):
            pcb_calc.via_estimate(1.6, 0.3, 1.7, 4.1, 5.0, None)
        with self.assertRaises(ValueError):
            pcb_calc.edge_screening(0.0, 10.0, 4.1)
        with self.assertRaises(ValueError):
            pcb_calc.trace_dc(10.0, 0.2, 0.0)
        with self.assertRaises(ValueError):
            pcb_calc.skin_depth(0.0)

    def test_ipc2152_width_and_current_modes(self):
        w_res = pcb_calc.ipc2152_trace(current_a=2.0, temp_rise_c=10.0, thickness_mm=0.035, layer="external")
        self.assertGreater(w_res["required_width_mm"], 0.5)
        self.assertEqual(w_res["mode"], "solve_width")
        i_res = pcb_calc.ipc2152_trace(width_mm=w_res["required_width_mm"], temp_rise_c=10.0, thickness_mm=0.035, layer="external")
        self.assertAlmostEqual(i_res["max_current_a"], 2.0, places=5)
        # Internal layer requires wider trace than external
        w_int = pcb_calc.ipc2152_trace(current_a=2.0, temp_rise_c=10.0, thickness_mm=0.035, layer="internal")
        self.assertGreater(w_int["required_width_mm"], w_res["required_width_mm"])
        # Adjacent plane lowers required width
        w_plane = pcb_calc.ipc2152_trace(current_a=2.0, temp_rise_c=10.0, thickness_mm=0.035, layer="external", adjacent_plane=True)
        self.assertLess(w_plane["required_width_mm"], w_res["required_width_mm"])

    def test_via_current_estimate(self):
        res = pcb_calc.via_current_estimate(drill_mm=0.3, plating_mm=0.020, temp_rise_c=10.0, current_a=2.0)
        self.assertGreater(res["max_current_per_via_a"], 0.5)
        self.assertEqual(res["recommended_vias_ti_200ma"], 10)
        self.assertGreaterEqual(res["recommended_vias_ipc_80pct"], 1)

    def test_crystal_margin_pass_and_fail(self):
        res_pass = pcb_calc.crystal_margin(freq_mhz=8.0, cl_pf=12.0, c0_pf=5.0, esr_ohm=60.0, gm_ma_per_v=10.0, cs_pf=3.0, dl_max_uw=100.0)
        self.assertAlmostEqual(res_pass["c_load_each_pf"], 18.0, places=5)
        self.assertTrue(res_pass["gain_margin_pass"])
        self.assertGreater(res_pass["iq_max_pp_ma"], 0.0)
        res_fail = pcb_calc.crystal_margin(freq_mhz=25.0, cl_pf=18.0, c0_pf=7.0, esr_ohm=100.0, gm_ma_per_v=2.0, cs_pf=3.0)
        self.assertFalse(res_fail["gain_margin_pass"])

    def test_pdn_target_golden(self):
        res = pcb_calc.pdn_target(vdd_v=1.0, i_transient_a=0.5, ripple_pct=5.0, l_pkg_nh=0.1, esl_nh=1.0)
        self.assertAlmostEqual(res["z_target_ohm"], 0.1, places=6)
        self.assertAlmostEqual(res["c_bulk_min_uf"], 1600.0, places=4)
        self.assertGreaterEqual(res["min_parallel_mlcc_count"], 1)

    def test_thermal_via_estimate(self):
        res = pcb_calc.thermal_via_estimate(p_diss_w=4.0, theta_jc_c_per_w=2.0, t_ambient_c=25.0, t_j_max_c=125.0, num_vias=16)
        self.assertAlmostEqual(res["theta_ja_target_c_per_w"], 25.0, places=5)
        self.assertEqual(res["recommended_min_copper_oz"], 2)
        self.assertAlmostEqual(res["theta_via_array_c_per_w"], 261.0 / 16.0, places=5)
        self.assertGreaterEqual(res["max_vias_to_beat_delta_theta"], 1)


if __name__ == "__main__":
    unittest.main()
