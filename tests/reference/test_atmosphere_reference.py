#!/usr/bin/env python3
"""Self-tests for the independent atmospheric RF delay reference.

Run from the repository root (standard library only, Python 3.9+):

    python3 -I -m unittest discover -s tests/reference -p 'test_atmosphere_reference.py' -v
"""

import json
import math
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import atmosphere_reference as ref  # noqa: E402

FIXTURES = os.path.join(HERE, ref.FIXTURE_DIR)


def _midpoint_integral(f, a, b, panels=2000):
    """Independent Richardson-extrapolated composite midpoint quadrature."""
    def mid(n):
        h = (b - a) / n
        return sum(f(a + (i + 0.5) * h) for i in range(n)) * h

    m1 = mid(panels)
    m2 = mid(2 * panels)
    return (4.0 * m2 - m1) / 3.0


class Wgs84Geometry(unittest.TestCase):
    def test_axes_and_round_trip(self):
        # Exact semi-major axis at equator, semi-minor at poles.
        self.assertEqual(ref.geodetic_to_ecef(0.0, 0.0, 0.0), (ref.WGS84_A_M, 0.0, 0.0))
        x, y, z = ref.geodetic_to_ecef(0.5 * math.pi, 0.0, 0.0)
        self.assertAlmostEqual(x, 0.0, places=9)
        self.assertAlmostEqual(y, 0.0, places=9)
        self.assertAlmostEqual(z, ref.WGS84_B_M, places=9)

        samples = [
            (0.0, 0.0, 0.0),
            (0.0, 120.0, -5000.0),
            (45.0, -75.0, 10000.0),
            (-33.8, 151.2, 550000.0),
            (75.0, 179.9, 20200000.0),
            (89.999, -45.0, 100.0),
            (90.0, 0.0, 2500.0),
            (-90.0, 0.0, -200.0),
        ]
        for lat_d, lon_d, h_m in samples:
            lat = math.radians(lat_d)
            lon = math.radians(lon_d)
            xyz = ref.geodetic_to_ecef(lat, lon, h_m)
            lat2, lon2, h2 = ref.ecef_to_geodetic(*xyz)
            self.assertAlmostEqual(lat2, lat, delta=1e-13, msg=(lat_d, lon_d, h_m))
            if abs(lat_d) < 90.0:
                self.assertAlmostEqual(lon2, lon, delta=1e-13, msg=(lat_d, lon_d, h_m))
            self.assertAlmostEqual(h2, h_m, delta=1e-8, msg=(lat_d, lon_d, h_m))


class KlobucharModel(unittest.TestCase):
    def test_hand_calculation_is_gps_200(self):
        # Independent step-by-step evaluation of IS-GPS-200 Figure 20-4.
        lat_rad = math.radians(40.0)
        lon_rad = math.radians(-100.0)
        az_rad = math.radians(210.0)
        el_rad = math.radians(20.0)
        tod = 74500.0
        alpha = [3.82e-8, 1.49e-8, -1.79e-7, 0.0]
        beta = [1.43e5, 0.0, -3.28e5, 1.13e5]

        e_sc = el_rad / math.pi
        psi = 0.0137 / (e_sc + 0.11) - 0.022
        phi_i = max(-0.416, min(0.416, lat_rad / math.pi + psi * math.cos(az_rad)))
        lam_i = lon_rad / math.pi + psi * math.sin(az_rad) / math.cos(phi_i * math.pi)
        phi_m = phi_i + 0.064 * math.cos((lam_i - 1.617) * math.pi)
        t = (43200.0 * lam_i + tod) % 86400.0
        f_slant = 1.0 + 16.0 * (0.53 - e_sc) ** 3
        per = max(72000.0, sum(beta[n] * (phi_m ** n) for n in range(4)))
        amp = max(0.0, sum(alpha[n] * (phi_m ** n) for n in range(4)))
        x = 2.0 * math.pi * (t - 50400.0) / per
        self.assertLess(abs(x), 1.57)
        t_l1 = f_slant * (5e-9 + amp * (1.0 - x * x / 2.0 + x ** 4 / 24.0))

        r = ref.klobuchar_delay(lat_rad, lon_rad, az_rad, el_rad, tod, alpha, beta, ref.GPS_L1_HZ)
        self.assertAlmostEqual(r["expected"]["x"], x, places=14)
        self.assertAlmostEqual(r["expected"]["delay_l1_s"], t_l1, places=18)
        self.assertEqual(r["expected"]["delay_s"], r["expected"]["delay_l1_s"])

    def test_day_night_boundary_step(self):
        alpha = [2.0e-8, 0.0, 0.0, 0.0]
        beta = [80000.0, 0.0, 0.0, 0.0]
        # az=0, lon=0 => lam_i = 0 => local time == gps_tod_s
        dt_in = 1.569999 * 80000.0 / (2.0 * math.pi)
        dt_out = 1.570001 * 80000.0 / (2.0 * math.pi)
        r_in = ref.klobuchar_delay(0.5, 0.0, 0.0, 0.5, 50400.0 + dt_in, alpha, beta, ref.GPS_L1_HZ)
        r_out = ref.klobuchar_delay(0.5, 0.0, 0.0, 0.5, 50400.0 + dt_out, alpha, beta, ref.GPS_L1_HZ)
        self.assertTrue(r_in["breakdown"]["day_branch"])
        self.assertFalse(r_out["breakdown"]["day_branch"])
        f_slant = r_in["breakdown"]["slant_factor"]
        # Night branch is exactly 5 ns * F; day branch just inside 1.57 is larger by ~0.020705 * AMP * F.
        self.assertAlmostEqual(r_out["expected"]["delay_l1_s"], 5e-9 * f_slant, places=18)
        expected_step = f_slant * 2.0e-8 * (1.0 - 1.57 ** 2 / 2.0 + 1.57 ** 4 / 24.0)
        self.assertAlmostEqual(
            r_in["expected"]["delay_l1_s"] - r_out["expected"]["delay_l1_s"],
            expected_step,
            delta=1e-13,
        )

    def test_clamps_wrap_and_frequency_scaling(self):
        a = [1.5e-8, 0.0, 0.0, 0.0]
        b = [80000.0, 0.0, 0.0, 0.0]
        # Negative elevation evaluated at 0.
        r0 = ref.klobuchar_delay(0.7, 0.2, 1.0, 0.0, 50400.0, a, b, ref.GPS_L1_HZ)
        rn = ref.klobuchar_delay(0.7, 0.2, 1.0, math.radians(-12.0), 50400.0, a, b, ref.GPS_L1_HZ)
        self.assertEqual(r0["expected"], rn["expected"])

        # gps_tod_s periodicity modulo 86400.
        r_plus = ref.klobuchar_delay(0.7, 0.2, 1.0, 0.5, 50400.0 + 86400.0, a, b, ref.GPS_L1_HZ)
        r_base = ref.klobuchar_delay(0.7, 0.2, 1.0, 0.5, 50400.0, a, b, ref.GPS_L1_HZ)
        self.assertAlmostEqual(r_plus["expected"]["delay_l1_s"], r_base["expected"]["delay_l1_s"], places=17)

        # Negative AMP clamps to 0 -> 5 ns * F even at x = 0.
        r_neg_amp = ref.klobuchar_delay(0.5, 0.0, 0.0, 0.5, 50400.0, [-5e-8, 0.0, 0.0, 0.0], b, ref.GPS_L1_HZ)
        self.assertEqual(r_neg_amp["breakdown"]["amp_s"], 0.0)
        self.assertAlmostEqual(r_neg_amp["expected"]["delay_l1_s"], 5e-9 * r_neg_amp["breakdown"]["slant_factor"], places=18)

        # Small PER clamps to 72000.
        r_small_per = ref.klobuchar_delay(0.5, 0.0, 0.0, 0.5, 54000.0, a, [40000.0, 0.0, 0.0, 0.0], ref.GPS_L1_HZ)
        self.assertEqual(r_small_per["breakdown"]["per_s"], 72000.0)
        self.assertAlmostEqual(r_small_per["expected"]["x"], 2.0 * math.pi * 3600.0 / 72000.0, places=14)

        # phi_i clamp near poles.
        r_np = ref.klobuchar_delay(math.radians(89.0), 0.0, 0.0, 0.1, 50400.0, a, b, ref.GPS_L1_HZ)
        r_sp = ref.klobuchar_delay(math.radians(-89.0), 0.0, math.pi, 0.1, 50400.0, a, b, ref.GPS_L1_HZ)
        self.assertEqual(r_np["breakdown"]["phi_i_sc"], 0.416)
        self.assertEqual(r_sp["breakdown"]["phi_i_sc"], -0.416)

        # Exact (f_L1 / f)^2 scaling.
        r_l2 = ref.klobuchar_delay(0.7, 0.2, 1.0, 0.5, 50400.0, a, b, 1227.60e6)
        self.assertAlmostEqual(
            r_l2["expected"]["delay_s"] / r_base["expected"]["delay_l1_s"],
            (1575.42 / 1227.60) ** 2,
            places=14,
        )


class SaastamoinenNiellModel(unittest.TestCase):
    def test_hand_check_zenith_and_dry_limit(self):
        # At lat = 45 deg, cos(2*lat) = 0, h = 0 -> denom = 1.0 exactly.
        r = ref.saastamoinen_niell(1013.25, 288.15, 10.0, math.radians(45.0), 0.0, 28.0, 0.5 * math.pi)
        e = r["expected"]
        self.assertAlmostEqual(e["zhd_m"], 0.0022768 * 1013.25, places=12)
        self.assertAlmostEqual(e["zwd_m"], 0.002277 * (1255.0 / 288.15 + 0.05) * 10.0, places=12)
        self.assertAlmostEqual(e["niell_hydrostatic"], 1.0, places=15)
        self.assertAlmostEqual(e["niell_wet"], 1.0, places=15)
        self.assertAlmostEqual(e["slant_niell_m"], e["zhd_m"] + e["zwd_m"], places=12)
        self.assertAlmostEqual(e["slant_cosecant_m"], e["zhd_m"] + e["zwd_m"], places=12)

        # Height correction vanishes at zenith even for h = 3000 m.
        r_hi = ref.saastamoinen_niell(700.0, 270.0, 0.0, math.radians(45.0), 3000.0, 100.0, 0.5 * math.pi)
        self.assertEqual(r_hi["expected"]["zwd_m"], 0.0)
        self.assertAlmostEqual(r_hi["expected"]["niell_hydrostatic"], 1.0, places=15)

    def test_niell_height_correction_and_symmetry(self):
        # Niell (1996) Fig. 4: dm/dh ~ +0.022 / km at 5 deg elevation.
        r0 = ref.saastamoinen_niell(1013.25, 288.15, 10.0, math.radians(45.0), 0.0, 28.0, math.radians(5.0))
        r1 = ref.saastamoinen_niell(1013.25, 288.15, 10.0, math.radians(45.0), 1000.0, 28.0, math.radians(5.0))
        dm = r1["expected"]["niell_hydrostatic"] - r0["expected"]["niell_hydrostatic"]
        self.assertGreater(dm, 0.020)
        self.assertLess(dm, 0.024)
        self.assertAlmostEqual(dm, r1["breakdown"]["dm_dh_per_km"], places=14)

        # Southern hemisphere +0.5 cycle shift equals Northern hemisphere half a year later.
        rn = ref.saastamoinen_niell(1000.0, 280.0, 8.0, math.radians(45.0), 0.0, 28.0 + 365.25 / 2.0, math.radians(5.0))
        rs = ref.saastamoinen_niell(1000.0, 280.0, 8.0, math.radians(-45.0), 0.0, 28.0, math.radians(5.0))
        self.assertAlmostEqual(rn["expected"]["niell_hydrostatic"], rs["expected"]["niell_hydrostatic"], places=14)
        self.assertAlmostEqual(rn["expected"]["niell_wet"], rs["expected"]["niell_wet"], places=14)

        # Latitude clamping outside [15, 75] deg.
        r_eq = ref.saastamoinen_niell(1000.0, 290.0, 15.0, 0.0, 0.0, 50.0, math.radians(5.0))
        r_15 = ref.saastamoinen_niell(1000.0, 290.0, 15.0, math.radians(15.0), 0.0, 50.0, math.radians(5.0))
        self.assertAlmostEqual(r_eq["expected"]["niell_hydrostatic"], r_15["expected"]["niell_hydrostatic"], places=15)
        self.assertAlmostEqual(r_eq["expected"]["niell_wet"], r_15["expected"]["niell_wet"], places=15)

        r_75 = ref.saastamoinen_niell(1000.0, 260.0, 2.0, math.radians(75.0), 0.0, 50.0, math.radians(5.0))
        r_85 = ref.saastamoinen_niell(1000.0, 260.0, 2.0, math.radians(85.0), 0.0, 50.0, math.radians(5.0))
        self.assertAlmostEqual(r_75["expected"]["niell_hydrostatic"], r_85["expected"]["niell_hydrostatic"], places=15)
        self.assertAlmostEqual(r_75["expected"]["niell_wet"], r_85["expected"]["niell_wet"], places=15)

        # Curved-Earth Niell slant delay is strictly less than flat-Earth cosecant for el < 90 deg.
        for el_d in (2.0, 5.0, 15.0, 45.0):
            rr = ref.saastamoinen_niell(1013.25, 288.15, 10.0, math.radians(45.0), 0.0, 100.0, math.radians(el_d))
            self.assertLess(rr["expected"]["slant_niell_m"], rr["expected"]["slant_cosecant_m"])


class SaturationModel(unittest.TestCase):
    def test_hand_checks_and_monotonicity(self):
        # At t = 0 C, exp(0) = 1 exactly.
        r0 = ref.saturation_vapour_pressure_hpa(0.0, 0.0)
        self.assertAlmostEqual(r0["breakdown"]["enhancement_factor"], 1.00072, places=15)
        self.assertAlmostEqual(r0["expected"]["e_s_hpa"], 1.00072 * 6.1121, places=12)

        r_std = ref.saturation_vapour_pressure_hpa(0.0, 1013.25)
        ef_expected = 1.0 + 1e-4 * (7.2 + 1013.25 * 0.0320)
        self.assertAlmostEqual(r_std["breakdown"]["enhancement_factor"], ef_expected, places=15)
        self.assertAlmostEqual(r_std["expected"]["e_s_hpa"], ef_expected * 6.1121, places=12)

        # Boiling point sanity: pure water saturation pressure at 100 C is ~1013.25 hPa.
        r_boil = ref.saturation_vapour_pressure_hpa(100.0, 1013.25)
        self.assertAlmostEqual(r_boil["breakdown"]["pure_e_s_hpa"], 1013.25, delta=1.0)

        # Strictly increasing with temperature.
        prev = 0.0
        for tc in range(-40, 101, 5):
            val = ref.saturation_vapour_pressure_hpa(float(tc), 1013.25)["expected"]["e_s_hpa"]
            self.assertGreater(val, prev)
            prev = val


class RefractivityModel(unittest.TestCase):
    def test_p835_layer_continuity_and_limits(self):
        # Continuous across every internal geopotential layer boundary.
        for h_m in ref.P835_BOUNDARY_HEIGHTS_M:
            n_below = ref.reference_refractivity(h_m - 1e-6, 1.0)
            n_at = ref.reference_refractivity(h_m, 1.0)
            n_above = ref.reference_refractivity(h_m + 1e-6, 1.0)
            self.assertAlmostEqual(n_below, n_at, delta=1e-7, msg=h_m)
            self.assertAlmostEqual(n_at, n_above, delta=1e-7, msg=h_m)

        # Chained base pressures match ITU-R P.835-7 printed 7-digit values to <= 2e-7 relative.
        printed_p = (1013.25, 226.3226, 54.74980, 8.680422, 1.109106, 0.6694167, 0.03956649)
        for layer, p_lit in zip(ref.P835_LAYERS, printed_p):
            self.assertLess(abs(layer[4] - p_lit) / p_lit, 2e-7)

        # Clamping below sea level and zero at/above top.
        self.assertEqual(ref.reference_refractivity(-500.0, 1.0), ref.reference_refractivity(0.0, 1.0))
        self.assertGreater(ref.reference_refractivity(85999.9, 1.0), 0.0)
        self.assertEqual(ref.reference_refractivity(86000.0, 1.0), 0.0)
        self.assertEqual(ref.reference_refractivity(100000.0, 1.0), 0.0)

        # pressure_scale scales only the dry/total-P term, linearly.
        n0 = ref.reference_refractivity(3000.0, 0.0)
        n1 = ref.reference_refractivity(3000.0, 1.0)
        n2 = ref.reference_refractivity(3000.0, 2.0)
        self.assertAlmostEqual(n2 - n1, n1 - n0, places=12)

    def test_surface_profile_and_analytic_vertical_integral(self):
        p0, t0, e0, h0 = 1013.25, 288.15, 10.0, 500.0
        self.assertEqual(ref.surface_refractivity(-100.0, p0, t0, e0, h0), ref.surface_refractivity(0.0, p0, t0, e0, h0))
        self.assertGreater(ref.surface_refractivity(99999.0, p0, t0, e0, h0), 0.0)
        self.assertEqual(ref.surface_refractivity(100000.0, p0, t0, e0, h0), 0.0)

        # Exact vertical integral along WGS84 normal from z1 = 0 to z2 = 10000 m and 0 to 100000 m.
        hh = ref.SURFACE_RD_M2_S2_K * t0 / ref.SURFACE_GM_M_S2
        n_dry0 = 77.6 * p0 / t0
        n_wet0 = -5.6 * e0 / t0 + 3.75e5 * e0 / (t0 * t0)
        for z2 in (10000.0, 100000.0, 200000.0):
            z_top = min(z2, ref.SURFACE_TOP_M)
            analytic = 1e-6 * (
                n_dry0 * hh * (math.exp(h0 / hh) - math.exp(-(z_top - h0) / hh))
                + n_wet0 * 2000.0 * (math.exp(h0 / 2000.0) - math.exp(-(z_top - h0) / 2000.0))
            )
            a = ref.geodetic_to_ecef(math.radians(40.0), math.radians(-105.0), 0.0)
            b = ref.geodetic_to_ecef(math.radians(40.0), math.radians(-105.0), z2)
            r = ref.integrate_refractivity_path(
                a, b, "surface", {"p0_hpa": p0, "t0_k": t0, "e0_hpa": e0, "h0_m": h0}
            )
            self.assertAlmostEqual(r["expected"]["excess_m"], analytic, delta=1e-10, msg=z2)
            self.assertLessEqual(r["expected"]["estimated_error_m"], 1e-8)

    def test_independent_quadrature_cross_check(self):
        # Cross-check vertical reference zenith delay (0 to 86 km) against independent
        # composite midpoint quadrature over each layer separately.
        bounds = (0.0,) + ref.P835_BOUNDARY_HEIGHTS_M + (ref.P835_TOP_M,)
        indep = 0.0
        for h_lo, h_hi in zip(bounds[:-1], bounds[1:]):
            indep += _midpoint_integral(lambda h: 1e-6 * ref.reference_refractivity(h, 1.0), h_lo, h_hi, panels=2000)

        a = ref.geodetic_to_ecef(math.radians(45.0), 0.0, 0.0)
        b = ref.geodetic_to_ecef(math.radians(45.0), 0.0, 20200e3)
        r = ref.integrate_refractivity_path(a, b, "reference", {"pressure_scale": 1.0})
        self.assertAlmostEqual(r["expected"]["excess_m"], indep, delta=1e-9)
        # Physically near ~2.40 m standard zenith tropospheric delay.
        self.assertAlmostEqual(r["expected"]["excess_m"], 2.401, delta=0.005)

    def test_swap_symmetry_and_dip_below_ellipsoid(self):
        a = ref.geodetic_to_ecef(math.radians(45.0), 0.0, 0.0)
        b = ref.geodetic_to_ecef(math.radians(45.5), 0.0, 0.0)
        chord = math.sqrt(sum((bi - ai) ** 2 for ai, bi in zip(a, b)))
        r_ab = ref.integrate_refractivity_path(a, b, "reference", {"pressure_scale": 1.0})
        r_ba = ref.integrate_refractivity_path(b, a, "reference", {"pressure_scale": 1.0})
        self.assertAlmostEqual(r_ab["expected"]["excess_m"], r_ba["expected"]["excess_m"], delta=1e-12)
        # Entire sea-level chord lies below the ellipsoid -> exact 1e-6 * N(0) * chord.
        self.assertLess(r_ab["breakdown"]["min_height_m"], 0.0)
        self.assertAlmostEqual(
            r_ab["expected"]["excess_m"], 1e-6 * ref.reference_refractivity(0.0, 1.0) * chord, delta=1e-12
        )


class IonexModel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.text = ref.generate_synthetic_ionex()
        cls.ionex = ref.parse_ionex(cls.text)

    def test_strict_ionex_1_0_columns_and_structure(self):
        lines = self.text.splitlines()
        labels_seen = []
        data_line_count = 0
        for line in lines:
            if len(line) == 80 and line[60:80].strip():
                label = line[60:80].strip()
                if any(c.isalpha() for c in label):
                    labels_seen.append(label)
                    continue
            # Otherwise it must be a 16I5 data line (either 80 chars = 16 ints, or 15 chars = 3 ints).
            self.assertIn(len(line), (80, 15), msg=repr(line))
            data_line_count += 1

        self.assertEqual(labels_seen[0], "IONEX VERSION / TYPE")
        self.assertEqual(labels_seen[-1], "END OF FILE")
        for req in (
            "EPOCH OF FIRST MAP", "EPOCH OF LAST MAP", "INTERVAL",
            "# OF MAPS IN FILE", "MAPPING FUNCTION", "BASE RADIUS",
            "MAP DIMENSION", "HGT1 / HGT2 / DHGT", "LAT1 / LAT2 / DLAT",
            "LON1 / LON2 / DLON", "EXPONENT", "COMMENT", "END OF HEADER",
            "START OF TEC MAP", "END OF TEC MAP", "START OF RMS MAP", "END OF RMS MAP",
        ):
            self.assertIn(req, labels_seen)

        # 4 TEC maps + 1 RMS map = 5 maps * 18 lat rows * 2 data lines = 180 data lines.
        self.assertEqual(data_line_count, 5 * 18 * 2)
        self.assertEqual(len(self.ionex["maps"]), 4)
        self.assertEqual([m["exponent"] for m in self.ionex["maps"]], [-1, -1, -2, -1])

        # Verify lon -180 == lon +180 on every row of every map, and Map 3 uses hundredths.
        has_hundredths = False
        for m_idx, m in enumerate(self.ionex["maps"]):
            for row in m["grid"]:
                self.assertEqual(row[0], row[-1])
                if m_idx == 2:
                    for v in row:
                        if abs(v * 10.0 - round(v * 10.0)) > 1e-6:
                            has_hundredths = True
        self.assertTrue(has_hundredths)

        # Verify asymmetry in latitude (85 vs -85), longitude (+40 vs -40), and time (map 0 vs map 3).
        g0 = self.ionex["maps"][0]["grid"]
        g3 = self.ionex["maps"][3]["grid"]
        self.assertNotEqual(g0[0], g0[-1])
        self.assertNotEqual(g0[6][7], g0[6][11])  # -40 deg vs +40 deg
        self.assertNotEqual(g0, g3)

    def test_hand_check_method3_and_edge_cases(self):
        # Exact grid node (25N, -20W) -> row index (85-25)/10 = 6, col index (-20+180)/20 = 8.
        p_lo = ref._geocentric_ecef(25.0, -20.0, 6371000.0)
        p_hi = ref._geocentric_ecef(25.0, -20.0, 26571000.0)
        t0 = ref._epoch_to_unix(ref.IONEX_EPOCHS_UTC[0])
        t1 = ref._epoch_to_unix(ref.IONEX_EPOCHS_UTC[1])
        t2 = ref._epoch_to_unix(ref.IONEX_EPOCHS_UTC[2])

        r0 = ref.ionex_delay(self.ionex, p_lo, p_hi, t0, ref.GPS_L1_HZ)
        self.assertAlmostEqual(r0["expected"]["mapping"], 1.0, places=14)
        self.assertAlmostEqual(r0["expected"]["vtec_tecu"], self.ionex["maps"][0]["grid"][6][8], places=14)
        expected_delay = 40.3e16 * r0["expected"]["stec_tecu"] / (ref.SPEED_OF_LIGHT_M_S * ref.GPS_L1_HZ ** 2)
        self.assertAlmostEqual(r0["expected"]["delay_s"], expected_delay, places=20)

        # Method 3 hand check at 23:00 UT (halfway between t0 and t1):
        # At (25N, -20W), rotated lon for map 0 is -20 + 15 = -5 deg; for map 1 is -20 - 15 = -35 deg.
        t_mid = 0.5 * (t0 + t1)
        r_mid = ref.ionex_delay(self.ionex, p_lo, p_hi, t_mid, ref.GPS_L1_HZ)
        # Map 0 at lat=25 (row 6), lon=-5: 0.25 between col 8 (-20) and col 9 (0) -> 0.25*g[9] + 0.75*g[8]
        e0_hand = 0.25 * self.ionex["maps"][0]["grid"][6][8] + 0.75 * self.ionex["maps"][0]["grid"][6][9]
        # Map 1 at lat=25 (row 6), lon=-35: 0.25 from col 7 (-40) toward col 8 (-20) -> 0.75*g[7] + 0.25*g[8]
        e1_hand = 0.75 * self.ionex["maps"][1]["grid"][6][7] + 0.25 * self.ionex["maps"][1]["grid"][6][8]
        self.assertAlmostEqual(r_mid["expected"]["vtec_tecu"], 0.5 * (e0_hand + e1_hand), places=13)

        # Latitude clamping beyond +-85 deg matches +-85 deg row identically.
        r_85 = ref.ionex_delay(self.ionex, ref._geocentric_ecef(85.0, 40.0, 6371e3),
                               ref._geocentric_ecef(85.0, 40.0, 26571e3), t2, ref.GPS_L1_HZ)
        r_89 = ref.ionex_delay(self.ionex, ref._geocentric_ecef(89.0, 40.0, 6371e3),
                               ref._geocentric_ecef(89.0, 40.0, 26571e3), t2, ref.GPS_L1_HZ)
        self.assertAlmostEqual(r_85["expected"]["vtec_tecu"], r_89["expected"]["vtec_tecu"], places=14)

        # Reversed endpoints give identical result (within float64 rounding).
        r_rev = ref.ionex_delay(self.ionex, p_hi, p_lo, t_mid, ref.GPS_L1_HZ)
        for k in r_mid["expected"]:
            self.assertAlmostEqual(r_mid["expected"][k], r_rev["expected"][k], places=12)

        # Both ends below shell or both ends above shell -> all zeros.
        r_below = ref.ionex_delay(
            self.ionex,
            ref._geocentric_ecef(10.0, 10.0, 6371e3),
            ref._geocentric_ecef(10.0, 12.0, 6371e3 + 300e3),
            t1, ref.GPS_L1_HZ,
        )
        self.assertTrue(all(v == 0.0 for v in r_below["expected"].values()))

        r_above = ref.ionex_delay(
            self.ionex,
            ref._geocentric_ecef(0.0, -15.0, 6371e3 + 550e3),
            ref._geocentric_ecef(0.0, 15.0, 6371e3 + 550e3),
            t1, ref.GPS_L1_HZ,
        )
        self.assertTrue(all(v == 0.0 for v in r_above["expected"].values()))


class InvalidInputs(unittest.TestCase):
    def test_rejects_bad_inputs(self):
        with self.assertRaises(ref.ReferenceError):
            ref.klobuchar_delay(0.0, 0.0, 0.0, 0.5, 0.0, [0.0] * 3, [0.0] * 4, ref.GPS_L1_HZ)
        with self.assertRaises(ref.ReferenceError):
            ref.klobuchar_delay(0.0, 0.0, 0.0, 0.5, 0.0, [0.0] * 4, [0.0] * 4, 0.0)
        with self.assertRaises(ref.ReferenceError):
            ref.saastamoinen_niell(1013.25, 0.0, 10.0, 0.5, 0.0, 1.0, 0.5)
        with self.assertRaises(ref.ReferenceError):
            ref.saastamoinen_niell(1013.25, 288.15, 10.0, 0.5, 0.0, 1.0, math.radians(1.0))
        with self.assertRaises(ref.ReferenceError):
            ref.saturation_vapour_pressure_hpa(-300.0, 1013.25)
        with self.assertRaises(ref.ReferenceError):
            ref.surface_refractivity(0.0, 1013.25, 0.0, 10.0, 0.0)
        with self.assertRaises(ref.ReferenceError):
            ref.integrate_refractivity_path([0.0, 0.0], [1.0, 0.0, 0.0], "reference", {"pressure_scale": 1.0})


class CheckedInFixtures(unittest.TestCase):
    def test_checked_in_fixtures_match_generator(self):
        with tempfile.TemporaryDirectory() as tmp:
            ref.generate(tmp)
            self.assertEqual(ref.compare_dirs(FIXTURES, tmp), [])

    def test_regenerate_twice_identical(self):
        with tempfile.TemporaryDirectory() as t1, tempfile.TemporaryDirectory() as t2:
            ref.generate(t1)
            ref.generate(t2)
            self.assertEqual(ref.compare_dirs(t1, t2), [])

    def test_sorted_keys_and_float_round_trip(self):
        for fname in ("klobuchar.json", "saastamoinen.json", "saturation.json", "refractivity.json", "ionex.json", "index.json"):
            path = os.path.join(FIXTURES, fname)
            with open(path, "r", encoding="ascii") as f:
                raw = f.read()
            parsed = json.loads(raw)
            reserialized = ref.dumps(parsed)
            self.assertEqual(raw, reserialized, msg="%s not deterministic sorted-key round-trip JSON" % fname)

    def test_stored_inputs_reproduce_expected_and_coverage(self):
        # A. Klobuchar
        with open(os.path.join(FIXTURES, "klobuchar.json"), "r", encoding="ascii") as f:
            klob = json.load(f)
        self.assertGreaterEqual(len(klob["cases"]), 40)
        for c in klob["cases"]:
            i = c["inputs"]
            r = ref.klobuchar_delay(
                i["lat_rad"], i["lon_rad"], i["az_rad"], i["el_rad"],
                i["gps_tod_s"], i["alpha"], i["beta"], i["carrier_hz"],
            )
            self.assertEqual(r["expected"], c["expected"], c["id"])

        # B. Saastamoinen
        with open(os.path.join(FIXTURES, "saastamoinen.json"), "r", encoding="ascii") as f:
            saas = json.load(f)
        self.assertGreaterEqual(len(saas["cases"]), 40)
        for c in saas["cases"]:
            i = c["inputs"]
            r = ref.saastamoinen_niell(
                i["pressure_hpa"], i["temperature_k"], i["vapour_hpa"],
                i["lat_rad"], i["height_m"], i["day_of_year"], i["el_rad"],
            )
            self.assertEqual(r["expected"], c["expected"], c["id"])

        # C. Saturation
        with open(os.path.join(FIXTURES, "saturation.json"), "r", encoding="ascii") as f:
            sat = json.load(f)
        self.assertGreaterEqual(len(sat["cases"]), 12)
        for c in sat["cases"]:
            i = c["inputs"]
            r = ref.saturation_vapour_pressure_hpa(i["t_c"], i["pressure_hpa"])
            self.assertEqual(r["expected"], c["expected"], c["id"])

        # D. Refractivity
        with open(os.path.join(FIXTURES, "refractivity.json"), "r", encoding="ascii") as f:
            refr = json.load(f)
        self.assertGreaterEqual(len(refr["path"]), 30)
        for c in refr["profile"]:
            i = c["inputs"]
            if c["model"] == "reference":
                val = ref.reference_refractivity(i["height_m"], i["pressure_scale"])
            else:
                val = ref.surface_refractivity(i["height_m"], i["p0_hpa"], i["t0_k"], i["e0_hpa"], i["h0_m"])
            self.assertEqual(val, c["expected"]["n_units"], c["id"])
        for c in refr["path"]:
            i = c["inputs"]
            params = {k: v for k, v in i.items() if k not in ("start_ecef_m", "end_ecef_m")}
            r = ref.integrate_refractivity_path(i["start_ecef_m"], i["end_ecef_m"], c["model"], params)
            self.assertEqual(r["expected"], c["expected"], c["id"])
            self.assertLessEqual(c["expected"]["estimated_error_m"], 1e-8, c["id"])

        # E. IONEX
        with open(os.path.join(FIXTURES, "synthetic.ionex"), "r", encoding="ascii") as f:
            ionex_parsed = ref.parse_ionex(f.read())
        with open(os.path.join(FIXTURES, "ionex.json"), "r", encoding="ascii") as f:
            ionex_doc = json.load(f)
        self.assertGreaterEqual(len(ionex_doc["cases"]), 40)
        for c in ionex_doc["cases"]:
            i = c["inputs"]
            r = ref.ionex_delay(
                ionex_parsed, i["lower_ecef_m"], i["upper_ecef_m"],
                i["unix_seconds_ut"], i["carrier_hz"],
            )
            self.assertEqual(r["expected"], c["expected"], c["id"])


if __name__ == "__main__":
    unittest.main()
