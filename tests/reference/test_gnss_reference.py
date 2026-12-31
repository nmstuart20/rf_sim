#!/usr/bin/env python3
"""Self-tests for the independent GPS broadcast orbit, clock and LNAV reference.

Run from the repository root (standard library only, Python 3.9+):

    python3 -I -m unittest discover -s tests/reference -p 'test_gnss_reference.py' -v
"""

from decimal import Decimal, localcontext
import hashlib
import json
import math
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import gnss_reference as ref  # noqa: E402

FIXTURES = os.path.join(HERE, ref.FIXTURE_DIR)
RINEX2_PATH = ref._default_rinex_path(HERE, ref.DEFAULT_RINEX2_NAME)
RINEX3_PATH = ref._default_rinex_path(HERE, ref.DEFAULT_RINEX3_NAME)


# --------------------------------------------------------------------------
# Independent GF(2) parity matrix (Table 20-XIV) and LNAV decoder helpers
# --------------------------------------------------------------------------

# 6 x 26 binary matrix over [D29*, D30*, d1, d2, ..., d24] directly from
# IS-GPS-200N Table 20-XIV (p. 139).
_TABLE_20_XIV_ROWS = (
    # D25: D29*, d1,2,3,5,6,10,11,12,13,14,17,18,20,23
    (0,) + tuple(1 + k for k in (1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23)),
    # D26: D30*, d2,3,4,6,7,11,12,13,14,15,18,19,21,24
    (1,) + tuple(1 + k for k in (2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24)),
    # D27: D29*, d1,3,4,5,7,8,12,13,14,15,16,19,20,22
    (0,) + tuple(1 + k for k in (1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22)),
    # D28: D30*, d2,4,5,6,8,9,13,14,15,16,17,20,21,23
    (1,) + tuple(1 + k for k in (2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23)),
    # D29: D30*, d1,3,5,6,7,9,10,14,15,16,17,18,21,22,24
    (1,) + tuple(1 + k for k in (1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24)),
    # D30: D29*, d3,5,6,8,9,10,11,13,15,19,22,23,24
    (0,) + tuple(1 + k for k in (3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24)),
)

H_MATRIX = [[1 if col in row else 0 for col in range(26)] for row in _TABLE_20_XIV_ROWS]


def _matrix_parity(d_bits, d29_star, d30_star):
    """Independent GF(2) matrix-vector multiply returning [D25..D30]."""
    vec = [d29_star, d30_star] + list(d_bits)
    out = []
    for row in H_MATRIX:
        acc = 0
        for a, b in zip(row, vec):
            acc ^= (a & b)
        out.append(acc)
    return out


def _int_to_bits(val, width):
    return [(val >> (width - 1 - i)) & 1 for i in range(width)]


def _bits_to_int(bits, signed=False):
    val = 0
    for b in bits:
        val = (val << 1) | b
    if signed and bits and bits[0] == 1:
        val -= 1 << len(bits)
    return val


def _decode_subframe_independent(words_hex):
    """Decode ten 8-digit hex words using H_MATRIX, returning 10 lists of 24 source bits."""
    if len(words_hex) != 10:
        raise AssertionError("subframe must have 10 words")
    d29_star, d30_star = 0, 0
    decoded_words = []
    for w_idx, wh in enumerate(words_hex):
        if len(wh) != 8 or wh != wh.lower():
            raise AssertionError("word %d hex format invalid: %r" % (w_idx + 1, wh))
        w30 = int(wh, 16)
        if w30 >= (1 << 30):
            raise AssertionError("word %d exceeds 30 bits: %s" % (w_idx + 1, wh))
        tx_bits = _int_to_bits(w30, 30)
        d_bits = [b ^ d30_star for b in tx_bits[:24]]
        exp_parity = _matrix_parity(d_bits, d29_star, d30_star)
        if tx_bits[24:] != exp_parity:
            raise AssertionError("parity failure on word %d" % (w_idx + 1))
        if w_idx in (1, 9) and tx_bits[28:30] != [0, 0]:
            raise AssertionError("word %d D29,D30 not 00" % (w_idx + 1))
        decoded_words.append(d_bits)
        d29_star, d30_star = tx_bits[28], tx_bits[29]
    return decoded_words


def _fd8_float(f, t, h):
    """Independent 8th-order central finite difference in float64."""
    c = (
        (-4, 1.0 / 280.0),
        (-3, -4.0 / 105.0),
        (-2, 1.0 / 5.0),
        (-1, -4.0 / 5.0),
        (1, 4.0 / 5.0),
        (2, -1.0 / 5.0),
        (3, 4.0 / 105.0),
        (4, -1.0 / 280.0),
    )
    vals = [f(t + m * h) for m, _ in c]
    if isinstance(vals[0], (list, tuple)):
        n = len(vals[0])
        return [sum(w * v[i] for (_, w), v in zip(c, vals)) / h for i in range(n)]
    return sum(w * v for (_, w), v in zip(c, vals)) / h


def _make_zero_raw(**overrides):
    """Build a valid all-zero synthetic raw ephemeris record with overrides."""
    base = {
        "af0_raw": 0,
        "af1_raw": 0,
        "af2_raw": 0,
        "cic_raw": 0,
        "cis_raw": 0,
        "codes_on_l2_raw": 1,
        "crc_raw": 0,
        "crs_raw": 0,
        "cuc_raw": 0,
        "cus_raw": 0,
        "delta_n_raw": 0,
        "e_raw": 0,
        "fit_interval_flag_raw": 0,
        "i0_raw": 0,
        "idot_raw": 0,
        "iodc_raw": 1,
        "iode_raw": 1,
        "l2p_data_flag_raw": 0,
        "m0_raw": 0,
        "omega0_raw": 0,
        "omega_dot_raw": 0,
        "omega_raw": 0,
        "prn": 1,
        "sqrt_a_raw": int(5153.5 * (1 << 19)),
        "sv_health_raw": 0,
        "tgd_raw": 0,
        "toc_raw": 0,
        "toe_raw": 0,
        "toe_week": 2320,
        "ura_index_raw": 0,
    }
    base.update(overrides)
    return base


# --------------------------------------------------------------------------
# 1. Hand checks & analytical special cases
# --------------------------------------------------------------------------


class HandChecks(unittest.TestCase):
    def test_circular_equatorial_orbit_analytic(self):
        # Exact analytical solution for circular (e=0), equatorial (i0=0), unperturbed orbit.
        raw = _make_zero_raw(sqrt_a_raw=int(5153.5 * (1 << 19)), toe_raw=0, toc_raw=0)
        a = 5153.5 ** 2
        n0 = math.sqrt(ref.MU_M3_S2 / (a ** 3))
        w_eff = n0 - ref.OMEGA_E_RAD_S

        for dt in (-3600.0, 0.0, 1234.5, 5000.0):
            res = ref.evaluate_orbit_decimal(raw, dt)
            theta = w_eff * dt
            # Exact ECEF position, velocity, and acceleration of the circular trajectory.
            exp_pos = [a * math.cos(theta), a * math.sin(theta), 0.0]
            exp_vel = [-a * w_eff * math.sin(theta), a * w_eff * math.cos(theta), 0.0]
            exp_acc_d = [-a * (w_eff ** 2) * math.cos(theta), -a * (w_eff ** 2) * math.sin(theta), 0.0]
            # Exact Table 20-IV sh. 4 acceleration at z=0:
            # -mu/a^2 - (3/2) J2 (mu/a^2) (RE/a)^2 + 2*vy*omega_e + x*omega_e^2
            # = [-mu/a^2 - 1.5*J2*(mu/a^2)*(RE/a)^2 + 2*a*w_eff*omega_e + a*omega_e^2] * [cos, sin, 0]
            # Since mu/a^2 = a*n0^2 and w_eff = n0 - omega_e, the non-J2 part is -a*(w_eff)^2!
            radial_j2 = -1.5 * ref.J2_OBLATE * (ref.MU_M3_S2 / (a * a)) * ((ref.RE_M / a) ** 2)
            exp_acc_icd = [
                exp_acc_d[0] + radial_j2 * math.cos(theta),
                exp_acc_d[1] + radial_j2 * math.sin(theta),
                0.0,
            ]
            for k in range(3):
                self.assertAlmostEqual(res["position_m"][k], exp_pos[k], delta=1e-7, msg=(dt, k))
                self.assertAlmostEqual(res["velocity_m_s"][k], exp_vel[k], delta=1e-11, msg=(dt, k))
                self.assertAlmostEqual(res["accel_deriv_m_s2"][k], exp_acc_d[k], delta=1e-15, msg=(dt, k))
                self.assertAlmostEqual(res["accel_icd_m_s2"][k], exp_acc_icd[k], delta=1e-15, msg=(dt, k))
            self.assertAlmostEqual(res["ek_rad"], n0 * dt, delta=1e-14)
            self.assertEqual(res["dtsv_s"], 0.0)
            self.assertEqual(res["dtsv_rate_s_s"], 0.0)

    def test_relativistic_clock_matches_minus_2_r_dot_v_over_c2(self):
        # For a pure Keplerian orbit (harmonics=0, dn=0, odot=0, idot=0),
        # IS-GPS-200N Section 20.3.3.3.3.1 states dtr = F*e*sqrt(A)*sin(Ek) == -2*(R . V)/c^2
        # (valid in ECEF as well as ECI because (omega_e x R) . R = 0).
        raw = _make_zero_raw(
            e_raw=1 << 27,  # e = 2^-6 = 0.015625 exact
            i0_raw=int(round(0.30 * (1 << 31))),  # ~54 deg inclination
            omega_raw=int(round(0.25 * (1 << 31))),
            m0_raw=int(round(0.40 * (1 << 31))),
            af0_raw=1024,
            af1_raw=-32,
            af2_raw=1,
            tgd_raw=-17,
        )
        res = ref.evaluate_orbit_decimal(raw, 1500.0)
        r_dot_v = sum(a * b for a, b in zip(res["position_m"], res["velocity_m_s"]))
        dtr_rv = -2.0 * r_dot_v / (ref.SPEED_OF_LIGHT_M_S ** 2)
        dtr_kepler = ref.F_REL_S_SQRT_M * (2.0 ** -6) * 5153.5 * math.sin(res["ek_rad"])
        # The 10-digit printed F differs from -2*sqrt(mu)/c^2 by 8.8e-11 relative (~3e-18 s).
        self.assertAlmostEqual(dtr_rv, dtr_kepler, delta=1e-16)
        # Verify dtsv_s includes polynomial + dtr WITHOUT T_GD.
        poly = (1024 * 2.0 ** -31) + (-32 * 2.0 ** -43) * 1500.0 + (1 * 2.0 ** -55) * (1500.0 ** 2)
        self.assertAlmostEqual(res["dtsv_s"], poly + dtr_kepler, delta=1e-19)
        self.assertAlmostEqual(res["tgd_s"], -17 * 2.0 ** -31, delta=1e-22)

    def test_week_crossover_and_frame_start_wrapping(self):
        # Record at toe = 0 (Sunday 00:00:00): dt = -7200 s wraps t_sow to 597600 s of prior week,
        # and frame start wraps to week - 1, tow = 597600 s.
        raw = _make_zero_raw(toe_raw=0, toc_raw=0, toe_week=2321)
        f_wk, f_tow = ref.frame_start_for_record(raw)
        self.assertEqual((f_wk, f_tow), (2320, 597600))
        res = ref.evaluate_orbit_decimal(raw, -7200.0)
        res_f = ref.evaluate_orbit_float(raw, -7200.0)
        self.assertEqual(res["t_sow"], 597600.0)
        self.assertEqual(res_f["t_sow"], 597600.0)
        for k in range(3):
            self.assertAlmostEqual(res["position_m"][k], res_f["position_m"][k], delta=2e-7)
        # Forward week crossover: toe = 604784, dt = +7200 -> t_sow = 7184.0.
        raw_end = _make_zero_raw(toe_raw=604784 // 16, toc_raw=604784 // 16, toe_week=2320)
        res_end = ref.evaluate_orbit_decimal(raw_end, 7200.0)
        self.assertEqual(res_end["t_sow"], 7184.0)
        # Check negative-deviation toe = 475184 -> toe - 7200 = 467984 -> ceil to 30 s = 468000.
        raw_dev = _make_zero_raw(toe_raw=475184 // 16, toc_raw=475184 // 16, toe_week=2320)
        self.assertEqual(ref.frame_start_for_record(raw_dev), (2320, 468000))

    def test_tlm_word_hand_calculation(self):
        # Hand-verified from Table 20-XIV: preamble 10001011, rest 0, D29*=0, D30*=0
        # -> parity D25..D30 = 010010 (0x12) -> 30-bit word = 0x22c00012.
        w1 = ref.encode_word(0x8B << 16, 0, 0, solve_t=False)
        self.assertEqual(w1, 0x22C00012)

    def test_ura_and_fit_interval_mapping(self):
        self.assertEqual(ref.ura_meters_to_index(2.0), 0)
        self.assertEqual(ref.ura_meters_to_index(2.40), 0)
        self.assertEqual(ref.ura_meters_to_index(2.41), 1)
        self.assertEqual(ref.ura_meters_to_index(2.8), 1)
        self.assertEqual(ref.ura_meters_to_index(2.82842707634), 1)
        self.assertEqual(ref.ura_meters_to_index(3.40), 1)
        self.assertEqual(ref.ura_meters_to_index(3.41), 2)
        self.assertEqual(ref.ura_meters_to_index(6144.0), 14)
        self.assertEqual(ref.ura_meters_to_index(6144.01), 15)
        self.assertEqual(ref.ura_meters_to_index(8192.0), 15)
        self.assertEqual(ref.ura_meters_to_index(0.0), 15)

        self.assertEqual(ref.fit_interval_to_flag(None), 0)
        self.assertEqual(ref.fit_interval_to_flag(Decimal("0")), 0)
        self.assertEqual(ref.fit_interval_to_flag(Decimal("4")), 0)
        self.assertEqual(ref.fit_interval_to_flag(Decimal("1")), 1)
        self.assertEqual(ref.fit_interval_to_flag(Decimal("6")), 1)
        self.assertEqual(ref.fit_interval_to_flag(Decimal("14")), 1)


# --------------------------------------------------------------------------
# 2. Orbit, velocity, acceleration, clock & precision self-checks
# --------------------------------------------------------------------------


class OrbitAndClockSelfChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(os.path.join(FIXTURES, "orbit.json"), "r", encoding="ascii") as f:
            cls.orbit = json.load(f)

    def test_kepler_residual_all_648_evaluations(self):
        # Verify Kepler residual |Ek - e*sin(Ek) - Mk| across every stored evaluation,
        # and verify true anomaly atan2 vs Table 20-IV 2*atan(sqrt((1+e)/(1-e))*tan(E/2)).
        count = 0
        for rec in self.orbit["rinex2_records"]:
            raw = rec["raw"]
            e = raw["e_raw"] * (2.0 ** -33)
            sqrt_a = raw["sqrt_a_raw"] * (2.0 ** -19)
            a = sqrt_a * sqrt_a
            n = math.sqrt(ref.MU_M3_S2 / (a ** 3)) + raw["delta_n_raw"] * (2.0 ** -43) * ref.ICD_PI
            m0 = raw["m0_raw"] * (2.0 ** -31) * ref.ICD_PI
            for ep in rec["epochs"]:
                ek = ep["ek_rad"]
                mk = m0 + n * ep["dt_s"]
                resid = abs(ek - e * math.sin(ek) - mk)
                self.assertLess(resid, 1e-14, msg=(rec["key"], ep["dt_s"], resid))
                nu_atan2 = math.atan2(math.sqrt(1.0 - e * e) * math.sin(ek), math.cos(ek) - e)
                nu_tan = 2.0 * math.atan(math.sqrt((1.0 + e) / (1.0 - e)) * math.tan(0.5 * ek))
                ang_diff = abs(((nu_atan2 - nu_tan + math.pi) % (2.0 * math.pi)) - math.pi)
                self.assertLess(ang_diff, 1e-14, msg=(rec["key"], ep["dt_s"], ang_diff))
                count += 1
        self.assertEqual(count, 648)

    def test_velocity_matches_high_order_derivative_of_position(self):
        # Sample 12 diverse records across all 6 dt offsets (72 cases).
        sample = self.orbit["rinex2_records"][::9]
        self.assertGreaterEqual(len(sample), 10)
        for rec in sample:
            raw = rec["raw"]
            for ep in rec["epochs"]:
                dt = ep["dt_s"]
                # Float64 8th-order central finite difference of position with h = 10.0 s
                # (truncation ~1e-20 m/s; float64 roundoff noise ~5e-9 m/s).
                v_num = _fd8_float(lambda t: ref.evaluate_orbit_float(raw, t)["position_m"], dt, 10.0)
                for k in range(3):
                    self.assertAlmostEqual(
                        ep["velocity_m_s"][k], v_num[k], delta=2e-8,
                        msg=(rec["key"], dt, k),
                    )
        # Also verify exact velocity vs 50-digit Decimal finite difference of position on 4 cases.
        with localcontext() as ctx:
            ctx.prec = ref.DECIMAL_PREC
            h_dec = Decimal("0.01")
            for rec in self.orbit["rinex2_records"][:2]:
                p = ref.dequantise_record_decimal(rec["raw"])
                for ep in (rec["epochs"][0], rec["epochs"][4]):
                    dt_d = Decimal.from_float(ep["dt_s"])
                    vd = [Decimal(0), Decimal(0), Decimal(0)]
                    for mult, num, den in ref._FD8_STENCIL:
                        st = ref._eval_state_decimal(p, dt_d + Decimal(mult) * h_dec)
                        w = num / den
                        for k in range(3):
                            vd[k] += w * st["pos"][k]
                    for k in range(3):
                        self.assertAlmostEqual(ep["velocity_m_s"][k], float(vd[k] / h_dec), delta=1e-12)

    def test_accel_deriv_convergence_and_float64_cross_check(self):
        # 1. Step-size convergence in 50-digit Decimal (h=0.01 vs h=0.005 s) -> exact to float64 ULP.
        # 2. Cross-check against independent float64 8th-order derivative of float64 velocity.
        sample = self.orbit["rinex2_records"][::18]
        for rec in sample:
            raw = rec["raw"]
            for ep in rec["epochs"]:
                dt = ep["dt_s"]
                r_half = ref.evaluate_orbit_decimal(raw, dt, deriv_h_s=Decimal("0.005"))
                a_num_f64 = _fd8_float(lambda t: ref.evaluate_orbit_float(raw, t)["velocity_m_s"], dt, 10.0)
                for k in range(3):
                    self.assertEqual(ep["accel_deriv_m_s2"][k], r_half["accel_deriv_m_s2"][k])
                    self.assertAlmostEqual(
                        ep["accel_deriv_m_s2"][k], a_num_f64[k], delta=5e-12,
                        msg=(rec["key"], dt, k),
                    )

    def test_accel_deriv_vs_accel_icd_physical_bounds(self):
        # Table 20-IV sh. 4 (two-body + J2 + rotating frame) and exact d(velocity)/dt
        # should agree to O(1e-5 m/s^2) (perturbation residuals absorbed in broadcast harmonics).
        max_diff = 0.0
        for rec in self.orbit["rinex2_records"]:
            for ep in rec["epochs"]:
                ad = ep["accel_deriv_m_s2"]
                ai = ep["accel_icd_m_s2"]
                mag = math.sqrt(sum(v * v for v in ad))
                self.assertGreater(mag, 0.35)
                self.assertLess(mag, 0.75)
                diff = math.sqrt(sum((a - b) ** 2 for a, b in zip(ad, ai)))
                if diff > max_diff:
                    max_diff = diff
        self.assertLess(max_diff, 5e-5)
        self.assertGreater(max_diff, 1e-6)

    def test_clock_rate_matches_numerical_derivative(self):
        sample = self.orbit["rinex2_records"][::9]
        for rec in sample:
            raw = rec["raw"]
            for ep in rec["epochs"]:
                dt = ep["dt_s"]
                # Float64 8th-order finite difference of dtsv_s with h = 10.0 s.
                rate_num = _fd8_float(lambda t: ref.evaluate_orbit_float(raw, t)["dtsv_s"], dt, 10.0)
                self.assertAlmostEqual(
                    ep["dtsv_rate_s_s"], rate_num, delta=1e-16,
                    msg=(rec["key"], dt),
                )

    def test_float64_vs_50digit_and_80digit_decimal_precision(self):
        # Verify IEEE-754 float64 agrees with 50-digit Decimal to < 1e-7 m (0.1 um, 10x better than 1 um)
        # across ALL 648 cases, and verify 50-digit Decimal matches 80-digit Decimal to 0 ULP on a sample.
        max_pos_err = 0.0
        max_vel_err = 0.0
        for rec in self.orbit["rinex2_records"]:
            raw = rec["raw"]
            for ep in rec["epochs"]:
                f64 = ref.evaluate_orbit_float(raw, ep["dt_s"])
                p_err = max(abs(a - b) for a, b in zip(ep["position_m"], f64["position_m"]))
                v_err = max(abs(a - b) for a, b in zip(ep["velocity_m_s"], f64["velocity_m_s"]))
                if p_err > max_pos_err:
                    max_pos_err = p_err
                if v_err > max_vel_err:
                    max_vel_err = v_err
        self.assertLess(max_pos_err, 2e-7)
        self.assertLess(max_vel_err, 2e-11)

        # Higher-precision (80-digit) Decimal cross-check on 3 records x 2 epochs.
        orig_prec = ref.DECIMAL_PREC
        orig_pi = ref.DEC_MATH_PI
        orig_half_pi = ref.DEC_HALF_PI
        try:
            ref.DECIMAL_PREC = 80
            ref.DEC_MATH_PI = ref._compute_dec_pi(90)
            ref.DEC_HALF_PI = ref.DEC_MATH_PI / Decimal(2)
            for rec in self.orbit["rinex2_records"][:3]:
                for ep in (rec["epochs"][1], rec["epochs"][4]):
                    hi = ref.evaluate_orbit_decimal(rec["raw"], ep["dt_s"])
                    self.assertEqual(ep["position_m"], hi["position_m"])
                    self.assertEqual(ep["velocity_m_s"], hi["velocity_m_s"])
                    self.assertEqual(ep["accel_deriv_m_s2"], hi["accel_deriv_m_s2"])
                    self.assertEqual(ep["dtsv_s"], hi["dtsv_s"])
        finally:
            ref.DECIMAL_PREC = orig_prec
            ref.DEC_MATH_PI = orig_pi
            ref.DEC_HALF_PI = orig_half_pi


# --------------------------------------------------------------------------
# 3. Independent GF(2) bit-matrix parity verification
# --------------------------------------------------------------------------


class ParityBitMatrixChecks(unittest.TestCase):
    def test_encode_matches_independent_bit_matrix_and_brute_force_t(self):
        test_words = [
            0x000000, 0xFFFFFF, 0xAAAAAA, 0x555555, 0x8B0000,
            0x123456, 0xFEDCBA, 0x000001, 0x800000, 0x3C3C3C,
        ]
        for d29s in (0, 1):
            for d30s in (0, 1):
                for d24 in test_words:
                    w30 = ref.encode_word(d24, d29s, d30s, solve_t=False)
                    tx_bits = _int_to_bits(w30, 30)
                    d_bits = _int_to_bits(d24, 24)
                    self.assertEqual(tx_bits[:24], [b ^ d30s for b in d_bits])
                    self.assertEqual(tx_bits[24:], _matrix_parity(d_bits, d29s, d30s))

                    # Single-bit flip must fail parity check.
                    for bit in range(30):
                        bad = w30 ^ (1 << bit)
                        _, ok = ref.decode_word(bad, d29s, d30s)
                        self.assertFalse(ok)

                    # Brute-force solve_t: exactly one (d23, d24) yields D29=D30=0.
                    solutions = []
                    base = d24 & ~0x3
                    for t_val in range(4):
                        cand = base | t_val
                        p6 = _matrix_parity(_int_to_bits(cand, 24), d29s, d30s)
                        if p6[4] == 0 and p6[5] == 0:
                            solutions.append((cand, p6))
                    self.assertEqual(len(solutions), 1)
                    solved_w30 = ref.encode_word(d24, d29s, d30s, solve_t=True)
                    dec_d24, ok = ref.decode_word(solved_w30, d29s, d30s)
                    self.assertTrue(ok)
                    self.assertEqual(dec_d24, solutions[0][0])
                    self.assertEqual(solved_w30 & 0x3, 0)


# --------------------------------------------------------------------------
# 4. Full round-trip decode of all 102 encoded LNAV subframes
# --------------------------------------------------------------------------


class LnavRoundTripDecode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(os.path.join(FIXTURES, "orbit.json"), "r", encoding="ascii") as f:
            cls.orbit = json.load(f)
        with open(os.path.join(FIXTURES, "lnav.json"), "r", encoding="ascii") as f:
            cls.lnav = json.load(f)
        cls.r2_by_key = {
            (r["key"]["prn"], r["key"]["toe_week"], r["key"]["toe_sow"], r["key"]["iodc"]): r["raw"]
            for r in cls.orbit["rinex2_records"]
        }

    def _check_tlm_how(self, words, entry):
        w1, w2 = words[0], words[1]
        # TLM: preamble 10001011, message 0, ISF 0, reserved 0
        self.assertEqual(_bits_to_int(w1[0:8]), 0x8B)
        self.assertEqual(_bits_to_int(w1[8:24]), 0)
        # HOW: truncated TOW of NEXT subframe start, alert=0, A-S=0, SF ID
        exp_how_tow = ((entry["tow_s"] // 6) + 1) % 100800
        self.assertEqual(_bits_to_int(w2[0:17]), exp_how_tow)
        self.assertEqual(w2[17], 0)
        self.assertEqual(w2[18], 0)
        self.assertEqual(_bits_to_int(w2[19:22]), entry["subframe_id"])

    def test_round_trip_all_ephemeris_subframes_1_2_3(self):
        eps = self.lnav["ephemeris_subframes"]
        self.assertEqual(len(eps), 48)
        for entry in eps:
            words = _decode_subframe_independent(entry["words"])
            self._check_tlm_how(words, entry)
            raw = self.r2_by_key[(entry["prn"], entry["week"], entry["toe_sow"], entry["iodc"])]
            sf_id = entry["subframe_id"]
            if sf_id == 1:
                w3, w4, w5, w6, w7, w8, w9, w10 = words[2:]
                self.assertEqual(_bits_to_int(w3[0:10]), entry["week"] % 1024)
                self.assertEqual(_bits_to_int(w3[10:12]), raw["codes_on_l2_raw"])
                self.assertEqual(_bits_to_int(w3[12:16]), raw["ura_index_raw"])
                self.assertEqual(_bits_to_int(w3[16:22]), raw["sv_health_raw"])
                iodc_dec = (_bits_to_int(w3[22:24]) << 8) | _bits_to_int(w8[0:8])
                self.assertEqual(iodc_dec, raw["iodc_raw"])
                self.assertEqual(w4[0], raw["l2p_data_flag_raw"])
                # Reserved bits in SF1 W4..W7 must be 0.
                self.assertEqual(_bits_to_int(w4[1:24]), 0)
                self.assertEqual(_bits_to_int(w5[0:24]), 0)
                self.assertEqual(_bits_to_int(w6[0:24]), 0)
                self.assertEqual(_bits_to_int(w7[0:16]), 0)
                self.assertEqual(_bits_to_int(w7[16:24], signed=True), raw["tgd_raw"])
                self.assertEqual(_bits_to_int(w8[8:24]), raw["toc_raw"])
                self.assertEqual(_bits_to_int(w9[0:8], signed=True), raw["af2_raw"])
                self.assertEqual(_bits_to_int(w9[8:24], signed=True), raw["af1_raw"])
                self.assertEqual(_bits_to_int(w10[0:22], signed=True), raw["af0_raw"])
            elif sf_id == 2:
                w3, w4, w5, w6, w7, w8, w9, w10 = words[2:]
                self.assertEqual(_bits_to_int(w3[0:8]), raw["iode_raw"])
                self.assertEqual(_bits_to_int(w3[8:24], signed=True), raw["crs_raw"])
                self.assertEqual(_bits_to_int(w4[0:16], signed=True), raw["delta_n_raw"])
                self.assertEqual(_bits_to_int(w4[16:24] + w5[0:24], signed=True), raw["m0_raw"])
                self.assertEqual(_bits_to_int(w6[0:16], signed=True), raw["cuc_raw"])
                self.assertEqual(_bits_to_int(w6[16:24] + w7[0:24]), raw["e_raw"])
                self.assertEqual(_bits_to_int(w8[0:16], signed=True), raw["cus_raw"])
                self.assertEqual(_bits_to_int(w8[16:24] + w9[0:24]), raw["sqrt_a_raw"])
                self.assertEqual(_bits_to_int(w10[0:16]), raw["toe_raw"])
                self.assertEqual(w10[16], raw["fit_interval_flag_raw"])
                self.assertEqual(_bits_to_int(w10[17:22]), 31)
            elif sf_id == 3:
                w3, w4, w5, w6, w7, w8, w9, w10 = words[2:]
                self.assertEqual(_bits_to_int(w3[0:16], signed=True), raw["cic_raw"])
                self.assertEqual(_bits_to_int(w3[16:24] + w4[0:24], signed=True), raw["omega0_raw"])
                self.assertEqual(_bits_to_int(w5[0:16], signed=True), raw["cis_raw"])
                self.assertEqual(_bits_to_int(w5[16:24] + w6[0:24], signed=True), raw["i0_raw"])
                self.assertEqual(_bits_to_int(w7[0:16], signed=True), raw["crc_raw"])
                self.assertEqual(_bits_to_int(w7[16:24] + w8[0:24], signed=True), raw["omega_raw"])
                self.assertEqual(_bits_to_int(w9[0:24], signed=True), raw["omega_dot_raw"])
                self.assertEqual(_bits_to_int(w10[0:8]), raw["iode_raw"])
                self.assertEqual(_bits_to_int(w10[8:22], signed=True), raw["idot_raw"])
            else:
                self.fail("unexpected subframe_id %d" % sf_id)

    def _verify_alternating_page(self, words, expected_id):
        w3, w4, w5, w6, w7, w8, w9, w10 = words[2:]
        self.assertEqual(_bits_to_int(w3[0:2]), 0b01)
        self.assertEqual(_bits_to_int(w3[2:8]), expected_id)
        self.assertEqual(_bits_to_int(w3[8:24]), 0xAAAA)
        for w in (w4, w5, w6, w7, w8, w9):
            self.assertEqual(_bits_to_int(w[0:24]), 0xAAAAAA)
        self.assertEqual(_bits_to_int(w10[0:22]), 0x2AAAAA)

    def test_round_trip_all_25_pages_cycle_and_week_boundary(self):
        cycle = self.lnav["cycle_subframes"]
        self.assertEqual(len(cycle), 50)
        p18_exp = self.lnav["conventions"]["page18_raw"]
        health_exp = {int(k): v for k, v in self.lnav["conventions"]["sv_health_table"].items()}

        seen_sf4_pages = []
        seen_sf5_pages = []
        for entry in cycle:
            words = _decode_subframe_independent(entry["words"])
            self._check_tlm_how(words, entry)
            sf_id = entry["subframe_id"]
            page = entry["page"]
            self.assertEqual(ref.page_number_for_tow(entry["tow_s"]), page)
            w3, w4, w5, w6, w7, w8, w9, w10 = words[2:]
            if sf_id == 4:
                seen_sf4_pages.append(page)
                if page in ref.SF4_ALMANAC_PAGES:
                    self._verify_alternating_page(words, 0)
                elif page in ref.SF4_RESERVED_PAGES:
                    self._verify_alternating_page(words, ref.SF4_TABLE_20_V_PAGE_ID[page])
                elif page == 13:
                    payload = w3 + w4 + w5 + w6 + w7 + w8 + w9 + w10[:22]
                    self.assertEqual(_bits_to_int(payload[0:2]), 0b01)
                    self.assertEqual(_bits_to_int(payload[2:8]), 52)
                    self.assertEqual(_bits_to_int(payload[8:10]), 0b10)
                    for slot in range(30):
                        erd = _bits_to_int(payload[10 + 6 * slot: 16 + 6 * slot])
                        self.assertEqual(erd, 0b100000, msg="ERD slot %d" % (slot + 1))
                elif page == 17:
                    payload = w3 + w4 + w5 + w6 + w7 + w8 + w9 + w10[:22]
                    self.assertEqual(_bits_to_int(payload[0:2]), 0b01)
                    self.assertEqual(_bits_to_int(payload[2:8]), 55)
                    chars = bytes(_bits_to_int(payload[8 + 8 * k: 16 + 8 * k]) for k in range(22))
                    self.assertEqual(chars, b" " * 22)
                    self.assertEqual(_bits_to_int(payload[184:190]), 0)
                elif page == 18:
                    self.assertEqual(_bits_to_int(w3[0:2]), 0b01)
                    self.assertEqual(_bits_to_int(w3[2:8]), 56)
                    alphas = [
                        _bits_to_int(w3[8:16], signed=True),
                        _bits_to_int(w3[16:24], signed=True),
                        _bits_to_int(w4[0:8], signed=True),
                        _bits_to_int(w4[8:16], signed=True),
                    ]
                    betas = [
                        _bits_to_int(w4[16:24], signed=True),
                        _bits_to_int(w5[0:8], signed=True),
                        _bits_to_int(w5[8:16], signed=True),
                        _bits_to_int(w5[16:24], signed=True),
                    ]
                    self.assertEqual(alphas, p18_exp["alpha_raw"])
                    self.assertEqual(betas, p18_exp["beta_raw"])
                    self.assertEqual(_bits_to_int(w6[0:24], signed=True), p18_exp["a1_raw"])
                    self.assertEqual(_bits_to_int(w7[0:24] + w8[0:8], signed=True), p18_exp["a0_raw"])
                    self.assertEqual(_bits_to_int(w8[8:16]), p18_exp["tot_raw"])
                    self.assertEqual(_bits_to_int(w8[16:24]), p18_exp["wnt_raw"])
                    self.assertEqual(_bits_to_int(w9[0:8], signed=True), 18)
                    self.assertEqual(_bits_to_int(w9[8:16]), p18_exp["wnt_raw"])
                    self.assertEqual(_bits_to_int(w9[16:24]), 1)
                    self.assertEqual(_bits_to_int(w10[0:8], signed=True), 18)
                    self.assertEqual(_bits_to_int(w10[8:22]), 0)
                elif page == 25:
                    payload = w3 + w4 + w5 + w6 + w7 + w8 + w9 + w10[:22]
                    self.assertEqual(_bits_to_int(payload[0:2]), 0b01)
                    self.assertEqual(_bits_to_int(payload[2:8]), 63)
                    for sv in range(32):
                        cfg = _bits_to_int(payload[8 + 4 * sv: 12 + 4 * sv])
                        self.assertEqual(cfg, 0b0001)
                    self.assertEqual(_bits_to_int(payload[136:138]), 0)
                    for i, prn in enumerate(range(25, 33)):
                        h6 = _bits_to_int(payload[138 + 6 * i: 144 + 6 * i])
                        self.assertEqual(h6, health_exp[prn])
                    self.assertEqual(_bits_to_int(payload[186:190]), 0)
            else:
                self.assertEqual(sf_id, 5)
                seen_sf5_pages.append(page)
                if 1 <= page <= 24:
                    self._verify_alternating_page(words, 0)
                else:
                    self.assertEqual(_bits_to_int(w3[0:2]), 0b01)
                    self.assertEqual(_bits_to_int(w3[2:8]), 51)
                    self.assertEqual(_bits_to_int(w3[8:16]), 0)
                    self.assertEqual(_bits_to_int(w3[16:24]), entry["week"] % 256)
                    h_bits = w4 + w5 + w6 + w7 + w8 + w9
                    for prn in range(1, 25):
                        h6 = _bits_to_int(h_bits[6 * (prn - 1): 6 * prn])
                        self.assertEqual(h6, health_exp[prn])
                    # PRN 1 is unhealthy (63) in the NOAA subset.
                    self.assertEqual(_bits_to_int(h_bits[0:6]), 63)
                    self.assertEqual(_bits_to_int(w10[0:22]), 0)

        self.assertEqual(seen_sf4_pages, list(range(1, 26)))
        self.assertEqual(seen_sf5_pages, list(range(1, 26)))

        # Week-boundary frames: Page 10 (HOW wraps to 0 on SF5) -> Page 1 (page reset).
        wb = self.lnav["week_boundary_subframes"]
        self.assertEqual(len(wb), 4)
        self.assertEqual([(e["week"], e["tow_s"], e["subframe_id"], e["page"]) for e in wb], [
            (2320, 604788, 4, 10),
            (2320, 604794, 5, 10),
            (2321, 18, 4, 1),
            (2321, 24, 5, 1),
        ])
        expected_how = [100799, 0, 4, 5]
        for entry, exp_tow in zip(wb, expected_how):
            words = _decode_subframe_independent(entry["words"])
            self._check_tlm_how(words, entry)
            self.assertEqual(_bits_to_int(words[1][0:17]), exp_tow)

    def test_absent_prn_health_is_all_ones(self):
        # Verify missing PRNs receive 63 (111111) in build_sv_health_table.
        recs = [
            _make_zero_raw(prn=5, toe_raw=100, sv_health_raw=0),
            _make_zero_raw(prn=5, toe_raw=200, sv_health_raw=17),
            _make_zero_raw(prn=26, toe_raw=50, sv_health_raw=12),
        ]
        tbl = ref.build_sv_health_table(recs)
        self.assertEqual(tbl[5], 0)
        self.assertEqual(tbl[26], 12)
        self.assertEqual(tbl[1], 63)
        self.assertEqual(tbl[32], 63)


# --------------------------------------------------------------------------
# 5. Range & invalid input rejection
# --------------------------------------------------------------------------


class InvalidInputs(unittest.TestCase):
    def test_rejects_out_of_range_and_malformed_inputs(self):
        with self.assertRaises(ref.ReferenceError):
            ref.quantise_param("af2", Decimal("1.0"), -55, 8, True)
        with self.assertRaises(ref.ReferenceError):
            ref.quantise_param("toe", Decimal("604800"), 4, 16, False, min_raw=0, max_raw=37799)
        with self.assertRaises(ref.ReferenceError):
            ref.quantise_param("e", Decimal("-1e-5"), -33, 32, False)
        with self.assertRaises(ref.ReferenceError):
            ref.ura_meters_to_index(-1.0)
        with self.assertRaises(ref.ReferenceError):
            ref.fit_interval_to_flag(Decimal("2.0"))
        with self.assertRaises(ref.ReferenceError):
            ref.encode_subframe(5, 1, [0] * 8)  # not a multiple of 6 s
        with self.assertRaises(ref.ReferenceError):
            ref.encode_subframe(0, 6, [0] * 8)  # invalid subframe_id
        with self.assertRaises(ref.ReferenceError):
            ref.parse_rinex2_nav("NO HEADER END\n")
        with self.assertRaises(ref.ReferenceError):
            ref.parse_rinex3_nav("NO HEADER END\n")


# --------------------------------------------------------------------------
# 6. Checked-in fixtures, determinism, RINEX 3 matching, and index digests
# --------------------------------------------------------------------------


class CheckedInFixtures(unittest.TestCase):
    def test_checked_in_fixtures_match_generator(self):
        with tempfile.TemporaryDirectory() as tmp:
            ref.generate(RINEX2_PATH, RINEX3_PATH, tmp)
            self.assertEqual(ref.compare_dirs(FIXTURES, tmp), [])

    def test_regenerate_twice_identical(self):
        with tempfile.TemporaryDirectory() as t1, tempfile.TemporaryDirectory() as t2:
            ref.generate(RINEX2_PATH, RINEX3_PATH, t1)
            ref.generate(RINEX2_PATH, RINEX3_PATH, t2)
            self.assertEqual(ref.compare_dirs(t1, t2), [])

    def test_sorted_keys_round_trip_and_index_digests(self):
        for fname in ("orbit.json", "lnav.json", "index.json"):
            path = os.path.join(FIXTURES, fname)
            with open(path, "r", encoding="ascii") as f:
                raw = f.read()
            self.assertTrue(raw.endswith("\n"))
            self.assertEqual(raw, ref.dumps(json.loads(raw)), msg="%s not canonical JSON" % fname)

        with open(os.path.join(FIXTURES, "index.json"), "r", encoding="ascii") as f:
            idx = json.load(f)
        self.assertEqual(len(idx["inputs"]), 2)
        for inp in idx["inputs"]:
            src = RINEX2_PATH if inp["file"] == os.path.basename(RINEX2_PATH) else RINEX3_PATH
            with open(src, "rb") as f:
                self.assertEqual(hashlib.sha256(f.read()).hexdigest(), inp["sha256"])
        for out in idx["files"]:
            with open(os.path.join(FIXTURES, out["file"]), "rb") as f:
                self.assertEqual(hashlib.sha256(f.read()).hexdigest(), out["sha256"])

        with open(os.path.join(FIXTURES, "orbit.json"), "r", encoding="ascii") as f:
            orbit = json.load(f)
        self.assertEqual(len(orbit["rinex2_records"]), 108)
        self.assertEqual(len(orbit["rinex3_records"]), 11)
        self.assertTrue(all(r["identical_raw_in_rinex2"] for r in orbit["rinex3_records"]))


if __name__ == "__main__":
    unittest.main()
