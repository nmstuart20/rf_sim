#!/usr/bin/env python3
"""Self-tests for the independent P.526-16 diffraction reference.

Run from the repository root (standard library only):

    python3 -I -m unittest discover -s tests/reference -p 'test_*.py' -v
"""

import cmath
import json
import math
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import p526_reference as ref  # noqa: E402

FIXTURES = os.path.join(HERE, ref.FIXTURE_DIR)

# Boersma coefficients, P.526-16 section 2.7 (transcribed independently of the
# generator, which does not use them).
A = [1.595769140, -0.000001702, -6.808568854, -0.000576361, 6.920691902, -0.016898657,
     -3.050485660, -0.075752419, 0.850663781, -0.025639041, -0.150230960, 0.034404779]
B = [-0.000000033, 4.255387524, -0.000092810, -7.780020400, -0.009520895, 5.075161298,
     -0.138341947, -1.363729124, -0.403349276, 0.702222016, -0.216195929, 0.019547031]
C = [0.000000000, -0.024933975, 0.000003936, 0.005770956, 0.000689892, -0.009497136,
     0.011948809, -0.006748873, 0.000246420, 0.002102967, -0.001217930, 0.000233939]
D = [0.199471140, 0.000000023, -0.009351341, 0.000023006, 0.004851466, 0.001903218,
     -0.017122914, 0.029064067, -0.027928955, 0.016497308, -0.005598515, 0.000838386]


def fresnel_boersma(nu):
    """Complex Fresnel integral Fc(nu) = C + jS, equations (8a), (8b), (9), (10)."""
    if nu < 0.0:
        return -fresnel_boersma(-nu)
    x = 0.5 * math.pi * nu * nu
    if x <= 4.0:
        s = sum(complex(A[n], -B[n]) * (x / 4.0) ** n for n in range(12))
        return cmath.exp(1j * x) * math.sqrt(x / 4.0) * s
    s = sum(complex(C[n], -D[n]) * (4.0 / x) ** n for n in range(12))
    return complex(0.5, 0.5) + cmath.exp(1j * x) * math.sqrt(4.0 / x) * s


def fresnel_simpson(nu, n=4000):
    """Equations (7a), (7b) by composite Simpson quadrature."""
    h = nu / n
    c = s = 0.0
    for i in range(n + 1):
        w = 1.0 if i in (0, n) else (4.0 if i % 2 else 2.0)
        a = math.pi * (i * h) ** 2 / 2.0
        c += w * math.cos(a)
        s += w * math.sin(a)
    return complex(c * h / 3.0, s * h / 3.0)


def j_exact(nu):
    """Equation (30), with the Fresnel integral from equation (8)."""
    f = fresnel_boersma(nu)
    c, s = f.real, f.imag
    return -20.0 * math.log10(math.sqrt((1.0 - c - s) ** 2 + (c - s) ** 2) / 2.0)


def two_edge_profile(a, b, c, h1_top, h2_top, base_terminal=200.0):
    """Flat Earth, terminals at base_terminal, two single-sample edges at
    distances a and a + b, path length a + b + c, all other terrain at 0."""
    total = a + b + c
    step = 250.0
    n = int(total / step)
    d = [i * step for i in range(n + 1)]
    assert d[-1] == total
    terr = [h1_top if x == a else (h2_top if x == a + b else 0.0) for x in d]
    return d, terr


class KnifeEdge(unittest.TestCase):
    def test_hand_case(self):
        # Flat Earth, lambda = 1 m, d1 = 4000 m, d2 = 6000 m, h = 20 m:
        # nu = 20 sqrt(2 (1/4000 + 1/6000)) = 20 / sqrt(1200) = 1/sqrt(3)
        # J = 6.9 + 20 log10( sqrt(0.47735^2 + 1) + 0.47735 )
        #   = 6.9 + 20 log10(1.58543) = 6.9 + 4.0029 = 10.9029 dB
        nu = ref.knife_edge_nu(20.0, 4000.0, 6000.0, 1.0)
        self.assertAlmostEqual(nu, 1.0 / math.sqrt(3.0), places=12)
        self.assertAlmostEqual(ref.knife_edge_loss_db(nu), 10.903, delta=0.001)
        d = [i * 1000.0 for i in range(11)]
        terr = [120.0 if x == 4000.0 else 0.0 for x in d]
        r = ref.diffraction_loss(d, terr, 100.0, 100.0, ref.SPEED_OF_LIGHT_M_S, None)
        self.assertTrue(r["obstructed"])
        self.assertAlmostEqual(r["raw_loss_db"], 10.903, delta=0.001)
        self.assertEqual(r["breakdown"]["spreading_correction_db"], 0.0)
        self.assertTrue(all(s["loss_db"] == 0.0 for s in r["breakdown"]["subpaths"]))

    def test_j_at_zero_and_cutoff(self):
        self.assertAlmostEqual(ref.knife_edge_loss_db(0.0), 6.0329, delta=1e-4)
        self.assertEqual(ref.knife_edge_loss_db(-0.78), 0.0)
        self.assertEqual(ref.knife_edge_loss_db(-5.0), 0.0)
        just_above = ref.knife_edge_loss_db(-0.78 + 1e-12)
        self.assertGreaterEqual(just_above, 0.0)
        self.assertLess(just_above, 0.005)  # continuous at the cutoff

    def test_j_is_monotonic(self):
        prev = -1.0
        for k in range(-100, 1001):
            v = ref.knife_edge_loss_db(k / 100.0)
            self.assertGreaterEqual(v, prev)
            prev = v

    def test_boersma_matches_quadrature(self):
        for k in range(-60, 61):
            nu = k / 10.0
            self.assertLess(abs(fresnel_boersma(nu) - fresnel_simpson(nu)), 1e-7, nu)

    def test_eq31_against_exact_eq30(self):
        # Equation (31) differs from the exact form by up to 0.12 dB on
        # nu in (-0.78, 6]: more than the 0.1 dB Rust budget, so the
        # implementation must use eq. (31) as the reference does.
        self.assertAlmostEqual(j_exact(0.0), 20.0 * math.log10(2.0), places=6)
        worst = 0.0
        for k in range(-77, 601):
            nu = k / 100.0
            worst = max(worst, abs(ref.knife_edge_loss_db(nu) - j_exact(nu)))
        self.assertGreater(worst, 0.1)
        self.assertLess(worst, 0.13)


class Method(unittest.TestCase):
    def test_two_edges_match_section_4_3(self):
        # Section 4.3 (Fig. 11), similar edges: L = L1 + L2 + Lc, with path 1
        # defined by a, b and h1 (above the line Tx - edge 2), path 2 by b, c
        # and h2 (above the line edge 1 - Rx), Lc by equation (39).
        lam = 0.3
        for (a, b, c, t1, t2) in ((5000.0, 6000.0, 4000.0, 260.0, 250.0),
                                  (3000.0, 1500.0, 7500.0, 230.0, 240.0),
                                  (6000.0, 8000.0, 2000.0, 300.0, 260.0)):
            d, terr = two_edge_profile(a, b, c, t1, t2)
            tx = rx = 200.0
            r = ref.diffraction_loss(d, terr, tx, rx, ref.SPEED_OF_LIGHT_M_S / lam, None)
            self.assertEqual(len(r["breakdown"]["obstructions"]), 2)
            self.assertTrue(all(s["loss_db"] == 0.0 for s in r["breakdown"]["subpaths"]))
            h1 = t1 - (tx + (t2 - tx) * a / (a + b))
            h2 = t2 - (t1 + (rx - t1) * b / (b + c))
            nu1 = h1 * math.sqrt(2.0 / lam * (1.0 / a + 1.0 / b))
            nu2 = h2 * math.sqrt(2.0 / lam * (1.0 / b + 1.0 / c))

            def j31(nu):
                t = nu - 0.1
                return 6.9 + 20.0 * math.log10(math.sqrt(t * t + 1.0) + t) if nu > -0.78 else 0.0

            lc = 10.0 * math.log10((a + b) * (b + c) / (b * (a + b + c)))
            expected = j31(nu1) + j31(nu2) + lc
            self.assertAlmostEqual(r["raw_loss_db"], expected, delta=1e-9)
            self.assertAlmostEqual(r["breakdown"]["spreading_correction_db"], lc, delta=1e-9)

    def test_curvature_applied_once(self):
        # A curved-Earth profile equals the flat-Earth profile whose heights
        # carry the bulge d (D - d) / (2 a_e) above the sea-level chord.
        ae = ref.ae_for_k(4.0 / 3.0)
        total = 30000.0
        d = [i * 100.0 for i in range(301)]
        terr = [5.0 + 70.0 * max(0.0, 1.0 - abs(x - 9000.0) / 800.0)
                + 55.0 * max(0.0, 1.0 - abs(x - 21000.0) / 800.0)
                + 30.0 * max(0.0, 1.0 - ((x - 15000.0) / 2000.0) ** 2) for x in d]
        curved = ref.diffraction_loss(d, terr, 40.0, 35.0, 1090e6, ae)
        flat_terr = [h + x * (total - x) / (2.0 * ae) for x, h in zip(d, terr)]
        flat = ref.diffraction_loss(d, flat_terr, 40.0, 35.0, 1090e6, None)
        self.assertTrue(curved["obstructed"])
        self.assertEqual(curved["breakdown"]["string_points"], flat["breakdown"]["string_points"])
        self.assertAlmostEqual(curved["raw_loss_db"], flat["raw_loss_db"], delta=1e-6)
        # Applying the bulge twice would change the answer substantially.
        twice = ref.diffraction_loss(d, flat_terr, 40.0, 35.0, 1090e6, ae)
        self.assertGreater(abs(twice["raw_loss_db"] - curved["raw_loss_db"]), 1.0)

    def test_tie_goes_to_farthest(self):
        # Samples at 2.5 km and 5 km lie exactly on the ray from Tx to Rx.
        d = [0.0, 2500.0, 5000.0, 7500.0, 10000.0]
        terr = [0.0, 50.0, 100.0, 0.0, 0.0]
        r = ref.diffraction_loss(d, terr, 0.0, 200.0, 1e9, None)
        self.assertEqual(r["breakdown"]["string_points"], [0, 4])
        self.assertFalse(r["obstructed"])
        self.assertEqual(r["applied_loss_db"], 0.0)
        self.assertAlmostEqual(r["raw_loss_db"], ref.knife_edge_loss_db(0.0), places=12)
        # Raise the receiver end by 1 mm less: the samples now obstruct.
        r = ref.diffraction_loss(d, terr, 0.0, 199.999, 1e9, None)
        self.assertTrue(r["obstructed"])

    def test_grouping_threshold(self):
        ae = ref.ae_for_k(4.0 / 3.0)
        for spacing, grouped in ((250.0, True), (250.5, False)):
            a = 20 * spacing
            b = a + spacing
            total = 50 * spacing
            d = [i * spacing for i in range(51)]
            terr = [0.0] * 51
            terr[20] = 40.0 - a * (total - a) / (2 * ae) + 15.0
            terr[21] = 40.0 - b * (total - b) / (2 * ae) + 15.0
            r = ref.diffraction_loss(d, terr, 40.0, 40.0, 1090e6, ae)
            self.assertEqual(r["breakdown"]["string_points"], [0, 20, 21, 50])
            self.assertEqual(len(r["breakdown"]["obstructions"]), 1 if grouped else 2, spacing)

    def test_terminal_heights_replace_profile_ends(self):
        d = [0.0, 1000.0, 2000.0]
        a = ref.diffraction_loss(d, [0.0, 10.0, 0.0], 30.0, 30.0, 1e9, None)
        b = ref.diffraction_loss(d, [500.0, 10.0, -500.0], 30.0, 30.0, 1e9, None)
        self.assertEqual(a["raw_loss_db"], b["raw_loss_db"])

    def test_invalid_inputs(self):
        ok = ([0.0, 1000.0, 2000.0], [0.0, 10.0, 0.0], 30.0, 30.0, 1e9, 8.5e6)
        ref.diffraction_loss(*ok)
        bad = [
            ([0.0, 1000.0, 1000.0], ok[1], 30.0, 30.0, 1e9, 8.5e6),  # not increasing
            ([0.0, 2000.0, 1000.0], ok[1], 30.0, 30.0, 1e9, 8.5e6),
            ([10.0, 1000.0, 2000.0], ok[1], 30.0, 30.0, 1e9, 8.5e6),  # first distance not 0
            (ok[0], [0.0, 10.0], 30.0, 30.0, 1e9, 8.5e6),  # length mismatch
            ([0.0], [0.0], 30.0, 30.0, 1e9, 8.5e6),  # one sample
            (ok[0], ok[1], 30.0, 30.0, 0.0, 8.5e6),  # frequency
            (ok[0], ok[1], 30.0, 30.0, -1e9, 8.5e6),
            (ok[0], ok[1], 30.0, 30.0, 1e9, 0.0),  # a_e
            (ok[0], ok[1], 30.0, 30.0, 1e9, -8.5e6),
            (ok[0], ok[1], 30.0, 30.0, 1e9, float("inf")),
            (ok[0], [0.0, float("nan"), 0.0], 30.0, 30.0, 1e9, 8.5e6),
            (ok[0], ok[1], float("inf"), 30.0, 1e9, 8.5e6),
        ]
        for args in bad:
            with self.assertRaises(ref.ReferenceError, msg=repr(args)):
                ref.diffraction_loss(*args)
        with self.assertRaises(ref.ReferenceError):
            ref.knife_edge_loss_db(float("nan"))


class Fixtures(unittest.TestCase):
    def load(self):
        with open(os.path.join(FIXTURES, "index.json")) as f:
            index = json.load(f)
        out = []
        for e in index["fixtures"]:
            with open(os.path.join(FIXTURES, e["file"])) as f:
                out.append(json.load(f))
        return index, out

    def test_checked_in_fixtures_match_generator(self):
        with tempfile.TemporaryDirectory() as tmp:
            ref.generate(tmp)
            self.assertEqual(ref.compare_dirs(FIXTURES, tmp), [])

    def test_regenerate_twice_identical(self):
        with tempfile.TemporaryDirectory() as t1, tempfile.TemporaryDirectory() as t2:
            ref.generate(t1)
            ref.generate(t2)
            self.assertEqual(ref.compare_dirs(t1, t2), [])

    def test_stored_inputs_reproduce_expected(self):
        _, fixtures = self.load()
        for fx in fixtures:
            i = fx["inputs"]
            r = ref.diffraction_loss(i["distance_m"], i["terrain_height_m"], i["tx_height_m"],
                                     i["rx_height_m"], i["frequency_hz"], i["effective_earth_radius_m"])
            self.assertEqual(r["raw_loss_db"], fx["expected"]["raw_loss_db"], fx["id"])
            self.assertEqual(r["obstructed"], fx["expected"]["obstructed"], fx["id"])
            if i["k_factor"] is not None:
                self.assertEqual(i["effective_earth_radius_m"], i["k_factor"] * ref.EARTH_RADIUS_M)
            # Inputs are millimetre decimals: their text is the value used.
            for v in i["distance_m"] + i["terrain_height_m"] + [i["tx_height_m"], i["rx_height_m"]]:
                self.assertEqual(round(v, 3), v, fx["id"])

    def test_raw_versus_applied(self):
        _, fixtures = self.load()
        kinds = set()
        for fx in fixtures:
            e = fx["expected"]
            self.assertEqual(e["applied_loss_db"], e["raw_loss_db"] if e["obstructed"] else 0.0, fx["id"])
            self.assertEqual(e["obstructed"], bool(fx["breakdown"]["obstructions"]))
            kinds.add((e["obstructed"], e["raw_loss_db"] > 0.0))
        # Clear with no loss, clear with raw loss not applied, obstructed.
        self.assertEqual(kinds, {(False, False), (False, True), (True, True)})

    def test_coverage(self):
        _, fixtures = self.load()
        ids = {fx["id"] for fx in fixtures}
        for prefix in ("clear_", "grazing_", "single_edge_", "double_edge_unequal", "multi_ridge_"):
            self.assertTrue(any(i.startswith(prefix) for i in ids), prefix)
        rules = {o["vertex_rule"] for fx in fixtures for o in fx["breakdown"]["obstructions"]}
        self.assertEqual(rules, {"single", "112a", "112b"})
        self.assertGreaterEqual(max(len(fx["breakdown"]["obstructions"]) for fx in fixtures), 3)
        freqs = {fx["inputs"]["frequency_hz"] for fx in fixtures}
        self.assertGreaterEqual(len(freqs), 5)

    def test_frequency_changes_obstructed_loss(self):
        _, fixtures = self.load()
        by_id = {fx["id"]: fx for fx in fixtures}
        trio = [by_id[i] for i in ("single_edge_100mhz", "single_edge_1030mhz", "single_edge_10ghz")]
        for f in trio[1:]:
            self.assertEqual(f["inputs"]["distance_m"], trio[0]["inputs"]["distance_m"])
            self.assertEqual(f["inputs"]["terrain_height_m"], trio[0]["inputs"]["terrain_height_m"])
        losses = [f["expected"]["applied_loss_db"] for f in trio]
        self.assertLess(losses[0], losses[1])
        self.assertLess(losses[1], losses[2])

    def test_k_factor_pair(self):
        _, fixtures = self.load()
        by_id = {fx["id"]: fx for fx in fixtures}
        a, b = by_id["k_factor_4_3_clear"], by_id["k_factor_1_blocked"]
        self.assertEqual(a["inputs"]["terrain_height_m"], b["inputs"]["terrain_height_m"])
        self.assertFalse(a["expected"]["obstructed"])
        self.assertTrue(b["expected"]["obstructed"])


if __name__ == "__main__":
    unittest.main()
