#!/usr/bin/env python3
"""Independent ITU-R P.526-16 multiple knife-edge diffraction reference.

Written from the text of Recommendation ITU-R P.526-16 (11/2025), "Propagation
by diffraction", without reference to the iqsim Rust code. It implements the
cascaded-obstacle method of section 4.4 ("Multiple isolated cylinders") in its
knife-edge limit (cylinder radius R = 0, so T(m, n) = 0 and equation (32)
reduces to J(nu), as the recommendation notes after equation (36)), with:

* the stretched-string analysis of section 4.4, equation (44);
* the 250 m grouping rule of section 4.4;
* the vertex construction of Attachment 1, section 1, equations (107)-(115);
* the obstacle height of Attachment 1, equation (116);
* the knife-edge parameter of equation (26) and the loss J(nu) of equation
  (31), taken as zero for nu <= -0.78 (the convention section 4.5.1 states
  after equation (52));
* the sub-path losses of Attachment 2, equations (124)-(129);
* the spreading correction C_N of equations (45)-(48).

Units are SI throughout: metres, hertz, radians. See README.md beside this file
for the conventions, the hand check and the regeneration commands.

Only the Python standard library is used, so the generator runs offline on a
stock RHEL 9 python3 (3.9). Usage:

    python3 -I tests/reference/p526_reference.py generate --out DIR
    python3 -I tests/reference/p526_reference.py check
"""

import argparse
import hashlib
import json
import math
import os
import sys
import tempfile

# --------------------------------------------------------------------------
# Constants and identity
# --------------------------------------------------------------------------

#: Speed of light in vacuum (m/s), exact by the SI definition.
SPEED_OF_LIGHT_M_S = 299792458.0

#: Mean Earth radius used by P.526-16 section 4.4: a_e = k x 6371 km.
EARTH_RADIUS_M = 6371000.0

#: Grouping threshold of section 4.4: consecutive string points at spacings of
#: 250 m or less form one obstruction.
GROUPING_SPACING_M = 250.0

#: Lower limit of equation (31); J(nu) is zero at or below it.
NU_MIN = -0.78

#: Fixture schema version. Bump on any change to the JSON layout.
SCHEMA_VERSION = 1

RECOMMENDATION = "ITU-R P.526-16 (11/2025)"
METHOD = (
    "Section 4.4 cascaded obstacles in the knife-edge limit (R = 0, T(m,n) = 0): "
    "stretched string eq. (44), 250 m grouping, vertices Attachment 1 eqs (107)-(116), "
    "J(nu) eq. (31) with nu from eq. (26) and J = 0 for nu <= -0.78, "
    "sub-paths Attachment 2 eqs (124)-(129), spreading correction eqs (45)-(48)"
)

#: Directory (relative to this file) holding the checked-in fixtures.
FIXTURE_DIR = "p526"


class ReferenceError(ValueError):
    """Invalid input to the reference method."""


# --------------------------------------------------------------------------
# The method
# --------------------------------------------------------------------------


def knife_edge_loss_db(nu):
    """J(nu) of P.526-16 equation (31), in dB; zero for nu <= -0.78.

    J(nu) = 6.9 + 20 log10( sqrt((nu - 0.1)^2 + 1) + nu - 0.1 )
    """
    if not math.isfinite(nu):
        raise ReferenceError("nu must be finite")
    if nu <= NU_MIN:
        return 0.0
    t = nu - 0.1
    return 6.9 + 20.0 * math.log10(math.sqrt(t * t + 1.0) + t)


def knife_edge_nu(h, d1, d2, wavelength):
    """Equation (26): nu = h sqrt( (2/lambda) (1/d1 + 1/d2) ), SI units."""
    if d1 <= 0.0 or d2 <= 0.0:
        raise ReferenceError("knife-edge distances must be positive")
    return h * math.sqrt((2.0 / wavelength) * (1.0 / d1 + 1.0 / d2))


def _half_bulge(a, b, ae):
    """a*b / (2 a_e), or 0 for flat Earth (a_e = None)."""
    if ae is None:
        return 0.0
    return a * b / (2.0 * ae)


def _validate(distance, terrain, tx_height, rx_height, frequency, ae):
    n = len(distance)
    if n < 2 or len(terrain) != n:
        raise ReferenceError("profile needs at least 2 samples and equal-length arrays")
    for v in list(distance) + list(terrain) + [tx_height, rx_height, frequency]:
        if not (isinstance(v, (int, float)) and math.isfinite(v)):
            raise ReferenceError("profile values must be finite numbers")
    if distance[0] != 0.0:
        raise ReferenceError("the first distance must be 0 (the transmitter)")
    for i in range(1, n):
        if not distance[i] > distance[i - 1]:
            raise ReferenceError("distances must increase strictly")
    if not frequency > 0.0:
        raise ReferenceError("frequency must be positive")
    if ae is not None and not (math.isfinite(ae) and ae > 0.0):
        raise ReferenceError("effective Earth radius must be positive and finite, or None")


def stretched_string(d, h, ae):
    """Section 4.4: indices of the string points from transmitter to receiver.

    From string point s, the next string point is the sample i > s with the
    highest elevation e = (h_i - h_s)/d_si - d_si/(2 a_e) (equation (44)).
    Ties go to the farthest sample, so a sample exactly on the ray to a later
    sample (grazing) is not a string point.
    """
    n = len(d)
    points = [0]
    s = 0
    while s != n - 1:
        best = None
        best_i = None
        for i in range(s + 1, n):
            dsi = d[i] - d[s]
            e = (h[i] - h[s]) / dsi - _half_bulge(dsi, 1.0, ae)  # (44)
            if best is None or e >= best:
                best = e
                best_i = i
        points.append(best_i)
        s = best_i
    return points


def group_obstructions(d, points):
    """Section 4.4 grouping: consecutive profile samples among the intermediate
    string points, at most 250 m apart, form one obstruction.

    Returns a list of (w, x, y, z) profile indices.
    """
    inner = points[1:-1]
    groups = []
    for idx in inner:
        if groups and idx == groups[-1][-1] + 1 and d[idx] - d[groups[-1][-1]] <= GROUPING_SPACING_M:
            groups[-1].append(idx)
        else:
            groups.append([idx])
    result = []
    for g in groups:
        x, y = g[0], g[-1]
        w = points[points.index(x) - 1]
        z = points[points.index(y) + 1]
        result.append((w, x, y, z))
    return result


def vertex(d, h, w, x, y, z, ae):
    """Attachment 1, section 1: vertex distance from w and vertex height.

    Returns (d_wv, h_v, rule) where rule is "single", "112a" or "112b".
    """
    dwx = d[x] - d[w]
    dyz = d[z] - d[y]
    dwz = d[z] - d[w]
    alpha_w = (h[x] - h[w]) / dwx - _half_bulge(dwx, 1.0, ae)  # (108)
    alpha_z = (h[y] - h[z]) / dyz - _half_bulge(dyz, 1.0, ae)  # (109)
    alpha_e = 0.0 if ae is None else dwz / ae  # (110)
    theta = alpha_w + alpha_z + alpha_e  # (107)
    if x == y:
        return dwx, h[x], "single"  # (111), (114)
    dxy = d[y] - d[x]
    dwy = d[y] - d[w]
    # Equation (112a) applies for theta * a_e >= d_xy. For flat Earth
    # (a_e infinite) that condition is theta > 0.
    use_a = (theta > 0.0) if ae is None else (theta * ae >= dxy)
    if use_a:
        dwv = ((alpha_z + alpha_e / 2.0) * dwz + h[z] - h[w]) / theta  # (112a)
        rule = "112a"
    else:
        dwv = (dwx + dwy) / 2.0  # (112b)
        rule = "112b"
    hv = dwv * alpha_w + h[w] + _half_bulge(dwv, dwv, ae)  # (115)
    return dwv, hv, rule


def subpath_loss(d, h, u, v, wavelength, ae):
    """Attachment 2: sub-path diffraction loss L'' between samples u and v.

    Returns a dict with u, v, p, q, the critical index, nu (None when p >= q)
    and loss_db.
    """
    p = u + 1
    while p < v and h[p] > h[p + 1]:
        p += 1
    q = v - 1
    while q > u and h[q] > h[q - 1]:
        q -= 1
    out = {"u": u, "v": v, "p": p, "q": q, "critical": None, "nu": None, "loss_db": 0.0}
    # The text sets L'' = 0 for p = q. For p > q the range is empty (u and v
    # adjacent, or the restriction crossed over), and L'' is 0 as well.
    if p >= q:
        return out
    duv = d[v] - d[u]
    cf = None
    crit = None
    for i in range(p, q + 1):
        dui = d[i] - d[u]
        div = d[v] - d[i]
        hr = (h[u] * div + h[v] * dui) / duv  # (127)
        ht = h[i] + _half_bulge(dui, div, ae)  # (128)
        hz = hr - ht  # (125)
        f1 = math.sqrt(wavelength * dui * div / duv)  # (126)
        c = hz / f1
        if cf is None or c < cf:  # (124); ties keep the first (nearest u)
            cf = c
            crit = i
    nu = -cf * math.sqrt(2.0)  # (129)
    out["critical"] = crit
    out["nu"] = nu
    out["loss_db"] = knife_edge_loss_db(nu)
    return out


def diffraction_loss(distance, terrain, tx_height, rx_height, frequency, ae):
    """P.526-16 section 4.4 multiple knife-edge diffraction loss (R = 0).

    distance:  sample distances from the transmitter along the path (m),
               strictly increasing, distance[0] = 0, distance[-1] = path length.
    terrain:   terrain heights above the datum at each sample (m), without
               any Earth-curvature correction (the method applies it).
    tx_height, rx_height: phase-centre heights above the datum (m). They
               replace the first and last terrain heights in the profile.
    frequency: carrier frequency (Hz).
    ae:        effective Earth radius (m), or None for flat Earth.

    Returns a dict with raw_loss_db, obstructed, applied_loss_db and a
    breakdown of every intermediate quantity.
    """
    _validate(distance, terrain, tx_height, rx_height, frequency, ae)
    d = [float(v) for v in distance]
    h = [float(v) for v in terrain]
    h[0] = float(tx_height)
    h[-1] = float(rx_height)
    n = len(d)
    wavelength = SPEED_OF_LIGHT_M_S / frequency

    points = stretched_string(d, h, ae)
    groups = group_obstructions(d, points)

    obstructions = []
    for (w, x, y, z) in groups:
        dwv, hv, rule = vertex(d, h, w, x, y, z, ae)
        dwz = d[z] - d[w]
        dvz = dwz - dwv  # (113)
        hh = hv + _half_bulge(dwv, dvz, ae) - (h[w] * dvz + h[z] * dwv) / dwz  # (116)
        obstructions.append(
            {
                "w": w,
                "x": x,
                "y": y,
                "z": z,
                "vertex_rule": rule,
                "vertex_distance_m": d[w] + dwv,
                "vertex_height_m": hv,
                "h_m": hh,
            }
        )

    # Inter-vertex distances (s1, s2 of Fig. 13; d1, d2 of Fig. 8c).
    positions = [0.0] + [o["vertex_distance_m"] for o in obstructions] + [d[-1]]
    for i, o in enumerate(obstructions):
        o["d1_m"] = positions[i + 1] - positions[i]
        o["d2_m"] = positions[i + 2] - positions[i + 1]
        if not (o["d1_m"] > 0.0 and o["d2_m"] > 0.0):
            raise ReferenceError("degenerate profile: vertices are not in path order")
        o["nu"] = knife_edge_nu(o["h_m"], o["d1_m"], o["d2_m"], wavelength)
        o["loss_db"] = knife_edge_loss_db(o["nu"])

    subpaths = []
    if not obstructions:
        subpaths.append(subpath_loss(d, h, 0, n - 1, wavelength, ae))
        spreading_db = 0.0
    else:
        first = obstructions[0]
        subpaths.append(subpath_loss(d, h, first["w"], first["x"], wavelength, ae))
        for o in obstructions:
            subpaths.append(subpath_loss(d, h, o["y"], o["z"], wavelength, ae))
        s1 = [o["d1_m"] for o in obstructions]
        s2 = [o["d2_m"] for o in obstructions]
        pa = s1[0]  # (47)
        for v in s2:
            pa *= v
        pa *= s1[0] + sum(s2)
        pb = s1[0] * s2[-1]  # (48)
        for a, b in zip(s1, s2):
            pb *= a + b
        cn = math.sqrt(pa / pb)  # (46)
        spreading_db = 0.0 - 20.0 * math.log10(cn)  # 0.0 - avoids writing -0.0

    raw = sum(o["loss_db"] for o in obstructions) + sum(s["loss_db"] for s in subpaths) + spreading_db  # (45)
    obstructed = bool(obstructions)
    return {
        "raw_loss_db": raw,
        "obstructed": obstructed,
        "applied_loss_db": raw if obstructed else 0.0,
        "breakdown": {
            "wavelength_m": wavelength,
            "string_points": points,
            "obstructions": obstructions,
            "subpaths": subpaths,
            "spreading_correction_db": spreading_db,
        },
    }


# --------------------------------------------------------------------------
# Fixture definitions
# --------------------------------------------------------------------------


def ae_for_k(k):
    """Effective Earth radius a_e = k x 6371 km (section 4.4), in metres."""
    return k * EARTH_RADIUS_M


def mm(x):
    """Round a height or distance to the millimetre, so the stored decimal
    input is exactly the value the method used."""
    v = round(x, 3)
    return 0.0 if v == 0.0 else v


def uniform(length, spacing):
    count = int(round(length / spacing))
    if abs(count * spacing - length) > 1e-9:
        raise ValueError("length must be a multiple of spacing")
    return [mm(i * spacing) for i in range(count + 1)]


def triangle(center, half_width, height):
    """A sharp ridge: peak `height` at `center`, falling linearly to zero."""

    def f(x):
        a = abs(x - center)
        return height * (1.0 - a / half_width) if a < half_width else 0.0

    return f


def parabola(center, half_width, height):
    """A rounded ridge: height (1 - (x-c)^2 / w^2), zero outside."""

    def f(x):
        a = (x - center) / half_width
        return height * (1.0 - a * a) if abs(a) < 1.0 else 0.0

    return f


def terrain_of(distance, base, *features):
    return [mm(base + sum(f(x) for f in features)) for x in distance]


def bulge(d1, d2, ae):
    return d1 * d2 / (2.0 * ae)


def fixture_definitions():
    """Every fixture: id, description, inputs and the structural expectations
    that prove it exercises what its name says."""
    k43 = 4.0 / 3.0
    fx = []

    def add(fid, desc, freq, k, dist, terr, tx, rx, expect, flat=False):
        fx.append(
            {
                "id": fid,
                "description": desc,
                "inputs": {
                    "frequency_hz": freq,
                    "k_factor": None if flat else k,
                    "effective_earth_radius_m": None if flat else ae_for_k(k),
                    "distance_m": dist,
                    "terrain_height_m": terr,
                    "tx_height_m": tx,
                    "rx_height_m": rx,
                },
                "expect": expect,
            }
        )

    # --- Clear paths -----------------------------------------------------
    d = uniform(20000.0, 100.0)
    add(
        "clear_wide",
        "20 km over flat 50 m terrain, terminals at 100 m and 120 m: the first Fresnel zone is clear.",
        1090e6, k43, d, terrain_of(d, 50.0), 100.0, 120.0,
        {"obstructed": False, "raw_zero": True},
    )

    # A low hill at mid-path intrudes into the first Fresnel zone (nu ~ -0.4).
    ae = ae_for_k(k43)
    f1 = math.sqrt((SPEED_OF_LIGHT_M_S / 1090e6) * 10000.0 * 10000.0 / 20000.0)
    peak = 110.0 - bulge(10000.0, 10000.0, ae) - 0.3 * f1
    add(
        "clear_fresnel_partial",
        "20 km, clear line of sight, but a hill fills part of the first Fresnel zone: raw loss > 0, not applied.",
        1090e6, k43, d, terrain_of(d, 20.0, triangle(10000.0, 3000.0, peak - 20.0)), 100.0, 120.0,
        {"obstructed": False, "raw_positive": True},
    )

    # --- Grazing ---------------------------------------------------------
    d = uniform(10000.0, 500.0)
    terr = [100.0 if x == 5000.0 else 0.0 for x in d]
    add(
        "grazing_exact_flat",
        "Flat Earth, a single sample exactly on the ray (exact in binary): a tie, so not obstructed; raw = J(0).",
        1000e6, None, d, terr, 100.0, 100.0,
        {"obstructed": False, "raw_positive": True},
        flat=True,
    )

    d = uniform(20000.0, 100.0)
    line_mid = 30.0
    for fid, sign, word in (("grazing_clear_5mm", -1.0, "below"), ("grazing_blocked_5mm", 1.0, "above")):
        top = line_mid - bulge(10000.0, 10000.0, ae) + sign * 0.005
        add(
            fid,
            "20 km, k = 4/3, a sharp ridge whose top is about 5 mm %s the curved-Earth ray." % word,
            1090e6, k43, d, terrain_of(d, 0.0, triangle(10000.0, 2000.0, top)), 30.0, 30.0,
            {"obstructed": sign > 0.0, "raw_positive": True},
        )

    # --- Single knife-edge -------------------------------------------------
    d = uniform(10000.0, 1000.0)
    terr = [120.0 if x == 4000.0 else 0.0 for x in d]
    add(
        "single_edge_hand",
        "Hand check: flat Earth, lambda = 1 m, d1 = 4 km, d2 = 6 km, h = 20 m: nu = 1/sqrt(3), J = 10.903 dB.",
        SPEED_OF_LIGHT_M_S, None, d, terr, 100.0, 100.0,
        {"obstructed": True, "edges": 1, "rules": ["single"]},
        flat=True,
    )

    d = uniform(15000.0, 75.0)
    edge_top = 60.0 - bulge(6000.0, 9000.0, ae) + 15.0
    terr = terrain_of(d, 0.0, triangle(6000.0, 600.0, edge_top))
    for fid, freq in (("single_edge_100mhz", 100e6), ("single_edge_1030mhz", 1030e6), ("single_edge_10ghz", 10e9)):
        add(
            fid,
            "15 km, 75 m spacing, a sharp ridge about 15 m above the ray at 6 km; only the frequency differs.",
            freq, k43, d, terr, 60.0, 60.0,
            {"obstructed": True, "edges": 1, "rules": ["single"]},
        )

    d = uniform(15000.0, 75.0)
    edge_top = 60.0 - bulge(6000.0, 9000.0, ae) + 2.0
    add(
        "single_edge_shallow",
        "15 km, a sharp ridge about 2 m above the ray at 1090 MHz (small positive nu).",
        1090e6, k43, d, terrain_of(d, 0.0, triangle(6000.0, 600.0, edge_top)), 60.0, 60.0,
        {"obstructed": True, "edges": 1, "rules": ["single"]},
    )
    edge_top = 60.0 - bulge(6000.0, 9000.0, ae) + 80.0
    add(
        "single_edge_deep",
        "15 km, a sharp ridge about 80 m above the ray at 3 GHz (deep shadow).",
        3e9, k43, d, terrain_of(d, 0.0, triangle(6000.0, 600.0, edge_top)), 60.0, 60.0,
        {"obstructed": True, "edges": 1, "rules": ["single"]},
    )

    d = uniform(60000.0, 300.0)
    edge_top = 50.0 - bulge(40000.0, 20000.0, ae) + 10.0
    add(
        "single_edge_long_curved",
        "60 km, k = 4/3: Earth bulge (~47 m) dominates; ridge at 40 km about 10 m above the curved-Earth ray.",
        1090e6, k43, d, terrain_of(d, 0.0, triangle(40000.0, 3000.0, edge_top)), 50.0, 50.0,
        {"obstructed": True, "edges": 1, "rules": ["single"]},
    )

    # Same profile, k = 4/3 (clear by ~4 m) and k = 1 (blocked by ~4 m).
    d = uniform(40000.0, 200.0)
    top = 40.0 - (bulge(20000.0, 20000.0, ae_for_k(k43)) + bulge(20000.0, 20000.0, ae_for_k(1.0))) / 2.0
    terr = terrain_of(d, 0.0, triangle(20000.0, 2000.0, top))
    add(
        "k_factor_4_3_clear",
        "40 km ridge at mid-path between the k = 4/3 and k = 1 horizons; with k = 4/3 it is clear.",
        1090e6, k43, d, terr, 40.0, 40.0,
        {"obstructed": False},
    )
    add(
        "k_factor_1_blocked",
        "The k_factor_4_3_clear profile with k = 1: the extra bulge obstructs the path.",
        1090e6, 1.0, d, terr, 40.0, 40.0,
        {"obstructed": True, "edges": 1},
    )

    # --- Broad ridge (grouped string points) -------------------------------
    d = uniform(12000.0, 30.0)
    top = 40.0 - bulge(5000.0, 7000.0, ae) + 25.0
    add(
        "broad_ridge_30m",
        "12 km, 30 m spacing, a rounded ridge 1.2 km wide: consecutive string points form one obstruction (eq. 112a vertex).",
        1090e6, k43, d, terrain_of(d, 0.0, parabola(5000.0, 600.0, top)), 40.0, 40.0,
        {"obstructed": True, "edges": 1, "rules": ["112a"]},
    )

    # --- Double edge --------------------------------------------------------
    def two_ridges(length, spacing, c1, t1, c2, t2, hw=500.0):
        dd = uniform(length, spacing)
        return dd, terrain_of(dd, 0.0, triangle(c1, hw, t1), triangle(c2, hw, t2))

    for fid, c1, c2, desc in (
        ("double_edge_equal_wide", 6000.0, 14000.0, "edges 8 km apart"),
        ("double_edge_equal_close", 9000.0, 11000.0, "edges 2 km apart"),
    ):
        dd, tt = two_ridges(
            20000.0, 100.0,
            c1, 50.0 - bulge(c1, 20000.0 - c1, ae) + 20.0,
            c2, 50.0 - bulge(c2, 20000.0 - c2, ae) + 20.0,
        )
        add(
            fid,
            "20 km, two similar sharp ridges about 20 m above the terminal ray, %s." % desc,
            1090e6, k43, dd, tt, 50.0, 50.0,
            {"obstructed": True, "edges": 2, "rules": ["single", "single"]},
        )

    dd, tt = two_ridges(
        20000.0, 100.0,
        5000.0, 50.0 - bulge(5000.0, 15000.0, ae) + 60.0,
        14000.0, 50.0 - bulge(14000.0, 6000.0, ae) + 32.0,
    )
    add(
        "double_edge_unequal",
        "20 km, a dominant ridge (~60 m above the terminal ray) at 5 km and a minor one at 14 km"
        " (~32 m above the terminal ray, ~8 m above the ray from the dominant top to the receiver).",
        1090e6, k43, dd, tt, 50.0, 50.0,
        {"obstructed": True, "edges": 2},
    )
    dd, tt = two_ridges(
        20000.0, 100.0,
        6000.0, 50.0 - bulge(6000.0, 14000.0, ae) + 30.0,
        15000.0, 50.0 - bulge(15000.0, 5000.0, ae) + 16.0,
    )
    add(
        "double_edge_unequal_3ghz",
        "20 km at 3 GHz, unequal ridges (~30 m and ~16 m above the terminal ray) 9 km apart.",
        3e9, k43, dd, tt, 50.0, 50.0,
        {"obstructed": True, "edges": 2},
    )

    # --- Grouping threshold -------------------------------------------------
    # Two adjacent samples form a convex cap that both lie on the string.
    for fid, spacing, edges in (("adjacent_points_200m_grouped", 200.0, 1), ("adjacent_points_300m_separate", 300.0, 2)):
        dd = uniform(12000.0, spacing)
        a = 6000.0 - spacing
        b = a + spacing
        ta = 40.0 - bulge(a, 12000.0 - a, ae) + 15.0
        tb = 40.0 - bulge(b, 12000.0 - b, ae) + 15.0
        tt = [mm(ta) if x == a else (mm(tb) if x == b else 0.0) for x in dd]
        add(
            fid,
            "12 km, two adjacent samples %g m apart, both ~15 m above the ray: %s."
            % (spacing, "one obstruction (<= 250 m)" if edges == 1 else "two obstructions (> 250 m)"),
            1090e6, k43, dd, tt, 40.0, 40.0,
            {"obstructed": True, "edges": edges, "rules": ["112a"] if edges == 1 else ["single", "single"]},
        )

    # --- Multiple ridges ----------------------------------------------------
    dd = uniform(29970.0, 90.0)
    feats = []
    for c, above in ((7020.0, 25.0), (15030.0, 35.0), (23040.0, 20.0)):
        feats.append(triangle(c, 900.0, 60.0 - bulge(c, 29970.0 - c, ae) + above))
    add(
        "multi_ridge_3",
        "29.97 km, 90 m spacing (DTED Level 1 like), three sharp ridges about 25, 35 and 20 m above the terminal ray.",
        1090e6, k43, dd, terrain_of(dd, 5.0, *feats), 60.0, 60.0,
        {"obstructed": True, "edges": 3},
    )

    dd = uniform(24000.0, 60.0)
    t1 = 50.0 - bulge(6000.0, 18000.0, ae) + 30.0
    t2 = 50.0 - bulge(18000.0, 6000.0, ae) + 30.0
    # A hill between the ridges just under the ridge-to-ridge ray (~-0.3 F1).
    lam = SPEED_OF_LIGHT_M_S / 1090e6
    f1_mid = math.sqrt(lam * 6000.0 * 6000.0 / 12000.0)
    ray_mid = (t1 + t2) / 2.0  # straight line between the ridge tops at 12 km
    t3 = ray_mid - bulge(6000.0, 6000.0, ae) - 0.3 * f1_mid
    add(
        "multi_ridge_subpath",
        "24 km, two ridges and a lower hill between them that fills part of the ridge-to-ridge Fresnel zone (sub-path loss).",
        1090e6, k43, dd,
        terrain_of(dd, 0.0, triangle(6000.0, 600.0, t1), triangle(18000.0, 600.0, t2), triangle(12000.0, 2500.0, t3)),
        50.0, 50.0,
        {"obstructed": True, "edges": 2, "subpath_positive": True},
    )

    # Irregular sample spacing (the method requires none).
    dd = [0.0]
    step = [37.0, 81.5, 120.25, 63.0, 210.0]
    i = 0
    while dd[-1] < 14000.0:
        dd.append(mm(dd[-1] + step[i % len(step)]))
        i += 1
    total = dd[-1]  # the first cumulative distance at or beyond 14 km
    feats = [
        parabola(4500.0, 400.0, 45.0 - bulge(4500.0, total - 4500.0, ae) + 18.0),
        triangle(9800.0, 700.0, 45.0 - bulge(9800.0, total - 9800.0, ae) + 26.0),
    ]
    add(
        "irregular_spacing",
        "~14 km with irregular sample spacing (37 to 210 m), a rounded ridge and a sharp ridge.",
        1500e6, k43, dd, terrain_of(dd, 3.0, *feats), 45.0, 45.0,
        {"obstructed": True, "edges": 2},
    )

    # A smooth, slightly concave dish (curvature a quarter of the Earth's
    # bulge, so the effective surface is convex with radius a_e / 0.75): the
    # string follows many consecutive samples, and theta * a_e ~ 0.75 d_xy is
    # below d_xy, so the vertex uses eq. (112b).
    dd = uniform(40000.0, 100.0)
    curv = 0.25 / (2.0 * ae)
    terr = [mm(curv * (x - 20000.0) * (x - 20000.0)) for x in dd]
    add(
        "smooth_dish_112b",
        "40 km over a smooth surface that is convex on the k = 4/3 Earth, terminals 10 m above it beyond each"
        " other's horizon: one long grouped obstruction whose vertex uses eq. (112b).",
        1090e6, k43, dd, terr, mm(terr[0] + 10.0), mm(terr[-1] + 10.0),
        {"obstructed": True, "edges": 1, "rules": ["112b"]},
    )
    return fx


def check_expectations(fid, expect, result):
    """Raise if a fixture does not exercise what its definition claims."""
    b = result["breakdown"]
    obs = b["obstructions"]
    problems = []
    if "obstructed" in expect and result["obstructed"] != expect["obstructed"]:
        problems.append("obstructed = %s" % result["obstructed"])
    if expect.get("raw_zero") and result["raw_loss_db"] != 0.0:
        problems.append("raw loss %r is not zero" % result["raw_loss_db"])
    if expect.get("raw_positive") and not result["raw_loss_db"] > 0.0:
        problems.append("raw loss %r is not positive" % result["raw_loss_db"])
    if "edges" in expect and len(obs) != expect["edges"]:
        problems.append("%d obstructions" % len(obs))
    if "rules" in expect and [o["vertex_rule"] for o in obs] != expect["rules"]:
        problems.append("vertex rules %r" % [o["vertex_rule"] for o in obs])
    if expect.get("subpath_positive") and not any(s["loss_db"] > 0.0 for s in b["subpaths"]):
        problems.append("no positive sub-path loss")
    if problems:
        raise AssertionError("fixture %s: %s" % (fid, "; ".join(problems)))


# --------------------------------------------------------------------------
# Output
# --------------------------------------------------------------------------


def compute_fixture(defn):
    inp = defn["inputs"]
    result = diffraction_loss(
        inp["distance_m"],
        inp["terrain_height_m"],
        inp["tx_height_m"],
        inp["rx_height_m"],
        inp["frequency_hz"],
        inp["effective_earth_radius_m"],
    )
    check_expectations(defn["id"], defn["expect"], result)
    return {
        "schema_version": SCHEMA_VERSION,
        "id": defn["id"],
        "description": defn["description"],
        "recommendation": RECOMMENDATION,
        "method": METHOD,
        "inputs": inp,
        "expected": {
            "raw_loss_db": result["raw_loss_db"],
            "obstructed": result["obstructed"],
            "applied_loss_db": result["applied_loss_db"],
        },
        "breakdown": result["breakdown"],
    }


def dumps(obj):
    """Deterministic JSON: fixed key order, shortest round-trip floats, LF."""
    return json.dumps(obj, indent=1, ensure_ascii=True, allow_nan=False) + "\n"


def generate(out_dir):
    """Write every fixture and index.json into out_dir (created if needed)."""
    os.makedirs(out_dir, exist_ok=True)
    index = []
    for defn in fixture_definitions():
        fixture = compute_fixture(defn)
        text = dumps(fixture).encode("ascii")
        name = defn["id"] + ".json"
        with open(os.path.join(out_dir, name), "wb") as f:
            f.write(text)
        index.append(
            {
                "id": defn["id"],
                "file": name,
                "sha256": hashlib.sha256(text).hexdigest(),
                "raw_loss_db": fixture["expected"]["raw_loss_db"],
                "obstructed": fixture["expected"]["obstructed"],
                "applied_loss_db": fixture["expected"]["applied_loss_db"],
            }
        )
    ids = [e["id"] for e in index]
    if len(set(ids)) != len(ids):
        raise AssertionError("duplicate fixture ids")
    doc = {
        "schema_version": SCHEMA_VERSION,
        "recommendation": RECOMMENDATION,
        "method": METHOD,
        "generator": "tests/reference/p526_reference.py",
        "regenerate": "python3 -I tests/reference/p526_reference.py generate --out tests/reference/p526",
        "fixtures": index,
    }
    with open(os.path.join(out_dir, "index.json"), "wb") as f:
        f.write(dumps(doc).encode("ascii"))
    return index


def compare_dirs(a, b):
    """Return a list of differences between two fixture directories."""
    diffs = []
    na = sorted(os.listdir(a))
    nb = sorted(os.listdir(b))
    if na != nb:
        diffs.append("file sets differ: %s vs %s" % (sorted(set(na) ^ set(nb)), ""))
    for name in sorted(set(na) & set(nb)):
        with open(os.path.join(a, name), "rb") as fa, open(os.path.join(b, name), "rb") as fb:
            if fa.read() != fb.read():
                diffs.append("%s differs" % name)
    return diffs


def main(argv=None):
    here = os.path.dirname(os.path.abspath(__file__))
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("generate", help="write the fixtures into a directory")
    g.add_argument("--out", required=True)
    c = sub.add_parser("check", help="regenerate into a temporary directory and compare with the checked-in fixtures")
    c.add_argument("--fixtures", default=os.path.join(here, FIXTURE_DIR))
    args = parser.parse_args(argv)
    if args.cmd == "generate":
        index = generate(args.out)
        for e in index:
            print("%-32s raw %9.4f dB  obstructed %-5s  applied %9.4f dB" % (
                e["id"], e["raw_loss_db"], e["obstructed"], e["applied_loss_db"]))
        return 0
    with tempfile.TemporaryDirectory() as tmp:
        generate(tmp)
        diffs = compare_dirs(args.fixtures, tmp)
    if diffs:
        for line in diffs:
            print("MISMATCH: " + line, file=sys.stderr)
        return 1
    print("fixtures match the generator")
    return 0


if __name__ == "__main__":
    sys.exit(main())
