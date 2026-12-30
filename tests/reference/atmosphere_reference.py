#!/usr/bin/env python3
"""Independent reference for atmospheric RF propagation delays.

Implements five self-contained atmospheric delay models from their published
specifications, using only the Python 3.9 standard library:

A. Klobuchar ionospheric delay (`klobuchar.json`):
   IS-GPS-200 (Interface Specification IS-GPS-200N), Section 20.3.3.5.2.5
   ("Ionospheric Correction") and Figure 20-4 ("Ionospheric Model"), with
   frequency scaling (f_L1 / f)^2 and negative elevations evaluated at 0.

B. Saastamoinen zenith tropospheric delay & Niell mapping functions
   (`saastamoinen.json`):
   - Saastamoinen, J. (1972), "Atmospheric correction for the troposphere and
     stratosphere in radio ranging satellites", AGU Geophysical Monograph 15,
     pp. 247-251; Davis, J. L. et al. (1985), Radio Science 20(6), 1593-1607
     (hydrostatic constant 0.0022768 m/hPa).
   - Niell, A. E. (1996), "Global mapping functions for the atmosphere delay
     at radio wavelengths", J. Geophys. Res. 101(B2), 3227-3246, Table 3 and
     equations (4)-(6).

C. Water saturation vapour pressure (`saturation.json`):
   Recommendation ITU-R P.453-14 (08/2019), "The radio refractive index: its
   formula and refractivity data", Annex 1, Section 2, equations (9)-(11)
   (saturation vapour pressure over liquid water).

D. Tropospheric refractivity profiles and straight-line path excess delay
   (`refractivity.json`):
   - Reference profile: Recommendation ITU-R P.835-7 (08/2024), "Reference
     standard atmospheres", Annex 1, Section 1.1 (mean annual global reference
     atmosphere, geopotential layers up to 84.852 km' / 86 km geometric,
     pressure constant 34.163, exponential water vapour density 7.5 exp(-h/2)
     g/m^3 without mixing-ratio floor, total pressure scaled by pressure_scale)
     and ITU-R P.453-14 Annex 1 Section 1 equation (2) written in total
     pressure P and water vapour partial pressure e:
     N = 77.6 P/T - 5.6 e/T + 3.75e5 e/T^2.
   - Surface exponential profile: two-scale exponential N(h) anchored at
     station height h0 with hydrostatic scale height Hh = 287.05307 T0 / 9.784
     and wet scale height 2000 m, truncated at 100 km.
   - Straight-line ECEF path integral over WGS84 ellipsoidal height using
     exact breakpoint finding (tangent point, sea level, layer boundaries, top)
     and adaptive Simpson quadrature converged to <= 1e-8 m.

E. IONEX 1.0 VTEC / STEC delay (`ionex.json` and `synthetic.ionex`):
   Schaer, S., Gurtner, W., & Feltens, J. (1998), "IONEX: The IONosphere Map
   EXchange Format Version 1", Section 2 (fixed-column ASCII format) and
   Section 3 (Method 3 linear interpolation of rotated Sun-fixed TEC maps,
   bilinear spatial interpolation, COSZ single-layer mapping function),
   with first-order group delay 40.3e16 * STEC / (c f^2).

Units are SI throughout (metres, seconds, hertz, radians) except for explicit
meteorological and ionospheric units indicated in field names (hPa, deg C,
TECU, day_of_year).

Usage (offline, stdlib only, Python 3.9+):

    python3 -I tests/reference/atmosphere_reference.py generate --out DIR
    python3 -I tests/reference/atmosphere_reference.py check
"""

import argparse
import calendar
import hashlib
import json
import math
import os
import sys
import tempfile

# --------------------------------------------------------------------------
# Physical, geodetic and format constants
# --------------------------------------------------------------------------

#: Speed of light in vacuum (m/s), exact by SI definition.
SPEED_OF_LIGHT_M_S = 299792458.0

#: WGS84 semi-major axis (m) and flattening.
WGS84_A_M = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_B_M = WGS84_A_M * (1.0 - WGS84_F)
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)
WGS84_EP2 = WGS84_E2 / (1.0 - WGS84_E2)

#: GPS L1 nominal carrier frequency (Hz), IS-GPS-200.
GPS_L1_HZ = 1575.42e6

#: First-order ionospheric dispersion constant * 1 TECU (m^3/s^2 per TECU).
IONO_K_TECU = 40.3e16

#: Fixture schema version.
SCHEMA_VERSION = 1

#: Default checked-in fixture directory relative to this script.
FIXTURE_DIR = "atmosphere"

#: Files in the fixture directory that are hand-written documentation rather
#: than generated outputs.
NON_GENERATED_FILES = frozenset({"README.md"})


class ReferenceError(ValueError):
    """Invalid input to an atmospheric reference model."""


def _clean_zero(v):
    """Normalize -0.0 to 0.0 so JSON output never emits negative zero."""
    return 0.0 if v == 0.0 else float(v)


def _check_finite(*values):
    for v in values:
        if not (isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)):
            raise ReferenceError("expected finite numeric value, got %r" % (v,))


def _r3(v):
    """Round metres to millimetres for clean exact decimal ECEF inputs."""
    return _clean_zero(round(float(v), 3))


# --------------------------------------------------------------------------
# WGS84 Geodetic <-> ECEF geometry
# --------------------------------------------------------------------------


def geodetic_to_ecef(lat_rad, lon_rad, height_m):
    """Convert WGS84 geodetic (lat_rad, lon_rad, height_m) to ECEF (m)."""
    _check_finite(lat_rad, lon_rad, height_m)
    sin_lat = math.sin(lat_rad)
    cos_lat = math.cos(lat_rad)
    n = WGS84_A_M / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + height_m) * cos_lat * math.cos(lon_rad)
    y = (n + height_m) * cos_lat * math.sin(lon_rad)
    z = (n * (1.0 - WGS84_E2) + height_m) * sin_lat
    return (x, y, z)


def ecef_to_geodetic(x, y, z):
    """Convert ECEF (m) to WGS84 geodetic (lat_rad, lon_rad, height_m).

    Uses Bowring's initial estimate refined by exact Newton-Raphson on
    f(phi) = p sin(phi) - z cos(phi) - a e^2 sin(phi) cos(phi) / sqrt(1 - e^2 sin^2(phi)),
    accurate to machine precision (< 1e-12 m) at all latitudes and altitudes
    outside the ellipsoid evolute.
    """
    _check_finite(x, y, z)
    p = math.hypot(x, y)
    lon = math.atan2(y, x)
    if p == 0.0:
        lat = math.copysign(0.5 * math.pi, z) if z != 0.0 else 0.0
        h = abs(z) - WGS84_B_M
        return (lat, 0.0, h)

    theta = math.atan2(z * WGS84_A_M, p * WGS84_B_M)
    sin_t = math.sin(theta)
    cos_t = math.cos(theta)
    lat = math.atan2(
        z + WGS84_EP2 * WGS84_B_M * sin_t * sin_t * sin_t,
        p - WGS84_E2 * WGS84_A_M * cos_t * cos_t * cos_t,
    )

    for _ in range(6):
        sin_lat = math.sin(lat)
        cos_lat = math.cos(lat)
        w2 = 1.0 - WGS84_E2 * sin_lat * sin_lat
        w = math.sqrt(w2)
        f_val = p * sin_lat - z * cos_lat - (WGS84_A_M * WGS84_E2 * sin_lat * cos_lat) / w
        df_val = (
            p * cos_lat
            + z * sin_lat
            - WGS84_A_M * WGS84_E2 * (cos_lat * cos_lat - sin_lat * sin_lat * w2) / (w * w2)
        )
        delta = f_val / df_val
        lat -= delta
        if abs(delta) <= 1e-15:
            break

    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    w = math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    # Uniformly accurate at poles and equator without dividing by sin or cos.
    h = p * cos_lat + z * sin_lat - WGS84_A_M * w
    return (lat, lon, h)


def _enu_basis(lat_rad, lon_rad):
    """Unit East, North, Up (WGS84 normal) vectors in ECEF at (lat, lon)."""
    sl, cl = math.sin(lat_rad), math.cos(lat_rad)
    so, co = math.sin(lon_rad), math.cos(lon_rad)
    east = (-so, co, 0.0)
    north = (-sl * co, -sl * so, cl)
    up = (cl * co, cl * so, sl)
    return east, north, up


def _vec_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _vec_add_scaled(a, u, s):
    return (a[0] + u[0] * s, a[1] + u[1] * s, a[2] + u[2] * s)


def _vec_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _vec_norm(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def _ray_to_altitude(origin_ecef, unit_dir, target_h_m):
    """Find s > 0 along origin + s * unit_dir where geodetic height == target_h_m."""
    # Bracket s where h(s) >= target_h_m.
    s_lo = 0.0
    h_lo = ecef_to_geodetic(*origin_ecef)[2]
    if h_lo >= target_h_m:
        raise ReferenceError("origin already at or above target altitude")
    s_hi = max(1000.0, target_h_m - h_lo)
    while ecef_to_geodetic(*_vec_add_scaled(origin_ecef, unit_dir, s_hi))[2] < target_h_m:
        s_lo = s_hi
        s_hi *= 2.0
    for _ in range(80):
        s_mid = 0.5 * (s_lo + s_hi)
        if ecef_to_geodetic(*_vec_add_scaled(origin_ecef, unit_dir, s_mid))[2] < target_h_m:
            s_lo = s_mid
        else:
            s_hi = s_mid
    return _vec_add_scaled(origin_ecef, unit_dir, 0.5 * (s_lo + s_hi))


# --------------------------------------------------------------------------
# A. Klobuchar Ionospheric Delay (IS-GPS-200 20.3.3.5.2.5)
# --------------------------------------------------------------------------


def klobuchar_delay(lat_rad, lon_rad, az_rad, el_rad, gps_tod_s, alpha, beta, carrier_hz):
    """IS-GPS-200 Section 20.3.3.5.2.5 / Figure 20-4 Klobuchar model.

    Elevation below 0 is evaluated at 0. Returns a dict with expected outputs
    (delay_l1_s, delay_s, x) and full intermediate breakdown.
    """
    _check_finite(lat_rad, lon_rad, az_rad, el_rad, gps_tod_s, carrier_hz)
    if len(alpha) != 4 or len(beta) != 4:
        raise ReferenceError("alpha and beta must each have 4 coefficients")
    _check_finite(*alpha)
    _check_finite(*beta)
    if carrier_hz <= 0.0:
        raise ReferenceError("carrier_hz must be positive")

    el_eff = 0.0 if el_rad < 0.0 else float(el_rad)
    el_sc = el_eff / math.pi
    lat_sc = lat_rad / math.pi
    lon_sc = lon_rad / math.pi

    # Earth's central angle (semicircles)
    psi = 0.0137 / (el_sc + 0.11) - 0.022

    # Geodetic latitude of IPP (semicircles), clamped to +-0.416
    phi_i = lat_sc + psi * math.cos(az_rad)
    if phi_i > 0.416:
        phi_i = 0.416
    elif phi_i < -0.416:
        phi_i = -0.416

    # Geodetic longitude of IPP (semicircles)
    lam_i = lon_sc + (psi * math.sin(az_rad)) / math.cos(phi_i * math.pi)

    # Geomagnetic latitude of IPP (semicircles)
    phi_m = phi_i + 0.064 * math.cos((lam_i - 1.617) * math.pi)

    # Local time (s) wrapped to [0, 86400)
    t_local = (43200.0 * lam_i + gps_tod_s) % 86400.0
    if t_local >= 86400.0 or t_local == 0.0:
        t_local = 0.0

    # Slant factor
    slant = 1.0 + 16.0 * (0.53 - el_sc) ** 3

    # Period (s), clamped >= 72000
    per_raw = beta[0] + phi_m * (beta[1] + phi_m * (beta[2] + phi_m * beta[3]))
    per = 72000.0 if per_raw < 72000.0 else per_raw

    # Phase (rad)
    x = 2.0 * math.pi * (t_local - 50400.0) / per

    # Amplitude (s), clamped >= 0
    amp_raw = alpha[0] + phi_m * (alpha[1] + phi_m * (alpha[2] + phi_m * alpha[3]))
    amp = 0.0 if amp_raw < 0.0 else amp_raw

    day_branch = abs(x) < 1.57
    if day_branch:
        x2 = x * x
        delay_l1_s = slant * (5.0e-9 + amp * (1.0 - 0.5 * x2 + (x2 * x2) / 24.0))
    else:
        delay_l1_s = slant * 5.0e-9

    scale = (GPS_L1_HZ / carrier_hz) ** 2
    delay_s = delay_l1_s * scale

    return {
        "expected": {
            "delay_l1_s": _clean_zero(delay_l1_s),
            "delay_s": _clean_zero(delay_s),
            "x": _clean_zero(x),
        },
        "breakdown": {
            "amp_raw_s": _clean_zero(amp_raw),
            "amp_s": _clean_zero(amp),
            "day_branch": day_branch,
            "el_eff_rad": _clean_zero(el_eff),
            "lam_i_sc": _clean_zero(lam_i),
            "local_time_s": _clean_zero(t_local),
            "per_raw_s": _clean_zero(per_raw),
            "per_s": _clean_zero(per),
            "phi_i_sc": _clean_zero(phi_i),
            "phi_m_sc": _clean_zero(phi_m),
            "psi_sc": _clean_zero(psi),
            "slant_factor": _clean_zero(slant),
        },
    }


# --------------------------------------------------------------------------
# B. Saastamoinen + Niell (1996) Tropospheric Delay
# --------------------------------------------------------------------------

# Niell (1996), JGR 101(B2), Table 3 latitude knots (degrees).
NIELL_LAT_DEG = (15.0, 30.0, 45.0, 60.0, 75.0)

# Hydrostatic average (a, b, c)
NIELL_H_AVG = (
    (1.2769934e-3, 1.2683230e-3, 1.2465397e-3, 1.2196049e-3, 1.2045996e-3),
    (2.9153695e-3, 2.9152299e-3, 2.9288445e-3, 2.9022565e-3, 2.9024912e-3),
    (62.610505e-3, 62.837393e-3, 63.721774e-3, 63.824265e-3, 64.258455e-3),
)

# Hydrostatic seasonal amplitude (a, b, c)
NIELL_H_AMP = (
    (0.0, 1.2709626e-5, 2.6523662e-5, 3.4000452e-5, 4.1202191e-5),
    (0.0, 2.1414979e-5, 3.0160779e-5, 7.2562722e-5, 11.723375e-5),
    (0.0, 9.0128400e-5, 4.3497037e-5, 84.795348e-5, 170.37206e-5),
)

# Wet (a, b, c)
NIELL_WET = (
    (5.8021897e-4, 5.6794847e-4, 5.8118019e-4, 5.9727542e-4, 6.1641693e-4),
    (1.4275268e-3, 1.5138625e-3, 1.4572752e-3, 1.5007428e-3, 1.7599082e-3),
    (4.3472961e-2, 4.6729510e-2, 4.3908931e-2, 4.4626982e-2, 5.4736038e-2),
)

# Hydrostatic height correction (a_ht, b_ht, c_ht)
NIELL_HT = (2.53e-5, 5.49e-3, 1.14e-3)


def _niell_cf(sin_el, a, b, c):
    """Normalized three-term continued fraction (Niell 1996, eq. 4)."""
    num = 1.0 + a / (1.0 + b / (1.0 + c))
    den = sin_el + a / (sin_el + b / (sin_el + c))
    return num / den


def _niell_interp_lat(abs_lat_deg, table_row):
    """Linearly interpolate a Niell Table 3 row in |lat| deg, clamped to [15, 75]."""
    if abs_lat_deg <= NIELL_LAT_DEG[0]:
        return table_row[0]
    if abs_lat_deg >= NIELL_LAT_DEG[-1]:
        return table_row[-1]
    for i in range(len(NIELL_LAT_DEG) - 1):
        l0, l1 = NIELL_LAT_DEG[i], NIELL_LAT_DEG[i + 1]
        if l0 <= abs_lat_deg <= l1:
            t = (abs_lat_deg - l0) / (l1 - l0)
            return table_row[i] + t * (table_row[i + 1] - table_row[i])
    return table_row[-1]


def saastamoinen_niell(pressure_hpa, temperature_k, vapour_hpa, lat_rad, height_m, day_of_year, el_rad):
    """Saastamoinen zenith delays and Niell (1996) / cosecant slant delays."""
    _check_finite(pressure_hpa, temperature_k, vapour_hpa, lat_rad, height_m, day_of_year, el_rad)
    if temperature_k <= 0.0:
        raise ReferenceError("temperature_k must be positive")
    if el_rad < math.radians(2.0) - 1e-12 or el_rad > 0.5 * math.pi + 1e-12:
        raise ReferenceError("el_rad must be in [2 deg, 90 deg]")

    h_km = height_m / 1000.0
    zhd_m = 0.0022768 * pressure_hpa / (1.0 - 0.00266 * math.cos(2.0 * lat_rad) - 0.00028 * h_km)
    zwd_m = 0.002277 * (1255.0 / temperature_k + 0.05) * vapour_hpa

    abs_lat_deg = abs(math.degrees(lat_rad))
    phase_cycles = (day_of_year - 28.0) / 365.25 + (0.5 if lat_rad < 0.0 else 0.0)
    cos_phase = math.cos(2.0 * math.pi * phase_cycles)

    # Note: linear interpolation of (avg - amp*cos_phase) is identical to
    # interpolating avg and amp separately and combining with cos_phase.
    h_coeffs = []
    for k in range(3):
        avg_k = _niell_interp_lat(abs_lat_deg, NIELL_H_AVG[k])
        amp_k = _niell_interp_lat(abs_lat_deg, NIELL_H_AMP[k])
        h_coeffs.append(avg_k - amp_k * cos_phase)
    w_coeffs = [_niell_interp_lat(abs_lat_deg, NIELL_WET[k]) for k in range(3)]

    sin_el = math.sin(el_rad)
    mh_sea = _niell_cf(sin_el, h_coeffs[0], h_coeffs[1], h_coeffs[2])
    dm_dh = (1.0 / sin_el) - _niell_cf(sin_el, NIELL_HT[0], NIELL_HT[1], NIELL_HT[2])
    dh_corr = dm_dh * h_km
    niell_hydrostatic = mh_sea + dh_corr
    niell_wet = _niell_cf(sin_el, w_coeffs[0], w_coeffs[1], w_coeffs[2])

    slant_niell_m = zhd_m * niell_hydrostatic + zwd_m * niell_wet
    slant_cosecant_m = (zhd_m + zwd_m) / sin_el

    return {
        "expected": {
            "niell_hydrostatic": _clean_zero(niell_hydrostatic),
            "niell_wet": _clean_zero(niell_wet),
            "slant_cosecant_m": _clean_zero(slant_cosecant_m),
            "slant_niell_m": _clean_zero(slant_niell_m),
            "zhd_m": _clean_zero(zhd_m),
            "zwd_m": _clean_zero(zwd_m),
        },
        "breakdown": {
            "a_h": _clean_zero(h_coeffs[0]),
            "a_w": _clean_zero(w_coeffs[0]),
            "b_h": _clean_zero(h_coeffs[1]),
            "b_w": _clean_zero(w_coeffs[1]),
            "c_h": _clean_zero(h_coeffs[2]),
            "c_w": _clean_zero(w_coeffs[2]),
            "dm_dh_per_km": _clean_zero(dm_dh),
            "height_correction": _clean_zero(dh_corr),
            "niell_hydrostatic_sea_level": _clean_zero(mh_sea),
        },
    }


# --------------------------------------------------------------------------
# C. Saturation Vapour Pressure (ITU-R P.453-14 Annex 1 Section 2, water)
# --------------------------------------------------------------------------


def saturation_vapour_pressure_hpa(t_c, pressure_hpa):
    """ITU-R P.453-14 equations (9)-(11) water saturation vapour pressure (hPa)."""
    _check_finite(t_c, pressure_hpa)
    if t_c <= -257.14:
        raise ReferenceError("t_c must be > -257.14 deg C")
    ef = 1.0 + 1.0e-4 * (7.2 + pressure_hpa * (0.0320 + 5.9e-6 * t_c * t_c))
    pure_es = 6.1121 * math.exp((18.678 - t_c / 234.5) * t_c / (t_c + 257.14))
    es = ef * pure_es
    return {
        "expected": {
            "e_s_hpa": _clean_zero(es),
        },
        "breakdown": {
            "enhancement_factor": _clean_zero(ef),
            "pure_e_s_hpa": _clean_zero(pure_es),
        },
    }


# --------------------------------------------------------------------------
# D. Refractivity Profiles & Straight-Line ECEF Path Integration
# --------------------------------------------------------------------------

#: ITU-R P.835-7 effective Earth radius for geometric <-> geopotential (km).
P835_RE_KM = 6356.766

#: ITU-R P.835-7 hydrostatic pressure constant (K/km').
P835_G_CONST = 34.163

#: Top geometric altitude of reference profile (m) and surface profile (m).
P835_TOP_M = 86000.0
SURFACE_TOP_M = 100000.0

#: Surface profile hydrostatic scale height ratio R_d / g_m (m/K).
SURFACE_RD_M2_S2_K = 287.05307
SURFACE_GM_M_S2 = 9.784
SURFACE_WET_SCALE_M = 2000.0


def _build_p835_layers():
    """ITU-R P.835-7 Annex 1 Section 1.1 geopotential layers (0 to 84.852 km').

    Base pressures are chained from P0 = 1013.25 hPa with constant 34.163 so
    pressure is strictly continuous across every layer boundary (matching
    P.835-7's 7-digit printed boundary pressures to <= 1.4e-7 relative).
    """
    specs = (
        (0.0, 11.0, 288.15, -6.5),
        (11.0, 20.0, 216.65, 0.0),
        (20.0, 32.0, 216.65, 1.0),
        (32.0, 47.0, 228.65, 2.8),
        (47.0, 51.0, 270.65, 0.0),
        (51.0, 71.0, 270.65, -2.8),
        (71.0, 84.852, 214.65, -2.0),
    )
    layers = []
    p = 1013.25
    for h0, h1, t0, lapse in specs:
        layers.append((h0, h1, t0, lapse, p))
        dh = h1 - h0
        if lapse == 0.0:
            p = p * math.exp(-P835_G_CONST * dh / t0)
        else:
            p = p * (t0 / (t0 + lapse * dh)) ** (P835_G_CONST / lapse)
    return tuple(layers)


P835_LAYERS = _build_p835_layers()

#: Geometric altitudes (m) of the internal ITU-R P.835-7 layer boundaries.
P835_BOUNDARY_HEIGHTS_M = tuple(
    (P835_RE_KM * h_gp / (P835_RE_KM - h_gp)) * 1000.0
    for h_gp in (11.0, 20.0, 32.0, 47.0, 51.0, 71.0)
)


def _reference_profile_eval(height_m, pressure_scale, allow_top_limit=False):
    """Evaluate ITU-R P.835-7 reference refractivity N(h).

    If allow_top_limit is True and height_m == P835_TOP_M, returns the
    left-hand limit lim_{h -> top^-} N(h) for smooth subinterval quadrature.
    """
    _check_finite(height_m, pressure_scale)
    if (not allow_top_limit and height_m >= P835_TOP_M) or height_m > P835_TOP_M:
        return {
            "n_units": 0.0,
            "geopotential_km": _clean_zero(P835_RE_KM * (height_m / 1000.0) / (P835_RE_KM + height_m / 1000.0)),
            "temperature_k": 0.0,
            "pressure_hpa": 0.0,
            "vapour_density_g_m3": 0.0,
            "vapour_hpa": 0.0,
        }

    h_eff_m = 0.0 if height_m < 0.0 else float(height_m)
    h_km = h_eff_m / 1000.0
    gp_km = P835_RE_KM * h_km / (P835_RE_KM + h_km)

    # Select layer (top layer covers up to geometric 86 km / ~84.852046 km').
    chosen = P835_LAYERS[-1]
    for layer in P835_LAYERS:
        if gp_km < layer[1]:
            chosen = layer
            break
    h0, _h1, t0, lapse, p0 = chosen
    dh = gp_km - h0
    t_k = t0 + lapse * dh
    if lapse == 0.0:
        p_base = p0 * math.exp(-P835_G_CONST * dh / t0)
    else:
        p_base = p0 * (t0 / t_k) ** (P835_G_CONST / lapse)

    p_hpa = p_base * pressure_scale
    rho_g_m3 = 7.5 * math.exp(-h_km / 2.0)
    e_hpa = rho_g_m3 * t_k / 216.7
    n_units = 77.6 * p_hpa / t_k - 5.6 * e_hpa / t_k + 3.75e5 * e_hpa / (t_k * t_k)
    return {
        "n_units": _clean_zero(n_units),
        "geopotential_km": _clean_zero(gp_km),
        "temperature_k": _clean_zero(t_k),
        "pressure_hpa": _clean_zero(p_hpa),
        "vapour_density_g_m3": _clean_zero(rho_g_m3),
        "vapour_hpa": _clean_zero(e_hpa),
    }


def reference_refractivity(height_m, pressure_scale=1.0):
    """ITU-R P.835-7 reference refractivity N(h) in N-units."""
    return _reference_profile_eval(height_m, pressure_scale, allow_top_limit=False)["n_units"]


def _surface_profile_eval(height_m, p0_hpa, t0_k, e0_hpa, h0_m, allow_top_limit=False):
    """Evaluate two-scale exponential surface refractivity N(h)."""
    _check_finite(height_m, p0_hpa, t0_k, e0_hpa, h0_m)
    if t0_k <= 0.0:
        raise ReferenceError("t0_k must be positive")
    hh_m = SURFACE_RD_M2_S2_K * t0_k / SURFACE_GM_M_S2
    if (not allow_top_limit and height_m >= SURFACE_TOP_M) or height_m > SURFACE_TOP_M:
        return {"n_units": 0.0, "n_dry": 0.0, "n_wet": 0.0, "hh_m": _clean_zero(hh_m)}

    h_eff_m = 0.0 if height_m < 0.0 else float(height_m)
    dh = h_eff_m - h0_m
    n_dry = (77.6 * p0_hpa / t0_k) * math.exp(-dh / hh_m)
    n_wet = (-5.6 * e0_hpa / t0_k + 3.75e5 * e0_hpa / (t0_k * t0_k)) * math.exp(-dh / SURFACE_WET_SCALE_M)
    return {
        "n_units": _clean_zero(n_dry + n_wet),
        "n_dry": _clean_zero(n_dry),
        "n_wet": _clean_zero(n_wet),
        "hh_m": _clean_zero(hh_m),
    }


def surface_refractivity(height_m, p0_hpa, t0_k, e0_hpa, h0_m):
    """Two-scale exponential surface refractivity N(h) in N-units."""
    return _surface_profile_eval(height_m, p0_hpa, t0_k, e0_hpa, h0_m, allow_top_limit=False)["n_units"]


def _adaptive_simpson(f, a, b, tol, min_depth=3, max_depth=24):
    """Adaptive Simpson quadrature on [a, b] returning (integral, error_est).

    Forces at least `min_depth` levels of binary subdivision before accepting
    the Richardson error bound |S2 - S1| / 15 <= tol, preventing premature
    convergence on coarse panels.
    """
    fa = f(a)
    fb = f(b)
    m = 0.5 * (a + b)
    fm = f(m)
    whole = (b - a) * (fa + 4.0 * fm + fb) / 6.0

    def rec(x0, x1, f0, f1, xm, fmid, s_whole, eps, depth):
        xl = 0.5 * (x0 + xm)
        xr = 0.5 * (xm + x1)
        fl = f(xl)
        fr = f(xr)
        s_left = (xm - x0) * (f0 + 4.0 * fl + fmid) / 6.0
        s_right = (x1 - xm) * (fmid + 4.0 * fr + f1) / 6.0
        s2 = s_left + s_right
        diff = s2 - s_whole
        err = abs(diff) / 15.0
        if depth >= min_depth and (err <= eps or depth >= max_depth):
            return s2 + diff / 15.0, err
        v_l, e_l = rec(x0, xm, f0, fmid, xl, fl, s_left, 0.5 * eps, depth + 1)
        v_r, e_r = rec(xm, x1, fmid, f1, xr, fr, s_right, 0.5 * eps, depth + 1)
        return v_l + v_r, e_l + e_r

    return rec(a, b, fa, fb, m, fm, whole, tol, 0)


def integrate_refractivity_path(start_ecef_m, end_ecef_m, model, params, target_tol_m=1.0e-11):
    """Integrate 1e-6 * N(h(s)) ds along the straight ECEF segment.

    Finds the exact WGS84 ellipsoidal tangent point (minimum height along the
    segment) using the analytical directional derivative dh/ds = n_hat . u_hat,
    then locates every sea-level, layer-boundary, and atmosphere-top crossing
    by bisection on each monotonic half, and applies adaptive Simpson quadrature
    separately to every smooth subinterval.
    """
    if len(start_ecef_m) != 3 or len(end_ecef_m) != 3:
        raise ReferenceError("ECEF endpoints must have length 3")
    _check_finite(*start_ecef_m)
    _check_finite(*end_ecef_m)

    if model == "reference":
        pressure_scale = float(params["pressure_scale"])
        _check_finite(pressure_scale)
        top_m = P835_TOP_M
        critical_heights = (0.0,) + P835_BOUNDARY_HEIGHTS_M + (top_m,)

        def eval_n(h_m, top_limit=False):
            return _reference_profile_eval(h_m, pressure_scale, allow_top_limit=top_limit)["n_units"]

    elif model == "surface":
        p0_hpa = float(params["p0_hpa"])
        t0_k = float(params["t0_k"])
        e0_hpa = float(params["e0_hpa"])
        h0_m = float(params["h0_m"])
        _check_finite(p0_hpa, t0_k, e0_hpa, h0_m)
        if t0_k <= 0.0:
            raise ReferenceError("t0_k must be positive")
        top_m = SURFACE_TOP_M
        critical_heights = (0.0, top_m)

        def eval_n(h_m, top_limit=False):
            return _surface_profile_eval(h_m, p0_hpa, t0_k, e0_hpa, h0_m, allow_top_limit=top_limit)["n_units"]

    else:
        raise ReferenceError("unknown refractivity model %r" % (model,))

    r0 = (float(start_ecef_m[0]), float(start_ecef_m[1]), float(start_ecef_m[2]))
    r1 = (float(end_ecef_m[0]), float(end_ecef_m[1]), float(end_ecef_m[2]))
    d_vec = _vec_sub(r1, r0)
    seg_len = _vec_norm(d_vec)
    h_start = ecef_to_geodetic(*r0)[2]
    h_end = ecef_to_geodetic(*r1)[2]
    if seg_len == 0.0:
        return {
            "expected": {"excess_m": 0.0, "estimated_error_m": 0.0},
            "breakdown": {
                "active_subintervals": 0,
                "breakpoint_count": 1,
                "end_height_m": _clean_zero(h_end),
                "min_height_m": _clean_zero(h_start),
                "segment_length_m": 0.0,
                "start_height_m": _clean_zero(h_start),
            },
        }

    u_hat = (d_vec[0] / seg_len, d_vec[1] / seg_len, d_vec[2] / seg_len)

    def height_at(s):
        return ecef_to_geodetic(*_vec_add_scaled(r0, u_hat, s))[2]

    def dh_ds(s):
        lat, lon, _ = ecef_to_geodetic(*_vec_add_scaled(r0, u_hat, s))
        cl = math.cos(lat)
        n_hat = (cl * math.cos(lon), cl * math.sin(lon), math.sin(lat))
        return _vec_dot(n_hat, u_hat)

    # 1. Exact tangent point s_min via bisection on dh/ds = 0.
    d0 = dh_ds(0.0)
    d1 = dh_ds(seg_len)
    if d0 >= 0.0:
        s_min = 0.0
    elif d1 <= 0.0:
        s_min = seg_len
    else:
        lo, hi = 0.0, seg_len
        for _ in range(70):
            mid = 0.5 * (lo + hi)
            if dh_ds(mid) < 0.0:
                lo = mid
            else:
                hi = mid
        s_min = 0.5 * (lo + hi)

    h_min = height_at(s_min)

    # 2. Breakpoints on each monotonic half.
    raw_breaks = [0.0, seg_len]
    if 0.0 < s_min < seg_len:
        raw_breaks.append(s_min)

    halves = []
    if s_min > 0.0:
        halves.append((0.0, s_min, h_start, h_min))  # monotonically decreasing
    if s_min < seg_len:
        halves.append((s_min, seg_len, h_min, h_end))  # monotonically increasing

    for sa, sb, ha, hb in halves:
        h_lo = min(ha, hb)
        h_hi = max(ha, hb)
        ascending = hb > ha
        for hc in critical_heights:
            if h_lo < hc < h_hi:
                lo, hi = sa, sb
                for _ in range(70):
                    mid = 0.5 * (lo + hi)
                    hm = height_at(mid)
                    if (hm < hc) == ascending:
                        lo = mid
                    else:
                        hi = mid
                raw_breaks.append(0.5 * (lo + hi))

    raw_breaks.sort()
    breaks = [raw_breaks[0]]
    for s in raw_breaks[1:]:
        if s - breaks[-1] > 1.0e-7:
            breaks.append(s)
    if breaks[-1] != seg_len:
        breaks[-1] = seg_len

    # 3. Classify subintervals and integrate active ones.
    n_at_zero = eval_n(0.0)
    active_intervals = []
    constant_intervals = []
    for i in range(len(breaks) - 1):
        sa, sb = breaks[i], breaks[i + 1]
        sm = 0.5 * (sa + sb)
        hm = height_at(sm)
        if hm >= top_m:
            continue  # identically zero above top
        if hm <= 0.0:
            constant_intervals.append((sa, sb))
        else:
            active_intervals.append((sa, sb))

    total_m = 0.0
    total_err_m = 0.0

    for sa, sb in constant_intervals:
        total_m += 1.0e-6 * n_at_zero * (sb - sa)

    if active_intervals:
        per_tol = target_tol_m / len(active_intervals)
        for sa, sb in active_intervals:
            def integrand(s, _sa=sa, _sb=sb):
                hm = height_at(s)
                # At an interior endpoint coinciding with top_m, use left-hand limit.
                if (s == _sa or s == _sb) and abs(hm - top_m) <= 1.0e-4:
                    return 1.0e-6 * eval_n(top_m, top_limit=True)
                return 1.0e-6 * eval_n(hm, top_limit=False)

            val, err = _adaptive_simpson(integrand, sa, sb, per_tol, min_depth=3, max_depth=24)
            total_m += val
            total_err_m += err

    if total_err_m > 1.0e-8:
        raise AssertionError("path quadrature did not converge to <= 1e-8 m: err=%g" % total_err_m)

    return {
        "expected": {
            "estimated_error_m": _clean_zero(total_err_m),
            "excess_m": _clean_zero(total_m),
        },
        "breakdown": {
            "active_subintervals": len(active_intervals),
            "breakpoint_count": len(breaks),
            "end_height_m": _clean_zero(h_end),
            "min_height_m": _clean_zero(h_min),
            "segment_length_m": _clean_zero(seg_len),
            "start_height_m": _clean_zero(h_start),
        },
    }


# --------------------------------------------------------------------------
# E. IONEX 1.0 Synthetic File Generator, Strict Parser & Evaluator
# --------------------------------------------------------------------------

IONEX_BASE_RADIUS_KM = 6371.0
IONEX_SHELL_HEIGHT_KM = 450.0
IONEX_SHELL_RADIUS_M = (IONEX_BASE_RADIUS_KM + IONEX_SHELL_HEIGHT_KM) * 1000.0

IONEX_EPOCHS_UTC = (
    (2026, 1, 1, 22, 0, 0),
    (2026, 1, 2, 0, 0, 0),
    (2026, 1, 2, 2, 0, 0),
    (2026, 1, 2, 4, 0, 0),
)
IONEX_INTERVAL_S = 7200
IONEX_LATS_DEG = tuple(85.0 - 10.0 * i for i in range(18))  # 85, 75, ..., -85
IONEX_LONS_DEG = tuple(-180.0 + 20.0 * j for j in range(19))  # -180, -160, ..., 180


def _epoch_to_unix(epoch_tuple):
    y, mo, d, hh, mm, ss = epoch_tuple
    return float(calendar.timegm((y, mo, d, hh, mm, ss, 0, 0, 0)))


def _ionex_line(body, label):
    """Build an exact 80-character IONEX 1.0 line with label in columns 61-80."""
    if len(body) > 60:
        raise ValueError("IONEX body exceeds 60 columns: %r" % (body,))
    if len(label) > 20:
        raise ValueError("IONEX label exceeds 20 columns: %r" % (label,))
    return body.ljust(60) + label.ljust(20)


def _synthetic_vtec_field(lat_deg, lon_deg, map_idx):
    """Smooth, asymmetric, 360-deg periodic VTEC (TECU) for synthetic.ionex.

    Periodic in lon_deg (exact equality at -180 and +180), asymmetric in
    latitude (north != south), asymmetric in longitude (Sun-fixed afternoon
    crest plus stationary longitudinal harmonic), and evolving across epochs.
    """
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    ut_hours = (22.0 + 2.0 * map_idx) % 24.0
    # Local solar time peak near 14:00 LT -> sub-crest longitude = (14 - UT)*15 deg.
    sun_lon = math.radians((14.0 - ut_hours) * 15.0)
    # Use sin/cos of lon so lon = -180 and lon = +180 evaluate identically.
    d_lon = lon - sun_lon
    # Asymmetric latitudinal crest (shifted north by 7 deg + northern bias).
    lat_env = math.exp(-((lat_deg - 7.0) / 38.0) ** 2)
    eq_anomaly = 1.0 + 0.35 * math.exp(-((lat_deg - 15.0) / 14.0) ** 2) + 0.22 * math.exp(-((lat_deg + 18.0) / 15.0) ** 2)
    diurnal = 1.0 + 0.58 * math.cos(d_lon) + 0.14 * math.sin(2.0 * d_lon - 0.3)
    # Stationary geographic asymmetry + slow temporal trend.
    geo_asym = 3.4 * math.sin(lon + 0.45) * math.cos(lat) + 2.8 * math.sin(lat)
    time_scale = 1.0 + 0.06 * map_idx - 0.015 * (map_idx * map_idx)
    val = (7.5 + 24.0 * lat_env * eq_anomaly * diurnal + geo_asym) * time_scale
    return max(2.0, val)


def _synthetic_rms_field(lat_deg, lon_deg):
    """Smooth RMS (TECU) for the skipped RMS map section."""
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    return 1.2 + 0.8 * abs(math.sin(lat)) + 0.3 * math.cos(lon - 0.7)


def generate_synthetic_ionex():
    """Return the exact ASCII text of synthetic.ionex (IONEX 1.0, LF endings)."""
    lines = []
    # Header (strict fixed columns, labels in 61-80)
    lines.append(_ionex_line("%8.1f%12s%-20s%-20s" % (1.0, "", "IONOSPHERE MAPS", "GPS"), "IONEX VERSION / TYPE"))
    lines.append(_ionex_line("%-20s%-20s%-20s" % ("atmosphere_ref.py", "INDEPENDENT REF", "20260102 000000 UTC"), "PGM / RUN BY / DATE"))
    lines.append(_ionex_line("%6d%6d%6d%6d%6d%6d" % IONEX_EPOCHS_UTC[0], "EPOCH OF FIRST MAP"))
    lines.append(_ionex_line("%6d%6d%6d%6d%6d%6d" % IONEX_EPOCHS_UTC[-1], "EPOCH OF LAST MAP"))
    lines.append(_ionex_line("%6d" % IONEX_INTERVAL_S, "INTERVAL"))
    lines.append(_ionex_line("%6d" % len(IONEX_EPOCHS_UTC), "# OF MAPS IN FILE"))
    lines.append(_ionex_line("  %-4s" % "COSZ", "MAPPING FUNCTION"))
    lines.append(_ionex_line("%8.1f" % 0.0, "ELEVATION CUTOFF"))
    lines.append(_ionex_line("%8.1f" % IONEX_BASE_RADIUS_KM, "BASE RADIUS"))
    lines.append(_ionex_line("%6d" % 2, "MAP DIMENSION"))
    lines.append(_ionex_line("  %6.1f%6.1f%6.1f" % (450.0, 450.0, 0.0), "HGT1 / HGT2 / DHGT"))
    lines.append(_ionex_line("  %6.1f%6.1f%6.1f" % (85.0, -85.0, -10.0), "LAT1 / LAT2 / DLAT"))
    lines.append(_ionex_line("  %6.1f%6.1f%6.1f" % (-180.0, 180.0, 20.0), "LON1 / LON2 / DLON"))
    lines.append(_ionex_line("%6d" % -1, "EXPONENT"))
    lines.append(_ionex_line("Synthetic IONEX 1.0 reference grid spanning UTC midnight.", "COMMENT"))
    lines.append(_ionex_line("Map 3 sets EXPONENT -2; map 4 sets it back to -1.", "COMMENT"))
    lines.append(_ionex_line("Followed by one RMS map section that TEC readers must skip.", "COMMENT"))
    lines.append(_ionex_line("", "END OF HEADER"))

    # Four TEC maps; map 3 (index 2, 2026-01-02 02:00 UT) sets EXPONENT -2. An exponent
    # holds for every following data block, so map 4 sets it back.
    for map_idx, epoch in enumerate(IONEX_EPOCHS_UTC):
        map_num = map_idx + 1
        local_exp = -2 if map_num == 3 else -1
        scale = 10.0 ** (-local_exp)  # 10 for -1, 100 for -2
        lines.append(_ionex_line("%6d" % map_num, "START OF TEC MAP"))
        lines.append(_ionex_line("%6d%6d%6d%6d%6d%6d" % epoch, "EPOCH OF CURRENT MAP"))
        if map_num >= 3:
            lines.append(_ionex_line("%6d" % local_exp, "EXPONENT"))
        for lat_deg in IONEX_LATS_DEG:
            lines.append(_ionex_line("  %6.1f%6.1f%6.1f%6.1f%6.1f" % (lat_deg, -180.0, 180.0, 20.0, 450.0), "LAT/LON1/LON2/DLON/H"))
            row_ints = [int(round(_synthetic_vtec_field(lat_deg, lon_deg, map_idx) * scale)) for lon_deg in IONEX_LONS_DEG]
            # Guarantee exact periodicity at +-180 deg.
            row_ints[-1] = row_ints[0]
            # 16I5 format: 16 integers on line 1, remaining 3 on line 2.
            for off in range(0, len(row_ints), 16):
                chunk = row_ints[off:off + 16]
                lines.append("".join("%5d" % v for v in chunk))
        lines.append(_ionex_line("%6d" % map_num, "END OF TEC MAP"))

    # One RMS map section (to be skipped by TEC readers).
    lines.append(_ionex_line("%6d" % 1, "START OF RMS MAP"))
    lines.append(_ionex_line("%6d%6d%6d%6d%6d%6d" % IONEX_EPOCHS_UTC[0], "EPOCH OF CURRENT MAP"))
    for lat_deg in IONEX_LATS_DEG:
        lines.append(_ionex_line("  %6.1f%6.1f%6.1f%6.1f%6.1f" % (lat_deg, -180.0, 180.0, 20.0, 450.0), "LAT/LON1/LON2/DLON/H"))
        row_ints = [int(round(_synthetic_rms_field(lat_deg, lon_deg) * 10.0)) for lon_deg in IONEX_LONS_DEG]
        row_ints[-1] = row_ints[0]
        for off in range(0, len(row_ints), 16):
            chunk = row_ints[off:off + 16]
            lines.append("".join("%5d" % v for v in chunk))
    lines.append(_ionex_line("%6d" % 1, "END OF RMS MAP"))

    lines.append(_ionex_line("", "END OF FILE"))
    return "\n".join(lines) + "\n"


def parse_ionex(text):
    """Strict fixed-column IONEX 1.0 parser (labels in columns 61-80)."""
    lines = text.splitlines()
    header = {
        "exponent": -1,
        "base_radius_km": 6371.0,
    }
    idx = 0
    n_lines = len(lines)

    # Parse header
    while idx < n_lines:
        line = lines[idx]
        idx += 1
        label = line[60:80].strip()
        body = line[:60]
        if label == "IONEX VERSION / TYPE":
            header["version"] = float(body[0:8])
        elif label == "EPOCH OF FIRST MAP":
            header["first_epoch_s"] = _epoch_to_unix(tuple(int(body[6 * k:6 * (k + 1)]) for k in range(6)))
        elif label == "EPOCH OF LAST MAP":
            header["last_epoch_s"] = _epoch_to_unix(tuple(int(body[6 * k:6 * (k + 1)]) for k in range(6)))
        elif label == "INTERVAL":
            header["interval_s"] = int(body[0:6])
        elif label == "# OF MAPS IN FILE":
            header["num_maps"] = int(body[0:6])
        elif label == "MAPPING FUNCTION":
            header["mapping_function"] = body[2:6].strip()
        elif label == "BASE RADIUS":
            header["base_radius_km"] = float(body[0:8])
        elif label == "MAP DIMENSION":
            header["map_dimension"] = int(body[0:6])
        elif label == "HGT1 / HGT2 / DHGT":
            header["hgt"] = tuple(float(body[2 + 6 * k:2 + 6 * (k + 1)]) for k in range(3))
        elif label == "LAT1 / LAT2 / DLAT":
            header["lat"] = tuple(float(body[2 + 6 * k:2 + 6 * (k + 1)]) for k in range(3))
        elif label == "LON1 / LON2 / DLON":
            header["lon"] = tuple(float(body[2 + 6 * k:2 + 6 * (k + 1)]) for k in range(3))
        elif label == "EXPONENT":
            header["exponent"] = int(body[0:6])
        elif label == "END OF HEADER":
            break

    lat1, lat2, dlat = header["lat"]
    lon1, lon2, dlon = header["lon"]
    n_lat = int(round((lat2 - lat1) / dlat)) + 1
    n_lon = int(round((lon2 - lon1) / dlon)) + 1

    maps = []
    exponent = header["exponent"]
    while idx < n_lines:
        line = lines[idx]
        idx += 1
        label = line[60:80].strip()
        if label == "END OF FILE":
            break
        if label == "EXPONENT":
            exponent = int(line[0:6])
            continue
        if label == "START OF RMS MAP":
            while idx < n_lines and lines[idx][60:80].strip() != "END OF RMS MAP":
                if lines[idx][60:80].strip() == "EXPONENT":
                    exponent = int(lines[idx][0:6])
                idx += 1
            idx += 1
            continue
        if label == "START OF TEC MAP":
            # The exponent in force holds for every following data block.
            map_exp = exponent
            epoch_s = None
            grid = []
            while idx < n_lines:
                mline = lines[idx]
                idx += 1
                mlabel = mline[60:80].strip()
                mbody = mline[:60]
                if mlabel == "END OF TEC MAP":
                    break
                elif mlabel == "EPOCH OF CURRENT MAP":
                    epoch_s = _epoch_to_unix(tuple(int(mbody[6 * k:6 * (k + 1)]) for k in range(6)))
                elif mlabel == "EXPONENT":
                    map_exp = exponent = int(mbody[0:6])
                elif mlabel == "LAT/LON1/LON2/DLON/H":
                    vals = []
                    while len(vals) < n_lon:
                        dline = lines[idx]
                        idx += 1
                        need = min(16, n_lon - len(vals))
                        for k in range(need):
                            vals.append(int(dline[5 * k:5 * (k + 1)]) * (10.0 ** map_exp))
                    grid.append(vals)
            if len(grid) != n_lat:
                raise ReferenceError("expected %d latitude rows, got %d" % (n_lat, len(grid)))
            maps.append({"epoch_s": epoch_s, "exponent": map_exp, "grid": grid})

    if len(maps) != header["num_maps"]:
        raise ReferenceError("parsed %d TEC maps, header declared %d" % (len(maps), header["num_maps"]))

    return {
        "header": header,
        "lat1": lat1,
        "lat2": lat2,
        "dlat": dlat,
        "lon1": lon1,
        "lon2": lon2,
        "dlon": dlon,
        "n_lat": n_lat,
        "n_lon": n_lon,
        "shell_radius_m": (header["base_radius_km"] + header["hgt"][0]) * 1000.0,
        "maps": maps,
    }


def _ionex_interp_map(ionex, map_grid, lat_deg, lon_deg):
    """Bilinear spatial interpolation on one IONEX 2D TEC map.

    Latitudes beyond [lat2, lat1] are clamped to the edge row; longitude is
    wrapped modulo 360 deg into [lon1, lon2).
    """
    lat_max = max(ionex["lat1"], ionex["lat2"])
    lat_min = min(ionex["lat1"], ionex["lat2"])
    lat_c = max(lat_min, min(lat_max, lat_deg))

    u_lat = (lat_c - ionex["lat1"]) / ionex["dlat"]
    i0 = int(math.floor(u_lat))
    if i0 < 0:
        i0 = 0
    if i0 >= ionex["n_lat"] - 1:
        i0 = ionex["n_lat"] - 2
    i1 = i0 + 1
    fy = u_lat - i0

    # Wrap longitude into [-180, 180)
    lon_w = ((lon_deg + 180.0) % 360.0) - 180.0
    if lon_w >= 180.0:
        lon_w = -180.0
    u_lon = (lon_w - ionex["lon1"]) / ionex["dlon"]
    j0 = int(math.floor(u_lon))
    if j0 < 0:
        j0 = 0
    if j0 >= ionex["n_lon"] - 1:
        j0 = ionex["n_lon"] - 2
    j1 = j0 + 1
    fx = u_lon - j0

    g00 = map_grid[i0][j0]
    g01 = map_grid[i0][j1]
    g10 = map_grid[i1][j0]
    g11 = map_grid[i1][j1]
    return (
        (1.0 - fx) * (1.0 - fy) * g00
        + fx * (1.0 - fy) * g01
        + (1.0 - fx) * fy * g10
        + fx * fy * g11
    )


def ionex_delay(ionex, lower_ecef_m, upper_ecef_m, unix_seconds_ut, carrier_hz):
    """Evaluate IONEX 1.0 single-layer slant delay for an ECEF segment.

    If not exactly one endpoint lies beyond the shell radius (r > R_shell),
    all outputs are zero. Time interpolation uses IONEX Method 3 (linear
    interpolation between consecutive Sun-fixed rotated maps).
    """
    if len(lower_ecef_m) != 3 or len(upper_ecef_m) != 3:
        raise ReferenceError("ECEF endpoints must have length 3")
    _check_finite(*lower_ecef_m)
    _check_finite(*upper_ecef_m)
    _check_finite(unix_seconds_ut, carrier_hz)
    if carrier_hz <= 0.0:
        raise ReferenceError("carrier_hz must be positive")

    p1 = (float(lower_ecef_m[0]), float(lower_ecef_m[1]), float(lower_ecef_m[2]))
    p2 = (float(upper_ecef_m[0]), float(upper_ecef_m[1]), float(upper_ecef_m[2]))
    r_shell = ionex["shell_radius_m"]
    r1 = _vec_norm(p1)
    r2 = _vec_norm(p2)

    beyond1 = r1 > r_shell
    beyond2 = r2 > r_shell
    if beyond1 == beyond2:
        return {
            "expected": {
                "delay_s": 0.0,
                "mapping": 0.0,
                "pierce_lat_rad": 0.0,
                "pierce_lon_rad": 0.0,
                "stec_tecu": 0.0,
                "vtec_tecu": 0.0,
            },
            "breakdown": {
                "crosses_shell": False,
                "r_lower_m": _clean_zero(r1),
                "r_upper_m": _clean_zero(r2),
                "shell_radius_m": _clean_zero(r_shell),
            },
        }

    # Solve ||p1 + t d||^2 = r_shell^2 for unique t in [0, 1].
    d = _vec_sub(p2, p1)
    a = _vec_dot(d, d)
    b = _vec_dot(p1, d)
    c = _vec_dot(p1, p1) - r_shell * r_shell
    disc = max(0.0, b * b - a * c)
    sqrt_disc = math.sqrt(disc)

    if not beyond1 and beyond2:
        # c <= 0, root in [0, 1] is the larger root (-b + sqrt_disc) / a
        t = (-b + sqrt_disc) / a if b <= 0.0 else (-c) / (b + sqrt_disc)
    else:
        # beyond1 and not beyond2: c > 0, b < 0, root in [0, 1] is (-b - sqrt_disc) / a
        t = c / (-b + sqrt_disc)

    pierce = _vec_add_scaled(p1, d, t)
    p_norm = _vec_norm(pierce)
    pierce_lat_rad = math.atan2(pierce[2], math.hypot(pierce[0], pierce[1]))
    pierce_lon_rad = math.atan2(pierce[1], pierce[0])

    d_norm = math.sqrt(a)
    cos_z = abs(_vec_dot(d, pierce) / (d_norm * p_norm))
    mapping = 1.0 / cos_z

    # Time interpolation (IONEX Method 3: rotated Sun-fixed maps)
    maps = ionex["maps"]
    if unix_seconds_ut < maps[0]["epoch_s"] or unix_seconds_ut > maps[-1]["epoch_s"]:
        raise ReferenceError("unix_seconds_ut outside IONEX map span")

    # Find consecutive maps [i, i+1] bracketing unix_seconds_ut.
    m_idx = 0
    for k in range(len(maps) - 1):
        if maps[k]["epoch_s"] <= unix_seconds_ut <= maps[k + 1]["epoch_s"]:
            m_idx = k
            break

    m0 = maps[m_idx]
    m1 = maps[m_idx + 1]
    t0 = m0["epoch_s"]
    t1 = m1["epoch_s"]
    w1 = (unix_seconds_ut - t0) / (t1 - t0)
    w0 = 1.0 - w1

    lat_deg = math.degrees(pierce_lat_rad)
    lon_deg = math.degrees(pierce_lon_rad)
    lon_rot0 = lon_deg + (unix_seconds_ut - t0) * 360.0 / 86400.0
    lon_rot1 = lon_deg + (unix_seconds_ut - t1) * 360.0 / 86400.0

    e0 = _ionex_interp_map(ionex, m0["grid"], lat_deg, lon_rot0)
    e1 = _ionex_interp_map(ionex, m1["grid"], lat_deg, lon_rot1)
    vtec_tecu = w0 * e0 + w1 * e1

    stec_tecu = vtec_tecu * mapping
    delay_s = IONO_K_TECU * stec_tecu / (SPEED_OF_LIGHT_M_S * carrier_hz * carrier_hz)

    return {
        "expected": {
            "delay_s": _clean_zero(delay_s),
            "mapping": _clean_zero(mapping),
            "pierce_lat_rad": _clean_zero(pierce_lat_rad),
            "pierce_lon_rad": _clean_zero(pierce_lon_rad),
            "stec_tecu": _clean_zero(stec_tecu),
            "vtec_tecu": _clean_zero(vtec_tecu),
        },
        "breakdown": {
            "crosses_shell": True,
            "e0_tecu": _clean_zero(e0),
            "e1_tecu": _clean_zero(e1),
            "lon_rot0_deg": _clean_zero(lon_rot0),
            "lon_rot1_deg": _clean_zero(lon_rot1),
            "map_indices": [m_idx, m_idx + 1],
            "pierce_ecef_m": [_clean_zero(pierce[0]), _clean_zero(pierce[1]), _clean_zero(pierce[2])],
            "r_lower_m": _clean_zero(r1),
            "r_upper_m": _clean_zero(r2),
            "shell_radius_m": _clean_zero(r_shell),
            "w0": _clean_zero(w0),
            "w1": _clean_zero(w1),
        },
    }


# --------------------------------------------------------------------------
# Fixture case definitions
# --------------------------------------------------------------------------


def _klobuchar_cases():
    """Build >= 40 Klobuchar reference cases covering every branch and clamp."""
    # Typical broadcast GPS Klobuchar coefficients (moderate solar activity).
    a_std = [1.4901e-8, 2.2352e-8, -1.1921e-7, -1.1921e-7]
    b_std = [1.1674e5, 1.8022e5, -1.3107e5, -4.5875e5]
    # High solar activity set.
    a_high = [3.8184e-8, 1.4901e-8, -5.9605e-8, 5.9605e-8]
    b_high = [1.4336e5, 0.0, -1.9661e5, 6.5536e4]
    # Constant alpha/beta for exact branch boundary positioning.
    a_const = [2.0e-8, 0.0, 0.0, 0.0]
    b_const = [80000.0, 0.0, 0.0, 0.0]
    # Negative amplitude set (triggers AMP < 0 -> 0 clamp).
    a_neg = [-1.0e-8, -2.0e-8, -1.0e-8, 0.0]
    # Small / negative period set (triggers PER < 72000 -> 72000 clamp).
    b_small = [50000.0, -10000.0, 0.0, 0.0]
    b_neg = [-20000.0, -50000.0, 0.0, 0.0]

    l1 = GPS_L1_HZ
    l2 = 1227.60e6
    l5 = 1176.45e6

    cases = []

    def add(cid, desc, lat_deg, lon_deg, az_deg, el_deg, tod_s, alpha, beta, freq_hz):
        inp = {
            "alpha": list(alpha),
            "az_rad": math.radians(az_deg),
            "beta": list(beta),
            "carrier_hz": float(freq_hz),
            "el_rad": math.radians(el_deg),
            "gps_tod_s": float(tod_s),
            "lat_rad": math.radians(lat_deg),
            "lon_rad": math.radians(lon_deg),
        }
        res = klobuchar_delay(
            inp["lat_rad"], inp["lon_rad"], inp["az_rad"], inp["el_rad"],
            inp["gps_tod_s"], inp["alpha"], inp["beta"], inp["carrier_hz"],
        )
        cases.append({
            "id": cid,
            "description": desc,
            "inputs": inp,
            "expected": res["expected"],
            "breakdown": res["breakdown"],
        })

    # 1-6: Classic mid-latitude day/night and elevation sweep (N hemisphere)
    add("midlat_n_day_peak", "40N 0E near 14:00 local time (peak daytime, x ~ 0), 45 deg el, L1.",
        40.0, 0.0, 180.0, 45.0, 50400.0, a_std, b_std, l1)
    add("midlat_n_day_el90", "40N 0E zenith (el = 90 deg), daytime, L1.",
        40.0, 0.0, 0.0, 90.0, 50400.0, a_std, b_std, l1)
    add("midlat_n_day_el30", "40N 10E 30 deg elevation, daytime, L1.",
        40.0, 10.0, 135.0, 30.0, 48000.0, a_std, b_std, l1)
    add("midlat_n_day_el15", "40N -75W 15 deg elevation, local afternoon, L1.",
        40.0, -75.0, 210.0, 15.0, 68400.0, a_std, b_std, l1)
    add("midlat_n_day_el5", "40N -105W 5 deg low elevation, local afternoon, L1.",
        40.0, -105.0, 240.0, 5.0, 75600.0, a_std, b_std, l1)
    add("midlat_n_night", "40N 0E local midnight (night branch, 5 ns * F), L1.",
        40.0, 0.0, 90.0, 30.0, 0.0, a_std, b_std, l1)

    # 7-11: Southern hemisphere & equatorial cases (both E and W longitudes)
    add("equator_day", "Equatorial user (0N 0E) at 14:00 LT, 60 deg el, L1.",
        0.0, 0.0, 45.0, 60.0, 50400.0, a_std, b_std, l1)
    add("midlat_s_e_day", "35S 150E (Sydney) local afternoon, 25 deg el, L1.",
        -35.0, 150.0, 315.0, 25.0, 14400.0, a_std, b_std, l1)
    add("midlat_s_w_day", "34S -58W (Buenos Aires) local afternoon, 40 deg el, L1.",
        -34.0, -58.0, 20.0, 40.0, 64800.0, a_std, b_std, l1)
    add("midlat_s_e_night", "45S 170E local night (|x| >= 1.57), 20 deg el, L1.",
        -45.0, 170.0, 0.0, 20.0, 50400.0, a_std, b_std, l1)
    add("midlat_s_w_morning", "23S -43W local morning (x < 0, day branch), 50 deg el, L1.",
        -23.0, -43.0, 90.0, 50.0, 48000.0, a_high, b_high, l1)

    # 12-17: Near-polar cases exercising phi_i clamp (+0.416 and -0.416 semicircles = +-74.88 deg)
    add("north_pole_clamp_pos", "North pole (89N) looking north: phi_i clamped to +0.416 sc.",
        89.0, 20.0, 0.0, 10.0, 46000.0, a_high, b_high, l1)
    add("high_lat_n_clamp_pos", "76N looking north at 5 deg el: phi_i clamped to +0.416 sc.",
        76.0, -30.0, 10.0, 5.0, 58000.0, a_std, b_std, l1)
    add("high_lat_n_just_under_clamp", "70N looking south at 30 deg el: phi_i below +0.416 sc.",
        70.0, 15.0, 180.0, 30.0, 47000.0, a_std, b_std, l1)
    add("south_pole_clamp_neg", "South pole (-89S) looking south: phi_i clamped to -0.416 sc.",
        -89.0, -40.0, 180.0, 10.0, 60000.0, a_high, b_high, l1)
    add("high_lat_s_clamp_neg", "77S looking south at 5 deg el: phi_i clamped to -0.416 sc.",
        -77.0, 120.0, 195.0, 5.0, 22000.0, a_std, b_std, l1)
    add("high_lat_s_exact_pole_night", "Exact south pole (-90S) during night branch.",
        -90.0, 0.0, 180.0, 20.0, 0.0, a_std, b_std, l1)

    # 18-23: Local time wrap cases (raw t < 0 and raw t >= 86400, plus exact 0 and 86399)
    add("wrap_negative_west", "West longitude (-150 deg) at gps_tod=1000 s: raw t < 0 wraps into [0,86400).",
        30.0, -150.0, 270.0, 20.0, 1000.0, a_std, b_std, l1)
    add("wrap_negative_dateline", "Longitude -179 deg at gps_tod=0 s: raw t < 0 wraps to ~43440 s (day).",
        15.0, -179.0, 270.0, 15.0, 0.0, a_std, b_std, l1)
    add("wrap_above_86400_east", "East longitude (+165 deg) at gps_tod=80000 s: raw t >= 86400 wraps down.",
        20.0, 165.0, 90.0, 25.0, 80000.0, a_std, b_std, l1)
    add("wrap_above_86400_dateline", "Longitude +179 deg at gps_tod=85000 s: raw t >= 86400 wraps to ~41500 s.",
        -10.0, 179.0, 90.0, 10.0, 85000.0, a_std, b_std, l1)
    add("wrap_multi_day_tod", "gps_tod_s = 136800 s (beyond 86400) wraps cleanly into [0, 86400).",
        35.0, 0.0, 0.0, 45.0, 136800.0, a_std, b_std, l1)
    add("wrap_exact_zero_local", "East longitude (+90 deg) at gps_tod=64800 s with az=0: local time wraps to 0 s.",
        30.0, 90.0, 0.0, 45.0, 64800.0, a_const, b_const, l1)

    # 24-29: Phase x just inside and just outside +-1.57 rad (with PER = 80000 s, az = 0, lon = 0 => lam_i = 0, t = tod)
    # x = 2*pi*(t - 50400)/80000 => t = 50400 + x * 80000 / (2*pi)
    dt_in = 1.569 * 80000.0 / (2.0 * math.pi)
    dt_out = 1.571 * 80000.0 / (2.0 * math.pi)
    add("x_just_inside_pos", "x = +1.569 rad (just inside +1.57 day branch).",
        30.0, 0.0, 0.0, 45.0, 50400.0 + dt_in, a_const, b_const, l1)
    add("x_just_outside_pos", "x = +1.571 rad (just outside +1.57, night branch 5 ns).",
        30.0, 0.0, 0.0, 45.0, 50400.0 + dt_out, a_const, b_const, l1)
    add("x_just_inside_neg", "x = -1.569 rad (just inside -1.57 day branch).",
        30.0, 0.0, 0.0, 45.0, 50400.0 - dt_in, a_const, b_const, l1)
    add("x_just_outside_neg", "x = -1.571 rad (just outside -1.57, night branch 5 ns).",
        30.0, 0.0, 0.0, 45.0, 50400.0 - dt_out, a_const, b_const, l1)
    add("x_exact_zero", "x = 0.0 rad exact (peak of daytime polynomial).",
        30.0, 0.0, 0.0, 45.0, 50400.0, a_const, b_const, l1)
    add("x_very_close_inside_pos", "x = +1.56999 rad (razor-thin inside day branch).",
        30.0, 0.0, 0.0, 45.0, 50400.0 + 1.56999 * 80000.0 / (2.0 * math.pi), a_const, b_const, l1)

    # 30-35: Negative AMP and small/negative PER clamps
    add("amp_negative_day", "Raw AMP < 0 during daytime: clamped to 0, leaving 5 ns * F.",
        35.0, 0.0, 0.0, 30.0, 50400.0, a_neg, b_const, l1)
    add("amp_negative_high_order", "Positive alpha[0] overwhelmed by negative alpha[2], alpha[3] at high |phi_m|.",
        65.0, -70.0, 0.0, 20.0, 67200.0, [1.0e-8, 0.0, -2.0e-7, -1.0e-7], b_high, l1)
    add("per_small_clamped", "Raw PER < 72000 s (50000 s): clamped to 72000 s.",
        25.0, 0.0, 0.0, 40.0, 54000.0, a_const, b_small, l1)
    add("per_negative_clamped", "Raw PER < 0 (-20000 s): clamped to 72000 s.",
        25.0, 0.0, 0.0, 40.0, 46000.0, a_const, b_neg, l1)
    add("per_clamped_changes_branch", "PER clamped to 72000 places |x| just inside 1.57 (would be outside if unclamped).",
        20.0, 0.0, 0.0, 30.0, 50400.0 + 17000.0, a_const, [50000.0, 0.0, 0.0, 0.0], l1)
    add("amp_zero_explicit", "All-zero alpha vector: daytime reduces to 5 ns * F.",
        10.0, 30.0, 120.0, 35.0, 43200.0, [0.0, 0.0, 0.0, 0.0], b_std, l1)

    # 36-39: Elevation at 0 and below 0 (evaluated at 0)
    add("el_zero_ref", "Elevation = 0 deg exact (reference for negative elevation clamp).",
        45.0, 12.0, 60.0, 0.0, 48000.0, a_std, b_std, l1)
    add("el_neg_5deg", "Elevation = -5 deg: evaluated identically to el = 0 deg.",
        45.0, 12.0, 60.0, -5.0, 48000.0, a_std, b_std, l1)
    add("el_neg_25deg", "Elevation = -25 deg (past -0.11 sc singularity if unclamped): evaluated at 0 deg.",
        -20.0, -60.0, 150.0, -25.0, 64800.0, a_high, b_high, l1)
    add("el_neg_tiny", "Elevation = -0.01 deg: evaluated at 0 deg.",
        45.0, 12.0, 60.0, -0.01, 48000.0, a_std, b_std, l1)

    # 40-46: Frequency scaling cases (L2, L5, S-band, C-band, X-band, VHF, L1-high)
    add("freq_l2", "GPS L2 (1227.60 MHz): delay_s = delay_l1_s * (1575.42/1227.60)^2.",
        40.0, 0.0, 180.0, 45.0, 50400.0, a_std, b_std, l2)
    add("freq_l5", "GPS L5 (1176.45 MHz): larger ionospheric delay than L1/L2.",
        40.0, 0.0, 180.0, 45.0, 50400.0, a_std, b_std, l5)
    add("freq_sband", "S-band (2.2 GHz) space telemetry link, southern hemisphere.",
        -30.0, 135.0, 45.0, 20.0, 18000.0, a_high, b_high, 2.2e9)
    add("freq_cband", "C-band (5.0 GHz) link, daytime.",
        50.0, -100.0, 200.0, 35.0, 74000.0, a_std, b_std, 5.0e9)
    add("freq_xband", "X-band (8.4 GHz) deep-space downlink, night branch.",
        35.0, -116.89, 100.0, 15.0, 30000.0, a_std, b_std, 8.4e9)
    add("freq_vhf", "VHF (150 MHz): ~110x larger delay than L1.",
        25.0, 45.0, 90.0, 30.0, 39600.0, a_std, b_std, 150.0e6)
    add("freq_l1_high_solar", "High solar activity near geomagnetic equator, 10 deg el, L1.",
        10.0, -70.0, 180.0, 10.0, 67200.0, a_high, b_high, l1)

    return cases


def _saastamoinen_cases():
    """Build >= 40 Saastamoinen + Niell (1996) cases across lat, doy, el, h, met."""
    cases = []

    def add(cid, desc, p_hpa, t_k, e_hpa, lat_deg, h_m, doy, el_deg):
        inp = {
            "day_of_year": float(doy),
            "el_rad": math.radians(el_deg),
            "height_m": float(h_m),
            "lat_rad": math.radians(lat_deg),
            "pressure_hpa": float(p_hpa),
            "temperature_k": float(t_k),
            "vapour_hpa": float(e_hpa),
        }
        res = saastamoinen_niell(
            inp["pressure_hpa"], inp["temperature_k"], inp["vapour_hpa"],
            inp["lat_rad"], inp["height_m"], inp["day_of_year"], inp["el_rad"],
        )
        cases.append({
            "id": cid,
            "description": desc,
            "inputs": inp,
            "expected": res["expected"],
            "breakdown": res["breakdown"],
        })

    # 1-7: Elevation sweep at 45N sea level, standard atmosphere (P=1013.25, T=288.15, e=10)
    for el in (90.0, 60.0, 45.0, 30.0, 15.0, 5.0, 2.0):
        add(
            "std_45n_el%g" % el,
            "Standard sea level at 45N, doy=28 (winter max), elevation %g deg." % el,
            1013.25, 288.15, 10.0, 45.0, 0.0, 28.0, el,
        )

    # 8-12: Exact Niell Table 3 latitude knots (15, 30, 45, 60, 75 deg N) at 5 deg el
    for lat in (15.0, 30.0, 45.0, 60.0, 75.0):
        add(
            "knot_%dn_el5" % int(lat),
            "Exact Niell Table 3 knot %dN, doy=100, elevation 5 deg." % int(lat),
            1010.0, 285.0, 12.0, lat, 0.0, 100.0, 5.0,
        )

    # 13-16: Midpoint latitude interpolation between Table 3 knots (22.5, 37.5, 52.5, 67.5 N)
    for lat in (22.5, 37.5, 52.5, 67.5):
        add(
            "interp_%gn_el7" % lat,
            "Midpoint latitude interpolation at %gN, doy=180.5, elevation 7 deg." % lat,
            1005.0, 290.0, 14.0, lat, 250.0, 180.5, 7.0,
        )

    # 17-22: Latitude clamping below 15 deg and above 75 deg (both hemispheres)
    add("clamp_eq_0", "Equator (0 deg): Niell coeffs clamped to 15 deg row, no seasonal amp.",
        1012.0, 300.0, 25.0, 0.0, 0.0, 28.0, 5.0)
    add("clamp_low_5n", "5N: Niell coeffs clamped to 15 deg row (same mapping as 15N).",
        1012.0, 300.0, 25.0, 5.0, 0.0, 210.625, 5.0)
    add("clamp_low_10s", "10S: |lat|=10 clamped to 15 deg row where amp=0.",
        1012.0, 298.0, 22.0, -10.0, 0.0, 28.0, 5.0)
    add("clamp_high_80n", "80N: Niell coeffs clamped to 75 deg row.",
        1008.0, 260.0, 2.0, 80.0, 0.0, 28.0, 5.0)
    add("clamp_high_89s", "89S: |lat|=89 clamped to 75 deg row with southern phase shift.",
        990.0, 240.0, 0.3, -89.0, 2800.0, 28.0, 5.0)
    add("clamp_pole_90n", "90N: cos(2*lat)=-1 in ZHD, Niell clamped to 75 deg.",
        1013.25, 255.0, 1.0, 90.0, 0.0, 210.625, 10.0)

    # 23-29: Seasonal phase & Southern hemisphere 0.5-cycle shift
    add("season_n_jan1", "45N Jan 1 0h (doy = 1.0), 5 deg el.",
        1013.25, 275.0, 5.0, 45.0, 0.0, 1.0, 5.0)
    add("season_n_winter_peak", "45N doy = 28.0 (cos = +1), 5 deg el.",
        1013.25, 275.0, 5.0, 45.0, 0.0, 28.0, 5.0)
    add("season_n_spring_zero", "45N doy = 28 + 365.25/4 = 119.3125 (cos = 0), 5 deg el.",
        1013.25, 285.0, 10.0, 45.0, 0.0, 119.3125, 5.0)
    add("season_n_summer_trough", "45N doy = 28 + 365.25/2 = 210.625 (cos = -1), 5 deg el.",
        1013.25, 298.0, 18.0, 45.0, 0.0, 210.625, 5.0)
    add("season_n_yearend", "45N doy = 365.25, 5 deg el.",
        1013.25, 276.0, 5.5, 45.0, 0.0, 365.25, 5.0)
    add("season_s_jan28_matches_n_jul", "45S doy = 28.0: southern +0.5 shift matches 45N at doy=210.625.",
        1013.25, 298.0, 18.0, -45.0, 0.0, 28.0, 5.0)
    add("season_s_jul29_matches_n_jan", "45S doy = 210.625: southern +0.5 shift matches 45N at doy=28.0.",
        1013.25, 275.0, 5.0, -45.0, 0.0, 210.625, 5.0)

    # 30-35: Station height correction & gravity height term
    add("height_0m_ref", "35N, height = 0 m, 3 deg el (baseline for height correction).",
        1013.25, 288.15, 10.0, 35.0, 0.0, 150.0, 3.0)
    add("height_500m", "35N, height = 500 m, 3 deg el.",
        955.0, 284.9, 8.0, 35.0, 500.0, 150.0, 3.0)
    add("height_2000m", "35N, height = 2000 m (mountain station), 3 deg el.",
        795.0, 275.15, 4.0, 35.0, 2000.0, 150.0, 3.0)
    add("height_5000m", "35N, height = 5000 m (high plateau), 5 deg el.",
        540.0, 255.65, 1.2, 35.0, 5000.0, 150.0, 5.0)
    add("height_neg_100m", "31.5N (Dead Sea), height = -100 m (negative height correction), 5 deg el.",
        1025.0, 305.0, 15.0, 31.5, -100.0, 200.0, 5.0)
    add("height_2000m_zenith", "35N, height = 2000 m at zenith (90 deg): height correction vanishes, m = 1.",
        795.0, 275.15, 4.0, 35.0, 2000.0, 150.0, 90.0)

    # 36-44: Meteorological extremes & additional Southern/elevation combinations
    add("dry_atmosphere", "Zero water vapour (e = 0): zwd_m = 0 exactly.",
        1013.25, 288.15, 0.0, 45.0, 0.0, 100.0, 10.0)
    add("tropical_humid", "Hot humid tropics (T=308 K, e=40 hPa), 10N, 10 deg el.",
        1008.0, 308.0, 40.0, 10.0, 15.0, 220.0, 10.0)
    add("arctic_winter", "Cold dry Arctic (T=235 K, e=0.2 hPa), 72N, 2.5 deg el.",
        1028.0, 235.0, 0.2, 72.0, 50.0, 15.0, 2.5)
    add("low_pressure_cyclone", "Deep low pressure (950 hPa), 55N, 8 deg el.",
        950.0, 280.0, 9.5, 55.0, 10.0, 320.0, 8.0)
    add("high_pressure_anticyclone", "Strong high pressure (1045 hPa), 60N, 12 deg el.",
        1045.0, 265.0, 2.5, 60.0, 120.0, 40.0, 12.0)
    add("south_midlat_el2", "33.9S (Cape Town), 2 deg minimum elevation, autumn.",
        1016.0, 291.0, 13.5, -33.9, 42.0, 110.25, 2.0)
    add("south_highlat_el15", "65S (Antarctic Peninsula), 15 deg el, austral winter.",
        985.0, 262.0, 1.8, -65.0, 30.0, 195.0, 15.0)
    add("fractional_doy_noon", "51.5N (London), Jan 1 12:00 UT (doy = 1.5), 20 deg el.",
        1015.0, 280.0, 8.2, 51.5, 25.0, 1.5, 20.0)
    add("low_el_3deg_60s", "60S exact knot, 3 deg el, 1000 m height.",
        890.0, 268.0, 3.0, -60.0, 1000.0, 300.75, 3.0)

    return cases


def _saturation_cases():
    """Build >= 12 ITU-R P.453-14 water saturation vapour pressure cases."""
    specs = (
        ("very_cold_m40c", "Supercooled water at -40 deg C, 1013.25 hPa.", -40.0, 1013.25),
        ("cold_m20c_sea", "-20 deg C at sea-level pressure.", -20.0, 1013.25),
        ("cold_m20c_aloft", "-20 deg C at 300 hPa (upper troposphere).", -20.0, 300.0),
        ("cold_m10c", "-10 deg C at 850 hPa.", -10.0, 850.0),
        ("near_freezing_neg", "-0.01 deg C at 1013.25 hPa.", -0.01, 1013.25),
        ("freezing_0c_std", "0 deg C at standard sea-level pressure 1013.25 hPa.", 0.0, 1013.25),
        ("freezing_0c_zero_p", "0 deg C at P = 0 hPa (isolates EF 7.2e-4 intercept).", 0.0, 0.0),
        ("freezing_0c_500hpa", "0 deg C at 500 hPa (mid-troposphere).", 0.0, 500.0),
        ("cool_10c", "10 deg C at 1013.25 hPa.", 10.0, 1013.25),
        ("std_15c", "ISA sea-level 15 deg C at 1013.25 hPa.", 15.0, 1013.25),
        ("room_20c", "20 deg C at 1013.25 hPa.", 20.0, 1013.25),
        ("warm_25c_high_p", "25 deg C at high pressure 1050 hPa.", 25.0, 1050.0),
        ("tropical_30c", "30 deg C at 1005 hPa.", 30.0, 1005.0),
        ("hot_40c", "40 deg C at 1013.25 hPa.", 40.0, 1013.25),
        ("extreme_50c", "50 deg C at 1000 hPa.", 50.0, 1000.0),
        ("boiling_100c", "100 deg C at 1013.25 hPa (pure water e_s ~ 1013 hPa).", 100.0, 1013.25),
    )
    cases = []
    for cid, desc, t_c, p_hpa in specs:
        res = saturation_vapour_pressure_hpa(t_c, p_hpa)
        cases.append({
            "id": cid,
            "description": desc,
            "inputs": {"pressure_hpa": float(p_hpa), "t_c": float(t_c)},
            "expected": res["expected"],
            "breakdown": res["breakdown"],
        })
    return cases


def _refractivity_profile_cases():
    """Profile N(h) cases for both reference and surface models."""
    cases = []

    def add_ref(cid, desc, h_m, p_scale=1.0):
        ev = _reference_profile_eval(h_m, p_scale)
        cases.append({
            "id": cid,
            "description": desc,
            "model": "reference",
            "inputs": {"height_m": float(h_m), "pressure_scale": float(p_scale)},
            "expected": {"n_units": ev["n_units"]},
            "breakdown": {
                "geopotential_km": ev["geopotential_km"],
                "pressure_hpa": ev["pressure_hpa"],
                "temperature_k": ev["temperature_k"],
                "vapour_density_g_m3": ev["vapour_density_g_m3"],
                "vapour_hpa": ev["vapour_hpa"],
            },
        })

    def add_surf(cid, desc, h_m, p0, t0, e0, h0):
        ev = _surface_profile_eval(h_m, p0, t0, e0, h0)
        cases.append({
            "id": cid,
            "description": desc,
            "model": "surface",
            "inputs": {
                "e0_hpa": float(e0),
                "h0_m": float(h0),
                "height_m": float(h_m),
                "p0_hpa": float(p0),
                "t0_k": float(t0),
            },
            "expected": {"n_units": ev["n_units"]},
            "breakdown": {
                "hh_m": ev["hh_m"],
                "n_dry": ev["n_dry"],
                "n_wet": ev["n_wet"],
            },
        })

    # Reference profile heights: negatives, sea level, troposphere, all layer boundaries, top, above top
    add_ref("ref_neg_500m", "Negative altitude (-500 m): uses N(0).", -500.0)
    add_ref("ref_neg_1m", "Negative altitude (-1 m): uses N(0).", -1.0)
    add_ref("ref_0m", "Sea level (0 m), standard pressure_scale = 1.", 0.0)
    add_ref("ref_1000m", "1 km geometric height.", 1000.0)
    add_ref("ref_2000m", "2 km geometric height (one water vapour scale height).", 2000.0)
    add_ref("ref_5000m", "5 km geometric height.", 5000.0)
    add_ref("ref_10000m", "10 km geometric height (cruise altitude).", 10000.0)
    for gp_km, h_geom_m in zip((11, 20, 32, 47, 51, 71), P835_BOUNDARY_HEIGHTS_M):
        add_ref("ref_layer_%dkm_gp" % gp_km, "Exact geopotential layer boundary H = %d km' (h = %.3f m)." % (gp_km, h_geom_m), h_geom_m)
    add_ref("ref_11000m_geom", "11 km geometric (just below 11 km' geopotential).", 11000.0)
    add_ref("ref_15000m", "15 km geometric (isothermal lower stratosphere).", 15000.0)
    add_ref("ref_25000m", "25 km geometric (layer 20-32 km').", 25000.0)
    add_ref("ref_40000m", "40 km geometric (layer 32-47 km').", 40000.0)
    add_ref("ref_49000m", "49 km geometric (isothermal stratopause 47-51 km').", 49000.0)
    add_ref("ref_60000m", "60 km geometric (mesosphere 51-71 km').", 60000.0)
    add_ref("ref_80000m", "80 km geometric (upper mesosphere 71-84.852 km').", 80000.0)
    add_ref("ref_84852m_gp", "Exact H = 84.852 km' geopotential (h = 85999.953 m, just below 86 km).",
            P835_RE_KM * 84.852 / (P835_RE_KM - 84.852) * 1000.0)
    add_ref("ref_below_top_85999m", "1 m below geometric top (85999 m): non-zero.", 85999.0)
    add_ref("ref_at_top_86000m", "At geometric top (86000 m): exactly zero.", 86000.0)
    add_ref("ref_above_top_90000m", "Above geometric top (90000 m): exactly zero.", 90000.0)
    add_ref("ref_pscale_095_0m", "Sea level with pressure_scale = 0.95 (scales P only, not e).", 0.0, 0.95)
    add_ref("ref_pscale_105_5km", "5 km with pressure_scale = 1.05.", 5000.0, 1.05)
    add_ref("ref_pscale_0_0m", "Sea level with pressure_scale = 0.0 (isolates wet term only).", 0.0, 0.0)

    # Surface exponential profile heights
    std_e0 = 7.5 * 288.15 / 216.7
    add_surf("surf_neg_200m", "Surface profile at -200 m (h0=0): uses N(0).", -200.0, 1013.25, 288.15, std_e0, 0.0)
    add_surf("surf_0m", "Surface profile at sea level (h0=0, ISA + 7.5 g/m3).", 0.0, 1013.25, 288.15, std_e0, 0.0)
    add_surf("surf_2000m", "Surface profile at 2000 m (one wet scale height).", 2000.0, 1013.25, 288.15, std_e0, 0.0)
    add_surf("surf_10000m", "Surface profile at 10 km.", 10000.0, 1013.25, 288.15, std_e0, 0.0)
    add_surf("surf_50000m", "Surface profile at 50 km.", 50000.0, 1013.25, 288.15, std_e0, 0.0)
    add_surf("surf_below_top_99999m", "1 m below surface top (99999 m): non-zero.", 99999.0, 1013.25, 288.15, std_e0, 0.0)
    add_surf("surf_at_top_100000m", "At surface top (100000 m): exactly zero.", 100000.0, 1013.25, 288.15, std_e0, 0.0)
    add_surf("surf_above_top_120000m", "Above surface top (120000 m): exactly zero.", 120000.0, 1013.25, 288.15, std_e0, 0.0)
    add_surf("surf_elevated_h0_at_h0", "Elevated station h0=1500 m evaluated at h=1500 m.", 1500.0, 845.6, 278.4, 6.0, 1500.0)
    add_surf("surf_elevated_h0_at_0m", "Elevated station h0=1500 m extrapolated down to h=0 m.", 0.0, 845.6, 278.4, 6.0, 1500.0)
    add_surf("surf_elevated_h0_neg", "Elevated station h0=1500 m at h=-300 m: clamps to N(0).", -300.0, 845.6, 278.4, 6.0, 1500.0)
    add_surf("surf_elevated_h0_5km", "Elevated station h0=1500 m evaluated at h=5000 m.", 5000.0, 845.6, 278.4, 6.0, 1500.0)
    add_surf("surf_dry_humid", "Hot humid sea-level station (T=305 K, e=30 hPa) at 500 m.", 500.0, 1008.0, 305.0, 30.0, 0.0)

    return cases


def _ground_space_endpoints(lat_deg, lon_deg, h0_m, az_deg, el_deg, target_alt_m):
    """Return millimetre-rounded (start_ecef, end_ecef) for a slant path."""
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    az = math.radians(az_deg)
    el = math.radians(el_deg)
    p0 = geodetic_to_ecef(lat, lon, h0_m)
    e_hat, n_hat, u_hat = _enu_basis(lat, lon)
    ce, se = math.cos(el), math.sin(el)
    ca, sa = math.cos(az), math.sin(az)
    d_hat = (
        ce * (sa * e_hat[0] + ca * n_hat[0]) + se * u_hat[0],
        ce * (sa * e_hat[1] + ca * n_hat[1]) + se * u_hat[1],
        ce * (sa * e_hat[2] + ca * n_hat[2]) + se * u_hat[2],
    )
    p1 = _ray_to_altitude(p0, d_hat, target_alt_m)
    return ([_r3(v) for v in p0], [_r3(v) for v in p1])


def _refractivity_path_cases():
    """Build >= 30 straight-line ECEF path integral cases."""
    cases = []
    std_e0 = 7.5 * 288.15 / 216.7
    surf_std = {"e0_hpa": std_e0, "h0_m": 0.0, "p0_hpa": 1013.25, "t0_k": 288.15}

    def add_path(cid, desc, model, start_ecef, end_ecef, params):
        start_clean = [_r3(v) for v in start_ecef]
        end_clean = [_r3(v) for v in end_ecef]
        res = integrate_refractivity_path(start_clean, end_clean, model, params)
        inp = {"end_ecef_m": end_clean, "start_ecef_m": start_clean}
        inp.update(params)
        cases.append({
            "id": cid,
            "description": desc,
            "model": model,
            "inputs": inp,
            "expected": res["expected"],
            "breakdown": res["breakdown"],
        })
        return start_clean, end_clean

    # 1-6: Ground-to-MEO (20200 km) elevation sweep (zenith, 30, 15, 5, 1, 0 deg) at 45N 0E
    p_ref_meo_5 = None
    for el in (90.0, 30.0, 15.0, 5.0, 1.0, 0.0):
        p0, p1 = _ground_space_endpoints(45.0, 0.0, 0.0, 90.0, el, 20200e3)
        s_c, e_c = add_path(
            "ref_meo_el%g" % el,
            "Reference ground-space (45N 0E, h=0 to 20200 km altitude), elevation %g deg." % el,
            "reference", p0, p1, {"pressure_scale": 1.0},
        )
        if el == 5.0:
            p_ref_meo_5 = (s_c, e_c)

    # 7-12: Ground-to-LEO (550 km) elevation sweep (zenith, 30, 15, 5, 1, 0 deg) at 45N 0E
    for el in (90.0, 30.0, 15.0, 5.0, 1.0, 0.0):
        p0, p1 = _ground_space_endpoints(45.0, 0.0, 0.0, 45.0, el, 550e3)
        add_path(
            "ref_leo_el%g" % el,
            "Reference ground-space (45N 0E, h=0 to 550 km altitude), elevation %g deg." % el,
            "reference", p0, p1, {"pressure_scale": 1.0},
        )

    # 13: Swapped endpoints of ref_meo_el5
    add_path(
        "ref_meo_el5_swapped",
        "Exact endpoints of ref_meo_el5 swapped (space-to-ground symmetry check).",
        "reference", p_ref_meo_5[1], p_ref_meo_5[0], {"pressure_scale": 1.0},
    )

    # 14-16: Latitude/oblateness & pressure_scale variations
    p0, p1 = _ground_space_endpoints(0.0, 30.0, 0.0, 90.0, 5.0, 20200e3)
    add_path("ref_equator_el5", "Equatorial ground-space (0N 30E, 5 deg el to 20200 km).",
             "reference", p0, p1, {"pressure_scale": 1.0})

    p0, p1 = _ground_space_endpoints(75.0, -100.0, 0.0, 180.0, 5.0, 20200e3)
    add_path("ref_arctic_el5", "High-latitude ground-space (75N 100W, 5 deg el to 20200 km).",
             "reference", p0, p1, {"pressure_scale": 1.0})

    p0, p1 = _ground_space_endpoints(45.0, 0.0, 0.0, 90.0, 15.0, 20200e3)
    add_path("ref_meo_el15_pscale095", "Reference ground-space (15 deg el) with pressure_scale = 0.95.",
             "reference", p0, p1, {"pressure_scale": 0.95})

    # 17-19: Air-ground at 10 km altitude (slant, steep, and swapped)
    gnd = geodetic_to_ecef(math.radians(40.0), math.radians(-105.0), 0.0)
    air_slant = geodetic_to_ecef(math.radians(40.4), math.radians(-104.3), 10000.0)
    s_ag, e_ag = add_path(
        "ref_air_ground_10km_slant",
        "Air-to-ground slant path from 10 km altitude to sea-level ground (~74 km horizontal).",
        "reference", air_slant, gnd, {"pressure_scale": 1.0},
    )
    add_path(
        "ref_ground_air_10km_swapped",
        "Exact endpoints of ref_air_ground_10km_slant swapped (ground-to-air).",
        "reference", e_ag, s_ag, {"pressure_scale": 1.0},
    )
    air_overhead = geodetic_to_ecef(math.radians(40.0), math.radians(-105.0), 10000.0)
    add_path(
        "ref_vertical_0_10km",
        "Exact vertical path along WGS84 normal from 0 m to 10 km altitude (40N 105W).",
        "reference", gnd, air_overhead, {"pressure_scale": 1.0},
    )

    # 20-22: Ground-ground chords dipping below WGS84 ellipsoid (60 km and 400 km)
    # 60 km along meridian at 45N: dlat ~ 60000 / 6367449 rad ~ 0.5399 deg -> midpoint h ~ -70.6 m
    gg60_a = geodetic_to_ecef(math.radians(45.0), 0.0, 0.0)
    gg60_b = geodetic_to_ecef(math.radians(45.0 + 0.5399), 0.0, 0.0)
    add_path(
        "ref_ground_ground_60km_dip",
        "60 km sea-level ground-ground chord dipping ~71 m below WGS84 ellipsoid (N clamped to N(0)).",
        "reference", gg60_a, gg60_b, {"pressure_scale": 1.0},
    )
    gg60_elev_a = geodetic_to_ecef(math.radians(45.0), 0.0, 20.0)
    gg60_elev_b = geodetic_to_ecef(math.radians(45.0 + 0.5399), 0.0, 20.0)
    add_path(
        "ref_ground_ground_60km_cross0",
        "60 km ground-ground chord from h=20 m dipping to ~-51 m (crosses sea level h=0 twice).",
        "reference", gg60_elev_a, gg60_elev_b, {"pressure_scale": 1.0},
    )
    # 400 km along meridian at 45N: dlat ~ 3.599 deg -> midpoint h ~ -3138 m
    gg400_a = geodetic_to_ecef(math.radians(43.2), 0.0, 0.0)
    gg400_b = geodetic_to_ecef(math.radians(46.8), 0.0, 0.0)
    add_path(
        "ref_ground_ground_400km_dip",
        "400 km sea-level ground-ground chord dipping ~3.1 km below WGS84 ellipsoid.",
        "reference", gg400_a, gg400_b, {"pressure_scale": 1.0},
    )

    # 22: Air-air at 12 km over 600 km (dips through 11 km tropopause twice to ~4.9 km)
    aa_a = geodetic_to_ecef(math.radians(35.0), math.radians(-3.29), 12000.0)
    aa_b = geodetic_to_ecef(math.radians(35.0), math.radians(3.29), 12000.0)
    add_path(
        "ref_air_air_12km_600km",
        "600 km air-to-air chord at 12 km altitude dipping to ~4.9 km (crosses tropopause twice).",
        "reference", aa_a, aa_b, {"pressure_scale": 1.0},
    )

    # 23-25: Satellite-to-satellite limb paths (two 550 km LEO satellites)
    # Tangent point at 0N 0E, h_tan = 10 km (or 25 km, or 0 m), ray along east direction.
    for cid, h_tan, desc in (
        ("ref_sat_sat_limb_10km", 10000.0, "Satellite-to-satellite 550 km LEO limb path with 10 km tangent altitude (crosses all layers twice)."),
        ("ref_sat_sat_limb_25km", 25000.0, "Satellite-to-satellite 550 km LEO limb path with 25 km stratospheric tangent altitude."),
        ("ref_sat_sat_limb_dip_neg", -500.0, "Satellite-to-satellite 550 km LEO limb path grazing -500 m below ellipsoid (exercises h<0 and all layers twice)."),
    ):
        pt = geodetic_to_ecef(0.0, 0.0, h_tan)
        e_hat, _, _ = _enu_basis(0.0, 0.0)
        e_neg = (-e_hat[0], -e_hat[1], -e_hat[2])
        sat_a = _ray_to_altitude(pt, e_neg, 550e3)
        sat_b = _ray_to_altitude(pt, e_hat, 550e3)
        add_path(cid, desc, "reference", sat_a, sat_b, {"pressure_scale": 1.0})

    # 26-27: Short 100 m path and entirely above-top path
    sh_a = geodetic_to_ecef(math.radians(30.0), math.radians(15.0), 100.0)
    e_hat, _, u_hat = _enu_basis(math.radians(30.0), math.radians(15.0))
    sh_b = _vec_add_scaled(sh_a, e_hat, 100.0)
    add_path(
        "ref_short_100m",
        "Short 100 m horizontal path at 100 m altitude (~30.4 mm excess).",
        "reference", sh_a, sh_b, {"pressure_scale": 1.0},
    )
    hi_a = geodetic_to_ecef(0.0, 0.0, 90000.0)
    hi_b = geodetic_to_ecef(0.0, 0.0, 550000.0)
    add_path(
        "ref_above_top_zero",
        "Vertical segment from 90 km to 550 km (entirely above 86 km top): excess_m = 0.",
        "reference", hi_a, hi_b, {"pressure_scale": 1.0},
    )

    # 28-38: Surface exponential profile path cases
    for el in (90.0, 30.0, 15.0, 5.0, 1.0, 0.0):
        p0, p1 = _ground_space_endpoints(45.0, 0.0, 0.0, 90.0, el, 20200e3)
        add_path(
            "surf_meo_el%g" % el,
            "Surface exponential ground-space (45N 0E, h0=0 to 20200 km), elevation %g deg." % el,
            "surface", p0, p1, surf_std,
        )

    add_path(
        "surf_vertical_0_10km",
        "Surface exponential exact vertical path 0 to 10 km (matches closed-form analytic integral).",
        "surface", gnd, air_overhead, surf_std,
    )
    add_path(
        "surf_short_100m",
        "Surface exponential short 100 m path at 100 m altitude.",
        "surface", sh_a, sh_b, surf_std,
    )
    add_path(
        "surf_ground_ground_60km_dip",
        "Surface exponential 60 km ground-ground chord dipping below ellipsoid.",
        "surface", gg60_a, gg60_b, surf_std,
    )
    p0_elev, p1_elev = _ground_space_endpoints(35.0, -110.0, 1500.0, 180.0, 10.0, 550e3)
    elev_params = {"e0_hpa": 6.0, "h0_m": 1500.0, "p0_hpa": 845.6, "t0_k": 278.4}
    s_el, e_el = add_path(
        "surf_elevated_h0_1500m_el10",
        "Surface exponential from elevated station h0=1500 m, 10 deg el to 550 km.",
        "surface", p0_elev, p1_elev, elev_params,
    )
    add_path(
        "surf_elevated_h0_1500m_swapped",
        "Exact endpoints of surf_elevated_h0_1500m_el10 swapped.",
        "surface", e_el, s_el, elev_params,
    )

    return cases


def _geocentric_ecef(lat_deg, lon_deg, radius_m):
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    cl = math.cos(lat)
    return (radius_m * cl * math.cos(lon), radius_m * cl * math.sin(lon), radius_m * math.sin(lat))


def _ionex_cases(ionex):
    """Build >= 40 IONEX reference cases covering epochs, grid, clamps, and edge geometry."""
    cases = []
    t_ep0 = _epoch_to_unix(IONEX_EPOCHS_UTC[0])  # 2026-01-01 22:00 UT
    t_mid = _epoch_to_unix(IONEX_EPOCHS_UTC[1])  # 2026-01-02 00:00 UT (midnight)
    t_ep2 = _epoch_to_unix(IONEX_EPOCHS_UTC[2])  # 2026-01-02 02:00 UT (EXPONENT -2!)
    t_ep3 = _epoch_to_unix(IONEX_EPOCHS_UTC[3])  # 2026-01-02 04:00 UT (reverted to -1)

    l1 = GPS_L1_HZ
    l2 = 1227.60e6
    l5 = 1176.45e6

    def add(cid, desc, lower_ecef, upper_ecef, unix_ut, freq_hz):
        lo = [_r3(v) for v in lower_ecef]
        hi = [_r3(v) for v in upper_ecef]
        res = ionex_delay(ionex, lo, hi, float(unix_ut), float(freq_hz))
        cases.append({
            "id": cid,
            "description": desc,
            "inputs": {
                "carrier_hz": float(freq_hz),
                "lower_ecef_m": lo,
                "unix_seconds_ut": float(unix_ut),
                "upper_ecef_m": hi,
            },
            "expected": res["expected"],
            "breakdown": res["breakdown"],
        })
        return lo, hi

    def radial_pair(lat_deg, lon_deg, r_lo_m=6371000.0, r_hi_m=26571000.0):
        return _geocentric_ecef(lat_deg, lon_deg, r_lo_m), _geocentric_ecef(lat_deg, lon_deg, r_hi_m)

    # 1-4: Exact map epochs (22:00, 00:00 midnight, 02:00 EXPONENT -2, 04:00 reverted -1)
    # Using geocentric radial ray right through grid node (25N, -20W) -> mapping = 1.0, exact grid value!
    p_lo, p_hi = radial_pair(25.0, -20.0)
    add("epoch0_exact_grid_node", "Exact map 1 epoch (22:00 UT), radial through grid node (25N, -20W), mapping=1.",
        p_lo, p_hi, t_ep0, l1)
    add("epoch1_midnight_grid_node", "Exact map 2 epoch (00:00 UT midnight), radial through grid node (25N, -20W).",
        p_lo, p_hi, t_mid, l1)
    add("epoch2_exp_m2_grid_node", "Exact map 3 epoch (02:00 UT, EXPONENT -2), radial through (25N, -20W).",
        p_lo, p_hi, t_ep2, l1)
    add("epoch3_reverted_exp_m1", "Exact map 4 epoch (04:00 UT, EXPONENT set back to -1), radial through (25N, -20W).",
        p_lo, p_hi, t_ep3, l1)

    # 5-8: Additional exact grid nodes at other epochs & hemispheres
    for cid, lat_d, lon_d, t_u, desc in (
        ("grid_node_south_west", -35.0, -120.0, t_mid, "Exact grid node (-35S, -120W) at UTC midnight."),
        ("grid_node_eq_prime", 5.0, 0.0, t_ep2, "Exact grid node (5N, 0E) at map 3 (EXPONENT -2)."),
        ("grid_node_neg_edge_lat", -85.0, 60.0, t_ep0, "Exact southern edge row (-85S, 60E) at map 1."),
        ("grid_node_pos_edge_lat", 85.0, -40.0, t_ep3, "Exact northern edge row (+85N, -40W) at map 4."),
    ):
        a, b = radial_pair(lat_d, lon_d)
        add(cid, desc, a, b, t_u, l1)

    # 9-16: Time interpolation across all three intervals (including midnight crossing and EXPONENT -2 blend)
    for cid, dt_s, lat_d, lon_d, desc in (
        ("interp_pre_midnight_2300", 3600.0, 25.0, 10.0, "Midpoint 23:00 UT between maps 1 and 2 (Sun-fixed rotation +15/-15 deg)."),
        ("interp_near_midnight_2350", 6600.0, 15.0, -30.0, "23:50 UT just before midnight."),
        ("interp_post_midnight_0015", 8100.0, -12.0, 48.0, "00:15 UT just after midnight (maps 2 & 3, blending EXPONENT -1 and -2)."),
        ("interp_0100_half", 10800.0, 32.0, -77.0, "01:00 UT midpoint between map 2 (-1) and map 3 (-2)."),
        ("interp_0145_near_m3", 13500.0, -28.0, 132.0, "01:45 UT weighted 75% toward map 3 (EXPONENT -2)."),
        ("interp_0230_m3_m4", 16200.0, 48.0, -105.0, "02:30 UT blending map 3 (-2) and map 4 (-1)."),
        ("interp_0300_half_m3_m4", 18000.0, -5.0, -155.0, "03:00 UT midpoint between map 3 (-2) and map 4 (-1)."),
        ("interp_0355_near_end", 21300.0, 62.0, 95.0, "03:55 UT near end of IONEX span."),
    ):
        a, b = radial_pair(lat_d, lon_d)
        add(cid, desc, a, b, t_ep0 + dt_s, l1)

    # 17-22: Date line (+-180 deg) exact & wrapped by Sun-fixed rotation
    a, b = radial_pair(20.0, 180.0)
    add("dateline_exact_180_ep0", "Pierce at exact +180 deg longitude at map 1 epoch (lon -180 == +180).",
        a, b, t_ep0, l1)
    a, b = radial_pair(20.0, -180.0)
    add("dateline_exact_m180_ep0", "Pierce at exact -180 deg longitude at map 1 epoch (matches +180).",
        a, b, t_ep0, l1)
    a, b = radial_pair(18.0, 179.0)
    add("dateline_east_179_rot", "Pierce at +179E at 23:00 UT: +15 deg rotation wraps across date line to -166W.",
        a, b, t_ep0 + 3600.0, l1)
    a, b = radial_pair(-22.0, -178.5)
    add("dateline_west_m178_rot", "Pierce at -178.5W at 01:00 UT: -15 deg rotation wraps across date line to +166.5E.",
        a, b, t_mid + 3600.0, l1)
    a, b = radial_pair(0.0, 172.0)
    add("dateline_172_rot_cross", "Pierce at +172E at 03:00 UT: map 3 rotated lon +187 wraps to -173W.",
        a, b, t_ep2 + 3600.0, l1)
    a, b = radial_pair(-40.0, -170.0)
    add("dateline_m170_rot_cross", "Pierce at -170W at 22:40 UT: map 2 rotated lon -190 wraps to +170E.",
        a, b, t_ep0 + 2400.0, l1)

    # 23-28: High latitudes (inside grid and clamped beyond +-85 deg)
    a, b = radial_pair(80.0, 40.0)
    add("highlat_80n_inside", "80N inside grid (interpolates between 85N and 75N).",
        a, b, t_mid + 1800.0, l1)
    a, b = radial_pair(88.0, 40.0)
    add("highlat_88n_clamped", "88N beyond +85N grid edge: latitude clamped to 85N row.",
        a, b, t_mid + 1800.0, l1)
    a, b = radial_pair(85.0, 40.0)
    add("highlat_85n_edge_ref", "85N edge row at same lon/time as highlat_88n_clamped (identical VTEC).",
        a, b, t_mid + 1800.0, l1)
    a, b = radial_pair(-88.5, -110.0)
    add("highlat_88s_clamped", "88.5S beyond -85S grid edge: latitude clamped to -85S row.",
        a, b, t_ep2 + 2700.0, l1)
    a, b = radial_pair(90.0, 0.0)
    add("highlat_north_pole", "Exact North Pole (+90N): clamped to +85N row.",
        a, b, t_mid, l1)
    a, b = radial_pair(-90.0, 0.0)
    add("highlat_south_pole", "Exact South Pole (-90S): clamped to -85S row.",
        a, b, t_ep2, l1)

    # 29-35: Slant paths (WGS84 ground stations to MEO/LEO at various elevations, plus reversed endpoints)
    slant_pair_save = None
    for cid, lat_d, lon_d, az_d, el_d, alt_m, t_u, desc in (
        ("slant_geodetic_zenith", 45.0, 10.0, 0.0, 90.0, 20200e3, t_mid + 1800.0,
         "WGS84 geodetic zenith at 45N (slight oblateness difference from geocentric radial)."),
        ("slant_45deg_meo", 40.0, -75.0, 135.0, 45.0, 20200e3, t_ep0 + 5400.0,
         "45 deg elevation ground-to-MEO slant path from 40N 75W."),
        ("slant_15deg_meo", 35.0, 139.0, 210.0, 15.0, 20200e3, t_mid + 4500.0,
         "15 deg elevation ground-to-MEO slant path from Tokyo."),
        ("slant_5deg_meo", -33.8, 151.2, 30.0, 5.0, 20200e3, t_ep2 + 1200.0,
         "5 deg low-elevation ground-to-MEO slant path from Sydney (mapping ~ 2.9)."),
        ("slant_0deg_horizon", 52.0, 4.5, 270.0, 0.0, 20200e3, t_ep0 + 3000.0,
         "0 deg horizon grazing ray from 52N 4.5E to 20200 km (mapping ~ 2.97)."),
        ("slant_leo_550km_el20", 25.0, -80.0, 60.0, 20.0, 550e3, t_mid + 5000.0,
         "20 deg elevation ground-to-LEO (550 km, above 450 km shell)."),
    ):
        p0, p1 = _ground_space_endpoints(lat_d, lon_d, 0.0, az_d, el_d, alt_m)
        lo_c, hi_c = add(cid, desc, p0, p1, t_u, l1)
        if cid == "slant_15deg_meo":
            slant_pair_save = (lo_c, hi_c, t_u)

    add("slant_15deg_reversed", "Reversed endpoint order of slant_15deg_meo (upper inside, lower outside): identical outputs.",
        slant_pair_save[1], slant_pair_save[0], slant_pair_save[2], l1)

    # 36-39: Airborne & sub-shell receivers (10 km, 15 km, 35 km balloon, 400 km LEO below shell)
    for cid, lat_d, lon_d, h0_m, el_d, alt_m, t_u, desc in (
        ("air_10km_el30", 48.0, 2.0, 10000.0, 30.0, 20200e3, t_mid + 2400.0,
         "Airborne receiver at 10 km altitude looking at 30 deg el to MEO."),
        ("air_12km_el5", -20.0, -45.0, 12000.0, 5.0, 20200e3, t_ep2 + 3600.0,
         "Airborne receiver at 12 km altitude looking at 5 deg el to MEO."),
        ("balloon_35km_el10", 60.0, 25.0, 35000.0, 10.0, 550e3, t_ep0 + 4800.0,
         "Stratospheric balloon at 35 km altitude to 550 km LEO at 10 deg el."),
        ("leo_400km_to_meo", 10.0, 100.0, 400000.0, 20.0, 20200e3, t_mid + 6000.0,
         "400 km LEO (inside 450 km shell) to 20200 km MEO (outside shell)."),
    ):
        p0, p1 = _ground_space_endpoints(lat_d, lon_d, h0_m, 110.0, el_d, alt_m)
        add(cid, desc, p0, p1, t_u, l1)

    # 40-42: Frequency scaling cases (L2, L5, VHF)
    p0, p1 = _ground_space_endpoints(40.0, -75.0, 0.0, 135.0, 45.0, 20200e3)
    add("freq_l2_slant45", "Same geometry/time as slant_45deg_meo at GPS L2 (1227.60 MHz).",
        p0, p1, t_ep0 + 5400.0, l2)
    add("freq_l5_slant45", "Same geometry/time as slant_45deg_meo at GPS L5 (1176.45 MHz).",
        p0, p1, t_ep0 + 5400.0, l5)
    add("freq_vhf_radial", "VHF (150 MHz) radial link at (25N, 10E), 23:00 UT.",
        *radial_pair(25.0, 10.0), t_ep0 + 3600.0, 150.0e6)

    # 43-48: Invalid shell-crossing cases (all zero when not exactly one end lies beyond R_shell)
    # 43: Satellite-to-satellite limb path dipping through the 450 km shell (both ends outside shell!)
    pt_limb = _geocentric_ecef(0.0, 20.0, 6371000.0 + 200000.0)
    e_hat, _, _ = _enu_basis(0.0, math.radians(20.0))
    e_neg = (-e_hat[0], -e_hat[1], -e_hat[2])
    sat_l1 = _ray_to_altitude(pt_limb, e_neg, 550e3)
    sat_l2 = _ray_to_altitude(pt_limb, e_hat, 550e3)
    add("limb_both_outside_crosses_twice",
        "LEO-to-LEO limb path (550 km to 550 km) dipping to 200 km: both ends > R_shell, all zero.",
        sat_l1, sat_l2, t_mid + 1800.0, l1)

    # 44: Both ends above shell without dipping below shell (550 km to 20200 km)
    s_above1 = _geocentric_ecef(30.0, 50.0, 6371000.0 + 550000.0)
    s_above2 = _geocentric_ecef(30.0, 50.0, 6371000.0 + 20200000.0)
    add("both_above_shell_zero",
        "Both ends above 450 km shell (550 km to 20200 km): all zero.",
        s_above1, s_above2, t_mid, l1)

    # 45: Below-shell ground-to-ground
    g1 = geodetic_to_ecef(math.radians(40.0), math.radians(-105.0), 0.0)
    g2 = geodetic_to_ecef(math.radians(41.0), math.radians(-104.0), 500.0)
    add("below_shell_ground_ground",
        "Ground-to-ground path (both ends < R_shell): all zero.",
        g1, g2, t_mid, l1)

    # 46: Below-shell ground-to-air (12 km)
    air12 = geodetic_to_ecef(math.radians(40.5), math.radians(-104.5), 12000.0)
    add("below_shell_ground_air",
        "Ground-to-air (12 km) path (both ends < R_shell): all zero.",
        g1, air12, t_mid, l1)

    # 47: Below-shell ground-to-LEO at 400 km (still inside 450 km shell)
    leo400 = _geocentric_ecef(40.0, -105.0, 6371000.0 + 400000.0)
    add("below_shell_ground_leo400",
        "Ground-to-400 km LEO (both ends below 450 km shell): all zero.",
        g1, leo400, t_mid, l1)

    # 48: Below-shell air-to-air at 12 km over 600 km
    aa1 = geodetic_to_ecef(math.radians(35.0), math.radians(-3.0), 12000.0)
    aa2 = geodetic_to_ecef(math.radians(35.0), math.radians(3.0), 12000.0)
    add("below_shell_air_air",
        "600 km air-to-air path at 12 km (both ends < R_shell): all zero.",
        aa1, aa2, t_ep2 + 1000.0, l1)

    return cases


# --------------------------------------------------------------------------
# Output, generation and check CLI
# --------------------------------------------------------------------------


def dumps(obj):
    """Deterministic JSON: sorted keys, shortest round-trip floats (repr), LF."""
    return json.dumps(obj, indent=1, sort_keys=True, ensure_ascii=True, allow_nan=False) + "\n"


def _common_constants():
    return {
        "c_m_s": SPEED_OF_LIGHT_M_S,
        "wgs84_a_m": WGS84_A_M,
        "wgs84_f": WGS84_F,
    }


def generate(out_dir):
    """Write all atmospheric reference JSON files, synthetic.ionex and index.json."""
    os.makedirs(out_dir, exist_ok=True)

    ionex_text = generate_synthetic_ionex()
    ionex_parsed = parse_ionex(ionex_text)

    klob = _klobuchar_cases()
    saas = _saastamoinen_cases()
    sat = _saturation_cases()
    ref_prof = _refractivity_profile_cases()
    ref_path = _refractivity_path_cases()
    ionex_cases = _ionex_cases(ionex_parsed)

    assert len(klob) >= 40
    assert len(saas) >= 40
    assert len(sat) >= 12
    assert len(ref_path) >= 30
    assert len(ionex_cases) >= 40

    documents = {
        "klobuchar.json": {
            "cases": klob,
            "constants": dict(_common_constants(), gps_l1_hz=GPS_L1_HZ),
            "method": (
                "IS-GPS-200 Section 20.3.3.5.2.5 / Fig. 20-4: phi_i clamped +-0.416 sc, "
                "phi_m = phi_i + 0.064 cos((lam_i - 1.617) pi), local time wrapped to [0,86400), "
                "PER >= 72000 s, AMP >= 0 s, day branch when |x| < 1.57 else 5 ns * F, "
                "el < 0 evaluated at 0, scaled by (1575.42e6 / carrier_hz)^2."
            ),
            "schema_version": SCHEMA_VERSION,
            "source": "IS-GPS-200N Section 20.3.3.5.2.5 (Figure 20-4)",
        },
        "saastamoinen.json": {
            "cases": saas,
            "constants": _common_constants(),
            "method": (
                "Saastamoinen (1972) / Davis et al. (1985) ZHD & ZWD; Niell (1996) Table 3 "
                "hydrostatic (with height correction) and wet continued-fraction mapping functions, "
                "linear in |lat| clamped to [15, 75] deg, southern hemisphere +0.5 yr phase shift; "
                "cosecant mapping (zhd + zwd) / sin(el)."
            ),
            "schema_version": SCHEMA_VERSION,
            "source": "Saastamoinen (1972); Davis et al. (1985); Niell (1996) Table 3",
        },
        "saturation.json": {
            "cases": sat,
            "constants": _common_constants(),
            "method": (
                "ITU-R P.453-14 Annex 1 Section 2 water saturation vapour pressure: "
                "EF = 1 + 1e-4[7.2 + P(0.0320 + 5.9e-6 t^2)], "
                "e_s = EF * 6.1121 * exp((18.678 - t/234.5) * t / (t + 257.14))."
            ),
            "schema_version": SCHEMA_VERSION,
            "source": "ITU-R P.453-14 (08/2019), Annex 1 Section 2, Eqs. (9)-(11)",
        },
        "refractivity.json": {
            "constants": dict(
                _common_constants(),
                p835_g_const=P835_G_CONST,
                p835_re_km=P835_RE_KM,
                p835_top_m=P835_TOP_M,
                surface_gm_m_s2=SURFACE_GM_M_S2,
                surface_rd_m2_s2_k=SURFACE_RD_M2_S2_K,
                surface_top_m=SURFACE_TOP_M,
                surface_wet_scale_m=SURFACE_WET_SCALE_M,
            ),
            "method": (
                "Two N(h) profiles (h<0 uses N(0), zero at and above top): ITU-R P.835-7 mean annual "
                "global atmosphere (34.163 pressure constant, total pressure scaled by pressure_scale, "
                "vapour 7.5 exp(-h/2km) g/m^3 without mixing-ratio floor, top 86 km) and two-scale "
                "surface exponential (top 100 km). Straight-line WGS84 ECEF path integral via exact "
                "tangent/layer/sea-level breakpoints and adaptive Simpson quadrature converged <= 1e-8 m."
            ),
            "path": ref_path,
            "profile": ref_prof,
            "schema_version": SCHEMA_VERSION,
            "source": "ITU-R P.835-7 (08/2024) Annex 1 Section 1.1; ITU-R P.453-14 Eq. (2)",
        },
        "ionex.json": {
            "cases": ionex_cases,
            "constants": dict(
                _common_constants(),
                base_radius_km=IONEX_BASE_RADIUS_KM,
                iono_k_tecu=IONO_K_TECU,
                shell_height_km=IONEX_SHELL_HEIGHT_KM,
                shell_radius_m=IONEX_SHELL_RADIUS_M,
            ),
            "ionex_file": "synthetic.ionex",
            "method": (
                "IONEX 1.0 single-layer sphere (R = 6371 + 450 km), pierce = straight ECEF segment "
                "intersection (all zero unless exactly one endpoint has r > R), COSZ mapping = 1/|cos|, "
                "Method 3 linear time interpolation of Sun-fixed rotated maps, bilinear spatial "
                "interpolation (lat clamped to [-85, 85], lon wrapped), delay = 40.3e16 * STEC / (c f^2)."
            ),
            "schema_version": SCHEMA_VERSION,
            "source": "Schaer, Gurtner & Feltens (1998), IONEX Version 1.0",
        },
    }

    written = []
    # Write synthetic.ionex
    ionex_bytes = ionex_text.encode("ascii")
    with open(os.path.join(out_dir, "synthetic.ionex"), "wb") as f:
        f.write(ionex_bytes)
    written.append({
        "file": "synthetic.ionex",
        "maps": len(ionex_parsed["maps"]),
        "sha256": hashlib.sha256(ionex_bytes).hexdigest(),
    })

    for name in sorted(documents.keys()):
        doc = documents[name]
        # Verify unique IDs within each case list.
        for key in ("cases", "profile", "path"):
            if key in doc:
                ids = [c["id"] for c in doc[key]]
                if len(set(ids)) != len(ids):
                    raise AssertionError("duplicate case id in %s[%s]" % (name, key))
        raw = dumps(doc).encode("ascii")
        with open(os.path.join(out_dir, name), "wb") as f:
            f.write(raw)
        entry = {"file": name, "sha256": hashlib.sha256(raw).hexdigest()}
        if "cases" in doc:
            entry["cases"] = len(doc["cases"])
        else:
            entry["path_cases"] = len(doc["path"])
            entry["profile_cases"] = len(doc["profile"])
        written.append(entry)

    index_doc = {
        "files": sorted(written, key=lambda e: e["file"]),
        "generator": "tests/reference/atmosphere_reference.py",
        "regenerate": "python3 -I tests/reference/atmosphere_reference.py generate --out tests/reference/atmosphere",
        "schema_version": SCHEMA_VERSION,
    }
    with open(os.path.join(out_dir, "index.json"), "wb") as f:
        f.write(dumps(index_doc).encode("ascii"))

    return index_doc


def compare_dirs(checked_in_dir, generated_dir):
    """Return a list of differences between checked-in and generated directories.

    Ignores hand-written documentation listed in NON_GENERATED_FILES.
    """
    diffs = []
    na = sorted(f for f in os.listdir(checked_in_dir) if f not in NON_GENERATED_FILES)
    nb = sorted(f for f in os.listdir(generated_dir) if f not in NON_GENERATED_FILES)
    if na != nb:
        diffs.append("file sets differ: %s" % sorted(set(na) ^ set(nb)))
    for name in sorted(set(na) & set(nb)):
        with open(os.path.join(checked_in_dir, name), "rb") as fa, open(os.path.join(generated_dir, name), "rb") as fb:
            if fa.read() != fb.read():
                diffs.append("%s differs" % name)
    return diffs


def main(argv=None):
    here = os.path.dirname(os.path.abspath(__file__))
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("generate", help="write atmospheric fixtures and synthetic.ionex into a directory")
    g.add_argument("--out", required=True)
    c = sub.add_parser("check", help="regenerate into a temporary directory and compare with checked-in fixtures")
    c.add_argument("--fixtures", default=os.path.join(here, FIXTURE_DIR))
    args = parser.parse_args(argv)

    if args.cmd == "generate":
        idx = generate(args.out)
        for e in idx["files"]:
            counts = (
                "%d cases" % e["cases"]
                if "cases" in e
                else (
                    "%d maps" % e["maps"]
                    if "maps" in e
                    else "%d profile, %d path" % (e["profile_cases"], e["path_cases"])
                )
            )
            print("%-20s  %-22s  sha256=%s" % (e["file"], counts, e["sha256"][:16]))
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
