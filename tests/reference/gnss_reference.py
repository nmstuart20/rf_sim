#!/usr/bin/env python3
"""Independent Python reference for GPS broadcast orbit, clock and LNAV encoding.

Implements GPS L1 C/A broadcast ephemeris, SV clock, and Legacy Navigation
(LNAV) 300-bit subframe encoding directly from IS-GPS-200N (01-AUG-2022), using
only the Python 3.9 standard library (offline, runnable with ``python3 -I``).

Authoritative IS-GPS-200N citations for every constant and algorithm:

A. Physical and geodetic constants:
   - mu = 3.986005e14 m^3/s^2: Section 20.3.3.3.3.1 (p. 98), Table 20-IV
     sheet 1 (p. 106).
   - OMEGA_DOT_E = 7.2921151467e-5 rad/s: Table 20-IV sheet 1 (p. 106).
   - ICD_PI = 3.1415926535898: Section 20.3.3.4.3.2 (p. 109) (exact value used
     in ephemeris curve fit to convert semi-circles <-> radians).
   - c = 2.99792458e8 m/s: Section 20.3.3.3.3.1 (p. 98), Section 20.3.4.3
     (p. 133).
   - F = -4.442807633e-10 s/sqrt(m): Section 20.3.3.3.3.1 (p. 98) relativistic
     clock correction constant (-2 * sqrt(mu) / c^2 printed to 10 digits).
   - R_E = 6378137.0 m, J_2 = 0.0010826262: Table 20-IV sheet 4 (p. 109).
   - GPS week = 604800 s, half-week = 302400 s, epoch 1980-01-06 00:00:00 GPS:
     Section 3.3.4 (pp. 37-38), Table 20-IV footnote * (p. 106),
     Section 20.3.3.3.3.1 (p. 99).

B. Broadcast ephemeris, velocity, acceleration and SV clock (`orbit.json`):
   - Parameter bit widths, signedness, LSB scale factors, and valid ranges:
     Table 20-I (p. 97), Section 20.3.3.3.1.3 (p. 94, URA index),
     Table 20-III (p. 105), Section 20.3.3.4.2 (p. 104),
     Section 20.3.3.4.3.1 (p. 105, fit interval flag).
   - SV ECEF antenna phase center position: Table 20-IV sheets 1-2 (pp. 106-107)
     with week-crossover wrapping of t_k = t - t_oe into [-302400, +302400] s.
   - SV ECEF velocity: Table 20-IV sheet 3 (p. 108).
   - SV ECEF acceleration (ICD gravity + J2 + rotating-frame model):
     Table 20-IV sheet 4 (p. 109).
   - SV ECEF acceleration (`accel_deriv`): exact time derivative d(velocity)/dt
     of the Table 20-IV sheet 3 velocity evaluated via an 8th-order central
     finite difference in 50-digit decimal arithmetic (achieved accuracy
     < 1e-40 m/s^2 before rounding to IEEE-754 float64 at <= 0.5 ULP).
   - SV clock offset (without T_GD) and clock rate: Section 20.3.3.3.3.1
     (pp. 98-99), with week-crossover wrapping of (t - t_oc). T_GD sign
     convention for single-frequency L1 C/A is Section 20.3.3.3.3.2 (p. 100);
     `dtsv_s` excludes T_GD and `tgd_s` is reported separately.

C. LNAV 300-bit subframe encoding (`lnav.json`):
   - Frame, subframe and 25-page structure, week-start reset:
     Section 20.3.2 (p. 79), Section 20.3.4.1 (p. 133), Section 3.3.4 and
     Figure 3-16 (pp. 38-39).
   - TLM and HOW words (Words 1-2): Sections 20.3.3.1-20.3.3.2 (pp. 90-92),
     Figure 20-2 (p. 92).
   - Subframes 1, 2, 3 bit layouts: Figure 20-1 sheets 1-3 (pp. 80-82),
     Sections 20.3.3.3-20.3.3.4 (pp. 92-112), Tables 20-I & 20-III.
     AODO = 31 (27900 s = invalid NMCT) per Section 20.3.3.4.4 (p. 111).
   - Subframes 4 and 5 bit layouts and page IDs: Figure 20-1 sheets 4-11
     (pp. 83-90), Section 20.3.3.5.1 (pp. 112-124), Table 20-V (p. 114),
     Table 20-VI (p. 115), Table 20-IX (p. 121, UTC), Table 20-X (p. 122,
     ionosphere), Section 20.3.3.5.1.2 (dummy SV), Section 20.3.3.5.1.3-5
     (Page 25 health & SV config), Section 20.3.3.5.1.8 (Page 17 ASCII),
     Section 20.3.3.5.1.9 (Page 13 NMCT).
   - (32, 26) Hamming parity and Words 2 & 10 non-information `t` bits:
     Section 20.3.5 (pp. 138-140), Table 20-XIV (p. 139), Figure 20-5 (p. 140).

Usage (offline, stdlib only, Python 3.9+):

    python3 -I tests/reference/gnss_reference.py generate \\
        --rinex2 examples/gnss/brdc1800_24n_subset.24n \\
        --rinex3 examples/gnss/BRDC00IGS_R_20241800000_01D_MN_subset.rnx \\
        --out tests/reference/gnss
    python3 -I tests/reference/gnss_reference.py check
"""

import argparse
from datetime import datetime, timezone
from decimal import Context, Decimal, ROUND_HALF_EVEN, localcontext
import hashlib
import json
import math
import os
import sys
import tempfile

# --------------------------------------------------------------------------
# Authoritative IS-GPS-200N constants
# --------------------------------------------------------------------------

#: WGS 84 Earth's gravitational constant for GPS user (m^3/s^2), Table 20-IV sh. 1.
MU_M3_S2 = 3.986005e14
DEC_MU = Decimal("3.986005e14")

#: WGS 84 Earth's rotation rate (rad/s), Table 20-IV sh. 1.
OMEGA_E_RAD_S = 7.2921151467e-5
DEC_OMEGA_E = Decimal("7.2921151467e-5")

#: ICD pi constant for semi-circles <-> radians conversion, Section 20.3.3.4.3.2.
ICD_PI = 3.1415926535898
DEC_ICD_PI = Decimal("3.1415926535898")

#: WGS 84 speed of light (m/s), Section 20.3.4.3.
SPEED_OF_LIGHT_M_S = 299792458.0
DEC_C = Decimal("299792458")

#: Relativistic clock correction constant (s/sqrt(m)), Section 20.3.3.3.3.1.
F_REL_S_SQRT_M = -4.442807633e-10
DEC_F_REL = Decimal("-4.442807633e-10")

#: WGS 84 Earth equatorial radius (m) and oblate gravity J2, Table 20-IV sh. 4.
RE_M = 6378137.0
DEC_RE = Decimal("6378137.0")
J2_OBLATE = 0.0010826262
DEC_J2 = Decimal("0.0010826262")

#: GPS time constants, Section 3.3.4.
SECONDS_PER_WEEK = 604800
HALF_WEEK_S = 302400
GPS_EPOCH_UTC = datetime(1980, 1, 6, 0, 0, 0, tzinfo=timezone.utc)

#: LNAV timing constants, Section 20.3.2 & Figure 3-16.
SUBFRAME_DURATION_S = 6
FRAME_DURATION_S = 30
PAGES_PER_CYCLE = 25
CYCLE_DURATION_S = FRAME_DURATION_S * PAGES_PER_CYCLE  # 750 s
HOW_TOW_MODULO = SECONDS_PER_WEEK // SUBFRAME_DURATION_S  # 100800

#: TLM preamble 10001011 (0x8B), Section 20.3.3.1 & Figure 20-2.
TLM_PREAMBLE = 0x8B

#: Data ID 2 (binary 01) for Appendix II LNAV, Section 20.3.3.5.1.1.
LNAV_DATA_ID = 0b01

#: AODO invalid NMCT value (31 * 900 = 27900 s), Section 20.3.3.4.4.
AODO_NMCT_INVALID = 31

#: Evaluation offsets dt = t - toe (seconds) for orbit.json.
ORBIT_DT_OFFSETS_S = (-7200.0, -5400.123456, -1800.0, 0.0, 1234.567, 7200.0)

#: PRNs included for SF1-3 in lnav.json.
LNAV_EPHEMERIS_PRNS = (5, 13, 17, 30)

#: PRN and master-frame start (week, tow_s) for the 25-page SF4/5 cycle in lnav.json.
#: 468000 s = 624 * 750 s (exact start of Page 1 in week 2320).
LNAV_CYCLE_PRN = 5
LNAV_CYCLE_WEEK = 2320
LNAV_CYCLE_START_TOW_S = 468000

#: Default GPS-UTC leap seconds (RINEX 2 subset has no LEAP SECONDS header).
DEFAULT_DT_LS = 18

#: Fixture schema version and layout conventions (matching atmosphere_reference.py).
SCHEMA_VERSION = 1
FIXTURE_DIR = "gnss"
DEFAULT_RINEX2_NAME = "brdc1800_24n_subset.24n"
DEFAULT_RINEX3_NAME = "BRDC00IGS_R_20241800000_01D_MN_subset.rnx"
NON_GENERATED_FILES = frozenset({"README.md"})

#: Working decimal precision (50 significant digits) for exact orbit & derivative evaluation.
DECIMAL_PREC = 50


class ReferenceError(ValueError):
    """Invalid input, out-of-range field, or malformed RINEX record."""


def _clean_zero(v):
    """Normalize -0.0 to 0.0 so JSON output never emits negative zero."""
    return 0.0 if v == 0.0 else float(v)


def _default_rinex_path(here, filename):
    """Resolve default RINEX path: ../../examples/gnss/<file>, else ./<file>."""
    repo_path = os.path.normpath(os.path.join(here, "..", "..", "examples", "gnss", filename))
    local_path = os.path.join(here, filename)
    if os.path.exists(repo_path):
        return repo_path
    if os.path.exists(local_path):
        return local_path
    return repo_path


# --------------------------------------------------------------------------
# High-precision (50-digit) Decimal transcendental functions
# --------------------------------------------------------------------------


def _compute_dec_pi(prec=60):
    """Compute mathematical pi to `prec` decimal digits using Machin's formula."""
    with localcontext() as ctx:
        ctx.prec = prec + 10

        def atan_inv(n):
            inv = Decimal(1) / Decimal(n)
            inv2 = inv * inv
            term = inv
            total = term
            k = 1
            while True:
                term = -term * inv2
                nxt = total + term / (2 * k + 1)
                if nxt == total:
                    break
                total = nxt
                k += 1
            return total

        pi_val = Decimal(4) * (Decimal(4) * atan_inv(5) - atan_inv(239))
    with localcontext() as ctx:
        ctx.prec = prec
        return +pi_val


#: Mathematical pi (distinct from ICD_PI = 3.1415926535898 used for semi-circle scaling)
#: for exact trigonometric argument reduction in 50-digit Decimal arithmetic.
DEC_MATH_PI = _compute_dec_pi(60)
DEC_HALF_PI = DEC_MATH_PI / Decimal(2)


def _dec_sin_cos(x):
    """Compute (sin(x), cos(x)) to active Decimal context precision (~50 digits)."""
    k = int((x / DEC_HALF_PI).to_integral_value(rounding=ROUND_HALF_EVEN))
    r = x - Decimal(k) * DEC_HALF_PI
    r2 = r * r

    s_term = r
    s = s_term
    n = 1
    while True:
        s_term = -s_term * r2 / Decimal((2 * n) * (2 * n + 1))
        ns = s + s_term
        if ns == s:
            break
        s = ns
        n += 1

    c_term = Decimal(1)
    c = c_term
    n = 1
    while True:
        c_term = -c_term * r2 / Decimal((2 * n - 1) * (2 * n))
        nc = c + c_term
        if nc == c:
            break
        c = nc
        n += 1

    q = k % 4
    if q == 0:
        return s, c
    if q == 1:
        return c, -s
    if q == 2:
        return -s, -c
    return -c, s


def _dec_atan(z):
    """Compute atan(z) to active Decimal context precision via half-angle reduction."""
    if z == 0:
        return Decimal(0)
    neg = z < 0
    if neg:
        z = -z
    inv = z > 1
    if inv:
        z = Decimal(1) / z
    scale = 1
    for _ in range(4):
        z = z / (Decimal(1) + (Decimal(1) + z * z).sqrt())
        scale *= 2
    z2 = z * z
    term = z
    total = term
    k = 1
    while True:
        term = -term * z2
        nxt = total + term / Decimal(2 * k + 1)
        if nxt == total:
            break
        total = nxt
        k += 1
    res = total * Decimal(scale)
    if inv:
        res = DEC_HALF_PI - res
    return -res if neg else res


def _dec_atan2(y, x):
    """Compute atan2(y, x) in (-pi, pi] to active Decimal context precision."""
    if x > 0:
        return _dec_atan(y / x)
    if x < 0:
        return _dec_atan(y / x) + (DEC_MATH_PI if y >= 0 else -DEC_MATH_PI)
    if y > 0:
        return DEC_HALF_PI
    if y < 0:
        return -DEC_HALF_PI
    return Decimal(0)


# --------------------------------------------------------------------------
# Parameter quantisation, range checking, and dequantisation
# --------------------------------------------------------------------------

#: Precomputed exact Decimal powers of 2 for all ICD LSB scale exponents.
_DEC_POW2 = {
    exp: (Decimal(2) ** exp if exp >= 0 else Decimal(1) / Decimal(1 << (-exp)))
    for exp in (-55, -50, -43, -33, -31, -30, -29, -27, -24, -19, -5, 0, 4, 11, 12, 14, 16)
}


def _check_int_range(name, raw, bits, signed, min_val=None, max_val=None):
    """Verify integer `raw` fits in `bits` (signed/unsigned) and optional valid range."""
    if not isinstance(raw, int) or isinstance(raw, bool):
        raise ReferenceError("%s: expected integer raw value, got %r" % (name, raw))
    lo = -(1 << (bits - 1)) if signed else 0
    hi = (1 << (bits - 1)) - 1 if signed else (1 << bits) - 1
    if min_val is not None and min_val > lo:
        lo = min_val
    if max_val is not None and max_val < hi:
        hi = max_val
    if raw < lo or raw > hi:
        raise ReferenceError("%s: raw value %d outside allowed range [%d, %d]" % (name, raw, lo, hi))
    return raw


def quantise_param(name, value_dec, lsb_exp, bits, signed, is_angle=False, min_raw=None, max_raw=None):
    """Quantise a RINEX Decimal value to its ICD integer: raw = round(value / LSB).

    Angular parameters are first divided by ICD_PI = 3.1415926535898 per
    IS-GPS-200N Section 20.3.3.4.3.2. Out-of-range raw integers raise ReferenceError.
    """
    with localcontext() as ctx:
        ctx.prec = DECIMAL_PREC
        val = value_dec if isinstance(value_dec, Decimal) else Decimal(str(value_dec))
        if is_angle:
            val = val / DEC_ICD_PI
        scaled = val / _DEC_POW2[lsb_exp]
        raw = int(scaled.to_integral_value(rounding=ROUND_HALF_EVEN))
    return _check_int_range(name, raw, bits, signed, min_val=min_raw, max_val=max_raw)


def ura_meters_to_index(ura_m):
    """Map RINEX SV accuracy (meters) to IS-GPS-200N 4-bit URA index N (0..15).

    IS-GPS-200N Section 20.3.3.3.1.3 (p. 94):
        N = 0:  0.00 < URA <= 2.40
        N = 1:  2.40 < URA <= 3.40
        ...
        N = 14: 3072.00 < URA <= 6144.00
        N = 15: 6144.00 < URA (or no accuracy prediction)
    """
    val = float(ura_m)
    if not math.isfinite(val) or val < 0.0:
        raise ReferenceError("URA accuracy must be finite and non-negative, got %r" % (ura_m,))
    if val == 0.0:
        return 15
    upper_bounds = (
        2.40, 3.40, 4.85, 6.85, 9.65, 13.65, 24.00, 48.00,
        96.00, 192.00, 384.00, 768.00, 1536.00, 3072.00, 6144.00,
    )
    for idx, bound in enumerate(upper_bounds):
        if val <= bound:
            return idx
    return 15


def fit_interval_to_flag(fit_dec):
    """Convert RINEX fit interval (hours, blank, or legacy 0/1 flag) to SF2 fit flag.

    0 when blank, 0, or 4 (hours); 1 when > 4 (or == 1 for legacy RINEX 3.02).
    """
    if fit_dec is None:
        return 0
    val = float(fit_dec)
    if not math.isfinite(val) or val < 0.0:
        raise ReferenceError("invalid fit interval: %r" % (fit_dec,))
    if val == 0.0 or val == 4.0:
        return 0
    if val == 1.0 or val > 4.0:
        return 1
    raise ReferenceError("ambiguous fit interval value: %r" % (fit_dec,))


def gps_week_and_sow(year, month, day, hour, minute, second_dec):
    """Convert GPS calendar epoch to (continuous_gps_week, seconds_of_week_Decimal)."""
    dt = datetime(year, month, day, hour, minute, 0, tzinfo=timezone.utc)
    delta_days = (dt - GPS_EPOCH_UTC).days
    rem_sec = (dt - GPS_EPOCH_UTC).seconds
    total_sec = Decimal(delta_days * 86400 + rem_sec) + second_dec
    if total_sec < 0:
        raise ReferenceError("GPS epoch precedes 1980-01-06: %04d-%02d-%02d" % (year, month, day))
    week = int(total_sec // Decimal(SECONDS_PER_WEEK))
    sow = total_sec - Decimal(week * SECONDS_PER_WEEK)
    return week, sow


# --------------------------------------------------------------------------
# Fixed-column RINEX 2.11 and RINEX 3.04 parsers
# --------------------------------------------------------------------------


def _parse_rinex_decimal(field):
    """Parse a RINEX D/E floating-point slice into Decimal, or None if blank."""
    s = field.strip()
    if not s:
        return None
    s = s.replace("D", "E").replace("d", "E")
    try:
        val = Decimal(s)
    except Exception as exc:
        raise ReferenceError("invalid RINEX numeric field %r" % (field,)) from exc
    if not val.is_finite():
        raise ReferenceError("non-finite RINEX numeric field %r" % (field,))
    return val


def _parse_rinex_int(field, name):
    """Parse a required integer RINEX header field."""
    s = field.strip()
    if not s:
        raise ReferenceError("missing required integer field %s" % name)
    try:
        return int(s)
    except ValueError as exc:
        raise ReferenceError("invalid integer for %s: %r" % (name, field)) from exc


def _quantise_ephemeris_grid(prn, toc_sow_dec, grid):
    """Quantise an 8-line GPS RINEX record grid into validated ICD integer raw fields.

    grid[0] = [af0, af1, af2]
    grid[1] = [iode, crs, delta_n, m0]
    grid[2] = [cuc, e, cus, sqrt_a]
    grid[3] = [toe, cic, omega0, cis]
    grid[4] = [i0, crc, omega, omega_dot]
    grid[5] = [idot, codes_on_l2, week, l2p_flag]
    grid[6] = [ura_m, sv_health, tgd, iodc]
    grid[7] = [tx_time, fit_interval, spare1, spare2]
    """
    if not (1 <= prn <= 32):
        raise ReferenceError("GPS PRN out of range 1..32: %d" % prn)

    def req(line_idx, field_idx, name):
        v = grid[line_idx][field_idx]
        if v is None:
            raise ReferenceError("PRN %d missing required field %s" % (prn, name))
        return v

    toc_raw = quantise_param("toc", toc_sow_dec, 4, 16, False, min_raw=0, max_raw=37799)
    af0_raw = quantise_param("af0", req(0, 0, "af0"), -31, 22, True)
    af1_raw = quantise_param("af1", req(0, 1, "af1"), -43, 16, True)
    af2_raw = quantise_param("af2", req(0, 2, "af2"), -55, 8, True)

    iode_raw = quantise_param("iode", req(1, 0, "iode"), 0, 8, False)
    crs_raw = quantise_param("crs", req(1, 1, "crs"), -5, 16, True)
    delta_n_raw = quantise_param("delta_n", req(1, 2, "delta_n"), -43, 16, True, is_angle=True)
    m0_raw = quantise_param("m0", req(1, 3, "m0"), -31, 32, True, is_angle=True)

    cuc_raw = quantise_param("cuc", req(2, 0, "cuc"), -29, 16, True)
    e_raw = quantise_param("e", req(2, 1, "e"), -33, 32, False)
    cus_raw = quantise_param("cus", req(2, 2, "cus"), -29, 16, True)
    sqrt_a_raw = quantise_param("sqrt_a", req(2, 3, "sqrt_a"), -19, 32, False)

    toe_raw = quantise_param("toe", req(3, 0, "toe"), 4, 16, False, min_raw=0, max_raw=37799)
    cic_raw = quantise_param("cic", req(3, 1, "cic"), -29, 16, True)
    omega0_raw = quantise_param("omega0", req(3, 2, "omega0"), -31, 32, True, is_angle=True)
    cis_raw = quantise_param("cis", req(3, 3, "cis"), -29, 16, True)

    i0_raw = quantise_param("i0", req(4, 0, "i0"), -31, 32, True, is_angle=True)
    crc_raw = quantise_param("crc", req(4, 1, "crc"), -5, 16, True)
    omega_raw = quantise_param("omega", req(4, 2, "omega"), -31, 32, True, is_angle=True)
    omega_dot_raw = quantise_param("omega_dot", req(4, 3, "omega_dot"), -43, 24, True, is_angle=True)

    idot_raw = quantise_param("idot", req(5, 0, "idot"), -43, 14, True, is_angle=True)
    codes_on_l2_raw = quantise_param("codes_on_l2", req(5, 1, "codes_on_l2"), 0, 2, False)
    toe_week = quantise_param("toe_week", req(5, 2, "week"), 0, 16, False)
    l2p_data_flag_raw = quantise_param("l2p_data_flag", req(5, 3, "l2p_flag"), 0, 1, False)

    ura_index_raw = ura_meters_to_index(req(6, 0, "ura_m"))
    sv_health_raw = quantise_param("sv_health", req(6, 1, "sv_health"), 0, 6, False)
    tgd_raw = quantise_param("tgd", req(6, 2, "tgd"), -31, 8, True)
    iodc_raw = quantise_param("iodc", req(6, 3, "iodc"), 0, 10, False)

    fit_interval_flag_raw = fit_interval_to_flag(grid[7][1])

    if iode_raw != (iodc_raw & 0xFF):
        raise ReferenceError(
            "PRN %d IODE (%d) != IODC & 0xFF (%d)" % (prn, iode_raw, iodc_raw & 0xFF)
        )

    return {
        "af0_raw": af0_raw,
        "af1_raw": af1_raw,
        "af2_raw": af2_raw,
        "cic_raw": cic_raw,
        "cis_raw": cis_raw,
        "codes_on_l2_raw": codes_on_l2_raw,
        "crc_raw": crc_raw,
        "crs_raw": crs_raw,
        "cuc_raw": cuc_raw,
        "cus_raw": cus_raw,
        "delta_n_raw": delta_n_raw,
        "e_raw": e_raw,
        "fit_interval_flag_raw": fit_interval_flag_raw,
        "i0_raw": i0_raw,
        "idot_raw": idot_raw,
        "iodc_raw": iodc_raw,
        "iode_raw": iode_raw,
        "l2p_data_flag_raw": l2p_data_flag_raw,
        "m0_raw": m0_raw,
        "omega0_raw": omega0_raw,
        "omega_dot_raw": omega_dot_raw,
        "omega_raw": omega_raw,
        "prn": prn,
        "sqrt_a_raw": sqrt_a_raw,
        "sv_health_raw": sv_health_raw,
        "tgd_raw": tgd_raw,
        "toc_raw": toc_raw,
        "toe_raw": toe_raw,
        "toe_week": toe_week,
        "ura_index_raw": ura_index_raw,
    }


def record_key(raw):
    """Canonical sort/identity tuple (prn, toe_week, toe_sow, iodc)."""
    return (raw["prn"], raw["toe_week"], raw["toe_raw"] * 16, raw["iodc_raw"])


def record_key_dict(raw):
    """JSON-serializable key dict for a broadcast ephemeris record."""
    return {
        "iodc": raw["iodc_raw"],
        "prn": raw["prn"],
        "toe_sow": raw["toe_raw"] * 16,
        "toe_week": raw["toe_week"],
    }


def parse_rinex2_nav(text):
    """Parse a RINEX 2.11 GPS navigation file by fixed columns.

    Returns dict with keys:
      - ``header``: parsed iono alpha/beta, UTC (a0, a1, tot, wnt), optional leap seconds
      - ``records``: list of quantised raw integer dicts
    """
    lines = text.splitlines()
    idx = 0
    header = {
        "alpha": None,
        "beta": None,
        "utc": None,
        "leap_seconds": None,
    }

    found_end = False
    while idx < len(lines):
        line = lines[idx].ljust(80)
        label = line[60:80].strip()
        if label == "ION ALPHA":
            header["alpha"] = [_parse_rinex_decimal(line[2 + 12 * k: 2 + 12 * (k + 1)]) for k in range(4)]
        elif label == "ION BETA":
            header["beta"] = [_parse_rinex_decimal(line[2 + 12 * k: 2 + 12 * (k + 1)]) for k in range(4)]
        elif label == "DELTA-UTC: A0,A1,T,W":
            header["utc"] = {
                "a0": _parse_rinex_decimal(line[3:22]),
                "a1": _parse_rinex_decimal(line[22:41]),
                "tot": _parse_rinex_int(line[41:50], "tot"),
                "wnt": _parse_rinex_int(line[50:59], "wnt"),
            }
        elif label == "LEAP SECONDS":
            dt_ls_s = line[0:6].strip()
            if dt_ls_s:
                header["leap_seconds"] = {"dt_ls": int(dt_ls_s)}
        elif label == "END OF HEADER":
            idx += 1
            found_end = True
            break
        idx += 1

    if not found_end:
        raise ReferenceError("RINEX 2 file missing END OF HEADER")

    records = []
    while idx < len(lines):
        if not lines[idx].strip():
            idx += 1
            continue
        if idx + 8 > len(lines):
            raise ReferenceError("truncated RINEX 2 record at line %d" % (idx + 1))
        blk = [lines[idx + k].ljust(80) for k in range(8)]
        idx += 8

        prn = _parse_rinex_int(blk[0][0:2], "PRN")
        yr2 = _parse_rinex_int(blk[0][3:5], "year")
        year = 1900 + yr2 if yr2 >= 80 else 2000 + yr2
        month = _parse_rinex_int(blk[0][6:8], "month")
        day = _parse_rinex_int(blk[0][9:11], "day")
        hour = _parse_rinex_int(blk[0][12:14], "hour")
        minute = _parse_rinex_int(blk[0][15:17], "minute")
        sec = _parse_rinex_decimal(blk[0][17:22])
        if sec is None:
            raise ReferenceError("missing epoch seconds in RINEX 2 record")
        _toc_wk, toc_sow = gps_week_and_sow(year, month, day, hour, minute, sec)

        grid = [[_parse_rinex_decimal(blk[0][22 + 19 * k: 22 + 19 * (k + 1)]) for k in range(3)]]
        for li in range(1, 8):
            grid.append([_parse_rinex_decimal(blk[li][3 + 19 * k: 3 + 19 * (k + 1)]) for k in range(4)])

        records.append(_quantise_ephemeris_grid(prn, toc_sow, grid))

    return {"header": header, "records": records}


def parse_rinex3_nav(text):
    """Parse a RINEX 3.04 (single or mixed) navigation file by fixed columns.

    Only GPS ('G') records are extracted and quantised; records from other
    constellations (R, E, C, J, I, S) are skipped cleanly.
    """
    lines = text.splitlines()
    idx = 0
    header = {
        "alpha": None,
        "beta": None,
        "utc": None,
        "leap_seconds": None,
    }

    found_end = False
    while idx < len(lines):
        line = lines[idx].ljust(80)
        label = line[60:80].strip()
        if label == "IONOSPHERIC CORR":
            corr_type = line[0:4]
            if corr_type == "GPSA":
                header["alpha"] = [_parse_rinex_decimal(line[5 + 12 * k: 5 + 12 * (k + 1)]) for k in range(4)]
            elif corr_type == "GPSB":
                header["beta"] = [_parse_rinex_decimal(line[5 + 12 * k: 5 + 12 * (k + 1)]) for k in range(4)]
        elif label == "TIME SYSTEM CORR":
            if line[0:4] == "GPUT":
                header["utc"] = {
                    "a0": _parse_rinex_decimal(line[5:22]),
                    "a1": _parse_rinex_decimal(line[22:38]),
                    "tot": _parse_rinex_int(line[39:45], "tot"),
                    "wnt": _parse_rinex_int(line[46:50], "wnt"),
                }
        elif label == "LEAP SECONDS":
            tsys = line[24:27].strip()
            if tsys in ("", "GPS"):
                dt_ls_s = line[0:6].strip()
                dt_lsf_s = line[6:12].strip()
                wn_lsf_s = line[12:18].strip()
                dn_s = line[18:24].strip()
                header["leap_seconds"] = {
                    "dt_ls": int(dt_ls_s) if dt_ls_s else None,
                    "dt_lsf": int(dt_lsf_s) if dt_lsf_s else None,
                    "wn_lsf": int(wn_lsf_s) if wn_lsf_s else None,
                    "dn": int(dn_s) if dn_s else None,
                }
        elif label == "END OF HEADER":
            idx += 1
            found_end = True
            break
        idx += 1

    if not found_end:
        raise ReferenceError("RINEX 3 file missing END OF HEADER")

    records = []
    while idx < len(lines):
        if not lines[idx].strip():
            idx += 1
            continue
        first_line = lines[idx]
        if first_line[0] == " ":
            raise ReferenceError("unexpected continuation line at line %d" % (idx + 1))
        sys_id = first_line[0]
        blk = [first_line.ljust(80)]
        idx += 1
        while idx < len(lines) and (not lines[idx].strip() or lines[idx][0] == " "):
            if lines[idx].strip():
                blk.append(lines[idx].ljust(80))
            idx += 1

        if sys_id != "G":
            continue
        if len(blk) != 8:
            raise ReferenceError("GPS RINEX 3 record expected 8 lines, got %d" % len(blk))

        prn = _parse_rinex_int(blk[0][1:3], "PRN")
        year = _parse_rinex_int(blk[0][4:8], "year")
        month = _parse_rinex_int(blk[0][9:11], "month")
        day = _parse_rinex_int(blk[0][12:14], "day")
        hour = _parse_rinex_int(blk[0][15:17], "hour")
        minute = _parse_rinex_int(blk[0][18:20], "minute")
        sec = _parse_rinex_decimal(blk[0][21:23])
        if sec is None:
            raise ReferenceError("missing epoch seconds in RINEX 3 record")
        _toc_wk, toc_sow = gps_week_and_sow(year, month, day, hour, minute, sec)

        grid = [[_parse_rinex_decimal(blk[0][23 + 19 * k: 23 + 19 * (k + 1)]) for k in range(3)]]
        for li in range(1, 8):
            grid.append([_parse_rinex_decimal(blk[li][4 + 19 * k: 4 + 19 * (k + 1)]) for k in range(4)])

        records.append(_quantise_ephemeris_grid(prn, toc_sow, grid))

    return {"header": header, "records": records}


# --------------------------------------------------------------------------
# Dequantisation and broadcast orbit / clock evaluation
# --------------------------------------------------------------------------


def dequantise_record_decimal(raw):
    """Dequantise raw ICD integers into exact 50-digit Decimal physical parameters.

    Angular parameters are multiplied by ICD_PI = 3.1415926535898 per
    IS-GPS-200N Section 20.3.3.4.3.2.
    """
    with localcontext() as ctx:
        ctx.prec = DECIMAL_PREC
        return {
            "af0": Decimal(raw["af0_raw"]) * _DEC_POW2[-31],
            "af1": Decimal(raw["af1_raw"]) * _DEC_POW2[-43],
            "af2": Decimal(raw["af2_raw"]) * _DEC_POW2[-55],
            "cic": Decimal(raw["cic_raw"]) * _DEC_POW2[-29],
            "cis": Decimal(raw["cis_raw"]) * _DEC_POW2[-29],
            "crc": Decimal(raw["crc_raw"]) * _DEC_POW2[-5],
            "crs": Decimal(raw["crs_raw"]) * _DEC_POW2[-5],
            "cuc": Decimal(raw["cuc_raw"]) * _DEC_POW2[-29],
            "cus": Decimal(raw["cus_raw"]) * _DEC_POW2[-29],
            "delta_n": Decimal(raw["delta_n_raw"]) * _DEC_POW2[-43] * DEC_ICD_PI,
            "e": Decimal(raw["e_raw"]) * _DEC_POW2[-33],
            "i0": Decimal(raw["i0_raw"]) * _DEC_POW2[-31] * DEC_ICD_PI,
            "idot": Decimal(raw["idot_raw"]) * _DEC_POW2[-43] * DEC_ICD_PI,
            "m0": Decimal(raw["m0_raw"]) * _DEC_POW2[-31] * DEC_ICD_PI,
            "omega": Decimal(raw["omega_raw"]) * _DEC_POW2[-31] * DEC_ICD_PI,
            "omega0": Decimal(raw["omega0_raw"]) * _DEC_POW2[-31] * DEC_ICD_PI,
            "omega_dot": Decimal(raw["omega_dot_raw"]) * _DEC_POW2[-43] * DEC_ICD_PI,
            "sqrt_a": Decimal(raw["sqrt_a_raw"]) * _DEC_POW2[-19],
            "tgd": Decimal(raw["tgd_raw"]) * _DEC_POW2[-31],
            "toc": Decimal(raw["toc_raw"]) * _DEC_POW2[4],
            "toe": Decimal(raw["toe_raw"]) * _DEC_POW2[4],
        }


def _wrap_half_week_dec(dt):
    """Wrap time difference into [-302400, +302400] s (Table 20-IV footnote *)."""
    half = Decimal(HALF_WEEK_S)
    week = Decimal(SECONDS_PER_WEEK)
    while dt > half:
        dt -= week
    while dt < -half:
        dt += week
    return dt


def _wrap_half_week_float(dt):
    """Wrap time difference into [-302400, +302400] s (Table 20-IV footnote *)."""
    while dt > HALF_WEEK_S:
        dt -= SECONDS_PER_WEEK
    while dt < -HALF_WEEK_S:
        dt += SECONDS_PER_WEEK
    return dt


def _eval_state_decimal(p, dt_from_toe):
    """Evaluate position, velocity, ICD accel, clock, and E_k in 50-digit Decimal.

    Implements IS-GPS-200N Table 20-IV sheets 1-4 and Section 20.3.3.3.3.1.
    `dt_from_toe` is the Decimal offset t - toe (seconds); t_k and (t - t_oc)
    are wrapped across week crossovers per Table 20-IV footnote * and
    Section 20.3.3.3.3.1.
    """
    toe = p["toe"]
    toc = p["toc"]
    t_sow = (toe + dt_from_toe) % Decimal(SECONDS_PER_WEEK)
    if t_sow < 0:
        t_sow += Decimal(SECONDS_PER_WEEK)
    tk = _wrap_half_week_dec(t_sow - toe)
    dt_oc = _wrap_half_week_dec(t_sow - toc)

    sqrt_a = p["sqrt_a"]
    e = p["e"]
    a = sqrt_a * sqrt_a
    n0 = (DEC_MU / (a * a * a)).sqrt()
    n = n0 + p["delta_n"]
    mk = p["m0"] + n * tk

    # Solve Kepler's equation Mk = Ek - e*sin(Ek) by Newton-Raphson (min 3 iters).
    ek = mk
    for it in range(15):
        sin_e, cos_e = _dec_sin_cos(ek)
        de = (mk - ek + e * sin_e) / (Decimal(1) - e * cos_e)
        ek += de
        if it >= 2 and abs(de) < Decimal("1e-45"):
            break

    sin_e, cos_e = _dec_sin_cos(ek)
    one_m_ecos = Decimal(1) - e * cos_e
    sqrt_1me2 = (Decimal(1) - e * e).sqrt()
    nuk = _dec_atan2(sqrt_1me2 * sin_e, cos_e - e)

    phik = nuk + p["omega"]
    sin_2phi, cos_2phi = _dec_sin_cos(Decimal(2) * phik)

    duk = p["cus"] * sin_2phi + p["cuc"] * cos_2phi
    drk = p["crs"] * sin_2phi + p["crc"] * cos_2phi
    dik = p["cis"] * sin_2phi + p["cic"] * cos_2phi

    uk = phik + duk
    rk = a * one_m_ecos + drk
    ik = p["i0"] + dik + p["idot"] * tk

    sin_u, cos_u = _dec_sin_cos(uk)
    xkp = rk * cos_u
    ykp = rk * sin_u

    omega_k = p["omega0"] + (p["omega_dot"] - DEC_OMEGA_E) * tk - DEC_OMEGA_E * toe
    sin_om, cos_om = _dec_sin_cos(omega_k)
    sin_i, cos_i = _dec_sin_cos(ik)

    xk = xkp * cos_om - ykp * cos_i * sin_om
    yk = xkp * sin_om + ykp * cos_i * cos_om
    zk = ykp * sin_i

    # Velocity: Table 20-IV sheet 3 (p. 108)
    ek_dot = n / one_m_ecos
    nuk_dot = ek_dot * sqrt_1me2 / one_m_ecos
    two_nuk_dot = Decimal(2) * nuk_dot
    ik_dot = p["idot"] + two_nuk_dot * (p["cis"] * cos_2phi - p["cic"] * sin_2phi)
    uk_dot = nuk_dot + two_nuk_dot * (p["cus"] * cos_2phi - p["cuc"] * sin_2phi)
    rk_dot = e * a * ek_dot * sin_e + two_nuk_dot * (p["crs"] * cos_2phi - p["crc"] * sin_2phi)
    omk_dot = p["omega_dot"] - DEC_OMEGA_E

    xkp_dot = rk_dot * cos_u - rk * uk_dot * sin_u
    ykp_dot = rk_dot * sin_u + rk * uk_dot * cos_u

    vx = (
        -xkp * omk_dot * sin_om
        + xkp_dot * cos_om
        - ykp_dot * sin_om * cos_i
        - ykp * (omk_dot * cos_om * cos_i - ik_dot * sin_om * sin_i)
    )
    vy = (
        xkp * omk_dot * cos_om
        + xkp_dot * sin_om
        + ykp_dot * cos_om * cos_i
        - ykp * (omk_dot * sin_om * cos_i + ik_dot * cos_om * sin_i)
    )
    vz = ykp_dot * sin_i + ykp * ik_dot * cos_i

    # Acceleration (ICD two-body + J2 + rotating frame): Table 20-IV sheet 4 (p. 109)
    rk2 = rk * rk
    rk3 = rk2 * rk
    re_over_rk = DEC_RE / rk
    f_obl = Decimal("-1.5") * DEC_J2 * (DEC_MU / rk2) * (re_over_rk * re_over_rk)
    zk_over_rk = zk / rk
    zk_over_rk_sq = zk_over_rk * zk_over_rk
    om_e2 = DEC_OMEGA_E * DEC_OMEGA_E

    ax_icd = (
        -DEC_MU * (xk / rk3)
        + f_obl * ((Decimal(1) - Decimal(5) * zk_over_rk_sq) * (xk / rk))
        + Decimal(2) * vy * DEC_OMEGA_E
        + xk * om_e2
    )
    ay_icd = (
        -DEC_MU * (yk / rk3)
        + f_obl * ((Decimal(1) - Decimal(5) * zk_over_rk_sq) * (yk / rk))
        - Decimal(2) * vx * DEC_OMEGA_E
        + yk * om_e2
    )
    az_icd = (
        -DEC_MU * (zk / rk3)
        + f_obl * ((Decimal(3) - Decimal(5) * zk_over_rk_sq) * (zk / rk))
    )

    # SV clock offset (WITHOUT T_GD) & rate: Section 20.3.3.3.3.1 (pp. 98-99)
    dtr = DEC_F_REL * e * sqrt_a * sin_e
    dtsv = p["af0"] + p["af1"] * dt_oc + p["af2"] * dt_oc * dt_oc + dtr
    dtsv_rate = p["af1"] + Decimal(2) * p["af2"] * dt_oc + (n * DEC_F_REL * e * sqrt_a * cos_e) / one_m_ecos

    return {
        "t_sow": t_sow,
        "ek": ek,
        "pos": (xk, yk, zk),
        "vel": (vx, vy, vz),
        "accel_icd": (ax_icd, ay_icd, az_icd),
        "dtsv": dtsv,
        "dtsv_rate": dtsv_rate,
        "tgd": p["tgd"],
    }


#: 8th-order central finite difference stencil (offset_multiplier, numerator, denominator).
_FD8_STENCIL = (
    (-4, Decimal(1), Decimal(280)),
    (-3, Decimal(-4), Decimal(105)),
    (-2, Decimal(1), Decimal(5)),
    (-1, Decimal(-4), Decimal(5)),
    (1, Decimal(4), Decimal(5)),
    (2, Decimal(-1), Decimal(5)),
    (3, Decimal(4), Decimal(105)),
    (4, Decimal(-1), Decimal(280)),
)


def evaluate_orbit_decimal(raw, dt_s, deriv_h_s=Decimal("0.01")):
    """Evaluate orbit, velocity, accel_deriv, accel_icd, and clock in 50-digit Decimal.

    Uses the exact IEEE-754 float value of `dt_s` (via ``Decimal.from_float``)
    when `dt_s` is a float, so the evaluation instant matches what a float64
    consumer reads from JSON. ``accel_deriv`` is computed via an 8th-order
    central finite difference of the Table 20-IV sheet 3 velocity with step
    ``h = 0.01 s`` in 50-digit Decimal (truncation error < 1e-42 m/s^2,
    roundoff error < 1e-46 m/s^2; final float64 output accurate to <= 0.5 ULP).
    """
    dt_dec = dt_s if isinstance(dt_s, Decimal) else Decimal.from_float(float(dt_s))
    with localcontext() as ctx:
        ctx.prec = DECIMAL_PREC
        p = dequantise_record_decimal(raw)
        base = _eval_state_decimal(p, dt_dec)

        ax_d = Decimal(0)
        ay_d = Decimal(0)
        az_d = Decimal(0)
        for mult, num, den in _FD8_STENCIL:
            st = _eval_state_decimal(p, dt_dec + Decimal(mult) * deriv_h_s)
            w = num / den
            ax_d += w * st["vel"][0]
            ay_d += w * st["vel"][1]
            az_d += w * st["vel"][2]
        ax_d /= deriv_h_s
        ay_d /= deriv_h_s
        az_d /= deriv_h_s

    return {
        "accel_deriv_m_s2": [_clean_zero(ax_d), _clean_zero(ay_d), _clean_zero(az_d)],
        "accel_icd_m_s2": [_clean_zero(v) for v in base["accel_icd"]],
        "dt_s": _clean_zero(float(dt_s)),
        "dtsv_rate_s_s": _clean_zero(base["dtsv_rate"]),
        "dtsv_s": _clean_zero(base["dtsv"]),
        "ek_rad": _clean_zero(base["ek"]),
        "position_m": [_clean_zero(v) for v in base["pos"]],
        "t_sow": _clean_zero(base["t_sow"]),
        "tgd_s": _clean_zero(base["tgd"]),
        "velocity_m_s": [_clean_zero(v) for v in base["vel"]],
    }


def evaluate_orbit_float(raw, dt_s):
    """Independent IEEE-754 float64 implementation of Table 20-IV & Section 20.3.3.3.3.1.

    Used for precision cross-checking against the 50-digit Decimal evaluator.
    """
    af0 = raw["af0_raw"] * (2.0 ** -31)
    af1 = raw["af1_raw"] * (2.0 ** -43)
    af2 = raw["af2_raw"] * (2.0 ** -55)
    tgd = raw["tgd_raw"] * (2.0 ** -31)
    toc = raw["toc_raw"] * 16.0
    toe = raw["toe_raw"] * 16.0

    crs = raw["crs_raw"] * (2.0 ** -5)
    crc = raw["crc_raw"] * (2.0 ** -5)
    cuc = raw["cuc_raw"] * (2.0 ** -29)
    cus = raw["cus_raw"] * (2.0 ** -29)
    cic = raw["cic_raw"] * (2.0 ** -29)
    cis = raw["cis_raw"] * (2.0 ** -29)
    delta_n = raw["delta_n_raw"] * (2.0 ** -43) * ICD_PI
    m0 = raw["m0_raw"] * (2.0 ** -31) * ICD_PI
    e = raw["e_raw"] * (2.0 ** -33)
    sqrt_a = raw["sqrt_a_raw"] * (2.0 ** -19)
    omega0 = raw["omega0_raw"] * (2.0 ** -31) * ICD_PI
    i0 = raw["i0_raw"] * (2.0 ** -31) * ICD_PI
    omega = raw["omega_raw"] * (2.0 ** -31) * ICD_PI
    omega_dot = raw["omega_dot_raw"] * (2.0 ** -43) * ICD_PI
    idot = raw["idot_raw"] * (2.0 ** -43) * ICD_PI

    t_sow = (toe + float(dt_s)) % SECONDS_PER_WEEK
    tk = _wrap_half_week_float(t_sow - toe)
    dt_oc = _wrap_half_week_float(t_sow - toc)

    a = sqrt_a * sqrt_a
    n0 = math.sqrt(MU_M3_S2 / (a * a * a))
    n = n0 + delta_n
    mk = m0 + n * tk

    ek = mk
    for it in range(15):
        de = (mk - ek + e * math.sin(ek)) / (1.0 - e * math.cos(ek))
        ek += de
        if it >= 2 and abs(de) <= 1e-15:
            break

    sin_e = math.sin(ek)
    cos_e = math.cos(ek)
    one_m_ecos = 1.0 - e * cos_e
    sqrt_1me2 = math.sqrt(1.0 - e * e)
    nuk = math.atan2(sqrt_1me2 * sin_e, cos_e - e)

    phik = nuk + omega
    sin_2phi = math.sin(2.0 * phik)
    cos_2phi = math.cos(2.0 * phik)

    uk = phik + cus * sin_2phi + cuc * cos_2phi
    rk = a * one_m_ecos + crs * sin_2phi + crc * cos_2phi
    ik = i0 + cis * sin_2phi + cic * cos_2phi + idot * tk

    sin_u = math.sin(uk)
    cos_u = math.cos(uk)
    xkp = rk * cos_u
    ykp = rk * sin_u

    omega_k = omega0 + (omega_dot - OMEGA_E_RAD_S) * tk - OMEGA_E_RAD_S * toe
    sin_om = math.sin(omega_k)
    cos_om = math.cos(omega_k)
    sin_i = math.sin(ik)
    cos_i = math.cos(ik)

    xk = xkp * cos_om - ykp * cos_i * sin_om
    yk = xkp * sin_om + ykp * cos_i * cos_om
    zk = ykp * sin_i

    ek_dot = n / one_m_ecos
    nuk_dot = ek_dot * sqrt_1me2 / one_m_ecos
    ik_dot = idot + 2.0 * nuk_dot * (cis * cos_2phi - cic * sin_2phi)
    uk_dot = nuk_dot + 2.0 * nuk_dot * (cus * cos_2phi - cuc * sin_2phi)
    rk_dot = e * a * ek_dot * sin_e + 2.0 * nuk_dot * (crs * cos_2phi - crc * sin_2phi)
    omk_dot = omega_dot - OMEGA_E_RAD_S

    xkp_dot = rk_dot * cos_u - rk * uk_dot * sin_u
    ykp_dot = rk_dot * sin_u + rk * uk_dot * cos_u

    vx = (
        -xkp * omk_dot * sin_om
        + xkp_dot * cos_om
        - ykp_dot * sin_om * cos_i
        - ykp * (omk_dot * cos_om * cos_i - ik_dot * sin_om * sin_i)
    )
    vy = (
        xkp * omk_dot * cos_om
        + xkp_dot * sin_om
        + ykp_dot * cos_om * cos_i
        - ykp * (omk_dot * sin_om * cos_i + ik_dot * cos_om * sin_i)
    )
    vz = ykp_dot * sin_i + ykp * ik_dot * cos_i

    rk2 = rk * rk
    rk3 = rk2 * rk
    f_obl = -1.5 * J2_OBLATE * (MU_M3_S2 / rk2) * ((RE_M / rk) ** 2)
    z_r2 = (zk / rk) ** 2
    om_e2 = OMEGA_E_RAD_S * OMEGA_E_RAD_S
    ax_icd = -MU_M3_S2 * (xk / rk3) + f_obl * ((1.0 - 5.0 * z_r2) * (xk / rk)) + 2.0 * vy * OMEGA_E_RAD_S + xk * om_e2
    ay_icd = -MU_M3_S2 * (yk / rk3) + f_obl * ((1.0 - 5.0 * z_r2) * (yk / rk)) - 2.0 * vx * OMEGA_E_RAD_S + yk * om_e2
    az_icd = -MU_M3_S2 * (zk / rk3) + f_obl * ((3.0 - 5.0 * z_r2) * (zk / rk))

    dtr = F_REL_S_SQRT_M * e * sqrt_a * sin_e
    dtsv = af0 + af1 * dt_oc + af2 * dt_oc * dt_oc + dtr
    dtsv_rate = af1 + 2.0 * af2 * dt_oc + (n * F_REL_S_SQRT_M * e * sqrt_a * cos_e) / one_m_ecos

    return {
        "accel_icd_m_s2": [_clean_zero(ax_icd), _clean_zero(ay_icd), _clean_zero(az_icd)],
        "dt_s": _clean_zero(float(dt_s)),
        "dtsv_rate_s_s": _clean_zero(dtsv_rate),
        "dtsv_s": _clean_zero(dtsv),
        "ek_rad": _clean_zero(ek),
        "position_m": [_clean_zero(xk), _clean_zero(yk), _clean_zero(zk)],
        "t_sow": _clean_zero(t_sow),
        "tgd_s": _clean_zero(tgd),
        "velocity_m_s": [_clean_zero(vx), _clean_zero(vy), _clean_zero(vz)],
    }


# --------------------------------------------------------------------------
# LNAV parity (Table 20-XIV) and 300-bit subframe encoding
# --------------------------------------------------------------------------

#: Table 20-XIV (p. 139) parity bit tap indices (1-based within d1..d24).
PARITY_TAPS_D25 = (1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23)
PARITY_TAPS_D26 = (2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24)
PARITY_TAPS_D27 = (1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22)
PARITY_TAPS_D28 = (2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23)
PARITY_TAPS_D29 = (1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24)
PARITY_TAPS_D30 = (3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24)


def _taps_to_mask24(taps):
    """Convert 1-based bit positions (1=MSB, 24=LSB) to a 24-bit integer mask."""
    mask = 0
    for pos in taps:
        mask |= 1 << (24 - pos)
    return mask


_MASK_D25 = _taps_to_mask24(PARITY_TAPS_D25)
_MASK_D26 = _taps_to_mask24(PARITY_TAPS_D26)
_MASK_D27 = _taps_to_mask24(PARITY_TAPS_D27)
_MASK_D28 = _taps_to_mask24(PARITY_TAPS_D28)
_MASK_D29 = _taps_to_mask24(PARITY_TAPS_D29)
_MASK_D30 = _taps_to_mask24(PARITY_TAPS_D30)


def _parity_bit(x):
    """Return 0 or 1: XOR of all bits set in non-negative integer x."""
    return bin(x).count("1") & 1


def encode_word(data24, d29_star, d30_star, solve_t=False):
    """Encode a 24-bit LNAV word into a 30-bit transmitted word (MSB = D1).

    Implements IS-GPS-200N Table 20-XIV (p. 139). When ``solve_t`` is True
    (Words 2 and 10), bits 23 and 24 of ``data24`` are replaced with the unique
    non-information bits that force D29 = 0 and D30 = 0.
    """
    if not (0 <= data24 < (1 << 24)):
        raise ReferenceError("data24 out of 24-bit range: 0x%x" % data24)
    if d29_star not in (0, 1) or d30_star not in (0, 1):
        raise ReferenceError("previous parity bits must be 0 or 1")

    d = data24
    if solve_t:
        # Clear bits 23 (bit 1) and 24 (bit 0) before solving D29 = 0, D30 = 0.
        d &= ~0x3
        # D29 depends on d24 but not d23 -> d24 = D30* XOR parity(d & MASK_D29)
        d24 = d30_star ^ _parity_bit(d & _MASK_D29)
        d |= d24
        # D30 depends on d23 and d24 -> d23 = D29* XOR parity(d & MASK_D30)
        d23 = d29_star ^ _parity_bit(d & _MASK_D30)
        d |= d23 << 1

    d25 = d29_star ^ _parity_bit(d & _MASK_D25)
    d26 = d30_star ^ _parity_bit(d & _MASK_D26)
    d27 = d29_star ^ _parity_bit(d & _MASK_D27)
    d28 = d30_star ^ _parity_bit(d & _MASK_D28)
    d29 = d30_star ^ _parity_bit(d & _MASK_D29)
    d30 = d29_star ^ _parity_bit(d & _MASK_D30)

    if solve_t and (d29 != 0 or d30 != 0):
        raise AssertionError("failed to force D29=D30=0 in solved word")

    tx_data24 = d ^ (0xFFFFFF if d30_star else 0)
    parity6 = (d25 << 5) | (d26 << 4) | (d27 << 3) | (d28 << 2) | (d29 << 1) | d30
    return (tx_data24 << 6) | parity6


def decode_word(word30, d29_star, d30_star):
    """Decode and verify parity of a 30-bit transmitted LNAV word (Figure 20-5).

    Returns ``(data24, parity_ok)``.
    """
    tx_data24 = (word30 >> 6) & 0xFFFFFF
    rx_parity = word30 & 0x3F
    d = tx_data24 ^ (0xFFFFFF if d30_star else 0)
    recomputed = encode_word(d, d29_star, d30_star, solve_t=False)
    return d, ((recomputed & 0x3F) == rx_parity)


def _twos_comp(value, bits):
    """Encode signed or unsigned integer into `bits`-wide bit field."""
    mask = (1 << bits) - 1
    return value & mask


def _pack_bits(items):
    """Pack a sequence of (value, width) pairs MSB-first into an integer."""
    acc = 0
    total_bits = 0
    for val, width in items:
        acc = (acc << width) | (val & ((1 << width) - 1))
        total_bits += width
    return acc, total_bits


def _split_190_to_words3_10(bits190):
    """Split a 190-bit subframe payload (W3..W9: 24b each, W10: 22b) into 8 data24 words.

    The 2 LSBs of W10 are left 0 for ``encode_word(..., solve_t=True)``.
    """
    words = []
    # W3..W9 occupy bits 190..23 (from MSB), i.e. shifts 166, 142, ..., 22.
    for w_idx in range(7):
        shift = 190 - 24 * (w_idx + 1)
        words.append((bits190 >> shift) & 0xFFFFFF)
    # W10 bits 1..22 occupy the 22 LSBs of bits190, placed in bits 23..2 of data24.
    words.append((bits190 & 0x3FFFFF) << 2)
    return words


def encode_subframe(tow_start_s, subframe_id, words3_10_data24):
    """Assemble and parity-encode a complete 10-word (300-bit) LNAV subframe.

    - Word 1 (TLM): preamble 10001011, message 0, ISF 0, reserved 0; encoded with
      D29*=0, D30*=0 (guaranteed by Word 10 of preceding subframe).
    - Word 2 (HOW): truncated TOW count of the NEXT subframe start
      ``((tow_start_s // 6) + 1) % 100800``, alert 0, A-S 0, subframe_id (1..5),
      solved t bits.
    - Words 3..10: data words with parity chained via previous word's D29*, D30*,
      with Word 10 t bits solved so D29 = D30 = 0.
    """
    if tow_start_s % SUBFRAME_DURATION_S != 0 or not (0 <= tow_start_s < SECONDS_PER_WEEK):
        raise ReferenceError("subframe start TOW must be a multiple of 6 s in [0, 604800): %r" % (tow_start_s,))
    if subframe_id not in (1, 2, 3, 4, 5):
        raise ReferenceError("subframe_id must be in 1..5, got %r" % (subframe_id,))
    if len(words3_10_data24) != 8:
        raise ReferenceError("expected 8 payload words (W3..W10), got %d" % len(words3_10_data24))

    # Word 1 (TLM): bits 1-8 preamble, 9-22 message=0, 23 ISF=0, 24 reserved=0
    tlm_data24 = TLM_PREAMBLE << 16
    # Word 2 (HOW): bits 1-17 truncated TOW of NEXT subframe, 18 alert=0, 19 A-S=0, 20-22 SF ID, 23-24 t
    how_tow = ((tow_start_s // SUBFRAME_DURATION_S) + 1) % HOW_TOW_MODULO
    how_data24 = (how_tow << 7) | (subframe_id << 2)

    all_data = [tlm_data24, how_data24] + list(words3_10_data24)
    tx_words = []
    d29_star, d30_star = 0, 0
    for idx, data24 in enumerate(all_data):
        solve_t = idx in (1, 9)  # Word 2 (HOW) and Word 10
        w30 = encode_word(data24, d29_star, d30_star, solve_t=solve_t)
        tx_words.append(w30)
        d29_star = (w30 >> 1) & 1
        d30_star = w30 & 1

    return tx_words


def format_words_hex(words30):
    """Format ten 30-bit words as 8-digit lowercase hex strings (MSB = D1)."""
    return ["%08x" % w for w in words30]


def frame_start_for_record(raw):
    """Return (frame_week, frame_tow_s) for toe - 7200 s rounded UP to a multiple of 30 s."""
    toe_sow = raw["toe_raw"] * 16
    t_raw = toe_sow - 7200
    t_ceil = ((t_raw + FRAME_DURATION_S - 1) // FRAME_DURATION_S) * FRAME_DURATION_S
    wk = raw["toe_week"]
    while t_ceil < 0:
        wk -= 1
        t_ceil += SECONDS_PER_WEEK
    while t_ceil >= SECONDS_PER_WEEK:
        wk += 1
        t_ceil -= SECONDS_PER_WEEK
    return wk, t_ceil


def encode_sf1(raw, frame_week, tow_start_s):
    """Encode Subframe 1 (Figure 20-1 sh. 1, Table 20-I, Section 20.3.3.3)."""
    wn10 = frame_week % 1024
    iodc = raw["iodc_raw"]
    iodc_msb = (iodc >> 8) & 0x3
    iodc_lsb = iodc & 0xFF
    bits190, nbits = _pack_bits([
        (wn10, 10),
        (raw["codes_on_l2_raw"], 2),
        (raw["ura_index_raw"], 4),
        (raw["sv_health_raw"], 6),
        (iodc_msb, 2),
        (raw["l2p_data_flag_raw"], 1),
        (0, 23),  # W4 reserved
        (0, 24),  # W5 reserved
        (0, 24),  # W6 reserved
        (0, 16),  # W7 reserved
        (_twos_comp(raw["tgd_raw"], 8), 8),
        (iodc_lsb, 8),
        (raw["toc_raw"], 16),
        (_twos_comp(raw["af2_raw"], 8), 8),
        (_twos_comp(raw["af1_raw"], 16), 16),
        (_twos_comp(raw["af0_raw"], 22), 22),
    ])
    assert nbits == 190
    return encode_subframe(tow_start_s, 1, _split_190_to_words3_10(bits190))


def encode_sf2(raw, tow_start_s, aodo=AODO_NMCT_INVALID):
    """Encode Subframe 2 (Figure 20-1 sh. 2, Table 20-III, Section 20.3.3.4)."""
    m0 = _twos_comp(raw["m0_raw"], 32)
    e = _twos_comp(raw["e_raw"], 32)
    sqrt_a = _twos_comp(raw["sqrt_a_raw"], 32)
    bits190, nbits = _pack_bits([
        (raw["iode_raw"], 8),
        (_twos_comp(raw["crs_raw"], 16), 16),
        (_twos_comp(raw["delta_n_raw"], 16), 16),
        (m0, 32),  # W4 b17-24 (8 MSBs) + W5 b1-24 (24 LSBs)
        (_twos_comp(raw["cuc_raw"], 16), 16),
        (e, 32),  # W6 b17-24 (8 MSBs) + W7 b1-24 (24 LSBs)
        (_twos_comp(raw["cus_raw"], 16), 16),
        (sqrt_a, 32),  # W8 b17-24 (8 MSBs) + W9 b1-24 (24 LSBs)
        (raw["toe_raw"], 16),
        (raw["fit_interval_flag_raw"], 1),
        (aodo, 5),
    ])
    assert nbits == 190
    return encode_subframe(tow_start_s, 2, _split_190_to_words3_10(bits190))


def encode_sf3(raw, tow_start_s):
    """Encode Subframe 3 (Figure 20-1 sh. 3, Table 20-III, Section 20.3.3.4)."""
    omega0 = _twos_comp(raw["omega0_raw"], 32)
    i0 = _twos_comp(raw["i0_raw"], 32)
    omega = _twos_comp(raw["omega_raw"], 32)
    bits190, nbits = _pack_bits([
        (_twos_comp(raw["cic_raw"], 16), 16),
        (omega0, 32),  # W3 b17-24 + W4 b1-24
        (_twos_comp(raw["cis_raw"], 16), 16),
        (i0, 32),  # W5 b17-24 + W6 b1-24
        (_twos_comp(raw["crc_raw"], 16), 16),
        (omega, 32),  # W7 b17-24 + W8 b1-24
        (_twos_comp(raw["omega_dot_raw"], 24), 24),
        (raw["iode_raw"], 8),
        (_twos_comp(raw["idot_raw"], 14), 14),
    ])
    assert nbits == 190
    return encode_subframe(tow_start_s, 3, _split_190_to_words3_10(bits190))


#: Table 20-V (p. 114) SV/Page IDs for Subframe 4 (pages 1..25).
SF4_TABLE_20_V_PAGE_ID = {
    1: 57, 2: 25, 3: 26, 4: 27, 5: 28,
    6: 57, 7: 29, 8: 30, 9: 31, 10: 32,
    11: 57, 12: 62, 13: 52, 14: 53, 15: 54,
    16: 57, 17: 55, 18: 56, 19: 58, 20: 59,
    21: 57, 22: 60, 23: 61, 24: 62, 25: 63,
}

SF4_ALMANAC_PAGES = frozenset({2, 3, 4, 5, 7, 8, 9, 10})
SF4_RESERVED_PAGES = frozenset({1, 6, 11, 12, 14, 15, 16, 19, 20, 21, 22, 23, 24})


def quantise_sf4_page18_params(header, dt_ls=DEFAULT_DT_LS):
    """Quantise RINEX header iono alpha/beta and UTC parameters per Tables 20-IX & 20-X."""
    alpha = header.get("alpha")
    beta = header.get("beta")
    utc = header.get("utc")
    if not alpha or len(alpha) != 4 or any(v is None for v in alpha):
        raise ReferenceError("missing RINEX ION ALPHA parameters")
    if not beta or len(beta) != 4 or any(v is None for v in beta):
        raise ReferenceError("missing RINEX ION BETA parameters")
    if not utc or utc.get("a0") is None or utc.get("a1") is None:
        raise ReferenceError("missing RINEX UTC parameters")

    alpha_exps = (-30, -27, -24, -24)
    beta_exps = (11, 14, 16, 16)
    alpha_raw = [quantise_param("alpha%d" % k, alpha[k], alpha_exps[k], 8, True) for k in range(4)]
    beta_raw = [quantise_param("beta%d" % k, beta[k], beta_exps[k], 8, True) for k in range(4)]

    a0_raw = quantise_param("A0", utc["a0"], -30, 32, True)
    a1_raw = quantise_param("A1", utc["a1"], -50, 24, True)
    tot_raw = quantise_param("tot", Decimal(utc["tot"]), 12, 8, False, min_raw=0, max_raw=147)
    wnt_raw = utc["wnt"] % 256

    ls = header.get("leap_seconds") or {}
    eff_dt_ls = ls.get("dt_ls") if ls.get("dt_ls") is not None else dt_ls
    eff_dt_lsf = ls.get("dt_lsf") if ls.get("dt_lsf") is not None else eff_dt_ls
    eff_wn_lsf = (ls["wn_lsf"] % 256) if ls.get("wn_lsf") is not None else wnt_raw
    eff_dn = ls["dn"] if ls.get("dn") is not None else 1

    _check_int_range("dt_ls", eff_dt_ls, 8, True)
    _check_int_range("dt_lsf", eff_dt_lsf, 8, True)
    _check_int_range("wn_lsf", eff_wn_lsf, 8, False)
    _check_int_range("dn", eff_dn, 8, False, min_val=1, max_val=7)

    return {
        "a0_raw": a0_raw,
        "a1_raw": a1_raw,
        "alpha_raw": alpha_raw,
        "beta_raw": beta_raw,
        "dn_raw": eff_dn,
        "dt_ls_raw": eff_dt_ls,
        "dt_lsf_raw": eff_dt_lsf,
        "tot_raw": tot_raw,
        "wn_lsf_raw": eff_wn_lsf,
        "wnt_raw": wnt_raw,
    }


def build_sv_health_table(records):
    """Build 1..32 SV 6-bit health map from smallest-toe record per PRN, else 63 (111111)."""
    by_prn = {}
    for rec in records:
        prn = rec["prn"]
        cur = by_prn.get(prn)
        key = (rec["toe_week"], rec["toe_raw"], rec["iodc_raw"])
        if cur is None or key < cur[0]:
            by_prn[prn] = (key, rec["sv_health_raw"])
    return {prn: (by_prn[prn][1] if prn in by_prn else 0b111111) for prn in range(1, 33)}


def _alternating_payload_words(sv_or_page_id):
    """Build W3..W10 data24 with Data ID 01, 6-bit ID, and alternating 1010... bits.

    Word 3 bits 9..24 = 0xAAAA (16 bits, starting with bit 9 = 1, bit 10 = 0).
    Words 4..9 bits 1..24 = 0xAAAAAA (24 bits each, starting with bit 1 = 1).
    Word 10 bits 1..22 = 0x2AAAAA (22 bits, starting with bit 1 = 1, shifted << 2).
    """
    w3 = (LNAV_DATA_ID << 22) | ((sv_or_page_id & 0x3F) << 16) | 0xAAAA
    w4_9 = [0xAAAAAA] * 6
    w10 = 0x2AAAAA << 2
    return [w3] + w4_9 + [w10]


def encode_sf4_page(page, tow_start_s, page18_params, health_by_prn):
    """Encode Subframe 4 page 1..25 (Figure 20-1 sh. 4, 6-11, Section 20.3.3.5.1)."""
    if not (1 <= page <= 25):
        raise ReferenceError("SF4 page must be in 1..25, got %r" % (page,))

    if page in SF4_ALMANAC_PAGES:
        # Dummy SV: Data ID 01, SV ID 0, alternating 1010... with valid parity.
        words3_10 = _alternating_payload_words(0)
    elif page in SF4_RESERVED_PAGES:
        # Reserved SF4 page: Data ID 01, Table 20-V page ID, alternating 1010...
        words3_10 = _alternating_payload_words(SF4_TABLE_20_V_PAGE_ID[page])
    elif page == 13:
        # NMCT (Figure 20-1 sh. 10, Section 20.3.3.5.1.9): AI = 10, 30 ERDs = 100000.
        items = [(LNAV_DATA_ID, 2), (52, 6), (0b10, 2)] + [(0b100000, 6)] * 30
        bits190, nbits = _pack_bits(items)
        assert nbits == 190
        words3_10 = _split_190_to_words3_10(bits190)
    elif page == 17:
        # Special messages (Figure 20-1 sh. 11, Section 20.3.3.5.1.8): 22 ASCII spaces (0x20), 6b reserved = 0.
        items = [(LNAV_DATA_ID, 2), (55, 6)] + [(0x20, 8)] * 22 + [(0, 6)]
        bits190, nbits = _pack_bits(items)
        assert nbits == 190
        words3_10 = _split_190_to_words3_10(bits190)
    elif page == 18:
        # Ionospheric & UTC data (Figure 20-1 sh. 8, Tables 20-IX & 20-X).
        p18 = page18_params
        items = [
            (LNAV_DATA_ID, 2),
            (56, 6),
            (_twos_comp(p18["alpha_raw"][0], 8), 8),
            (_twos_comp(p18["alpha_raw"][1], 8), 8),
            (_twos_comp(p18["alpha_raw"][2], 8), 8),
            (_twos_comp(p18["alpha_raw"][3], 8), 8),
            (_twos_comp(p18["beta_raw"][0], 8), 8),
            (_twos_comp(p18["beta_raw"][1], 8), 8),
            (_twos_comp(p18["beta_raw"][2], 8), 8),
            (_twos_comp(p18["beta_raw"][3], 8), 8),
            (_twos_comp(p18["a1_raw"], 24), 24),
            (_twos_comp(p18["a0_raw"], 32), 32),  # W7 b1-24 (24 MSBs) + W8 b1-8 (8 LSBs)
            (p18["tot_raw"], 8),
            (p18["wnt_raw"], 8),
            (_twos_comp(p18["dt_ls_raw"], 8), 8),
            (p18["wn_lsf_raw"], 8),
            (p18["dn_raw"], 8),
            (_twos_comp(p18["dt_lsf_raw"], 8), 8),
            (0, 14),  # W10 b9-22 reserved for system use
        ]
        bits190, nbits = _pack_bits(items)
        assert nbits == 190
        words3_10 = _split_190_to_words3_10(bits190)
    elif page == 25:
        # A-S flags (0) & SV config (001) for SV 1..32, 2b reserved, SV 25..32 health, 4b reserved.
        items = [(LNAV_DATA_ID, 2), (63, 6)]
        items += [(0b0001, 4)] * 32
        items.append((0, 2))  # W8 b17-18 reserved for system use
        for prn in range(25, 33):
            items.append((health_by_prn[prn], 6))
        items.append((0, 4))  # W10 b19-22 reserved for system use
        bits190, nbits = _pack_bits(items)
        assert nbits == 190
        words3_10 = _split_190_to_words3_10(bits190)
    else:
        raise AssertionError("unhandled SF4 page %d" % page)

    return encode_subframe(tow_start_s, 4, words3_10)


def encode_sf5_page(page, frame_week, tow_start_s, health_by_prn):
    """Encode Subframe 5 page 1..25 (Figure 20-1 sh. 4-5, Section 20.3.3.5.1)."""
    if not (1 <= page <= 25):
        raise ReferenceError("SF5 page must be in 1..25, got %r" % (page,))

    if 1 <= page <= 24:
        # Dummy SV: Data ID 01, SV ID 0, alternating 1010... with valid parity.
        words3_10 = _alternating_payload_words(0)
    else:
        # Page 25: Data ID 01, Page ID 51, toa=0, WNa=frame_week%256, SV 1..24 health, 22b reserved=0.
        items = [
            (LNAV_DATA_ID, 2),
            (51, 6),
            (0, 8),  # toa count = 0
            (frame_week % 256, 8),  # WNa
        ]
        for prn in range(1, 25):
            items.append((health_by_prn[prn], 6))
        items.append((0, 22))  # W10 b1-6 reserved + b7-22 reserved for system use
        bits190, nbits = _pack_bits(items)
        assert nbits == 190
        words3_10 = _split_190_to_words3_10(bits190)

    return encode_subframe(tow_start_s, 5, words3_10)


def page_number_for_tow(tow_start_s):
    """Return 1..25 page number of SF4/SF5 for a subframe starting at `tow_start_s`."""
    frame_idx = tow_start_s // FRAME_DURATION_S
    return (frame_idx % PAGES_PER_CYCLE) + 1


# --------------------------------------------------------------------------
# Fixture generation, determinism, and CLI
# --------------------------------------------------------------------------


def dumps(obj):
    """Deterministic JSON: sorted keys, shortest round-trip floats (repr), LF."""
    return json.dumps(obj, indent=1, sort_keys=True, ensure_ascii=True, allow_nan=False) + "\n"


def _file_sha256(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def build_fixtures(rinex2_path, rinex3_path, dt_ls=DEFAULT_DT_LS):
    """Build orbit.json, lnav.json, and metadata from the two RINEX input files."""
    with open(rinex2_path, "r", encoding="ascii") as f:
        r2_text = f.read()
    with open(rinex3_path, "r", encoding="ascii") as f:
        r3_text = f.read()

    r2 = parse_rinex2_nav(r2_text)
    r3 = parse_rinex3_nav(r3_text)

    r2_records = sorted(r2["records"], key=record_key)
    r3_records = sorted(r3["records"], key=record_key)

    # Verify unique canonical keys in RINEX 2.
    r2_keys = [record_key(rec) for rec in r2_records]
    if len(set(r2_keys)) != len(r2_keys):
        raise ReferenceError("duplicate (prn, toe_week, toe_sow, iodc) key in RINEX 2")

    # Set of canonical raw tuples for exact raw equality lookup from RINEX 3.
    r2_raw_set = {tuple(sorted(rec.items())) for rec in r2_records}

    # --- Build orbit.json ---
    orbit_r2_entries = []
    for rec in r2_records:
        epochs = [evaluate_orbit_decimal(rec, dt) for dt in ORBIT_DT_OFFSETS_S]
        orbit_r2_entries.append({
            "epochs": epochs,
            "key": record_key_dict(rec),
            "raw": rec,
        })

    orbit_r3_entries = []
    for rec in r3_records:
        orbit_r3_entries.append({
            "identical_raw_in_rinex2": tuple(sorted(rec.items())) in r2_raw_set,
            "key": record_key_dict(rec),
            "raw": rec,
        })

    orbit_doc = {
        "constants": {
            "c_m_s": SPEED_OF_LIGHT_M_S,
            "f_rel_s_sqrt_m": F_REL_S_SQRT_M,
            "icd_pi": ICD_PI,
            "j2": J2_OBLATE,
            "mu_m3_s2": MU_M3_S2,
            "omega_e_rad_s": OMEGA_E_RAD_S,
            "re_m": RE_M,
        },
        "dt_offsets_s": list(ORBIT_DT_OFFSETS_S),
        "method": (
            "All parameters quantised to ICD integer raw = round(value / LSB) with angles "
            "first divided by ICD pi = 3.1415926535898; orbit and clock evaluated strictly "
            "from dequantised values in 50-digit Decimal arithmetic (Kepler residual < 1e-45 rad) "
            "and rounded once to IEEE-754 float64 (position accuracy <= 0.5 ULP ~ 2 nm, "
            "well below 1 um). accel_deriv_m_s2 is d(velocity)/dt via 8th-order central finite "
            "difference of Table 20-IV sh. 3 velocity with h = 0.01 s in 50-digit Decimal "
            "(achieved accuracy < 1e-40 m/s^2 before float64 rounding, <= 0.5 ULP ~ 1e-16 m/s^2). "
            "accel_icd_m_s2 is Table 20-IV sh. 4. dtsv_s includes polynomial + relativistic term "
            "WITHOUT T_GD; tgd_s is reported separately."
        ),
        "rinex2_file": os.path.basename(rinex2_path),
        "rinex2_records": orbit_r2_entries,
        "rinex3_file": os.path.basename(rinex3_path),
        "rinex3_records": orbit_r3_entries,
        "schema_version": SCHEMA_VERSION,
        "source": "IS-GPS-200N Sections 20.3.3.3.3.1, 20.3.3.3.3.2, 20.3.3.4.3, Tables 20-I, 20-III, 20-IV",
    }

    # --- Build lnav.json ---
    page18_params = quantise_sf4_page18_params(r2["header"], dt_ls=dt_ls)
    health_by_prn = build_sv_health_table(r2_records)

    ephemeris_subframes = []
    for rec in r2_records:
        if rec["prn"] not in LNAV_EPHEMERIS_PRNS:
            continue
        f_wk, f_tow = frame_start_for_record(rec)
        sf1_w = encode_sf1(rec, f_wk, f_tow)
        sf2_w = encode_sf2(rec, f_tow + 6)
        sf3_w = encode_sf3(rec, f_tow + 12)
        for sf_id, offset_s, words30 in ((1, 0, sf1_w), (2, 6, sf2_w), (3, 12, sf3_w)):
            ephemeris_subframes.append({
                "iodc": rec["iodc_raw"],
                "prn": rec["prn"],
                "subframe_id": sf_id,
                "toe_sow": rec["toe_raw"] * 16,
                "tow_s": f_tow + offset_s,
                "week": f_wk,
                "words": format_words_hex(words30),
            })

    # Full 25-page (750 s) cycle of SF4 and SF5 for LNAV_CYCLE_PRN starting at LNAV_CYCLE_START_TOW_S.
    cycle_subframes = []
    for frame_offset in range(PAGES_PER_CYCLE):
        frame_tow = LNAV_CYCLE_START_TOW_S + frame_offset * FRAME_DURATION_S
        sf4_tow = frame_tow + 18
        sf5_tow = frame_tow + 24
        page = page_number_for_tow(sf4_tow)
        assert page == frame_offset + 1
        cycle_subframes.append({
            "page": page,
            "prn": LNAV_CYCLE_PRN,
            "subframe_id": 4,
            "tow_s": sf4_tow,
            "week": LNAV_CYCLE_WEEK,
            "words": format_words_hex(encode_sf4_page(page, sf4_tow, page18_params, health_by_prn)),
        })
        cycle_subframes.append({
            "page": page,
            "prn": LNAV_CYCLE_PRN,
            "subframe_id": 5,
            "tow_s": sf5_tow,
            "week": LNAV_CYCLE_WEEK,
            "words": format_words_hex(encode_sf5_page(page, LNAV_CYCLE_WEEK, sf5_tow, health_by_prn)),
        })

    # Week-boundary frames: last frame of week 2320 (Page 10, HOW wraps to 0 in SF5)
    # and first frame of week 2321 (Page 1, page numbering resets).
    week_boundary_subframes = []
    for b_week, frame_tow in ((LNAV_CYCLE_WEEK, SECONDS_PER_WEEK - FRAME_DURATION_S), (LNAV_CYCLE_WEEK + 1, 0)):
        sf4_tow = frame_tow + 18
        sf5_tow = frame_tow + 24
        page = page_number_for_tow(sf4_tow)
        week_boundary_subframes.append({
            "page": page,
            "prn": LNAV_CYCLE_PRN,
            "subframe_id": 4,
            "tow_s": sf4_tow,
            "week": b_week,
            "words": format_words_hex(encode_sf4_page(page, sf4_tow, page18_params, health_by_prn)),
        })
        week_boundary_subframes.append({
            "page": page,
            "prn": LNAV_CYCLE_PRN,
            "subframe_id": 5,
            "tow_s": sf5_tow,
            "week": b_week,
            "words": format_words_hex(encode_sf5_page(page, b_week, sf5_tow, health_by_prn)),
        })

    lnav_doc = {
        "conventions": {
            "aodo_raw": AODO_NMCT_INVALID,
            "cycle_prn": LNAV_CYCLE_PRN,
            "cycle_start_tow_s": LNAV_CYCLE_START_TOW_S,
            "cycle_week": LNAV_CYCLE_WEEK,
            "dt_ls_s": dt_ls,
            "ephemeris_prns": list(LNAV_EPHEMERIS_PRNS),
            "page18_raw": page18_params,
            "sv_health_table": {str(k): health_by_prn[k] for k in range(1, 33)},
            "word_format": "8-digit lowercase hex of 30-bit transmitted word (MSB = D1, LSB = D30)",
        },
        "cycle_subframes": cycle_subframes,
        "ephemeris_subframes": ephemeris_subframes,
        "method": (
            "Full 300-bit LNAV subframes (ten 30-bit transmitted words D1..D30, MSB = D1) "
            "per IS-GPS-200N Figure 20-1, Figure 20-2, Tables 20-I/III/V/IX/X/XIV. "
            "TLM preamble 10001011, message=0, ISF=0, reserved=0. HOW truncated TOW = "
            "((tow_s // 6) + 1) % 100800, alert=0, A-S=0. SF1-3 encoded at frame start "
            "ceil((toe - 7200) / 30) * 30 with WN = frame_week % 1024 and AODO = 31. "
            "SF4/5 almanac pages use dummy SV (Data ID 01, SV ID 0) with alternating data "
            "bits starting with 1 and valid parity; reserved SF4 pages use Table 20-V Page ID "
            "with alternating data bits starting with 1 and valid parity; SF4 P13 uses AI=10 "
            "and 30 ERDs=100000; SF4 P17 uses 22 ASCII spaces; SF4 P18 uses RINEX 2 header "
            "iono/UTC with dt_LS=dt_LSF=18, WN_LSF=WN_t%256, DN=1; SF4/5 P25 use smallest-toe "
            "health per PRN (or 63 if absent), A-S=0, config=001, toa=0, WNa=week%256. "
            "Words 2 and 10 solve t bits (23, 24) for D29=D30=0."
        ),
        "rinex2_file": os.path.basename(rinex2_path),
        "schema_version": SCHEMA_VERSION,
        "source": "IS-GPS-200N Sections 20.3.2-20.3.5, Figures 20-1, 20-2, 20-5, 3-16, Tables 20-I through 20-XIV",
        "week_boundary_subframes": week_boundary_subframes,
    }

    return orbit_doc, lnav_doc


def generate(rinex2_path, rinex3_path, out_dir, dt_ls=DEFAULT_DT_LS):
    """Write orbit.json, lnav.json, and index.json into `out_dir`."""
    os.makedirs(out_dir, exist_ok=True)
    orbit_doc, lnav_doc = build_fixtures(rinex2_path, rinex3_path, dt_ls=dt_ls)

    documents = {
        "lnav.json": lnav_doc,
        "orbit.json": orbit_doc,
    }

    written = []
    for name in sorted(documents.keys()):
        doc = documents[name]
        raw_bytes = dumps(doc).encode("ascii")
        with open(os.path.join(out_dir, name), "wb") as f:
            f.write(raw_bytes)
        entry = {
            "file": name,
            "sha256": hashlib.sha256(raw_bytes).hexdigest(),
        }
        if name == "orbit.json":
            entry["orbit_evaluations"] = sum(len(r["epochs"]) for r in doc["rinex2_records"])
            entry["rinex2_records"] = len(doc["rinex2_records"])
            entry["rinex3_records"] = len(doc["rinex3_records"])
        elif name == "lnav.json":
            entry["cycle_subframes"] = len(doc["cycle_subframes"])
            entry["ephemeris_subframes"] = len(doc["ephemeris_subframes"])
            entry["total_subframes"] = (
                len(doc["ephemeris_subframes"])
                + len(doc["cycle_subframes"])
                + len(doc["week_boundary_subframes"])
            )
            entry["week_boundary_subframes"] = len(doc["week_boundary_subframes"])
        written.append(entry)

    inputs = [
        {
            "file": os.path.basename(rinex2_path),
            "records": len(orbit_doc["rinex2_records"]),
            "sha256": _file_sha256(rinex2_path),
        },
        {
            "file": os.path.basename(rinex3_path),
            "records": len(orbit_doc["rinex3_records"]),
            "sha256": _file_sha256(rinex3_path),
        },
    ]

    index_doc = {
        "files": sorted(written, key=lambda e: e["file"]),
        "generator": "tests/reference/gnss_reference.py",
        "inputs": sorted(inputs, key=lambda e: e["file"]),
        "regenerate": (
            "python3 -I tests/reference/gnss_reference.py generate "
            "--rinex2 examples/gnss/%s --rinex3 examples/gnss/%s --out tests/reference/gnss"
            % (DEFAULT_RINEX2_NAME, DEFAULT_RINEX3_NAME)
        ),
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
        with open(os.path.join(checked_in_dir, name), "rb") as fa, open(
            os.path.join(generated_dir, name), "rb"
        ) as fb:
            if fa.read() != fb.read():
                diffs.append("%s differs" % name)
    return diffs


def main(argv=None):
    here = os.path.dirname(os.path.abspath(__file__))
    default_r2 = _default_rinex_path(here, DEFAULT_RINEX2_NAME)
    default_r3 = _default_rinex_path(here, DEFAULT_RINEX3_NAME)
    default_out = os.path.join(here, FIXTURE_DIR)

    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="cmd", required=True)

    g = sub.add_parser("generate", help="write GNSS orbit and LNAV fixtures into a directory")
    g.add_argument("--rinex2", default=default_r2, help="RINEX 2.11 GPS navigation file")
    g.add_argument("--rinex3", default=default_r3, help="RINEX 3.04 GNSS navigation file")
    g.add_argument("--out", default=default_out, help="output fixture directory")

    c = sub.add_parser("check", help="regenerate into a temporary directory and compare with checked-in fixtures")
    c.add_argument("--rinex2", default=default_r2, help="RINEX 2.11 GPS navigation file")
    c.add_argument("--rinex3", default=default_r3, help="RINEX 3.04 GNSS navigation file")
    c.add_argument("--out", "--fixtures", dest="out", default=default_out, help="checked-in fixture directory")

    args = parser.parse_args(argv)

    if args.cmd == "generate":
        idx = generate(args.rinex2, args.rinex3, args.out)
        for e in idx["files"]:
            if e["file"] == "orbit.json":
                counts = "%d R2 (%d evals), %d R3" % (
                    e["rinex2_records"], e["orbit_evaluations"], e["rinex3_records"]
                )
            else:
                counts = "%d subframes" % e["total_subframes"]
            print("%-14s  %-28s  sha256=%s" % (e["file"], counts, e["sha256"][:16]))
        return 0

    with tempfile.TemporaryDirectory() as tmp:
        generate(args.rinex2, args.rinex3, tmp)
        diffs = compare_dirs(args.out, tmp)
    if diffs:
        for line in diffs:
            print("MISMATCH: " + line, file=sys.stderr)
        return 1
    print("fixtures match the generator")
    return 0


if __name__ == "__main__":
    sys.exit(main())
