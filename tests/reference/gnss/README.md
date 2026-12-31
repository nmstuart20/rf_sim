# GNSS Broadcast Orbit, Clock, and LNAV Reference Fixtures

Generated offline from IS-GPS-200N (01-AUG-2022) by `gnss_reference.py` (Python 3.9+ standard library only).

## Files

- `orbit.json`: All 108 GPS broadcast records from `brdc1800_24n_subset.24n` (RINEX 2.11), quantised to ICD integers and evaluated strictly from dequantised parameters at `dt_s` ∈ `{-7200, -5400.123456, -1800, 0, +1234.567, +7200}` s (648 evaluations): ECEF position (`position_m`), Table 20-IV sh. 3 velocity (`velocity_m_s`), 8th-order numerical derivative of velocity (`accel_deriv_m_s2`), Table 20-IV sh. 4 gravity+$J_2$ acceleration (`accel_icd_m_s2`), SV clock offset without $T_{GD}$ (`dtsv_s`), clock rate (`dtsv_rate_s_s`), $T_{GD}$ (`tgd_s`), and eccentric anomaly (`ek_rad`). Also includes raw quantised integer fields for all 11 GPS (`G`) records from `BRDC00IGS_R_20241800000_01D_MN_subset.rnx` (RINEX 3.04) with an `identical_raw_in_rinex2` match flag.
- `lnav.json`: 102 full 300-bit LNAV subframes (ten 30-bit transmitted words $D_1 \dots D_{30}$ in 8-digit lowercase hex, MSB = $D_1$):
  - `ephemeris_subframes` (48): Subframes 1–3 for every RINEX 2 record of PRNs 5, 13, 17, 30 at frame start $\lceil (t_{oe} - 7200) / 30 \rceil \cdot 30$.
  - `cycle_subframes` (50): All 25 pages of Subframes 4 and 5 for PRN 5 over one 750 s cycle starting at week 2320, TOW 468000 s (Page 1).
  - `week_boundary_subframes` (4): Subframes 4 and 5 for the last frame of week 2320 (Page 10, TOW 604788 / 604794 s; HOW TOW wraps to 0) and the first frame of week 2321 (Page 1, TOW 18 / 24 s; page numbering resets).
- `index.json`: Input and output file names, record/subframe counts, and SHA-256 digests.

## Numerical Precision

Orbit, clock, and `accel_deriv_m_s2` are computed in 50-digit decimal arithmetic (`decimal.Decimal`) with Kepler residual $< 10^{-45}\text{ rad}$ and an 8th-order central finite difference ($h = 0.01\text{ s}$, truncation + roundoff error $< 10^{-40}\text{ m/s}^2$) before rounding once to IEEE-754 binary64 ($\le 0.5\text{ ULP}$, i.e., $\approx 2\text{ nm}$ for position and $\approx 10^{-16}\text{ m/s}^2$ for acceleration).

## Regenerating and Checking

```sh
python3 -I tests/reference/gnss_reference.py generate \
    --rinex2 examples/gnss/brdc1800_24n_subset.24n \
    --rinex3 examples/gnss/BRDC00IGS_R_20241800000_01D_MN_subset.rnx \
    --out tests/reference/gnss

python3 -I tests/reference/gnss_reference.py check
python3 -I -m unittest discover -s tests/reference -p 'test_gnss_reference.py' -v
```
