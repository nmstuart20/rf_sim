# Atmospheric RF Delay Reference Fixtures

Independent Python 3.9 (stdlib-only) reference fixtures for tropospheric and ionospheric RF propagation delays. Generated deterministically by `tests/reference/atmosphere_reference.py`.

## Constants & Conventions

- SI units throughout (metres, seconds, hertz, radians) except explicit meteorological/ionospheric fields (`pressure_hpa`, `vapour_hpa`, `t_c`, `day_of_year`, `tecu`).
- Speed of light: `c = 299792458` m/s.
- WGS84 ellipsoid: `a = 6378137` m, `f = 1 / 298.257223563`.
- JSON files use sorted keys, ASCII encoding, LF endings, and shortest round-trip IEEE-754 floats (`repr`).

## Sources & Definitions

| Fixture | Published Source | Model Summary |
|---|---|---|
| `klobuchar.json` (46 cases) | IS-GPS-200N §20.3.3.5.2.5, Fig. 20-4 | Klobuchar L1 delay scaled by `(1575.42e6 / f)^2`; `el < 0` evaluated at `0`; `phi_i` clamped to `±0.416` sc; `phi_m = phi_i + 0.064 cos((lam_i - 1.617) pi)`; local time wrapped to `[0, 86400)`; `PER >= 72000` s; `AMP >= 0`; day polynomial for `|x| < 1.57`, else `5 ns * F`. |
| `saastamoinen.json` (44 cases) | Saastamoinen (1972); Davis et al. (1985); Niell (1996) *JGR* 101(B2), Table 3 & Eqs. (4)–(6) | `zhd_m = 0.0022768 P / (1 - 0.00266 cos(2 phi) - 0.00028 h_km)`, `zwd_m = 0.002277 (1255/T + 0.05) e`; Niell hydrostatic (incl. height correction `a=2.53e-5, b=5.49e-3, c=1.14e-3`) and wet continued-fraction mapping functions interpolated linearly in `|lat|` clamped to `[15, 75]` deg with `+0.5` yr southern-hemisphere phase shift (`doy` Jan 1 0h = `1.0`); cosecant `(zhd + zwd) / sin(el)`. |
| `saturation.json` (16 cases) | ITU-R P.453-14 (08/2019), Annex 1 §2, Eqs. (9)–(11) | Liquid-water saturation vapour pressure `EF = 1 + 1e-4[7.2 + P(0.0320 + 5.9e-6 t^2)]`, `e_s = EF * 6.1121 * exp((18.678 - t/234.5) t / (t + 257.14))`. |
| `refractivity.json` (40 profile, 39 path) | ITU-R P.835-7 (08/2024) Annex 1 §1.1; ITU-R P.453-14 Eq. (2) | Two `N(h)` profiles (`h < 0` uses `N(0)`, zero at and above top): **reference** P.835-7 global atmosphere (`H = 6356.766 h / (6356.766 + h)` km, constant `34.163`, total pressure scaled by `pressure_scale`, `rho = 7.5 exp(-h/2 km)` without mixing-ratio floor, `e = rho T / 216.7`, top `86 km`, `N = 77.6 P/T - 5.6 e/T + 3.75e5 e/T^2`) and **surface** exponential (`Hh = 287.05307 T0 / 9.784`, wet scale `2000 m`, top `100 km`). Straight-line ECEF path integral `1e-6 ∫ N(h) ds` over WGS84 ellipsoidal height via exact breakpoints (tangent point, sea level, layer boundaries, top) and adaptive Simpson quadrature converged to `<= 1e-8 m`. |
| `ionex.json` (48 cases) + `synthetic.ionex` | Schaer, Gurtner & Feltens (1998), IONEX 1.0 | Strict fixed-column IONEX 1.0 grid (`85..-85` by `-10` deg, `-180..180` by `20` deg, `R = 6371 + 450 km`, 4 TEC maps `2026-01-01 22:00 UT` to `2026-01-02 04:00 UT` at `7200 s` interval, header `EXPONENT -1`, map 3 sets `EXPONENT -2` and map 4 sets it back, plus one skipped RMS map). Straight-segment pierce with `R_shell` (all zero unless exactly one endpoint has `r > R_shell`), `COSZ` mapping `1/|cos|`, Method 3 Sun-fixed rotated linear time interpolation, bilinear spatial interpolation (lat clamped to `[-85, 85]`, lon wrapped), `delay_s = 40.3e16 * STEC / (c f^2)`. |

## File Layout

- `tests/reference/atmosphere_reference.py` — independent models, IONEX generator/parser, fixture generator & checker CLI.
- `tests/reference/test_atmosphere_reference.py` — `unittest` self-tests (hand checks, analytic limits, independent quadrature cross-check, IONEX format checks, determinism & round-trip).
- `tests/reference/atmosphere/`
  - `klobuchar.json`, `saastamoinen.json`, `saturation.json`, `refractivity.json`, `ionex.json`, `index.json`
  - `synthetic.ionex`
  - `README.md`

## Commands

Run from the repository root:

```bash
# Regenerate all fixtures and synthetic.ionex
python3 -I tests/reference/atmosphere_reference.py generate --out tests/reference/atmosphere

# Verify checked-in fixtures match the generator byte-for-byte
python3 -I tests/reference/atmosphere_reference.py check

# Run self-tests
python3 -I -m unittest discover -s tests/reference -p 'test_atmosphere_reference.py' -v
```
