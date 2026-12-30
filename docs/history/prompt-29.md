# Prompt 29: atmospheric propagation (2026-12-30)

Tropospheric and ionospheric delays on every path, off by default. The envelope and the carrier take different delays. Contracts §32, design text in `project_plan.md` ("Atmosphere"). The user approved the design and the five decisions below before implementation.

## What was built

- **Models** (`iqsim_geo::atmosphere`): `troposphere` (refractivity integral over the P.835-7 or a surface-weather profile; Saastamoinen with Niell or cosecant mapping), `ionosphere` (Klobuchar, thin-shell TEC), `ionex` (strict IONEX 1.0/1.1 reader and Sun-fixed interpolation) and `delay` (`AtmosphereModel::excess` → `Excess` with delays, rates, TEC and the formula branch).
- **Geometry** (`iqsim-runtime`, `geometry.rs`, `geometry/excess.rs`): each evaluation has an envelope delay τ + T + I and a carrier delay τ + T − I. Epoch cuts use the waveform's emission instant; trajectory knots, attitude and gain keep the geometric one. New split reason `atmosphere`.
- **Behavior:** `LinkModel::set_atmosphere`, delays in reports and arrivals, `ArrivalSpan::early`, wider windows only for links that can have an excess (§32.5).
- **Relays** apply it to each leg at that leg's carrier. Live maneuvers rebuild links and scenes with it. Live retunes below 100 MHz are rejected with an ionosphere.
- **Scenario:** `[atmosphere]` with `troposphere`, `ionosphere`, `broadcast` and `gps_utc_offset`; a `Temperature` unit; validation, lint warnings, regenerated schema; [example](../../examples/atmosphere_leo.toml).
- **Assets:** IONEX files are hashed `ionex_map` assets. Changed bytes reject replay, and bundles relocate them.
- **Truth:** schema 6 with an atmosphere: delay parts per link, `atmosphere.paths` and the Parquet table `path_delays` at the truth-state interval.
- **References:** `tests/reference/atmosphere_reference.py`, standard library only, with fixtures and 18 self-tests.

## User decisions

1. Truth schema 6 is written only with `[atmosphere]`. Other runs keep schema 5 byte for byte.
2. With an ionosphere every carrier must be at least 100 MHz. Lint warns when a channel is too wide for one delay across its band.
3. Klobuchar is implemented as published, including its step of 2.07 % of the amplitude at |x| = 1.57. The fit splits there and logs it. Prompt 31 should avoid those times or use IONEX.
4. IONEX follows the format: geocentric latitude, UT, interpolation between Sun-fixed maps. A missing value that is needed is an error.
5. The scenario epoch is UTC. An optional GPS − UTC offset defaults to 18 s from 2017 and is required before that with Klobuchar. Maps must cover the run.

## Tests and measurements

| Check | Result |
| --- | --- |
| Klobuchar, Saastamoinen, Niell, saturation, IONEX against Python | Klobuchar 10⁻¹⁸ s, IONEX 10⁻⁹ relative (limit 1 mm at L1) |
| Refractivity integral against adaptive Simpson, 39 paths | within 10 nm for the P.835 profile, horizon and grazing rays included |
| Integral against Saastamoinen + Niell, 15° to 90° | −0.13 to −0.52 % (limit 1.5 %) |
| Zenith and horizon | 2.401 m and 87.8 m |
| Code minus carrier over 600 s of a satellite pass, rendered IQ | follows 2·I from 1.5 to 6.05 m, well inside the delay and phase budgets, one published Klobuchar step |
| Link below the shell, ionosphere on or off | bit-identical samples |
| Threads 1 and 7, replay | identical |
| CPU and CUDA, example | identical samples and manifest hash |

`cargo xtask ci` passed (975 passed, 8 ignored, after the review fixes). `cargo xtask gpu-test` passed on the RTX 3060 and GTX 1660 SUPER.

**Fit cost** (release, 1 ms blocks, CPU per ms of signal and link): troposphere 0.15 ms for ground to space and 0.05 ms for an aircraft link; Klobuchar 0.02 ms.

**Goldens:** one new, `runtime/atmosphere_leo`. No existing golden changed.

## Findings during the work

- The first layout of the integral cut panels where a spherical approximation crossed each height. It missed the 51 and 71 km layers (2.7 µm) and converged slowly on near-horizontal rays (61 µm on a 60 km ground link). Newton steps on the geodetic height fixed both.
- The IONEX reader first tested grid steps with `x·10` exactly, which rejected values such as 1.1°. It now rounds to tenths and has a test.

## Deviations and approximations

- The transmitter's state is taken at the geometric emission instant (§32.1). The range error is at most v/c of the excess.
- No ray bending, no tropospheric loss, no higher-order ionosphere, no scintillation. The k-factor stays for visibility only.
- Surface-profile fixtures agree to 0.3 µm, not 10 nm, because the reference rounds the gas constant.

## Dependencies

None. No crate edge or GPU kernel changed. IONEX dates reuse chrono through the existing sgp4 package.

## How the work was split

agy researched the sources and wrote the Python references. Codex wrote the IONEX reader, the scenario section and the resolver until its usage limit; Claude Code reviewed and finished that part and wrote the models, geometry, behavior, truth and integration.

## Open questions

- Should `cargo xtask ci` run the Python reference checks? (same question as 23a)
- Should a run be able to replace the P.835 mean atmosphere by a seasonal or tabulated profile?

## Review (agy, independent, read-only copy)

agy reviewed the whole diff and reported ten findings. Each was checked against the code, and the IONEX ones against the format's text (Schaer et al. 1998).

| # | Finding | Outcome |
| --- | --- | --- |
| 1 | IONEX epochs written as `24 0 0` were rejected | Accepted now. The format's own examples use 0 h of the next day, but the meaning is unambiguous |
| 2 | `EXPONENT` was local to one map | Fixed. It "defin[es] the unit of the values listed in the following data block(s)", and the format's example 2 changes it between blocks. The Python reference made the same mistake and was fixed too. Map 4 of `synthetic.ionex` now restates its exponent, so no reference value changed |
| 3 | A platform just under the IONEX shell could get an infinite delay or rate | Fixed. The obliquity is limited to 10 (contracts §32.3) |
| 4 | Arrival windows were sized from the direct ray's own ionospheric delay, so a reflection through denser air could be dropped silently | Fixed. The margin is a bound of the whole model (§32.5), and the fit checks both ends of each reflected stretch |
| 5 | Optional header records and negative TEC values | Rejected. The format does not mark `INTERVAL`, `MAPPING FUNCTION` or `END OF FILE` as optional. A negative TEC stays an error that names its line |
| 6 | The closed-form troposphere used height above the ellipsoid, not sea level | Fixed. The error was about 2 cm at zenith for a 65 m geoid |
| 7 | An ionospheric step can move the waveform clock back across an operator epoch or a source's end | Fixed (§32.1) |
| 8 | Windows were widened where no delay is possible | Fixed with 4 |
| 9 | `atmosphere.paths` ignored live retunes and the sampling clock's offset, and mixed two instants for a filtered CW tone | Fixed. Emitters added live still have no rows, as in `links` |
| 10 | IONEX coverage ignored sampling-clock offsets | Fixed. Up to 1 s outside the maps is allowed |

New tests cover 1, 2, 3, 4, 6, 8, 9 (retunes and clock offset), 10 and the epoch cuts of 7. Two parts have no test of their own: the source-end check of 7, and the filtered-tone instant in 9.
