# Prompt 23g — Direct and reflected paths at geometry time (2026-12-19)

Codex started this session, got plan approval and wrote the implementation and tests. It hit its usage limit while Clippy and the timing run were in flight. Claude Code picked it up from the Codex transcript, then reran Clippy and the tests, took the release timings, wrote §26.6 and this handoff, and ran CI. The code needed no changes after the handoff.

## Approved plan

1. Keep the existing direct ECI solver. Apply the configured terrain diffraction once to the installed complex gain.
2. Solve both reflected leg times in the rotating bounce frame, forward from emission and backward from acquisition. Derive Doppler from the two rays, and reuse the exact phase, waveform coordinate and response math for each path.
3. Test clear and obstructed links, a planar mirror, moving Doppler, clock timing, mounted antennas and forward/inverse agreement. Measure terrain query cost, update contracts and handoffs, and run `cargo xtask ci`.

Fitting, scheduling and public activation stay in 23h–23j.

## What was built

[Contracts §26.6](../contracts.md#266-geometry-time-path-evaluation-prompt-23g) has the full rules.

- [geometry/paths.rs](../../crates/iqsim-runtime/src/geometry/paths.rs) (new module, re-exported from `iqsim_runtime::geometry`):
  - `Propagation { settings, terrain }` and `Propagation::solve`. Both inverse (`BoundarySide::Receive`) and forward (`BoundarySide::Emit`) queries are supported.
  - `LinkPaths<T> { direct, reflected }`, `PathSolution`, `Interaction::{Direct, Reflected}` and `ExactPath`.
  - `PathModel::exact_paths` evaluates both rays at a `ClockMap` sample.
- Direct ray: §14 light time, §26.1 clearance with the resolved k, §26.2 diffraction. The complex installed gain is multiplied by `voltage_factor` once. Delay, phase and coordinate are unaffected by obstruction.
- Reflected ray:
  - Timing: a fixed-point solve of the bounce instant and the free endpoint. Each endpoint is rotated into the bounce-time Earth-fixed frame over its own leg, as 23d asked.
  - τ̇: analytic, including the moving specular point on a facet and Earth rotation.
  - Gain: 23e's `reflected_gain` with TX at emission and RX at reception, each on its own ray (lever arms, airframe shadow), and material from `ground.at(carrier_uhz)`.
- [geometry.rs](../../crates/iqsim-runtime/src/geometry.rs): `eval` is split into `receive_instant` (ClockMap instant plus the CW τ_g shift), `eval_ray` (the exact model for any τ, τ̇, range and coupling) and `sample`. Free-space behavior is unchanged. One module-doc line now says CW geometry is evaluated at t − τ_g, which matches the code since an earlier review fix (the old text described the superseded first-order fold).
- [light_time.rs](../../crates/iqsim-geo/src/light_time.rs): `PathEnd::at` is now public, so the reflected solve can re-evaluate a moving endpoint.

## Tests and measurements

[tests/propagation_geometry.rs](../../crates/iqsim-runtime/tests/propagation_geometry.rs) has 6 tests plus 1 ignored timing test. The 23g checks map to tests as follows:

| Check | Test | Result |
| --- | --- | --- |
| Direct-only agreement, clear case | `planar_mirror_…`, `masked_direct_…`, `smooth_earth_cw_…` | Direct `ExactSample` and coordinate equal `PathModel::exact` bit for bit |
| Obstructed direct ray | `masked_direct_retains_timing_and_uses_voltage_loss_once` | Smooth Earth at k = 1, 64 km. Same delay, phase, coordinate and V_ref. Amplitude scaled exactly once by 10^(−L/20) |
| Reflected excess delay and wrapped phase, analytic plane | `planar_mirror_excess_delay_phase_spreading_and_coordinate` | 90:120:150 m mirror triangle at a fractional acquisition instant. Excess delay error 3.1·10⁻¹⁸ s, wrapped phase error 2.1·10⁻⁸ rad (includes the π of Γ < 0). Amplitude matches 2Γ/150 m. Coordinate within 3 LSB. Roughness 0.01 m changes only the reflected amplitude |
| Moving-path Doppler, independent finite difference | `moving_doppler_and_forward_inverse_on_a_rotating_slope` | Independent image-method mirror in inertial axes, rotating with the Earth. Worst Doppler error 4.9·10⁻⁵ Hz at 1090 MHz over 3 instants. Leg timing checked against ECI distances to 3·10⁻¹⁶ s |
| Forward/inverse consistency | same test | Round trip within 1.1·10⁻⁵ ps for both rays. τ̇ within 10⁻¹⁴, gain within 10⁻¹⁰ |
| Actual ClockMap, CW, per-ray Doppler | `smooth_earth_cw_uses_actual_clock_and_each_rays_doppler` | Oscillator clock with frequency error and 1 ms group delay. Both rays at t − τ_g. f_inst differs by more than 100 Hz between rays. Ellipsoid τ̇ agrees with a central difference to 2·10⁻¹³ |
| Mounted phase centres, airframe shadow per ray | `mounted_phase_centres_and_ray_specific_airframe_shadow` | A cylinder on the incident ray only shadows the reflection (×0.1, TX side) and leaves the direct ray identical |
| One blocked leg removes the reflection | `one_masked_leg_removes_only_the_reflection` | A 16 m ridge masks only the TX leg. The reflection is gone and the direct gain and delay are unchanged. An uncovered carrier is still an error with no visible bounce |

**Terrain query cost** (`cargo test --release … terrain_query_cost -- --ignored`, i7-9700KF, flat 1″ synthetic tile, terminals at 5 km height, ms per `solve`):

| Link | Direct only | Direct + reflection |
| --- | --- | --- |
| 3 km | 0.018 | 1.41 |
| 30 km | 0.145 | 14.6 |
| 300 km | 1.46 | 162 |

The direct cost is linear in length: one ~10 000-sample profile at 300 km takes 1.5 ms. Reflection costs about 100× direct, because every fixed-point step repeats the full ±4-cell corridor search, and each candidate facet's two legs run their own LOS profiles. Fitting does about 19 light-time evaluations per interval (prompt 9), so a 300 km reflected link would take about 3 s per fit interval. That is far too slow for geometry rate, so 23h must cache or reuse the previous facet. The answer goes to the two open cost questions from 23b and 23d. The timing test makes no wall-clock assertion.

`cargo clippy -p iqsim-runtime -p iqsim-geo --all-targets -D warnings` is clean. `cargo xtask ci`: see the end of this file.

## Deviations, decisions and approximations

- **Direct clearance frame (declared approximation, §26.6).** TX is taken in Earth-fixed coordinates at emission and RX at reception. The mismatch is at most ω_E·R·τ (0.47 m at 300 km, mm at 3 km), far below terrain post spacing. The reflected ray does use one common bounce frame, as 23d requires.
- **V_ref.** The reflected `ExactSample` reports the direct ray's V_ref, so a link has one reference voltage for culling and the null floor.
- **Material lookup.** `ground.at(carrier_uhz)` runs whenever reflection is enabled, before the bounce search. An uncovered carrier therefore fails even when no bounce is visible, which matches §26.5.
- No new dependencies, graph edges, schema changes or golden changes. Resolver, manifest, truth and numeric versions are unchanged. Public runs still refuse `[propagation]` (§26.5 guard).

## Open questions and next steps

- **Facet caching (for 23h).** Measured above. Options: seed `specular_path` with the previous facet and its neighbours and fall back to the corridor search only on a miss, or solve the bounce once per fit interval and reuse the facet at nodes when `same_solution` holds. Either must keep results identical to the full search, or be declared.
- 23h fits each ray separately and splits on direct obstruction changes (the ~6 dB grazing step) and on reflection appearance, disappearance or facet change. `Interaction` carries what it needs: the diffraction flag, `Reflector` and `same_solution`.
- **Next prompt: 23h.**

## CI

`cargo xtask ci` passed (exit 0): formatting, Clippy with warnings denied, **836 passed, 7 ignored, 0 failed** (23f: 830 and 6), rustdoc with warnings denied and dependency boundaries. `git diff --check` is clean.
