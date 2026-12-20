# Prompt 23i — Keep scheduled emissions until all paths have arrived (2026-12-20)

## Approved plan and decisions

The user approved the plan with two decisions and asked for no Codex review this time.

- **Listener links report the direct ray only.** Timing is the direct arrival. Power includes the direct ray's held diffraction loss, exactly as the renderer applies it. A reflection never changes a listener's timing, sensitivity or decisions (declared).
- **Fixed 1 ms excess-delay limit.** A full query treats a bounce more than 1 ms longer than the direct ray as no reflection. With reflection on, every arrival window extends past the direct arrival by that limit plus slack. The engine does no terrain work for windows.

Rejected alternatives:
- Strongest path or incoherent power sum for listeners. Both need reflection queries on every listener link, about 0.18 ms of CPU per ms per 30 km link on the single behavior thread.
- A tight window bound from survey-grid excess delays. It costs terrain queries in behavior and can clip an echo from a reflector that only a render target's bisection finds.
- An analytic geometric bound. It is about 300 µs too long and tied to 23d's corridor definition.

## Review against §§4 and 16

- The engine's windows came from two direct-ray `query` calls (first pulse start, last pulse end). Retirement and `emissions_for` used them directly. A reflected echo arrives up to the excess delay later, so with reflection on it would have been dropped from later blocks and retired too early.
- `refresh_links` rebuilt windows the same way, so a maneuver would also have shrunk windows back to the direct ray.
- `LinkModel` was free space only, so a listener behind a ridge heard at full power.
- Event identity, emission immutability (`Arc<Emission>`), the committed-arrival check and replay ordering needed no change. One `Reception` per (emission, listener) is kept whatever the paths.

## What was built

[Contracts §26.8](../contracts.md#268-behavior-links-and-arrival-windows-prompt-23i) has the rules. §16.2, §16.3 and §26.7 point to it.

- **`iqsim-behavior`** ([link.rs](../../crates/iqsim-behavior/src/link.rs), [engine.rs](../../crates/iqsim-behavior/src/engine.rs)):
  - New `LinkQuery::arrival_span(request, last_emit) → ArrivalSpan { first, first_delay_s, last }`. By default it makes the two `query` calls the engine made before, so free-space runs are unchanged bit for bit.
  - `emit` and `refresh_links` build windows from it through one shared `window` helper.
  - `LinkReport` gains `obstructed` and `diffraction_loss_db`.
- **`iqsim-runtime` link model** ([link.rs](../../crates/iqsim-runtime/src/link.rs)):
  - `LinkModel::set_propagation(settings, terrain, interval_ps)`, with per-link `Surveys` and `Track` keyed by (tx antenna, rx antenna, carrier) behind a mutex. Reflection is stripped from the settings, so listener links never run the corridor search.
  - Transitions are placed on an ideal 1 GS/s truth-time grid from the epoch. A query takes the piece holding the first grid sample at or after the reception, then `Held::diffraction_at` at the reception instant.
  - `arrival_span` uses light time alone and adds `REFLECTED_WINDOW_PS` (1 ms + 20 µs) when reflection is enabled.
- **Geometry** ([paths.rs](../../crates/iqsim-runtime/src/geometry/paths.rs), [track.rs](../../crates/iqsim-runtime/src/geometry/track.rs)):
  - `MAX_REFLECTED_EXCESS_PS` (1 ms) filters full queries. `HELD_EXCESS_SLACK_PS` (10 µs) bounds held drift, beyond which a held query fails.
  - `Track::piece_at` (factored out of `exact`, drops no cache) and `Track::prune`.
- **Wiring**: [pipeline.rs](../../crates/iqsim-runtime/src/pipeline.rs) and [pipeline/changes.rs](../../crates/iqsim-runtime/src/pipeline/changes.rs) call `set_propagation` with `TERRAIN_UPDATE_PS`. It stays unreachable until 23j removes the §26.5 guard.

## Tests

[tests/propagation_windows.rs](../../crates/iqsim-runtime/tests/propagation_windows.rs), 5 tests. The window tests run the engine as the pipeline does: advance to the horizon, `emissions_for`, then `retire`. The selection is compared with a brute-force scan of the renderer's held exact model (`Track::exact`) at every 1 MS/s render sample, over every emission of the run with none retired. A target lead of 2 µs and lag of 3 µs give the response support.

| Check | Test | Result |
| --- | --- | --- |
| Echo in a later block after the direct pulse ends | `an_echo_after_the_direct_pulse_ends_keeps_its_emission_in_later_blocks` | Smooth Earth, TX 10 km, RX 2 km, 4 km apart: echo 12.4 µs late. 8 emissions, 7 blocks with echo energy only, none missed. Windows from the direct ray alone miss exactly those 7. The reflection never arrives before the direct ray. 84 extra selections across 30 blocks (the cost of the 1 ms extension) |
| Appearance during a train | `a_reflection_that_appears_during_a_train_is_covered_to_its_last_echo` | A 2.2 m strip, TX climbing at 2 km/s. Echoes from 2.789 ms to 5.901 ms of a 1.000–5.902 ms train (absent for its first 1.8 ms). None missed. Direct-only windows miss the last echo (blocks 2958–2959) |
| Sensitivity behind a ridge | `a_responder_behind_a_ridge_falls_below_its_sensitivity` | 300 m ridge, sites 10 m up, 2.2 km apart. Free space 9.66·10⁻⁹ W, behind the ridge 5.46·10⁻¹³ W (42.48 dB). With the sensitivity at their geometric mean: 5 replies in free space, 0 behind the ridge. Timing fields equal free space. The loss equals `Held::between` of the surrounding full queries bit for bit. Adding reflection leaves the report identical |
| Maneuver with energy in flight | `a_maneuver_with_energy_in_flight_keeps_every_echo_and_committed_arrival` | The receiver changes velocity at C = 121 µs with one emission in flight. Emissions and committed arrivals are unchanged, the in-flight delay moved, every later echo is covered, and a second run is identical. Temporarily making `refresh_links` build windows from direct queries fails this test (`[(14, [3])]` missed). A maneuver 40 µs behind C is refused with no change |
| Excess limit | `reflections_beyond_the_excess_limit_are_absent` | Terminals 20 km apart, 140 km up: bounce 0.87 ms longer, kept. 170 km up (1.07 ms): no reflection |

All existing behavior, runtime and propagation tests pass unchanged. That includes the windowed-versus-exhaustive work-list tests in `tests/behavior.rs`, 23g's `propagation_geometry` and 23h's `propagation_fit`. No golden moved.

## Deviations, decisions and approximations

- **Declared: no multipath at listeners.** Fading, enhancement and garbling at a listener's detector are not modelled. The open question on pulse-level decoding and garbling (prompts 10 and 12) covers the follow-up.
- **Declared: excess limit.** Bounces more than 1 ms longer than the direct ray are not modelled. Over smooth ground the excess is at most 2·min(h_tx, h_rx), so this needs terminals above about 150 km with a ground bounce. A held reflection drifting more than 10 µs past the limit between updates stops the run with an error rather than being clipped.
- **Listener transitions to 1 ns.** A listener has no sample clock, so transitions are bisected on a 1 GS/s truth-time grid. A render target places the same transition at its own sample. Between transitions, behavior and render diffraction agree bit for bit.
- **Window error timing.** The runtime's `arrival_span` evaluates light time but no antennas. A render receiver's installation failure (a pattern that cannot be built at the carrier) now surfaces when the scene builder builds the block, not as a behavior link error at the first emission. Both stop the run.
- No new dependencies, graph edges, schema, golden, resolver, manifest, truth or numeric version changes. `LinkReport` grew two fields. Truth exports still write the same columns, and reporting path behavior is 23k.

## Open questions and next steps

- **23j** renders separate direct and reflected contributions. Its IQ-level comparison against keeping every emission should reuse this file's geometries (echo, partial train, maneuver), including a partial last block.
- Should truth exports carry `obstructed` and `diffraction_loss_db` per reception? That would be a truth schema bump; 23k (path reporting) is the natural place.
- The 1 ms window extension adds selections. They are cheap at Mode A/C rates (84 extra pulse-train candidates over 30 blocks of 10 µs in the echo test), but a dense pulse environment in 23j may want a tighter per-emission bound.

## CI

- **First run: failed.** `iqsim-cli/tests/control.rs:112` (`live_retry_drain_and_verified_replay`) got effective time 332 061 362 180 ps for a command requested at 330 ms: the paced run's commit boundary had already passed 330 ms when the command was admitted. The test does not use propagation. It passed 3 of 3 times alone, so this is wall-clock flakiness under parallel load, like the known quickstart test. It is logged under known flaky tests.
- **Second run: passed** (exit 0): formatting, Clippy with warnings denied, **852 passed, 0 failed, 8 ignored** (23h: 847 and 8; this prompt added 5), rustdoc with warnings denied and dependency boundaries. `git diff --check` is clean.
