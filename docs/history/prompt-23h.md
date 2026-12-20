# Prompt 23h — Fit smooth intervals, split path transitions, and terrain cost (2026-12-19)

Run in the same Claude Code session that finished 23g. The user asked for 23h to also fix the terrain cost measured in 23g. Plan approved with two user decisions: a full corridor search at every terrain update (not facet tracking with a periodic search), and a 10 ms update interval.

## Why the cost had to change first

23g ran full terrain queries at every fit evaluation. A breakdown at 30 km on 1″ terrain:

| Step | Time |
| --- | --- |
| Clearance profile | 0.16 ms |
| Diffraction loss | 0.015 ms |
| Corridor search | 4.6 ms |
| 23g reflected solve (search repeated about 3.3× across light-time iterations) | 14.6 ms |

A fit interval makes about 19 evaluations, so a 30 km reflected link projected to about 280 ms of CPU per ms of signal, and direct diffraction alone to about 3 ms. 23g's progress note blamed only reflection, but direct diffraction was also over budget.

## What was built

[Contracts §26.7](../contracts.md#267-terrain-updates-held-paths-and-fitting-prompt-23h) has the rules.

**Terrain crate** ([specular.rs](../../crates/iqsim-terrain/src/specular.rs)):
- The corridor is now built as merged column ranges per row instead of one sorted-set insertion per cell. Posts are converted once per search through a two-row cache. The cell set, order and values are identical; a unit test compares against a sorted-set reference, including ±180° wrap. The search is 2.9× faster: 4.6 → 1.58 ms at 30 km, 49 → 15 ms at 300 km. A first attempt with a `BTreeMap` post cache was slower, which is how the profile led to the corridor construction.
- New `Surface` holds one reflector: `Surface::new(terrain, reflector)` and `reflect(tx, rx, bounded)`. Bounded, it reproduces `specular_path` bit for bit (tested both endpoint orders). Unbounded, it extends the facet's plane.

**Runtime path solver** ([geometry/paths.rs](../../crates/iqsim-runtime/src/geometry/paths.rs)):
- A full query searches once, converges on the `Surface`, verifies containment and leg visibility, and retries up to `FULL_QUERY_ROUNDS` = 3. A full reflected query now costs 1.8 ms at 30 km (from 14.6) and 18.5 ms at 300 km (from 162).
- `Held` and `Propagation::solve_held`: interpolated direct diffraction (exactly unity when clear), and the reflector re-solved without any search.
- `LinkPaths::same_topology`, `obstructed`, `reflection`, plus `PathSolution::diffraction` and `PathSolution::specular`.

**Update grid and pieces** ([geometry/track.rs](../../crates/iqsim-runtime/src/geometry/track.rs)):
- `Surveys` is the per-link cache of full queries at T_k = k·Δ, with `TERRAIN_UPDATE_PS` = 10 ms.
- `Track` holds the per-target pieces of constant topology, with bisection to the first sample in the new state. `Track::exact` is the held exact model.
- Old intervals are pruned. Values are pure memos.

**Fitting** ([geometry.rs](../../crates/iqsim-runtime/src/geometry.rs)):
- `fit_paths` returns `LinkFit { direct, reflected: Option<PathFit> }`.
- New `SplitReason`s: `los_crossing`, `reflection_appears`, `reflection_disappears`, `reflection_switch` and `terrain_update`.
- `fit_interval` and `fit_refined` take the exact model as a closure with the block's V_ref. `fit_path` keeps the same arithmetic (V_ref is computed once instead of per interval, with the same value).
- Knot and boundary cuts are factored into `knot_cuts`, which maps emission instants through each ray.

## Tests and measurements

[tests/propagation_fit.rs](../../crates/iqsim-runtime/tests/propagation_fit.rs): 9 tests, plus 1 ignored timing test. Split indices are checked against a brute-force full query at every sample. Residuals are checked separately at every sample against `Track::exact`. The worst value reported below is residual over the full budget.

| Check | Test | Result |
| --- | --- | --- |
| Change and return within one block | `reflection_appears_and_disappears_within_one_block` | A 2.2 m strip: appears at sample 269, disappears at 932, exactly as brute force. Segments only in between. Worst 1.9·10⁻⁴ (reflected), 6.6·10⁻³ (direct) |
| Switch while present | `reflection_switches_valley_walls_while_present` | West wall to east wall at sample 561. Segments cover the whole block. Worst 5.2·10⁻⁵ |
| Crease switches on curved ground | `every_crease_switch_on_curved_ground_is_found` | Every transition the brute-force scan finds, at the same samples |
| Block-edge crossing | `a_transition_on_a_block_edge_needs_no_split` | Blocks ending or starting at the transition have no split. Straddling it puts the split on the same absolute sample |
| Deep null | `brewster_null_on_the_reflected_ray_is_fitted_through_zero` | Vertical dipoles over ε′ = 4, σ = 0. The TM coefficient crosses zero, with amplitude from 1.1·10⁻⁷ to 1.6·10⁻⁴ V. One segment, no state split, fitted amplitude changes sign. Worst 2.7·10⁻² |
| LOS crossing, interpolated diffraction | `los_crossing_with_interpolated_diffraction` | Smooth Earth at k = 1, climbing at 2 km/s. `los_crossing` at brute-force sample 488. `terrain_update` cuts at every update before it. Held vs full loss within 4.2·10⁻³ dB, identical delay and phase. Clear afterwards: exactly the free-space sample. Worst 7.5·10⁻⁵ |
| Knots through each ray | `transmitter_knots_map_through_each_rays_own_delay` | One transmitter knot cuts the direct fit and the reflected fit at different samples, 17 apart at 1 MS/s |
| Determinism and caches | `cached_and_fresh_tracks_give_identical_fits` | 8 consecutive blocks with shared caches equal fresh caches. At most 4 updates are cached |
| Detection limit | `an_excursion_between_two_updates_is_missed` | With Δ = 10 ms the 6.6 ms reflection is missed, as declared |

**Cost** (`fit_cost_per_millisecond_of_signal`, release, i7-9700KF, flat 1″ strip, aircraft at 250 m/s and 5 km, 100 blocks of 1 ms at 1 MS/s, Δ = 10 ms). The table is in §26.7: 30 km costs 0.093 ms of CPU per ms of signal direct-only and 0.44 with reflection (free space 0.062). At 3 km the reflected fit's held evaluations dominate (0.26). At 300 km reflection costs 4.2, because the bounce flickers at convex creases (present in 58/100 blocks) and each flicker bisects with 18.5 ms full queries.

`cargo clippy -D warnings` is clean on iqsim-terrain, iqsim-geo and iqsim-runtime. All existing runtime tests and goldens pass unchanged, including 23g's `propagation_geometry`. `cargo xtask ci`: see the end of this file.

## Deviations, decisions and approximations

- **Selection at the first iterate** (declared, §26.7). It differs from 23g only for candidates tied to within sub-centimetre endpoint motion. 23g's tests pass unchanged.
- **Held state between updates** (declared, §26.7):
  - The direct loss is linear in dB; measured error is above.
  - The reflector's validity (containment and leg visibility) is assumed between updates.
  - Excursions shorter than Δ are missed. Δ = 10 ms is the user's decision.
- **Coplanar plane change.** A coplanar reflector change at a piece boundary moves the plane by at most 1 µm, with no cut.
- **Split dedup.** One split per sample, keeping the earliest reason in declaration order, so knots win over transitions on the same sample. Unchanged rule.
- **Cache sharing.** `Surveys` is per link and shared across targets. `Track` is per target, because bisection uses the target's sample instants.
- No new dependencies, graph edges, schema changes, golden changes or version changes. Runs still refuse `[propagation]` (§26.5 guard). Wiring `Surveys` and `Track` into scenes is 23j.

## Open questions and next steps

- **300 km crease flicker.** On fine grids over long links the bounce disappears briefly at convex curvature creases (§26.3). Each flicker costs a bisection of full queries (about 17 × 18.5 ms). Options: bisect with held surfaces and leg checks instead of full searches, or treat sub-update flickers as continuous. This needs a decision before long-range reflection is used in real time.
- **Held reflected evaluation** is now the main cost on short links (about 0.18 ms per ms at 3 km). It could be reduced by caching endpoint states across the fit's nodes and checks.
- **Next prompt: 23i** (keep scheduled emissions until all paths have arrived). It should use each ray's forward mapping (`solve` / `solve_held` with `BoundarySide::Emit`) for arrival windows.

## CI

`cargo xtask ci` passed (exit 0): formatting, Clippy with warnings denied, **847 passed, 8 ignored, 0 failed** (23g: 836 and 7; this prompt added 9 fit tests, 2 terrain tests and 1 ignored timing test), rustdoc with warnings denied and dependency boundaries. `git diff --check` is clean.
