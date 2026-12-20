# Prompt 23j — Render separate paths through the existing work lists (2026-12-20)

## What was built

[Contracts §26.9](../contracts.md#269-rendering-separate-paths-and-activation-prompt-23j) has the rules; §24.2, §24.3 and §26.5 were updated.

- **`iqsim-runtime` geometry** ([geometry.rs](../../crates/iqsim-runtime/src/geometry.rs)):
  - Made `PathModel::receive_instant` `pub(crate)` for `SceneBuilder` epoch and `stop` checks.
  - In `fit_paths`, switched the reflected emission-range endpoint query to `model.receive_instant(clock, n)` so CW group delay is respected.
  - Updated reflected emission-boundary mapping (`BoundarySide::Emit`) to check the piece containing the direct arrival first and, if that piece lacks a reflection or the mapped arrival falls into another piece, scan later present pieces (`τ_r ≥ τ_d`) for the piece containing its own arrival.
- **`iqsim-runtime` scene builder** ([scene.rs](../../crates/iqsim-runtime/src/scene.rs)):
  - Added `SceneBuilder::with_propagation` and `with_propagation_interval`, storing per-link `Surveys` and `Track` memos behind `Mutex`es so `SceneBuilder` stays `Sync`.
  - Replaced the single `Vec<PathFit>` in `build_block_with` and `continuous_windows` with `Vec<LinkFit>`. When `propagation` is `None`, the free-space `fit_path` path is untouched bit for bit.
  - Emits direct segments followed by reflected segments per link in emitter order, both with the emitter's `coord_source`. CW direct and reflected segments share one `CwEmission` / `EmissionRef`, keeping them grouped under `split_work`.
  - Active-epoch filtering checks each segment against its own ray's retarded emission instant (`held_direct` / `held_reflection`).
  - Pulses (static and scheduled) check activity and select Doppler-shifted edge tables using each ray's own coordinate range and `seg.offset_uhz`.
  - Continuous IQ windows include `is_reflected` in the grouping key so direct and reflected rays never filter a silent gap across large excess delays, and `EndPolicy::Stop` checks each ray's own exact retarded coordinate.
  - Each segment is culled independently. `Headroom::add` runs once per ray (not once per link), summing simultaneous direct and reflected bounds in the §2 headroom proof.
  - Added `pub reflected: Option<PathFit>` on `PathLog` for inspection without changing truth exports (reserved for 23k).
- **Wiring and partition sizing**:
  - [pipeline.rs](../../crates/iqsim-runtime/src/pipeline.rs) and [pipeline/changes.rs](../../crates/iqsim-runtime/src/pipeline/changes.rs) attach `r.propagation` and `r.ground.terrain().cloned()` to every constructed `SceneBuilder`.
  - [partition.rs](../../crates/iqsim-runtime/src/partition.rs) adds `paths_per_channel` (2 when reflection is enabled, 1 otherwise) and scales `stream_loads` and `upload_reservation` (path records and continuous source window slots).
- **Public activation**:
  - Removed the `RunPlan::new` guard in [plan.rs](../../crates/iqsim-runtime/src/plan.rs).
  - Removed `VALIDATION_ONLY` from [propagation.rs](../../crates/iqsim-runtime/src/propagation.rs) and the validation-only lint warning from [dry_run.rs](../../crates/iqsim-runtime/src/dry_run.rs).
  - Updated the doc comment on `Scenario::propagation` in [model.rs](../../crates/iqsim-scenario/src/model.rs) and regenerated `schema/scenario.schema.json` with `cargo xtask schema`.

## Tests

- **New integration suite** [propagation_render.rs](../../crates/iqsim-runtime/tests/propagation_render.rs) (8 tests, all passing):
  - `cw_emits_direct_and_reflected_sharing_one_emission_and_sums_both_rays`
  - `static_pulses_separate_direct_and_delayed_echo_across_blocks`
  - `scheduled_delayed_echo_matches_all_emissions_with_partial_last_block` (windowed engine + retirement vs retaining all emissions with a partial last block: bit-identical `content_hash()` and raw i64 IQ on every block, echo-only blocks and nonzero energy in the partial last block)
  - `continuous_iq_uses_separate_windows_per_ray_and_delays_echo` (`ZeroPad` separate windows + echo delay centroid within 120–128 samples; `Stop` returns `SourceExhausted`)
  - `combined_headroom_rejects_two_rays_and_culling_drops_weak_reflection` (direct-only passes at ~0.9·L, two-ray rejected with `AmplitudeError::Headroom`; 100 m roughness culls reflection losslessly to exact direct-only IQ)
  - `split_work_matches_unsplit_sums_and_keeps_cw_emission_together` (3 CPU devices with unequal weights `[1, 3, 2]` match unsplit sums bit for bit; CW direct + reflected stay on one partition)
  - `antenna_port_is_isolated_from_virtual_receiver_with_propagation` (virtual receiver changes leave antenna-port `content_hash()` and rendered samples bit-identical)
  - `reflection_doubles_partition_load_and_upload_reservation`
- **New unit test** in [scene.rs](../../crates/iqsim-runtime/src/scene.rs): `cw_epoch_cuts_direct_and_reflected_at_each_rays_own_emission_time` (direct drops inside block 1 while reflected stays on across block 1 and runs into block 2 before stopping).
- **Updated existing tests**:
  - [bundle.rs](../../crates/iqsim-runtime/src/bundle.rs) `ground_table_replay_preflight_and_relocation` now runs a real `run_offline`, `replay`, `write_bundle`, relocate and `replay_bundle` with a `ground_table` asset instead of patching a free-space manifest shell.
  - [dry_run.rs](../../crates/iqsim-cli/tests/dry_run.rs) `propagation_lint_checks_the_material_and_runs` asserts valid propagation lints without a `validation only` warning and runs `dry-run` and `run --offline` cleanly.
  - [propagation.rs](../../crates/iqsim-runtime/src/propagation.rs) `propagation_is_opt_in_and_builds_a_run_plan`.

## Decisions, deviations and dependencies

- **Separate continuous IQ windows per ray.** Grouping keys include `is_reflected` so a reflection with a large excess delay (up to 1 ms) never forces filtering the silent gap between the direct and reflected arrivals.
- **Per-builder terrain memos.** `Surveys` and `Track` live per `SceneBuilder` link behind `Mutex`es instead of being shared across builders. Because both are pure memos (§26.7), this avoids any pointer-keyed cache sharing and keeps antenna-port and virtual-receiver state completely separate.
- **Test finding on `lead_ps`.** In `scheduled_delayed_echo_matches_all_emissions_with_partial_last_block`, a hardcoded 2 µs lead missed the Gaussian edge-table tail of a 10 MS/s filter (whose support is wider); computing `lead_ps`/`lag_ps` from `TapResponse::support_s` exactly as `pipeline.rs` does gave bit-identical work lists and IQ on every block.
- No new dependencies, internal dependency edges, golden changes, resolver/manifest/truth/numeric version bumps.

## Open questions and next steps

- **Next prompt: 23k** (report path behavior in dry-run, fit logs and privileged truth, and settle the optional Longley–Rice / ITM hook). `PathLog.reflected` is already available for 23k to consume.
- **CI:** first run hit the known flaky `iqsim-cli/tests/quickstart.rs` step 6 acknowledgement deadline under parallel load (already tracked in `docs/progress.md`). Second run of `cargo xtask ci` passed (exit 0): formatting, Clippy with warnings denied, **861 passed, 0 failed, 8 ignored** (23i: 852 and 8; this prompt added 8 in `propagation_render.rs` and 1 in `scene.rs`), rustdoc with warnings denied and dependency checks. `git diff --check` is clean.

## Branch review

- The fitter mapped CW boundaries on the acquisition clock while epoch filtering evaluated them on the group-delayed geometry clock. Both propagation rays now place their cuts on the latter. The CW regression uses a 3 µs response delay and checks the exact last active sample for each ray.
- A single reflected emission span and forward search could miss a boundary after a reflector switch or query the wrong held plane. Each continuous reflector stretch now searches its own retarded sample times for transmitter knots and epoch boundaries. Continuous IQ with `stop` checks the exact endpoint of each kept reflected segment. Looping and zero-padded sources skip exhaustion queries.
- The fitter consumes the upper endpoint of a 10 ms terrain survey. Short flights could end before this query, and live commands could land inside the survey interval of a committed block. Resolution now extends trajectories by the update interval when propagation is enabled. Admission, drain prediction and latency budgeting cover the inclusive survey endpoint and the listener’s 1 ns sampling grid. A regression renders a 1 ms moving CW run with a 5 ms flight plan and checks the commit and behavior horizons independently.
- The review changes runtime timing and trajectory coverage for propagation-enabled runs. No dependency, schema, or golden changes.
- Verification: `cargo xtask ci` passed with 862 tests passed and 8 ignored, including formatting, Clippy, rustdoc and dependency checks. CI used localhost access for the ZeroMQ tests. A release CPU run of `examples/moving.toml` with `[propagation.reflection]` produced 80,000 samples on each of the virtual receiver and antenna port. Replaying that manifest on the RTX 3060 and GTX 1660 SUPER matched both outputs on each GPU.
