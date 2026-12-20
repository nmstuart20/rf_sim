# Progress

What earlier sessions built, which decisions are still in force, and what is still open. Each session's full handoff (test lists, measurements, review findings, dependency footprints) is in `docs/history/prompt-NN.md`. Open one only when your task touches that area or you need the detail behind a summary. `AGENTS.md` ("Progress log") says how to add an entry.

## Current state (after the prompt 23 review, 2026-12-20)

- **End to end:** `sim lint`, `sim dry-run`, `sim run --offline|--realtime`, `sim replay` (also `--bundle`, `--library-bundle`), `sim bundle`, `sim new`, `sim receive framed|vita`, `sim bridge gnuradio`, `sim backend` and `sim bench` all work. The reference scenario (`examples/reference_modeac.toml`: 3 Mode A/C aircraft, 4 SSRs, one 2-channel receiver) runs, replays bit for bit on CPU and both GPUs, and passes the independent decoder and geolocation estimator in `iqsim-testtools`.
- **Versions:** numeric contract 0 (see open questions), `RESOLVER_VERSION` 12, manifest schema 3, truth schema 5, work-list hash v2. Philox `StreamKind`s: 1 receiver thermal noise, 2 behavior, 3 survey error, 4 receiver clock, 5 injected noise source.
- **Machines:** prompts 0–19 ran on an Apple M2 MacBook Air (no GPU). From prompt 20 work moved to RHEL 9.8 (i7-9700KF, RTX 3060 sm_86 12 GB, GTX 1660 SUPER sm_75 6 GB, CUDA 13.4). The 4× T1000 target host has not been available. All target-host measurements are still to do.
- **Next:** prompt 24 (SDR TX through uhd-rs). Prompt 23 (propagation, 23a–23l) is complete with the permitted ITM deferral. See the [requirements mapping](history/prompt-23l.md#original-prompt-23-coverage).

## Prompt summaries

Each item says what exists and where, then the deviations or decisions that still matter. Contracts sections are in parentheses.

- **0, bootstrap** ([history](history/prompt-00.md)). Workspace, 19 crates and fixed dependency graph (§9), clippy bans (std transcendentals, `mul_add`, HashMap/HashSet), xtask `ci|bless|gpu-test|deps`, `iqsim-testkit::assert_golden`. `AGENTS.md` replaces `CLAUDE.md`. Added `iqsim-contracts` (shared types, no I/O) and `iqsim-testkit`, which the original plan lacked.
- **1, time and rate types** ([history](history/prompt-01.md)). `iqsim-core`: `TruthTime` (i64 ps), `SampleRate` (rational, den ≤ 2³², num ≤ 2⁴⁸, ≤ 1 GS/s), `ChannelTimebase`, `AcqInstant` (Q64.64 ps), `ClockMap` and `IdealClockMap`, `TimestampClock` (separate `ReportedTime` type), `BlockSpec` (§1.1–1.2, §3.1). Proptest policy: random seeds, commit every regression file.
- **2, fixed point, phase, polynomials, sin/cos** ([history](history/prompt-02.md)). `wide::U128` (no native u128), `Delay` Q32.32, `Phase` u64, 128-bit Newton `BlockPoly` (`MAX_BLOCK_LEN` 4 801 281), table `sincos` (5.98·10⁻⁸ max error), exact `OffsetFrequency::phase_at` (§1.3–1.6). Headroom limit L = 2⁶². Below-floor amplitude bound 10⁻⁵·V_ref (user decision). `DELAY_RANGE_MARGIN_LSB = 2`.
- **3, Philox and noise** ([history](history/prompt-03.md)). Philox4x32-10 (Random123 KATs), SplitMix64 key mix, `StreamKind` registry, in-house f32 `ln` (≤ 0.86 ulp), Box-Muller with **unit complex power** (component variance ½) from a 64-bit radius uniform (§1.5).
- **4, units, scenario skeleton, `sim lint`** ([history](history/prompt-04.md)). `iqsim-units` (exact decimal parsing, MGRS/UTM in house, DMS), strict serde scenario types with spans, `validate.rs`, `file:line:col` diagnostics, JSON Schema via `cargo xtask schema`, negative lint fixtures (§11). Flight levels are a `PressureStd` altitude reference. Polar UPS is rejected.
- **5, work list and CPU render backend** ([history](history/prompt-05.md)). Amplitude normalization and `Headroom` (§2), Gaussian-transition tap responses with `TapResponseId` (§5.1), `#[repr(C)]` work-list types (§5.2), band-limited edge tables (§5.3), `CpuBackend` with checked i64 adds. The response family is sinc × Gaussian (raised cosine rejected). Only linear-ramp edges exist.
- **6, receiver chain, SigMF, first validation** ([history](history/prompt-06.md)). `iqsim-receiver` chain with one state owner per channel, split-invariant (§5.4). Integer antenna-port conversion (§5.5). SigMF writer, `RunManifest` and asset registry, canonical JSON v1 (§6). `sim run --offline` and `sim replay`. The manifest uses a source fingerprint, not a git commit. Noise is recomputed from counter-indexed Philox each block (no carried state). Bandwidth must be < stopband ≤ rate.
- **6a, IQ-file emitters** ([history](history/prompt-06a.md)). Two-stage resampler: stage 1 on the control plane in f64, stage 2 a 6-tap Farrow kernel (§5.6). `iqsim-io::iq_input` with page hashes. Assets verified by digest. End policies `stop` (strict, user decision), `zero_pad` and `loop`. Normalization `full_scale` or `rms` is required.
- **7, frames, geodesy, altitude** ([history](history/prompt-07.md)). `iqsim-geo`: ECEF/geodetic (Bowring), ECI with integer Earth-rotation reduction, Hamilton quaternions (`q_a_b`), NED, GeographicLib PGM geoid, ISA, Gillham (§12). Positions and heights to 10⁻⁶ m. Zero-geoid fallback is explicit and a manifest warning.
- **8, trajectories and attitude** ([history](history/prompt-08.md)). Quintic Hermite pieces, n-vector ODE flight with maneuvers, routes, tracks (smoothing spline), appends, derived attitude (§13). "Straight" is a geodesic. Bank uses g₀. One attitude function for every source. Appends restart from (p, v, a).
- **9, light time and per-block fitting** ([history](history/prompt-09.md)). `light_time::solve_receive/solve_emit` in ECI (Sagnac included), 1 s C2 look-back extrapolation for transmitters (user decision), cubic fit on Chebyshev–Lobatto nodes with 15 checks, ¼-budget acceptance and halving to depth 12. `PathSegment` segment ranges. `Scene`/`SceneBuilder` replace `static_scene` (§14). Moving platforms render. Pulse and continuous responses are taken at each segment's Doppler-shifted offset.
- **10, antennas, mounts, blockage** ([history](history/prompt-10.md)). `iqsim-antenna` parametric patterns and grid format, polarization coupling, airframe blockage (hard 20 dB step), `Mounted` phase centres, signed amplitude through nulls, complex residuals with null floor 10⁻²·V_ref, 0.25° angular-step check (§15). A belly blade loses a site on the *inside* of a banked turn (the prompt text said outside).
- **11, behavior engine and truth log** ([history](history/prompt-11.md)). `CommitBoundary` (§4), discrete-event `Engine` ordered by (time, lane, id, seq), lookahead with arrival windows from the exact link query, atomic admission and logged replay insertion, `TruthLog`, `LinkQuery` trait implemented by the runtime, block-major `Pipeline`, generic `periodic`/`responder` behaviors (§16). Event ids are per entity.
- **12, SSR interrogator and Mode A/C transponder** ([history](history/prompt-12.md)). `iqsim-waveform::mode_ac` (ICAO timings), rotating `Scan`, `SsrInterrogator` (stagger, jitter, interlace, P2 on a control channel), `ModeAcTransponder` (MTL, SLS, suppression, dead time, Gillham) (§17). New edge behavior → waveform. P2 is a separate emission on channel 1 sharing the mount. SLS between 0 and 9 dB is a linear-in-dB reply probability (my choice, unconfirmed). Every ICAO paragraph number must be rechecked against the edition in force.
- **13, reference scenario end to end** ([history](history/prompt-13.md)). `examples/reference_modeac.toml`, Parquet truth tables and `consumer/knowledge.json` (§18), `iqsim-testtools` (no iqsim dependencies) with decoder and per-burst bistatic estimator. 12/12 fixes in every run. Dev-profile opt-level 2 for the heavy crates. Human decisions: SigMF `core:description` is the stream id only, slower than real time on the Mac is fine, a cross-scan tracker is prompt 33.
- **14, real-time pipeline and pacer** ([history](history/prompt-14.md)). `Scheduler` (behavior, geometry, render pool, ordered receiver owners, pacing, delivery), `Pacer`, `RequiredSink`, `sim run --realtime`, privileged `run/telemetry.json` (§19). Reference ran paced on the Mac with ≥ 44 ms delivery margin. Block 0 and initial pulse tables are prepared before the output clock starts.
- **15, receiver clocks and streaming outputs** ([history](history/prompt-15.md)). `Oscillator`/`OscillatorClockMap` (offset, aging, random walk, GPSDO), separate sampling, reported and LO clocks (§3). Sinks behind `BlockSink`: strict framed ZMQ `IQSF` v1 (§7), VITA-49 `iqsim-vita49-v1`, PUB preview, GNU Radio bridge. `docs/transport.md`. New dependency `zmq` 0.10 (bundled libzmq 4.3.4, LGPL with static exception, accepted by the user). Every connection, reconnects included, must send READY.
- **16, control plane, event log, replay** ([history](history/prompt-16.md), includes two review rounds). `iqsim-contracts::control` v1 protocol and `control.schema.json`, ZMQ ROUTER/PUB adapter in `iqsim-control`, durable `run/events.jsonl`, replay preflight. Commands: enable, disable, remove, power, retune, squawk, CW/noise sources, maneuvers. Group commit (one `sync_all` per lock hold, 2 ms hold budget) and a ½ duty cap on admission. Operator power 0–1 MW, bank 0.01–60°. Declared approximation: switching CW and continuous paths gates them abruptly (no filtered transient). `zmq` is used in both io and control (deliberate exception).
- **17, libraries and templates** ([history](history/prompt-17.md)). Library items in five kinds expanded on the TOML tree before the strict parse, with per-file diagnostics (§20). Merge rule: scenario wins, named tables merge by name. `library_item` assets, `run/library/` bundle, `sim new --template`. Starter `library/`. The reference scenario uses it, with goldens unchanged. Runs search only `[library] paths`. Items cannot reference files.
- **18, full lint and dry run** ([history](history/prompt-18.md)). Severity and `help:` on diagnostics, advisories and plausibility table (§21.2), per-sink and per-resource budget with `headroom` (§8), `sim dry-run [--json]` (§21.3). `sim run --realtime` refuses a known overload. Text goldens via `assert_golden_text`. Library shadowing is a warning.
- **19, packaging** ([history](history/prompt-19.md)). `cargo xtask package` (deterministic tarball, RPM, `SHA256SUMS`, licenses), `cargo xtask vendor`, `packaging/verify-offline-build.sh`, `cargo xtask container-test`, replay bundles `sim bundle`/`sim replay --bundle` with an input guard (§22). `docs/install.md`, `docs/quickstart.md`. CUDA sits behind the `iqsim-cli/cuda` feature.
- **20, CUDA backend** ([history](history/prompt-20.md)). `iqsim-render-cuda`: kernels ported line by line, fatbin for sm_75/sm_86 plus compute_86 PTX, no fast math, bit-exact against the CPU on 3000 random lists. Device finalizers for port and receiver (§23). `sim run|replay --backend`, `sim backend`. Manifest records `features: ["cuda"]` and `build.cuda`. **One RPM ships both `sim` and `sim-cuda`** (user decision). New dependency cudarc 0.19 (dynamic loading). New edge render-cuda → receiver.
- **21, multi-GPU partitioning and benchmark** ([history](history/prompt-21.md), includes review fixes). `RenderDevice` interface, `split_work`, `reduce_exact`, `render_assigned` (§24). Runtime planner with whole channels first and splits only when needed, a memory plan, `[[devices]]`, `[[resources]] via` chains, `sim bench`, `docs/performance.md`. `auto` opens every GPU but not the CPU. Plans use declared or default throughput, never live measurement. New edge render → receiver.
- **22, terrain data** ([history](history/prompt-22.md), includes review fixes). `iqsim-terrain`: in-house DTED reader, GeoTIFF via `tiff` 0.11, header index, verified LRU cache, bilinear `elevation`/`profile` and bicubic Catmull-Rom `surface`, `TerrainGround` (§25). Ground platforms follow terrain. `terrain_tile` assets. Resolver 11. Tiles are read into memory, not mmapped (user decision). Smooth-Earth fallback is a manifest warning.
- **23 planning** ([history](history/prompt-23-plan.md)). Prompt 23 split into 12 sessions in `prompt_23_prompts.md`.
- **23a, P.526 reference** ([history](history/prompt-23a.md)). `tests/reference/p526_reference.py` (stdlib Python, ITU-R P.526-16) with 25 fixtures and 18 self-tests. Knife-edge limit (R = 0, user decision), J from eq. 31 (23c must match), 250 m grouping, curvature applied once, grazing counts as clear. Fixture conventions are in `tests/reference/README.md`.
- **23b, propagation decisions and line of sight** ([history](history/prompt-23b.md)). Decisions in §26.1: LOS and diffraction use the bilinear profile (bicubic stays for heights and ground following), WGS84 ellipsoid heights, aₑ = k·R_α (default k = 4/3), grazing is clear, terminal ground samples are never obstacles, gaps fill at the ellipsoid and are counted. `iqsim-terrain::los::clearance` returns a `PathProfile` in the 23a fixture convention. No runtime wiring yet.
- **23c, direct diffraction** ([history](history/prompt-23c.md)). `iqsim_terrain::diffraction_loss` returns raw and applied P.526-16 §4.4 knife-edge loss and the direct voltage multiplier (§26.2).
  All 25 fixtures passed, worst error 7.11·10⁻¹⁵ dB on `multi_ridge_3`. Clear and grazing rays retain unity gain. Obstructed rays remain present.
  Tests reuse workspace `serde` and `serde_json` (MIT OR Apache-2.0) for typed fixture parsing and round-trip numbers, avoiding a custom parser. No new packages or internal edges.
- **23d, specular geometry** ([history](history/prompt-23d.md)). `iqsim_terrain::specular_path` returns the shortest visible bounce in a corridor of WGS84 terrain triangles, or on the smooth ellipsoid without terrain (§26.3).
  `SpecularPath` has ECEF point, outward normal, incident and reflected travel directions, both lengths and reflector identity. Use `same_solution` for transitions across facets. Planar length error ≤ 2.85·10⁻¹⁴ m in tests.
  Pass both terminals in the bounce frame in 23g. Both legs use §26.1 LOS. Loaded terrain gaps supply no reflectors. No runtime changes.
- **23e, complex reflected field** ([history](history/prompt-23e.md)). `iqsim_terrain` has four P.527-6 presets (100 MHz–1 THz) and validated external tables of ε′ and effective conductivity. Interpolate linearly in Hz without extrapolation (§26.4).
  `iqsim_runtime::reflection::reflected_gain` combines 23d geometry with installed Jones fields, complex Fresnel coefficients, Gaussian roughness and shadows. Use even for isotropic pairs (horizontal). Add only spreading and propagation phase in 23g.
  An independent Snell-law sweep over 24,600 cases agreed within 5.67 × 10⁻¹⁶. No settings, graph or golden changes.
- **23f, settings and verified ground assets** ([history](history/prompt-23f.md)). Resolver 12 records optional `propagation` (§26.5). Omitting it preserves free-space behavior with or without terrain. Lint checks the settings and warns. `RunPlan::new` rejects configured propagation until 23j.
  `[propagation]` selects direct diffraction with k = 4/3 by default. `[propagation.reflection]` adds a bounce with dry silty loam and 0 m RMS roughness by default. Presets record the P.527-6 identity. External `iqsim-ground/1` JSON tables are verified `ground_table` assets.
  Use `ResolvedMaterial::at(carrier_uhz)` in 23g. Resolution and command admission reject uncovered carriers. Bundle and replay input checks pass. Full propagation IQ replay awaits 23j.
- **23g, geometry-time paths** ([history](history/prompt-23g.md); started by Codex, finished by Claude Code). `iqsim_runtime::geometry::Propagation::solve` (forward and inverse) and `PathModel::exact_paths` return the direct ray and an optional reflection, each with its own light time, τ̇, phase, coordinate and installed gain (§26.6).
  The direct ray keeps §14 timing and takes diffraction once in the complex gain. The reflection solves bounce time in the bounce-time Earth frame, has an analytic τ̇ and uses 23e's gain per ray. The reflected ray reports the direct V_ref.
  Planar mirror: 3·10⁻¹⁸ s excess delay, 2·10⁻⁸ rad phase. Rotating-slope Doppler within 5·10⁻⁵ Hz of an independent image method. Forward/inverse round trip within 10⁻⁵ ps.
  Cost (release): 300 km reflected query 162 ms, about 100× direct (fixed in 23h). Declared approximation: direct clearance mixes emission and reception Earth frames (≤ 0.47 m at 300 km).
- **23h, fitting paths and terrain cost** ([history](history/prompt-23h.md)). `fit_paths` → `LinkFit { direct, reflected }` fits each ray independently. Both use the direct V_ref. New splits `los_crossing`, `reflection_appears/disappears/switch` and `terrain_update` cut at the first sample in the new state. A reflection has segments only where present (§26.7).
  Terrain is sampled only by full queries on an absolute 10 ms grid (`Surveys` per link, `Track` per target, pure memos) with bisection at transitions. Between updates, `Held` interpolates direct loss in dB and re-solves the reflector (`iqsim_terrain::Surface`) in closed form.
  A full query searches once (bit-identical corridor 2.9× faster). Cost at 30 km: 0.44 ms CPU per ms of signal with reflection, 0.093 direct-only (23g: ~280 projected).
  Declared: excursions shorter than the update interval are missed; held loss within 4.2·10⁻³ dB of full queries in tests; reflector chosen at the first light-time iterate. Not wired into scenes until 23j.
- **23i, behavior links and arrival windows** ([history](history/prompt-23i.md)). `LinkQuery::arrival_span` gives windows the earliest and latest arrival over all paths, with the old two direct queries as the default (§26.8). `LinkReport` gains `obstructed` and `diffraction_loss_db`.
  **Listeners hear the direct ray only** (user decision): free-space timing, power times the held diffraction factor. `LinkModel::set_propagation` keeps per-link `Surveys`/`Track` on the 10 ms grid, with transitions placed on a 1 GS/s truth grid. Reflections never affect behavior.
  **1 ms excess-delay limit** (user decision): full queries drop longer bounces, and held drift beyond 10 µs past the limit is an error. With reflection, windows (and so retirement) extend by `REFLECTED_WINDOW_PS` = 1 ms + 20 µs, with no terrain work in behavior. `refresh_links` keeps the extension.
  Wired in `pipeline.rs`/`changes.rs`, still behind the §26.5 guard. Tests compare windowed selection with a brute-force held-model scan over every emission.
- **23j, render separate paths and activation** ([history](history/prompt-23j.md)). `SceneBuilder::with_propagation` emits separate direct and reflected `PathSegment`s for CW (shared `EmissionRef`), static and scheduled pulses, and continuous IQ (separate windows per ray) (§26.9). Each ray uses its own epoch timing, pulse extents, Doppler responses, `stop` checks, culling and summed headroom bound. `PathLog` adds `reflected`.
  `partition.rs` doubles `stream_loads` and `upload_reservation` with reflection on. Activated `[propagation]` by removing the `RunPlan::new` guard and `VALIDATION_ONLY` lint warning. `fit_paths` uses `receive_instant` for propagation-enabled CW epoch checks.
  Review fixed nonzero CW group-delay cuts and searches each continuous reflector stretch on its retarded clock. Trajectories, commit reservations and latency budgeting cover the next terrain survey endpoint.
  Tests cover all four waveform families, delayed echo vs all emissions retained with a partial last block, combined headroom rejection, split vs unsplit sums, antenna-port isolation, CW epoch tails and full relocated-bundle replay. No new deps, edges, goldens or version bumps.
- **23k, path diagnostics and ITM deferral** ([history](history/prompt-23k.md)). Dry-run and truth share held path observations at fitted piece starts. Both rays contribute fit statistics. Dry-run link peaks and SNR use the strongest kept ray, while clip estimates sum ray peak voltages (§26.10).
  Truth schema 5 records initial direct and reflected levels and timing, separate fit summaries and listener obstruction and diffraction in JSON and Parquet. Consumer metadata and IQ goldens are unchanged.
  ITM is deferred (§26.11). No active option or excess loss. The proposed hook would apply only the positive excess above P.526 on obstructed direct rays.
- **23l, full propagation validation** ([history](history/prompt-23l.md)). Runtime `tests/devices/propagation.rs` checks both taps. Nine heights reached 0.003885–1.998 V_ref with worst complex error 1.11 × 10⁻⁷ V_ref, amplitude 8.27 × 10⁻⁷ dB and phase 6.61 × 10⁻⁸ rad.
  Two generated ridges crossed at samples 1508/4493 and 1493/4508. Worst held-model error was 0.000989 dB. Python self-tests and fixture check passed. `cargo test -p iqsim-terrain --test diffraction -- --nocapture` passed all 25 profiles within 7.11 × 10⁻¹⁵ dB (limit 0.1 dB).
  Reflection appearance, disappearance and wall switch matched sample and canonical truth hashes on repeated CPU, channel and split runs and CUDA replays on both dev GPUs. Replay rejected changed tiles and tables. No golden, dependency or contract changes.
  `cargo xtask ci` passed (867 passed, 8 ignored). `cargo xtask gpu-test` passed on the RTX 3060 and GTX 1660 SUPER, including propagation replay and 3000 randomized work lists. The 4× T1000 host remains untested.
- **23 review, post-completion fixes** ([history](history/prompt-23-review.md)). Fixed eight findings: smooth-Earth bisection tolerance now scales with the shorter leg (100-step cap); facet orientation uses the ellipsoid normal, and pole-row posts snap to ±90° with the collapsed half-cell skipped (§26.3). Near-vertical links (< 10⁻¹² rad) always get the two-sample profile (§26.1). A moving receiver starting inside (T_k, T_{k+1}) takes that survey at its start (§26.7).
  Emission-boundary cuts on both rays and in free-space `fit_path` use the same inverse retarded-emission search as epoch filtering (§15.6). Free-space CW uses the group-delayed clock. Per-epoch observations cover only the epoch's active span. The stream owner merges a link's epochs into one disjoint timeline and counts a block once (§26.10). Untracked `__pycache__`; test scratch dirs no longer collide.
  No golden, dependency, schema or version changes. CI passes apart from the known quickstart flake (870 passed, 8 ignored; the previous commit fails it the same way). `gpu-test` passed on both dev GPUs.

## Decisions in force

Cross-cutting choices that later work could easily break. The contracts hold the details.

- **Bit-identical when off:** a scenario that does not use a newer feature (antennas, receiver clocks, libraries, control, `[terrain]`, `[propagation]`) renders the same bits as before the feature existed. Every prompt since 10 has kept this, and goldens move only through `cargo xtask bless` with the reason in the history entry.
- **Replay** rejects any difference in the asset list, not only changed bytes (prompt 7). Bundles index exactly the files the manifest's layout determines (prompt 19).
- **Truth stays out of consumer files:** SigMF `core:description` is the stream id only, and scenario names never reach consumer files (prompt 13).
- **Determinism exceptions are declared**, never implicit: CPU and GPU assignments never change output (prompt 21), and telemetry and wall-clock data stay out of canonical hashes (prompt 14).
- **Strict delivery:** every ZMQ connection must announce itself with READY. A silent reconnect fails the run (prompt 15).
- **Look-back:** transmitters extrapolate 1 s before their span. Receivers do not (prompt 9).
- **Packaging:** one `iqsim` RPM and tarball carries `sim` (no CUDA) and, with `--cuda`, `sim-cuda` (prompt 20).
- **Licenses:** libzmq 4.3.4 LGPL-3.0 with the static-linking exception is accepted (user, after prompt 19).
- **Terrain:** tiles are read into owned buffers and re-hashed on every load. No mmap (prompt 22). LOS uses the bilinear profile (prompt 23b). Propagation samples terrain only by full queries on an absolute 10 ms grid, with a full corridor search at each (user decisions, prompt 23h).
- **Lookahead and commands:** commands are admitted at C. Already reserved jobs keep their scene. The engine refreshes unprocessed receptions with the revised link model (prompt 16).
- **Multipath and behavior:** listeners hear the direct ray only, with its diffraction. Reflections more than 1 ms longer than the direct ray are not modelled, and windows extend by that limit when reflection is on (user decisions, prompt 23i).

## Open questions

Questions that need a decision from the user or a later prompt. Each item names the prompt that raised it. Strike an item through (`~~…~~`) with the answer and date when it is settled, and delete struck items once the summaries above reflect the answer.

**Prompt 23 (propagation)**

- ~~Apply raw diffraction loss on clear paths?~~ Unity on clear and grazing paths, with a step at LOS crossings for 23h (23c, 2026-12-19).
- ~~Cap knife-edge loss or add spherical-Earth diffraction on smooth paths?~~ Keep the uncapped §4.4 method throughout (23c plan approval, 2026-12-19).
- Gap fill: over seas or coastal voids, should void samples use the run's geoid N (up to ±100 m) instead of the ellipsoid? (23b; related to prompt 7's question of what AGL means with a geoid but no terrain)
- ~~Geometry cost of LOS and the specular search; facet reuse?~~ Full queries only on a 10 ms grid with held state between, search once per query, faster corridor: 0.44 ms CPU per ms of signal for a 30 km reflected link (23h, user decisions, 2026-12-19).
- Should a future accuracy mode shorten or adapt the 10 ms terrain interval on steep ridges? The 23l stress case differs from instantaneous loss by 0.58 dB between surveys. The 0.1 dB criterion applies to diffraction on a given profile.
- Long-range crease flicker: at 300 km on a 1″ grid the bounce disappears briefly at convex curvature creases, and each flicker bisects with ~18 ms full queries (4.2 ms CPU per ms of signal). Bisect with held surfaces and leg checks, or treat sub-update flickers as continuous? (23h)
- ~~Which ground and roughness defaults, and how to handle uncovered carriers?~~ Dry silty loam and 0 m RMS when reflection is enabled. Reject uncovered carriers at resolution and command admission (23f plan approval, 2026-12-19).
- Should `cargo xtask ci` run the Python P.526 self-tests and `check`? That makes python3 a CI requirement. (23a)
- ~~Export listener obstruction and diffraction?~~ Yes, in JSON and Parquet with truth schema 5 (23k plan approval, 2026-12-20).
- The 1 ms window extension adds selections. Cheap at Mode A/C rates, but a dense pulse environment may want a tighter per-emission bound. (23i)
- Should blockage and other gain steps be band-limited (edge-table treatment of amplitude steps) rather than a sample-resolution step? (10)

**Contracts and numerics**

- Every §10 decision is now marked settled (decision 9 by prompts 11/16), but the numeric contract is still version 0 and `NUMERIC_CONTRACT_VERSION = 0`. §10 says to bump to 1 once settled. Bump it, and when?
- Trajectory extension and tap isolation: virtual-receiver clock offsets lengthen automatic straight-flight extensions, which can change their discretization inside the run, which an antenna port also observes. Build extensions on a fixed absolute node grid? Check whether any golden moves. (15)

**Performance and target host**

- Sparse scenarios are slower on GPUs (synchronous upload, launch and download per stream-block, and AGC on one thread). Default to `cpu` in a CUDA build, let `auto` include the CPU for low-load streams, or batch GPU work per block across streams? (20, 21)
- At 100 MS/s the file, strict framed and VITA-49 sinks could not sustain 400 MB/s on the dev machine. Deeper ACK window, declared fast volume? Measure on the target first. (15, 21)
- Still to measure on the target host: sustained multi-hour real time, sink throughput on the real NIC with the real consumers, `fdatasync` latency for the journal (the 2 ms hold budget and ½ duty cap are untuned), command load. (14, 15, 16, 21)

**Lint, dry run, libraries**

- Older lint errors put their fix in the message rather than a `help:` line, and resolution errors (`RunError::Resolve`) have no file location. The user wants this fixed later. Start from `crates/iqsim-scenario/src/validate.rs` and the `every_message_is_actionable` test in `crates/iqsim-cli/tests/dry_run.rs`. (18)
- Should the clip check model pulse coincidence from the behavior schedule? Should plausibility ranges be configurable per scenario? Should a starved ADC be an advisory? Should resources get an MTU field for TCP overhead? (18)
- Library files: their own JSON Schema per kind? File references inside items (base directory, bundle layout)? Spans per vector component after a merge (open P3 review finding)? The Python `jsonschema` cross-check is manual, not in CI. (17)

**Packaging and terrain inputs**

- Should `sim bundle` write a tarball itself, and should bundles carry a detached signature? (19)
- `[terrain]`: accept a list of directories or a tile manifest for large holdings (the scan reads every header)? Support vertical datums beyond EGM96, EGM2008, generic MSL and WGS84 (e.g. NAVD88)? (22)

**Models**

- SLS between 0 and 9 dB is a linear-in-dB reply probability (my choice). Keep it or use a hard threshold? Pulse-level decoding and garbling? Control antenna on a separate mount? Measured LVA grids instead of the analytic SSR beam? (10, 12)
- Should a receiver's pattern use the channel centre instead of the emitter carrier? (10)
- Should operator switching get filtered transients for spectral measurements? (16)
- Should consumer metadata label the decimation group delay and start-up transient? (6)

## Deferred work and known limitations

Declared approximations and gaps that are not bugs. Fix one only when a prompt asks for it.

- **Rates and ranges:** `SampleRate` ≤ 1 GS/s; seeds ≤ 2⁶³−1 (TOML); no polar UPS; geoid grids are held in memory as u16 (EGM2008 1′ is 466 MB).
- **Trajectories:** wind is constant and horizontal; ground vehicles cannot stop (derived attitude needs ≥ 0.1 m/s); tracks are inline only (no track file asset).
- **Antennas:** blockage is a hard step with no diffraction around the airframe; velocity aberration is not modelled; patterns are built at the emitter carrier.
- **Diffraction:** a long smooth obstruction can group into one edge, underestimating loss far beyond the horizon. Closely spaced separate edges can overestimate loss. The single-edge LOS step is about 6.03 dB (§26.2).
- **Terrain updates (§26.7):** topology changes shorter than the 10 ms update interval are missed; obstructed direct loss is linear in dB between updates; the reflector is chosen at the first light-time iterate of a full query.
- **Multipath at listeners (§26.8):** no fading, enhancement or garbling. Bounces more than 1 ms longer than the direct ray are not modelled. Listener transitions are placed to 1 ns.
- **Reflection:** distant cross-track bounces can fall outside the search corridor. Direct-ray clearance takes TX at its emission Earth frame and RX at reception (≤ ω_E·R·τ, 0.47 m at 300 km, §26.6). The facet mesh differs from bilinear LOS inside cells. At a convex crease both faces can miss, even on a constant-height grid (§26.3). Coherent carrier-frequency model only, with no diffuse scattering or in-band dispersion (§26.4).
- **Receiver:** AGC is a simple multiplicative loop; phase noise is a stub (`PhaseNoise::None`).
- **Sources:** live or generated continuous sources would need stage-1 lookahead in the commit boundary; full-band recordings are attenuated by φ's transition; stage 1 does not decimate.
- **Performance:** held reflected evaluation dominates short reflected links (~0.18 ms CPU per ms of signal at 3 km, 23h); the CPU kernel scans active pulses linearly; every fit interval costs 19 light-time solves; the Doppler table tolerance uses the global max|H′|, so fast movers in long blocks refine heavily; very long runs retain splits and, with propagation, observations per fitted block and terrain piece (no summary-only truth mode); LO phases go host → device at 8 B per sample.
- **Dry run:** "visible" means above the ¼ LSB cull threshold; the clip check assumes no pulse coincidence; terrain coverage is sampled at bin starts only; the ZMQ preview is budgeted for one subscriber.
- **Reference scenario:** 1.2 s long, so no burst crosses a 100 ft Mode C boundary (prompt 33's long scenario covers it).
- **Two independent hashes** when SigMF and a network sink share a stream, kept deliberately (15).

## Known bugs and flaky tests

- A receiving platform whose trajectory starts after the epoch fails the behavior link query (no receive-side look-back). Found in prompt 13, not fixed. The 23 review fixed only the terrain-survey case, for a receiver whose samples all follow its start (§26.7).
- A maneuvers trajectory whose only maneuver is a zero-length speed change fails to extend. Found in prompt 13, not fixed.
- `iqsim-cli/tests/quickstart.rs` step 6 sometimes misses the reference consumer's acknowledgement deadline for stream 0 block 0 when the whole workspace's tests run in parallel. Seen in prompts 20, 21 and 23 planning (reproduced alone once). In the 23 review it failed every full workspace run on the RHEL machine, at both the 23l commit and the review changes, but passed when run alone. Widen the delivery timeout or run the test serially?
- `iqsim-cli/tests/control.rs` `live_retry_drain_and_verified_replay` failed once in a full CI run (23i): a command requested at 330 ms got 332.06 ms because the paced run's C had already passed 330 ms under parallel load. It passes alone. Request a time further ahead, or hold the run before admitting?
- The journal sync-failure path (acks turned into errors) is covered by inspection only. Testing it needs a hook in the journal (16).
