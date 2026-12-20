<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 13: Reference scenario end to end, offline (2026-12-16)

**Built** (contracts new §18; §1.5, §6, §9, §11.4 updated)

- `examples/reference_modeac.toml`: three Mode A/C aircraft on maneuvering routes (ac1 4521 at FL120 turning left 90° at 3°/s with ident; ac2 1200 at FL080 climbing to FL120; ac3 6543 at FL200 slowing to 250 kt, then turning right), four fixed SSRs around a fixed receiver (scan periods 5, 4.6, 4 and 6 s; PRFs 250, 310, 370, 430 Hz; different staggers, jitters, powers and start azimuths; LVA sum/control patterns; A/C interlace), and one receiver with 1030 and 1090 MHz channels. Every aircraft passes through every SSR's main beam once, which gives 12 reply bursts of 8–20 replies.
- **Exports** (`iqsim-runtime::exports`, run after the truth record and listed in the manifest):
  - Eight truth tables as Parquet under `run/truth/`: platform states, emissions (with the phase centre and pressure altitude at emission), pulses, causal links, arrivals (render and output sample index per receiver stream), receptions, entity states and admissions.
  - `consumer/knowledge.json`: interrogator positions (with an optional seeded survey error), nominal PRF/PRI, interlace, scan schedule (period, UTC reference, azimuth at reference, direction), and the receiver site with its channels and recordings.

  Truth never reaches SigMF metadata or the knowledge file (tested).
- `iqsim-io::table`: a small column table (`Table`, `ColumnData`) plus a deterministic Parquet writer and reader (§18.1).
- `iqsim-contracts`: manifest schema 3 adds `exports` (`ExportRecord`). Replay regenerates every export and compares the records.
- `iqsim-scenario`: `[consumer_knowledge] survey_error` (lint: 0 m – 10 km). The schema is regenerated.
- `iqsim-core`: `StreamKind::SurveyError = 3`.
- `iqsim-runtime::plan`: `ResolvedScenario.consumer_knowledge` (σ and the drawn ENU offsets), `survey_offset`, `RESOLVER_VERSION` 7.
- **`iqsim-testtools`** (new workspace member at `tests/tools`, depending only on `libm` and `serde_json`; `cargo xtask deps` forbids any iqsim dependency, dev ones included):
  - `sigmf`: reader and UTC parsing;
  - `pulses`: noise estimate and half-amplitude pulse detection;
  - `modeac`: interrogation pairing and reply framing, codes and garble rules;
  - `gillham`: checked against all 1280 published rows;
  - `geodesy`: WGS84, ENU and ISA pressure altitude;
  - `knowledge`: the knowledge-file parser;
  - `bistatic`: the estimator (§18.3).
  - Two diagnostic examples: `geolocate <run dir>` and `pulses <data> <from> <to>`.

  Codex wrote `sigmf`, `pulses`, `modeac` and `gillham` to my spec in a separate worktree. I reviewed and changed them (see Decisions), and wrote the rest.
- Tests:
  - testtools: 15 unit tests (2 synthetic estimator scenes: one fix per SSR within σ, and an ambiguous-PRI rejection; the solver and its ambiguous geometry; knowledge parsing; geodesy; Gillham; SigMF), 8 detection tests and 10 protocol tests.
  - runtime: 7 in `tests/reference.rs`, 2 in `tests/mode_ac.rs` (an altered export record fails replay; a late-starting interrogator exports), 1 unit test (survey offsets).
  - scenario: 1 (survey-error lint) and the examples list.
  - cli: 1 (`sim run --offline` then `sim replay` on the reference scenario, with the same goldens as the library run).
  - xtask: 1 (the independence rule).

**Reference run** (release build, Apple M2, 8 cores)

| Item | Value |
| --- | --- |
| Simulated duration | 1.2 s (block 1 ms, truth-state interval 100 ms) |
| Channels | 2 × 10 MS/s, 8 MHz bandwidth, NF 5 dB, ci16 (12 000 000 samples each, 93 MB) |
| Render time | 4.55 s with 1 thread, 4.07 s with 8: about 3.4–3.8× slower than real time |
| Test build | debug with the opt-level overrides below: 11.5 s per run (57 s without them) |
| Truth tables | 2.1 MB Parquet (largest: receptions 0.8 MB, emissions 0.5 MB) |
| Estimator | 0.49 s release (decode both channels and locate) |

**Measured** (four runs: the example; noiseless = no thermal noise and no reply jitter; seeded = seed 14 with σ = 5 m survey error; held-out = seed 21, scored only after the review froze the assumptions). Numbers are after the review fixes.

- **Decoding** (one-to-one matching): every truth reply was decoded clean (153, 153 and 157 in the example, noiseless and seeded runs), with 0 wrong squawk/SPI/altitude and 0 clean decoded replies matching no truth reply. Interrogations recalled: 94.4 %, 98.3 % and 94.9 %, with 0 wrong modes. The losses are interrogations overlapped at the receiver by another SSR's pulses. Interrogation precision: 97.0 %, 82.0 % (351 phantoms) and 97.1 %. Without noise the detector sees weak back-lobe pulses, and pairs of those from different SSRs pass for interrogations; no phantom reaches a fix. Measured edge offsets: 40 ns (replies) and 37 ns (interrogations), which is group delay plus half the rise.
- **Reply delay** (IQ P3 → F1 minus the truth bistatic excess τ_SA + τ_AR − τ_SR):
  - noiseless: 152 replies, mean 3 µs + 2.95 ns, σ 3.5 ns, worst 9.6 ns;
  - example (±50 ns uniform jitter, model σ 28.9 ns): 144 replies, mean 3 µs + 4.1 ns, σ 30.3 ns, worst 62.6 ns.
- **Geolocation**: 12 truth bursts per run. Every run produced 12 fixes with the right identity and Mode C level, 0 missed, 0 spurious and 0 rejected; 0–2 ambiguous replies and 0–2 fragments.

  | Run | Horizontal error median / RMS / max | Normalized RMS | Worst error/σ | Vertical |
  | --- | --- | --- | --- | --- |
  | noiseless | 49 / 109 / 269 m | 0.68 | 1.56 | 0.0 m |
  | example | 48 / 108 / 269 m | 0.67 | 1.56 | 0.0 m |
  | seeded | 78 / 104 / 236 m | 0.78 | 1.47 | 0.0 m |
  | held-out | 53 / 74 / 137 m | 0.54 | 1.15 | 0.0 m |

  Declared per-fix σ_h: 58–172 m (azimuth dominates); σ_v = 8.8 m; bias bound 2–8 m. The error is almost entirely along the scan direction. Through truth, the reply region extends 1.0–1.8° each side of the aircraft's bearing (the SLS band), and a lost edge interrogation shifts the midpoint by half a PRI step. Range-sum error is a few metres. Vertical error is 0 because the estimator's altitude model (ISA, MSL on the ellipsoid) is the simulator's when no geoid grid is set, and no aircraft left its 100 ft band in 1.2 s.
- **Acceptance thresholds** (in the tests):
  - decode: 0 wrong codes and 0 unmatched clean replies; ≥ 95 % of replies and ≥ 90 % of interrogations recalled; interrogation precision ≥ 95 % (≥ 75 % noiseless).
  - reply delay: noiseless ≤ 10 ns; with jitter, mean within 3σ/√N + 4 ns, σ 25–35 ns, all within 70 ns, both tails beyond ±40 ns.
  - geolocation: every truth burst of ≥ 4 replies fixed exactly once, with its Mode C level; no spurious fix; each fix within 4σ + bias horizontally and vertically; normalized horizontal RMS in [0.1, 1.5], held-out seed included.
- **Determinism:** the library run (4 threads) and the CLI run (3 threads) match the same goldens, and replay passes.

**Golden hashes**

- New: `runtime/reference_truth`, `runtime/reference_rx_uplink`, `runtime/reference_rx_downlink`, blessed by the new test and checked by both the runtime and CLI tests.
- **No existing golden changed.** `truth.json` is unchanged; the resolved scenario omits `consumer_knowledge` without the table.

**Contracts changed** (numeric contract still version 0)

- New §18: the reference scenario, truth tables, consumer knowledge, the independent decoder and estimator, and their tests.
- §1.5: stream kind 3, `SurveyError`.
- §6: manifest schema 3 (`exports`), resolver 7, run-directory layout.
- §9: placement, the new crate and its independence rule.
- §11.4: the `[consumer_knowledge]` lint.

**New dependencies**

- **`parquet` 60.2.0, `default-features = false`** (Apache-2.0; Apache Arrow project), in iqsim-io only. It writes and reads the truth tables. Writing Parquet in-house means Thrift compact encoding of the footer, page headers and repetition/definition levels. That is a lot of format code to get byte-exact and keep correct, for a file whose value is that other tools read it. With default features off there is no Arrow, no compression codecs and no async.
  - Built transitively: `ahash`, `bytes`, `chrono` (+ `iana-time-zone`, `core-foundation-sys` on macOS), `half`, `hashbrown`, `num-bigint`, `num-integer`, `num-traits`, `once_cell`, `seq-macro`, `twox-hash`, `zerocopy` (+ derive), a second `syn` (proc macros).
  - `Cargo.lock` grew from 72 to 116 packages. The rest are target-specific (Windows, wasm, Android) or optional and are locked but not built on Linux. `cargo vendor` will still vendor them.
  - Its `HashMap` use is internal. The writer emits a fixed schema, one row group, no statistics and a fixed `created_by`, so the bytes are deterministic (tested: the same table twice gives identical bytes).
- **`bytes` 1.12.2** (MIT): already a parquet dependency. Named directly because the reader takes `Bytes`.
- **iqsim-testtools** is an internal crate, used only as a dev-dependency by iqsim-runtime and iqsim-cli. It adds no internal normal edge.
- **Dev-profile opt-level 2** for iqsim-core, -geo, -antenna, -waveform, -worklist, -render, -receiver, -io, -runtime and -testtools (root `Cargo.toml`). This makes the reference tests take seconds rather than minutes. Results cannot change: there is no fast-math, no FMA contraction and no target-cpu, and overflow checks stay on. The debug run's hashes equal the release run's.

**Decisions and deviations**

- **What "baseline bistatic ellipse" means here.** One receiver hears each SSR's beam pass an aircraft once per scan, and different SSRs see an aircraft at different times. So a fix is per burst: the range-sum ellipsoid (foci SSR and receiver), cut by the scan-azimuth ray from the SSR and by the Mode C height. That point is unique. Intersecting several SSRs' ellipses would need tracking across scans, which is beyond a baseline.
- **σ_edge = 0.25° was set after a first scoring run.** I first declared 0.15° per reply-region edge. Scored against truth, that gave a normalized RMS of 1.35–1.43, so the budget was optimistic. I re-derived the term from the SLS rule (each edge lies anywhere in the 0–9 dB band, assumed ≤ 0.9° wide for a 2–3° LVA, so σ ≤ 0.26°) and set 0.25°. The derivation uses no truth, but the trigger for revisiting it was the truth score. The per-fix 4σ gate would have passed with 0.15° too (worst 2.7σ). After the review the assumptions were frozen and a held-out seed (21) was scored with the same gates: normalized RMS 0.54, worst 1.15σ.
- **The duration is 1.2 s** to keep the tests and CLI test in seconds. In that time the maneuvers have only begun (a turn of ≈ 3.6°, a climb of under 100 ft), so the burst geometry varies through aircraft placement rather than maneuvers. Longer runs only need a different `duration`.
- **Decoder changes after merging Codex's code:**
  - **Cubic crossing interpolation.** Codex kept linear interpolation and relaxed its own targets. Cubic halves the noiseless edge error: 8.3 → 4.2 ns at 10 MS/s, and 6.9 ns at 8 MS/s.
  - **Overlap rule.** A pulse is overlapped only if a crossing is hidden, or the magnitude between it and its neighbour never falls to half. Before, every pulse in a threshold run was flagged.
  - **Dynamic-range rule.** Ringing more than 24 dB down is dropped.
  - **Weak pulses.** Pulses more than 20 dB below a reply no longer garble it.
  - **Phantoms.** A frame starting inside an earlier clean frame is marked garbled; Codex's regression test had documented the phantom as a limitation.

  Without these changes the noiseless run produced no fixes. With no noise, the threshold drops to the 2.5·10⁻⁴ FS floor and band-limit ringing joins neighbouring pulses.
- **The survey error is drawn at resolution** from a new Philox stream and recorded in the resolved scenario, so replay checks it. Knowledge positions are the sum antennas' phase centres at truth 0 (the sites are fixed).
- **The truth tables and knowledge file are a separate export step** after the truth record, so `truth.json` and all earlier goldens are unchanged.
- **The truth reply-delay check uses truth link delays** (receptions and arrivals). Only the Δ comes from the IQ, so it tests the rendered timing, not the geometry code.

**Open questions**

- No burst in the reference crosses a 100 ft Mode C boundary (the climb has barely started in 1.2 s), so the median-altitude rule is not exercised across a boundary. Prompt 33's long scenario covers it.

**Decisions after review (human, 2026-12-16)**

- **SigMF `core:description` is now only the stream id** (it was `<scenario name>: <stream>` since prompt 6). The scenario name is author text and could carry truth into consumer files. Sample bytes and truth are unchanged, so no golden moved. The reference test asserts the description and that the name appears in no consumer file. Contracts §7 (SigMF) updated.
- **Slower than real time is acceptable for now.** The development machine is a MacBook Air with no GPU; real-time capacity is measured on the target host (prompt 21).
- **The larger lockfile is acceptable** for the air-gapped vendor build.
- **A tracker across scans and SSRs is planned:** prompt 33 in `agent_prompts.md` (phase 14). It is an IMM/EKF-or-UKF tracker on bistatic measurements in iqsim-testtools, scored by OSPA/GOSPA, RMSE, NEES and track continuity against the per-burst baseline.

**Codex review** (read-only, after the first CI pass; every finding fixed except where noted)

- **P1, reply ownership.** A tie between two small groups made a reply permanently unowned, so a larger burst could not claim it later (3 replies in the noiseless run). Fix: ownership is decided after all claims; the largest group wins, and only a tie for the largest is ambiguous. The noiseless and example bursts are now complete (e.g. 12/12 instead of 11/12), and normalized RMS fell from 0.84–0.91 to 0.67–0.78.
- **P1, uniqueness.** "A ray from a focus meets its ellipsoid once" does not apply: the height constraint makes the locus a curve, not a ray. Codex's counter-example: an equatorial 40 km baseline, FL100, two points 10 km and 30 km along it, same azimuth, height and range sum. Fix: `solve` scans for roots and rejects two as `AmbiguousGeometry`. Test: that exact case, plus a unique one across the baseline. No reference burst is ambiguous.
- **P1, exports and lookback.** Exports evaluated raw trajectories, so an interrogator on a platform starting after the epoch rendered (through the 1 s transmitter lookback) but failed to export. The knowledge file also probed the scan direction a quarter period ahead. Fix: emission phase centres and platform states use the renderer's `Lookback`. Knowledge positions and the scan reference are taken at the site's first defined instant ≥ 0, and the direction comes from a 1/64-turn step within the run. Test: `exports_follow_the_transmitter_lookback_of_a_late_trajectory`. While building that test I found that a receiving platform starting after the epoch fails the behavior link query (no RX lookback), and that a maneuvers trajectory whose only maneuver is a zero-length speed change fails to extend. Both predate this prompt and are left as they are.
- **P2, overlap spreading.** The pairwise overlap loop read flags it had just set, so A–B overlap marked an unrelated C. Fix: hidden crossings are kept per side and each pair is judged on its own. Regression test added.
- **P2, interrogation false positives** were not scored, and duplicate matches overwrote each other. Fix: one-to-one matching, precision reported and gated, the seeded run scored too, and every clean decoded reply must match a truth reply.
- **P2, altitude gate.** A one-level (100 ft ≈ 30 m) error fit inside the vertical 4σ gate. Fix: every fix's Mode C level must equal its burst's truth level.
- **P2, uplink TOA.** Both TOA terms used the downlink SNR and rate. Fix: P3 uses the uplink's (noise estimated per channel), F1 the downlink's, summed per pair.
- **P2, budget validation.** I froze the assumptions and added the held-out seed (above).
- **P2, squawk ties** picked the lexically first value. Fix: identity requires a strict majority, otherwise none.
- **P2, scenario name in consumer files.** Removed from the knowledge file. The SigMF description is unchanged (open question).
- **P2, pressure-altitude column.** It is the platform's, not the phase centre's. It is renamed `platform_pressure_altitude_ft` and documented.
- **P2, non-finite samples.** The SigMF reader rejects recordings with NaN or ±inf (tested).
- **P3:** decimation parameters are computed once per stream rather than per arrival. The fixtures' own generators are documented as a deliberate exception to the Philox rule: they must share nothing with the simulator.
- Codex found no issue in: estimator independence, the bistatic equation, emission back-dating, scan direction, Jacobian units, survey-offset keying, cubic coefficients, Gillham/SPI/X handling, Parquet determinism, the output-index formula, manifest schema 3, resolver 7, replay comparison, the dev-profile settings, iteration order and unsafe-code rules.
