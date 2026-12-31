# Claude Code prompts

Thirty prompts, run in order (0–6, 6a, then 7–28), take the design from an empty repository to phase 12. Prompts 0–25 and 6a contain concrete implementation steps; 26–28 plan first and get refined once earlier phases land. Phase 13 (prompts 29–32) adds external physics validation with GNSS-SDR and KrakenSDR DoA; each of those prompts lists its prerequisites and runs once they have landed. Prompts 30a and 30b make GNSS constellations render faster and are best run before 31. Phase 14 (prompt 33) adds a multi-scan, multi-SSR aircraft tracker to the independent test tools; it also runs once its prerequisites have landed.

## How to run these

- Keep `project_plan.md` and `agent_prompts.md` at the repository root. `project_plan.md` is the canonical design; every prompt cites its sections by heading.
- Run one prompt per fresh Claude Code session (or `/clear` between prompts), in order. Start each in plan mode and approve the plan before any code is written.
- Prompt 0 writes `AGENTS.md` with the project invariants and a Definition of Done. Later prompts point to it instead of repeating it.
- Prompt 0 also writes `docs/contracts.md` with the numeric, clock, commit-boundary, replay, tap and transport contracts. Every session reads it; phase 1 fixes the proposed tolerances before rendering begins.
- Each prompt ends by appending to `docs/progress.md`: what was built, deviations from the design, open questions. The next session reads it first.
- After each prompt: review the diff, run `cargo xtask ci`, commit. Golden hashes change only through `cargo xtask bless`, and only on purpose.
- `iqsim` is a working name for the workspace and `iqsim` for the binary; rename them before prompt 0 if you like.
- Prompts 20–21 need an NVIDIA GPU and 24–25 need an SDR. The rest run on any Linux machine. The `cargo xtask validate` commands from prompts 30–32 also need GNSS-SDR or krakensdr_doa installed, and skip without them.

## Setup

**Prompt 0: Repository bootstrap**

```text
Read project_plan.md end to end. You are starting a new Rust workspace, "iqsim", for the real-time scenario IQ simulator it describes. Do not implement simulation logic yet.

1. Create a Cargo workspace (stable toolchain pinned in rust-toolchain.toml) with these library crates, each with a crate-level doc stating its responsibility from the design:
   iqsim-core (time, fixed-point, phase, sin/cos, RNG), iqsim-units, iqsim-scenario, iqsim-geo, iqsim-antenna, iqsim-terrain, iqsim-behavior, iqsim-waveform, iqsim-worklist, iqsim-render (backend trait + CPU backend), iqsim-render-cuda, iqsim-receiver, iqsim-io (sinks and exports), iqsim-control, iqsim-runtime, iqsim-hil.
   Add a binary crate iqsim-cli that builds `sim`, and an xtask crate.
2. xtask commands: `ci` (fmt check, clippy with -D warnings, all tests), `bless` (regenerate golden hashes), `gpu-test` (placeholder for now).
3. Golden-test helper: assert_golden(name, bytes) compares a SHA-256 against tests/golden/<name>.sha256 and fails with a clear message; `cargo xtask bless` rewrites them.
4. Write AGENTS.md containing:
   - Project summary; read project_plan.md, docs/contracts.md and docs/progress.md at the start of every session after bootstrap.
   - Invariants:
     * No floating point for time, delay or carrier phase on the render path.
     * Integer (i64) accumulation with documented physical units, scale and checked headroom. Emitter partitions return raw sums; receiver effects and final conversion occur once after global reduction.
     * No std f64 transcendentals (sin, cos, exp, ln, atan2, powf) in control-plane code; use the libm crate so results match across machines and libc versions.
     * No fast-math, no FMA contraction, no nightly features.
     * #![forbid(unsafe_code)] everywhere except iqsim-render-cuda and iqsim-hil.
     * Deterministic iteration: no HashMap/HashSet iteration order in outputs; use BTreeMap or sorted Vecs.
     * Every random draw comes from the Philox streams in iqsim-core.
     * Actual sampling instants, reported timestamps and LO errors are distinct models. Use the ClockMap interface from the first render implementation.
     * Antenna-port rendering uses B_out; virtual-receiver rendering uses H_rx. No virtual receiver effects enter an antenna-port output.
     * Commands are admitted atomically at the shared exclusive commit boundary, covering behavior lookahead and all committed dependencies; replay uses logged effective times.
     * Replay validates a run manifest and every external input hash. Truth and manifests stay separate from consumer metadata.
     * Strict delivery uses acknowledged framed streams; raw PUB is best effort. Budget aggregate traffic on shared resources.
   - Dependency policy: few, well-maintained crates that vendor cleanly for an air-gapped RHEL 9 build; justify each new dependency in your summary; no network access at build time.
   - Definition of Done: `cargo xtask ci` passes; new behavior has unit tests and, where project_plan.md names a validation check, a test for that check; public items documented; docs/progress.md appended with what was built, deviations from the design and why, and open questions.
5. Write docs/contracts.md from the corresponding sections of project_plan.md: numeric operation/rounding rules, amplitude normalization and overflow policy; ideal and perturbed ClockMap interfaces; exclusive commit-boundary semantics; tap responses and state ownership; run-manifest fields; transport choice/alternatives and delivery guarantees. Record proposed tolerances and the decisions phase 1 must settle, including the amplitude null floor. Keep protocols independent of simulation handlers. A dependency graph must keep these shared contracts usable without a runtime/control dependency cycle.
6. Create docs/progress.md with a "Prompt 0" entry.

Stop when the workspace builds, `cargo xtask ci` passes and AGENTS.md and docs/contracts.md are complete. Summarize the layout and any decisions you made.
```

## Phase 1: Foundations

**Prompt 1: Time and rate types**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md section "Time, numerics and determinism". Implement in iqsim-core:

- TruthTime: i64 picoseconds with checked arithmetic. Overflow is an error, never a wrap.
- SampleRate: an exact rational (u64 numerator and denominator, reduced). Constructors from integer Hz and from rationals; reject zero.
- SampleIndex: u64 per receiver channel. Exact conversions between SampleIndex and TruthTime given a channel epoch and SampleRate, with documented rounding (floor for time to index; exact for index to time when representable, otherwise floor plus the returned remainder).
- ClockMap interface: sample index -> actual acquisition truth time with its sub-picosecond remainder, and a documented inverse. Implement the ideal rational map now; prompt 15 adds monotone oscillator-error models behind this interface. Keep the timestamp-clock mapping separate. Geometry must retain the remainder rather than floor every acquisition instant.
- Block: a half-open range of sample indices for one channel; BlockSpec (block length in samples) and an iterator over blocks.
- Use u128/i128 intermediates where needed, and document why no intermediate can overflow for rates up to 1 GS/s and runs up to 100 days.
- Fix the time/phase tolerances in docs/contracts.md and validate or explicitly bound rational numerator/denominator sizes so the intermediate-overflow argument covers every accepted SampleRate.

Tests: property tests (proptest) for round trips, monotonicity and block tiling (no gaps, no overlaps), plus edge cases at 61.44 MS/s and 250 MS/s. Follow the Definition of Done in AGENTS.md.
```

**Prompt 2: Fixed-point delay, carrier phase, polynomials and sin/cos**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Time, numerics and determinism". In iqsim-core, implement the numeric core every render backend shares. The CUDA backend (prompt 20) will port this code line by line, so write it with that in mind.

- Delay output: Q32.32 fixed-point samples in i64.
- Phase output: u64 fraction of a cycle (2^64 = one cycle), wrapping arithmetic.
- BlockPoly: a polynomial of order <= 3 in local sample index k (0..block_len), stored in Newton forward-difference form (D0..D3) as 128-bit fixed point, with 64 extra fractional bits beyond the outputs above.
  * Jump: p(k) = D0 + C(k,1)*D1 + C(k,2)*D2 + C(k,3)*D3 in wrapping integer arithmetic, exact for any k.
  * Step: advance one sample with three 128-bit adds.
  * Document the maximum block length (C(k,3) must fit in u64), and show that coefficient quantization error stays far below 0.001 samples of delay and 0.01 rad of phase over a full block.
- Implement the 128-bit arithmetic with explicit 64-bit primitives (mul_hi_u64, wrapping mul, add with carry) in one small module rather than native i128, so the CUDA C version can mirror it exactly. Test it against an i128 reference.
- sincos(phase) -> (f32, f32): the top phase bits index a table built by a documented deterministic routine; a fixed-order polynomial corrects the remainder. Write every operation explicitly (separate mul and add). Report max absolute error over a sweep of the top 24 bits with random low bits; target <= 3e-7.
- Pin the numeric contract in docs/contracts.md: ties-to-even conversion, finite-value validation, subnormal handling, precise division/sqrt and compiler flags on CPU/CUDA. Separate intentional polynomial/phase wrapping from forbidden accumulator overflow. Settle amplitude tolerances and the null floor before prompt 5. Provide modular carrier-offset phase from exact time without a large floating-point absolute-time product.

Tests: jumping and stepping agree bit for bit over full blocks, including phase wrap and negative delay rates; modular offset phase retains precision at times near 100 days; rounding boundary cases and non-finite rejection; golden hash over a fixed set of 1e6 evaluations. Follow the Definition of Done in AGENTS.md.
```

**Prompt 3: Philox and Gaussian noise**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Time, numerics and determinism" (Noise). In iqsim-core:

- Implement Philox4x32-10 as specified in the Random123 paper. Take the Philox4x32-10 known-answer vectors from the Random123 distribution's kat_vectors file and include them as tests. Do not invent expected values; if you cannot obtain the file, stop and ask.
- Stream keying: key derived from (scenario seed: u64, entity id: u32, stream id: u32) with a documented, deterministic mixing function; counter = (sample index, sub-index).
- Gaussian: Box-Muller where the angle is a u32 treated as a phase and passed to the sincos from prompt 2, and the radius uses an in-house ln (range reduction plus a fixed polynomial, explicit operations, no std or libm call) and IEEE sqrt, so the GPU port matches bit for bit. Document the error of ln.
- noise(seed, entity, stream, sample_index) -> (f32, f32) with documented variance.

Tests: known-answer vectors; moments plus an Anderson-Darling or chi-square test over 1e7 samples; cross-correlation between adjacent streams; golden hash of 1e6 samples. Follow the Definition of Done in AGENTS.md.
```

**Prompt 4: Units, scenario schema skeleton and `sim lint`**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Interfaces" (Scenario files, CLI) and "World model". Scenario files are TOML.

1. iqsim-units: typed quantities parsed from strings with units and deserializable with serde:
   Frequency (Hz, kHz, MHz, GHz); Power (W, mW, dBm, dBW); Gain (dB, dBi); Distance (m, km, ft, nmi); Speed (m/s, km/h, kt); Altitude (m, ft, FL, with an explicit reference: ellipsoid, MSL or AGL); Angle (deg, rad, DMS); Duration (s, ms, us, ns); Position (latitude/longitude in decimal degrees, DMS or MGRS, plus altitude).
   Reject unitless numbers where a unit is required, with a helpful error. For MGRS, implement it or pick a vendorable crate, and test against published reference points.
2. iqsim-scenario: serde types for the top level of a scenario: metadata, epoch (UTC), seed, run mode, receivers (channels with center frequency, sample rate, bandwidth and separate clock/LO placeholders), antenna-port output targets, platforms (position, with trajectory and mounts as placeholders), emitters (behavior and waveform references as placeholders), library search paths, and sink/resource identities for shared NICs/disks/USB/PCIe links. Use deny_unknown_fields. Generate JSON Schema with schemars into schema/scenario.schema.json through an xtask command and check it in.
3. `sim lint <file>`: parse and validate; errors point at file:line:column using toml spans; non-zero exit code on error.
4. examples/minimal.toml (one static CW emitter, one receiver) lints clean. Add negative tests for common mistakes: missing unit, unknown field, bad MGRS.

Follow the Definition of Done in AGENTS.md.
```

## Phase 2: Static render on CPU

**Prompt 5: Work list and CPU render backend**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Architecture", "Time, numerics and determinism", "Receiver model" (Band-limiting before sampling) and "Emitters, behaviors and waveforms" (Rendering paths).

1. iqsim-worklist: plain-data #[repr(C)] types a GPU can consume unchanged, with no pointers (indices into flat arrays only):
   PathSegment (render target/tap, block, delay BlockPoly, retarded waveform-coordinate BlockPoly with declared units/source segment, phase BlockPoly, f32 amplitude polynomial, emission index); PulseTrain (pulse start offsets in Q32.32 target sample units relative to emission time, widths, edge-table references, per-pulse amplitude); CwEmission. A BlockWorkList holds everything one block needs. Waveform coordinates come from ClockMap acquisition instants minus propagation delay, preserving fractional time, rather than ideal sample index minus nominal delay. Define source rebasing so fixed-point coordinates cannot overflow during long runs.
2. Define physical complex-voltage/RMS normalization, reference impedance, output full scale, supported peak overlap and the fixed-point accumulator scale with guard bits. Keep antenna-port units independent of virtual ADC configuration. Document these in iqsim-core, AGENTS.md and docs/contracts.md. Prove headroom from configured peak path contributions and reject unsafe configurations; i64 accumulator overflow is an error.
3. Responses: add separate H_rx(f) for the virtual receiver and B_out(f) for an antenna-port output target, each with documented passband, transition band, stopband attenuation and group delay. The antenna-port target excludes H_rx and all virtual receiver effects. Build separate tap-specific work lists when responses differ.
4. Band-limiting before sampling, applied per path:
   * Narrowband emitters (CW now, modulated later): fold the selected tap's response at the emitter's offset frequency, gain and phase, into the path's amplitude and phase. Cull paths whose in-band contribution is below a documented threshold.
   * Pulses: complex edge tables (the edge shape convolved with the selected response shifted to the emitter's offset), built deterministically before use (libm, fixed order), keyed by tap, response identity, edge shape and offset. A pulse renders as the difference of two shifted edge responses. Choose the table resolution so interpolation error stays under a documented bound. Define cache invalidation/preparation at future runtime frequency or response changes.
5. iqsim-render: a Backend trait, render(&BlockWorkList, accumulators per channel as &mut [i64]). CPU backend: each worker takes a chunk of output samples, jumps every overlapping path's polynomials to the chunk start, then steps sample by sample: band-limited envelope at the exact delayed time, carrier rotation from the phase polynomial and sincos, amplitude scaling to accumulator units, round to i64 and add. Integer accumulation makes the result independent of chunking and path order.
6. A temporary static-geometry builder using the ideal ClockMap: emitter and receiver at fixed ECEF positions, free-space loss, isotropic antennas, constant delay and carrier-offset phase per block, and retarded waveform-coordinate polynomials.

Tests: a single pulse lands at the expected fractional sample (estimated time of arrival within 0.001 samples after removing the selected filter's group delay); a CW tone lands at the expected frequency and level for each tap response; an emitter 60 MHz outside the target band leaves no aliased image above the declared threshold; output hashes are identical across 1, 2 and 8 threads; invalid accumulator headroom is rejected. Follow the Definition of Done in AGENTS.md.
```

**Prompt 6: Receiver chain, SigMF output and first validation checks**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Receiver model", "Interfaces" (IQ outputs) and "Validation strategy".

1. iqsim-receiver: the chain from the design, in order, each stage switchable: front-end gain and noise figure; thermal noise (kTBF) from the Philox noise generator, shaped by a digital equivalent of H_rx(f) from prompt 5; LO frequency offset (phase noise as a documented stub); IQ imbalance and DC offset; optional digital decimation filter; AGC off by default; ADC quantization and clipping to sc16. H_rx is already applied to each virtual-receiver path before sampling and is not applied again here. Specify per-channel state ownership, filter history and ordered block handoff. Apply the chain once after the complete path sum. The separately rendered antenna-port target uses B_out and bypasses all virtual receiver effects; give it its own output-level conversion.
2. iqsim-io: a SigMF writer (ci16_le and cf32_le) with core:sample_rate, core:frequency and core:datetime from the ideal receiver timestamp-clock interface; prompt 15 adds impairments. Check write failures, final sample count and sample hash. Truth annotations go to a separate sidecar file, never into the consumer's .sigmf-meta.
3. Versioned run manifest and asset registry: resolved scenario, seed, build/numeric-contract identities, available asset hashes, event-log identity when present and deterministic sample/canonical-truth hashes. External asset types register here as later prompts add them. Keep manifests with privileged run artifacts, separate from consumer files. Hash source bytes and meaningful metadata, and reject missing/changed assets before replay. Runtime measurements are separate from deterministic truth.
4. iqsim-runtime and iqsim-cli: `sim run --offline <scenario> --out <dir>`, wiring scenario, static geometry, both render targets, CPU backend, receiver chain, SigMF writer and run manifest. `sim replay <run-manifest>` initially supports runs without live commands; prompt 16 extends it with the event log.
5. Validation tests from the design's table: delay; power within 0.1 dB of a closed-form link budget; noise floor within 0.2 dB of kTBF plus noise figure over the channel's noise bandwidth (Welch PSD); out-of-band rejection (a 1030 MHz emitter into a 1090 MHz channel leaves no aliased image, and in-band levels match the selected response within 0.1 dB). Change virtual H_rx, gain, noise and clock configuration while holding B_out/output timebase fixed: antenna-port hashes must stay unchanged. Golden hash for examples/minimal.toml, replay equivalence and input-mismatch rejection.

Follow the Definition of Done in AGENTS.md.
```

**Prompt 6a: IQ-file emitters and CPU resampling**

```text
Read AGENTS.md, docs/contracts.md, docs/progress.md, and project_plan.md "Emitters, behaviors and waveforms" (IQ-file emitter, Rendering paths), "Receiver model" and "Time, numerics and determinism".

1. Add a continuous-source interface and SigMF ci16_le/cf32_le IQ-file emitter, with native rate/frequency, explicit physical level normalization, start time and stop/zero-pad/loop policy. Define loop-boundary behavior and validate malformed metadata, non-finite values and truncated inputs.
2. Generate/read each source once at its native rate and share immutable windows across paths. On CPU, select and filter its spectrum to each render target before sampling, with the target's H_rx or B_out, then apply the rate conversion/Farrow fractional delay at retarded native-sample coordinates. Retain deterministic filter history/halos across blocks and specify boundary padding and group delay. A common low native rate must still support frequency translation into another channel without aliasing intermediate samples.
3. Extend work-list source/table references and scenario TOML; manifest entries hash the IQ bytes and source metadata. Large files are streamed through bounded caches, with source-relative rebasing for long runs.
4. examples/iq_file.toml and tests: independently generated tone/chirp fixtures verify frequency, power, fractional delay and out-of-band rejection for both taps; split-block processing preserves source/filter continuity; stop/loop policies are deterministic; changed IQ bytes make replay fail. Record the numeric operation order for the CUDA port in prompt 20.

Follow the Definition of Done in AGENTS.md.
```

## Phase 3: Motion and channel

**Prompt 7: Frames, geodesy and altitude**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "World model" (Frames, Mode C altitude). In iqsim-geo, all in f64 using libm:

- WGS84 geodetic <-> ECEF (document the method and convergence), ECEF <-> ECI as a fixed-rate rotation about z from the scenario epoch, local NED at a reference point, body frame from attitude quaternions, antenna frame from mount orientation. One quaternion type with documented conventions (Hamilton; active vs passive), pinned by tests.
- Geoid: load an EGM96 or EGM2008 grid from a file path in config (no download at build time), bilinear interpolation. If no grid is configured, geoid height is 0 and a warning goes into run metadata.
- Register geoid content/metadata hashes in the run manifest, including the explicit zero-geoid fallback when selected.
- Pressure altitude: ellipsoid height -> MSL -> ISA pressure altitude, with an optional local pressure offset. Gillham (Mode C) encoding in 100 ft steps, tested against published Gillham tables.

Tests: published geodetic/ECEF reference points and round trips with separate dimensional tolerances: an initial 1e-6 m absolute ECEF tolerance for terrestrial/LEO cases, scale-aware ULP allowances, and angular/altitude tolerances stated separately. Justify them against the highest carrier's phase budget in docs/contracts.md rather than requiring a universal 1 nm bound. Test poles, dateline and altitude extremes; NED and body rotations against hand-computed cases; changed geoid data rejects replay. Follow the Definition of Done in AGENTS.md.
```

**Prompt 8: Trajectories and attitude**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "World model" (Motion sources, Runtime maneuvers). In iqsim-geo:

- Trajectory trait: state(t) -> position, velocity, acceleration, attitude, angular rate, for any TruthTime; deterministic and pure.
- Maneuver primitives: straight and level, coordinated turn (by rate or bank), climb or descent (by rate or angle), speed change. Jerk-limited transitions keep position C2 continuous.
- Derived attitude as in the design: bank from tan(phi) = V*omega/g, heading from track, pitch from flight-path angle; optional angle of attack and wind crab.
- Route compiler: waypoints with speeds and altitudes -> primitive sequence.
- Track replay: timestamped positions -> C2 smoothing spline, with a documented smoothing parameter.
- Static and ground-clamped placeholders (terrain arrives in prompt 22).
- An append API that adds primitives from the current state at a given time (runtime control uses it in prompt 16).
- Scenario TOML for all of the above.

Tests: C2 continuity by finite differences at every joint; coordinated-turn bank within 0.01 deg of the formula; routes pass through waypoints within tolerance; replay preserves timing. Follow the Definition of Done in AGENTS.md.
```

**Prompt 9: Light time and per-block polynomial fitting**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Time, numerics and determinism" (Error budget) and "Antennas and propagation" (Light time).

1. For each path, solve |r_rx(t) - r_tx(t - tau)| = c*tau in ECI by fixed-point iteration with a documented stopping rule. Use platform origins for now; prompt 10 switches to antenna phase centers.
2. Evaluate geometry at ClockMap acquisition instants with their retained fractional time. Fit delay, retarded waveform-coordinate and phase polynomials (order <= 3, documented nodes such as Chebyshev), then convert to fixed-point BlockPoly. Include propagation phase -f_c*tau and transmitter/receiver carrier offsets evaluated at actual acquisition time. Use the modular phase routine from prompt 2; avoid large floating-point absolute-time phase products.
3. Check endpoints and interior residuals against exact solutions, with default bounds 0.001 samples and 0.01 rad, plus waveform-coordinate error under the equivalent timing bound. Define derivative bounds or conservative adaptive refinement between checks. Add amplitude/complex-gain checks as prompt 10 supplies them. Split first at trajectory knots and known discontinuities, mapped from emit time to receive time per path, then refine smooth intervals as needed. Log every split with block, path and residual; fail explicitly at the refinement limit.
4. Replace the static-geometry builder from prompt 5 with this geometry engine.

Tests: a moving CW emitter's measured frequency and phase trajectory match the analytic solution within the bounds; a LEO-like fast mover forces splits and still meets the bounds; hashes are stable across thread counts. Follow the Definition of Done in AGENTS.md.
```

**Prompt 10: Antennas, mounts and airframe blockage**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Antennas and propagation" (Pattern representation through When gains are evaluated) and "World model" (Platforms and mounts). In iqsim-antenna:

- PatternGrid: complex gain on a theta/phi grid with polarization as a Jones vector, bilinear interpolation, documented frame conventions.
- Parametric library: isotropic; dipole; monopole and blade over a finite ground plane (document the approximation); SSR large-vertical-aperture antenna with sum, difference and control patterns (parameters: azimuth beamwidth, elevation shaping, control-pattern fill); parabolic dish from diameter and efficiency; circularly polarized patch; arrays as element pattern x array factor.
- Mounts: lever arm and orientation in the body frame. The light-time solver now uses antenna phase centers.
- Polarization mismatch from TX and RX Jones vectors rotated into a common frame.
- TX gain evaluated at emit time, RX gain at receive time; antenna phase goes into the phase polynomial.
- Airframe blockage: a fuselage cylinder plus wing and tail plates per platform. A path whose ray from the antenna hits a primitive gets shadow loss (document the loss model). Gains, losses and mismatch fold into the amplitude polynomial.
- Extend prompt 9's refinement to the amplitude and near-null complex-gain bounds in docs/contracts.md. Detect blockage/pattern discontinuity crossings, refine their times and create explicit segment boundaries; never smooth across a shadow step or demand phase at a zero. Carry future effective parameter-change boundaries through the same API. Register external pattern/airframe assets with the manifest.
- Scenario TOML for mounts, patterns and airframes.

Tests: each parametric pattern integrates to its expected directivity within tolerance; linear-to-circular mismatch is 3 dB; a belly antenna loses sight of a ground site on the outside of a banked turn; a lever arm shifts delay by the expected amount; a null and a blockage crossing inside a block meet the gain budgets with explicit boundaries. Follow the Definition of Done in AGENTS.md.
```

## Phase 4: Mode A/C end to end, offline

**Prompt 11: Behavior engine and truth log**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Emitters, behaviors and waveforms" (Behavior engine) and "Interfaces" (Exports). In iqsim-behavior:

- A discrete-event engine: events ordered by (TruthTime, entity id, sequence number). Handlers are pure functions of state and event; they may schedule new events and produce Emission records. No wall-clock access.
- A link query API that behaviors use to ask what a given antenna on another platform would see from an emission: arrival time, received power and per-component gains, using the geometry and antenna code. Link-budget level, not IQ.
- Lookahead: the engine hands each block every emission that can reach any receiver within it, accounting for maximum path delay, emission duration and filter support. It may run ahead of rendering only inside the overall latency budget, reserving its consumed dependency interval at the shared exclusive commit boundary C before advancing. State before C is immutable. Future commands at a boundary are processed before advancing across it; future scheduled events are not themselves processed state. Keep rendering progress distinct from C. Provide an atomic admission API for prompt 16; v1 uses no rollback.
- Truth log records: emissions, causal links (the event that caused each emission), and entity states at a configurable rate.
- Wire emissions into the work-list builder.

Tests: ties in event ordering resolve deterministically; lookahead never misses an emission (adversarial test with long delays); an admitted boundary event cannot be overtaken by behavior advancement; truth hashes are identical across runs. Follow the Definition of Done in AGENTS.md.
```

**Prompt 12: SSR interrogator and Mode A/C transponder**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Emitters, behaviors and waveforms" (SSR interrogator, Mode A/C transponder, Rendering paths). Implement in iqsim-behavior and iqsim-waveform, and cite the source of every timing constant in a comment:

- SSR interrogator: rotating antenna using the sum and control patterns from prompt 10; configurable scan period and start azimuth; PRF with stagger or jitter patterns drawn from Philox; Mode A/C interlace pattern; P1/P2/P3 pulses 0.8 us wide, P1-P3 spacing 8 us (Mode A) or 21 us (Mode C), P2 2 us after P1 and radiated on the control pattern.
- Mode A/C transponder: reception decided at link-budget level through the link query (P1/P3 power vs sensitivity; P2 vs P1 for sidelobe suppression). Reply 3.0 +/- 0.5 us after P3 with jitter; reply pulses 0.45 us wide on a 1.45 us grid; framing pulses 20.3 us apart; the 12 code pulses in standard positions; SPI. Per-unit carrier offset within 1090 +/- 3 MHz; dead time and suppression windows. Mode A code from the scenario (settable at runtime later); Mode C from the Gillham encoder in prompt 7.
- Pulse shapes with parameterized rise and fall times.
- Scenario TOML for both, with defaults matching typical equipment.

Tests: pulse positions and widths match the standard timing; a transponder in the interrogator's sidelobes does not reply; replies carry the right code bits; dead time is enforced; all randomness is reproducible. Follow the Definition of Done in AGENTS.md.
```

**Prompt 13: Reference scenario end to end, offline**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Purpose and scope" (Reference scenario), "Interfaces" (Exports) and "Validation strategy".

1. examples/reference_modeac.toml: 3 aircraft with Mode A/C transponders on maneuvering routes; 4 fixed SSR interrogators with different scan periods and PRFs; 1 fixed receiver with two channels at 1030 and 1090 MHz.
2. Exports: the truth log as Parquet (entity states, emissions, causal links, receiver sample indices) and the consumer-knowledge JSON (interrogator positions with optional survey error, nominal PRI and scan schedules, receiver site). Truth never appears in SigMF metadata.
3. An independent Mode A/C decoder under tests/tools that does not import iqsim-waveform or iqsim-behavior: pulse detection on IQ, framing-pair search, code extraction. Decode the reference run with it.
4. An independent baseline bistatic-ellipse estimator under tests/tools, importing neither geometry/light-time code nor behavior implementations. Its inputs are the two receiver IQ streams, ordinary receiver metadata and the consumer-knowledge JSON. Associate received interrogations/replies using observable timing and codes; never use truth identifiers, true stagger schedules or causal links to choose associations. Declare the altitude/ambiguity assumptions and choose a well-conditioned test geometry. Truth is used only after estimation for scoring.
5. Tests: decoded squawks and altitudes match truth; reply-delay statistics match the model; noiseless geolocation and seeded timing/noise cases meet an explicit, independently derived position-error budget and report ambiguity/missed fixes; two runs give identical sample and canonical truth hashes; `sim run --offline` and manifest replay complete the reference scenario. Add impaired-clock geolocation cases in prompt 15.
6. Record reference duration, channel rates/bandwidths, render time against simulated time, estimator error statistics and acceptance thresholds in docs/progress.md. Add all resolved inputs to the manifest.

Follow the Definition of Done in AGENTS.md.
```

## Phase 5: Real time and control

**Prompt 14: Real-time pipeline and pacer**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Time, numerics and determinism" (Blocks and latency) and "Architecture".

In iqsim-runtime, build the block pipeline: behavior and geometry stages run ahead, then render, global path reduction, tap-specific finalization/receiver chain and sinks. Stages connect through bounded queues sized from the latency budget. Offline mode runs the same pipeline, unpaced. Stateful receiver stages have one ordered owner per channel, with explicit history handoff.

- Real-time mode: a wall-clock pacer releases blocks against the configured output timebase, and each block must be ready before its release time. A late block is a hard error with a diagnostic (which stage, by how much), never a silent drop or zero-fill. Required sinks have bounded delivery deadlines; optional preview queues cannot stall them.
- Coordinate the shared exclusive commit boundary C from prompt 11 across behavior, geometry, work-list preparation and receiver/filter lookahead. A stage reserves its dependencies before consuming them. Atomic command admission at max(requested time, C) inserts the event before any further advancement across that time. All lookahead counts toward the overall latency budget; no rollback in v1.
- Telemetry counters: render margin per block, queue depths, stage timings, commit boundary, admission latency and required-sink delivery margin. Keep these nondeterministic measurements outside canonical truth hashes.
- A pacing abstraction, so a hardware sink (prompt 24) can replace the wall clock as the pacer.
- Config: block length, latency budget, thread counts.

Tests: offline and real-time modes give identical sample hashes for the same scenario; an artificially slowed stage triggers the underrun error; injected test commands cannot change a dependency already committed by a later stage; optional preview stalls do not block required output; the reference scenario runs in real time on this machine, with its margin recorded in docs/progress.md. Follow the Definition of Done in AGENTS.md.
```

**Prompt 15: Receiver clock and streaming outputs**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Receiver model" (Clock model) and "Interfaces" (IQ outputs).

1. Implement distinct sampling-oscillator, timestamp-clock and LO-error models, with explicit coupling in receiver profiles. Extend ClockMap with offset, frequency error, drift/aging and an optional documented Philox-driven GPSDO process. Require monotonicity and a stable inverse, preserve fractional time, and evaluate geometry, retarded waveform coordinates and carrier phase at actual acquisition instants. Generate stream timestamps/SigMF datetimes from the reported clock. Shared-channel errors are evaluated at common physical times even at different rates. Truth records acquisition time, reported time and sample index separately; antenna-port rendering uses its independent output-device timebase.
2. Strict framed ZMQ IQ sink over TCP or IPC: ROUTER/DEALER sessions with ROUTER_MANDATORY, bounded queues and explicit per-consumer routing/fan-out. Define a versioned header (stream/session id, block sequence, first sample index, count, datatype/endianness, reported first-sample timestamp, context version) plus binary IQ payload and RF context. Include no truth fields. READY handshake, acknowledgements of contiguous received blocks, bounded outstanding-byte/ack windows, connection-loss handling and a final acknowledged end-of-stream boundary. Required-sink deadline expiry fails a real-time run; successful enqueue alone never proves delivery. A failed session cannot silently reconnect/resume as a successful stream. Prefer the zmq crate with vendored libzmq; verify an offline build.
3. VITA-49 UDP sink: implement and document a specific VITA 49.2 profile, signal-data stream IDs/packet counts, integer/fractional reported timestamps, context fields/cadence and MTU. Its receiver detects gaps/reordering/duplicates using packet count, timestamp and payload length together, including count wrap. UDP has no receiver delivery guarantee; document that sender-visible end-to-end confirmation requires the strict framed sink. Validate interoperability with an independent parser or an authoritative packet fixture, as well as local round trips.
4. Raw ZMQ PUB preview: sc16/fc32 items directly readable by GNU Radio ZMQ SUB Source, one socket per channel. Explicitly best effort under startup/overflow, with no claim of gap detection or strict TDOA timing. Keep its queues independent of required sinks. Document that per-subscriber drops are not all observable at the publisher.
5. Reference strict and VITA receivers plus a GNU Radio adapter for framed streams. Publish docs/transport.md with the alternative/selection rationale from the design, wire formats, startup, failure and shutdown semantics. Raw preview uses the stock SUB Source; framed metadata needs the adapter. Preserve this decision behind replaceable sink interfaces.
6. Measure strict framed ZMQ and VITA-49 throughput/latency on this machine at the reference rates, including slow-consumer behavior, memory/copy cost and ACK overhead. Record results and required headroom in docs/progress.md; if the reference workload cannot meet its latency budget, resolve the sink design or configured workload before declaring phase 5 complete. Prompt 21 repeats capacity measurement on the target host.

Tests: two receivers observing analytic CW/pulses show the predicted sampling-error shift in IQ and a separately configured timestamp offset in metadata; coherent channels at differing rates share the correct error process; run impaired-clock geolocation cases from prompt 13. Strict streams hash exactly after handshake and either finish with final acknowledgement or fail on slow/missing consumers, disconnects and lost ACKs; use protocol synchronization instead of arbitrary startup sleeps. UDP tests inject loss/reordering/duplicates and count wrap; preview late-join/overflow is allowed and never stalls required output. Re-run antenna-port isolation checks with clock/LO impairments enabled. Follow the Definition of Done in AGENTS.md.
```

**Prompt 16: Control plane, event log and replay**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Interfaces" (Control plane) and "World model" (Runtime maneuvers). In iqsim-control:

- Transport-independent command handlers and JSON messages in a versioned envelope {schema_version, msg_type, client_session_id, id, payload}, defined as Rust types. Generate docs/control.schema.json with schemars through xtask and check it in; it is the contract the existing range tool will adapt to and the later HTTP/WebSocket adapter will reuse.
- A ROUTER socket for DEALER command clients, with ROUTER_MANDATORY, bounded queues, send deadlines and acks carrying the effective time and ingress sequence after durable event-log append. Deduplicate retries by client/session and request id and return the original outcome. Add a status/snapshot query. PUB telemetry (entity states, link status, render/commit/delivery margins, underruns) is best effort, includes sequence numbers and supports snapshot-based resynchronization.
- Commands: maneuver (through the trajectory append API), add and remove entity, enable and disable emitter, set parameters (squawk, power, frequency), noise or jamming injection, start, stop.
- Effective time = max(requested truth time, shared exclusive commit boundary C), using the atomic admission API from prompts 11/14. A stage cannot advance across that time before insertion. No rollback; preserve already emitted/in-flight signals. Prepare frequency-dependent response tables and other command resources before accepting their effective boundary. The append-only deterministic event log records request identity, requested/effective times, ingress sequence, command and acceptance/rejection outcome, plus start/stop/final-output boundaries. Define how future pending commands are handled at stop.
- Extend `sim replay <run-manifest>` to verify all inputs/event-log content and replay accepted events at their logged effective times and ordering; never recompute effective times from replay speed. Canonical truth hashes exclude wall-clock telemetry. Register the finalized event-log hash with the manifest and report incomplete runs explicitly.

Tests: a scripted client sends commands during a real-time run, and replay matches sample/canonical-truth hashes. Exercise behavior already ahead of rendering, concurrent admission at a boundary, long-delay in-flight emissions, equal-time commands, a lost ACK followed by retry, runtime frequency/table changes and stop with pending commands. No command executes twice or changes committed history; malformed requests get clear errors. Changed/missing input assets or event-log bytes reject replay before rendering. Follow the Definition of Done in AGENTS.md.
```

## Phase 6: Authoring and packaging

**Prompt 17: Libraries and templates**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Interfaces" (Scenario files) and "World model" (Platforms and mounts).

- Library system: platform templates (airframe primitives, mounts, default emitters), antennas, waveform presets, receiver profiles and interrogator presets. Each is a TOML file found on the library search paths, referenced by name, with parameter overrides in the scenario. Document and test resolution order and conflict rules.
- Save fully resolved configuration and hash every resolved library asset in the manifest. Replay must not silently pick a changed search-path item; test changed-content rejection and replay from an explicit matching asset bundle.
- Ship a starter library: generic transport and business-jet airframes with top and bottom L-band blades; generic terminal and en-route SSR presets; a two-channel 1030/1090 MHz receiver profile; a wideband receiver profile.
- `sim new --template <name> <dir>` creates a scenario from a template.
- Convert examples/reference_modeac.toml to use the library. Its output hash must not change.

Follow the Definition of Done in AGENTS.md.
```

**Prompt 18: Full lint and dry-run**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Interfaces" (CLI, IQ outputs).

- `sim lint`: everything from prompt 4, plus library resolution, unattached antennas, emitters on platforms with no mount, overlapping receiver channels, and plausibility warnings (for example a 1090 MHz transponder at 10 W).
- `sim dry-run`: no IQ rendering. Run behavior and geometry over the scenario and report per-link visibility over time, predicted SNR per link, emitters outside every receiver's band, terrain coverage (stub until prompt 22), polynomial split counts, and estimated render cost per second of scenario. Terminal summary plus --json.
- Output/resource budget: map every sink/device to named shared NICs, disks, USB controllers and PCIe links/roots with usable capacity and headroom. Sum concurrent sample traffic, framing/packet/ACK overhead and fan-out copies along each shared resource, plus the two-i64-per-complex-sample partition transfers introduced in prompt 21. Show per-sink rates and aggregate resource totals. Two 20 MS/s sc16 streams sharing 1 GbE need at least 1.28 Gb/s and fail even though each fits alone. Reject known real-time overloads; offline runs warn where pacing can avoid them. Report unknown topology/capacity as unverified, with an actionable measurement/configuration step.
- Every lint and dry-run message is actionable: what is wrong, where (file:line), and how to fix it.

Tests: golden text output for the reference scenario and deliberately broken scenarios, including an over-budget sink, individually valid sinks sharing an overloaded NIC/disk, explicit fan-out copies and unknown capacity. Extend PCIe cases when prompt 21 lands. Follow the Definition of Done in AGENTS.md.
```

**Prompt 19: Packaging for air-gapped RHEL 9**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Requirements" (Easy installation).

- `cargo xtask package`: a release build, then an RPM (spec file or cargo-generate-rpm) and a tarball containing the binary, starter library, schemas, examples, transport reference clients/GNU Radio adapter and docs. Include a way to bundle a manifest with its permitted input assets for replay on an air-gapped machine.
- Vendored build: a `cargo vendor` flow, a .cargo/config.toml template that points at either vendored sources or an internal registry, and a script that verifies the build with networking disabled.
- The default build needs no CUDA. The CUDA backend sits behind a feature and loads the driver at runtime.
- docs/install.md and docs/quickstart.md: install, first lint, first dry-run, first offline run and verified replay, first strict real-time stream into a GNU Radio flowgraph through the supplied adapter, and optional raw preview using SUB Source. Explain delivery guarantees and enumerate native build/runtime prerequisites for vendored libzmq; later CUDA/UHD features extend packaging verification.
- If podman is available, add an xtask that installs the RPM in a clean RHEL 9-compatible container and runs the quickstart.

Follow the Definition of Done in AGENTS.md.
```

## Phase 7: CUDA and multi-GPU

**Prompt 20: CUDA backend**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Compute backends and scaling", "Time, numerics and determinism" and "Receiver model" (Band-limiting before sampling). Implement iqsim-render-cuda behind a cargo feature.

- build.rs: when the feature is on, compile the kernels with nvcc into a fatbin for sm_75 and sm_86 with -fmad=false and no fast-math flags, and embed it with include_bytes!. If nvcc is missing, fail with a clear message.
- Host side on cudarc with dynamic loading. At startup, if no driver or device is found, fall back to the CPU backend and log it.
- Extend prompt 19's air-gapped package checks/documentation for CUDA-enabled artifacts: pin compatible toolkit/driver versions, include the fatbins and distinguish build-time nvcc from the runtime driver prerequisite. Verify the same shipped CUDA-enabled binary falls back on a machine without a CUDA driver.
- Kernels port the iqsim-core arithmetic line by line under docs/contracts.md: Newton-form delay, retarded waveform-coordinate and phase polynomials with the same explicit 64-bit primitives (each thread jumps once to its chunk start, then steps with 128-bit adds); the sincos table in constant memory; band-limited edge tables in global memory; the CPU IQ-file filter/resampler from prompt 6a; Philox, ln and Box-Muller. Each render thread owns a chunk of output samples and accumulates path contributions into i64; no atomics and no receiver noise/effects in partial-sum output.
- Expose separate raw-sum and finalization operations. A complete channel may finalize on its owning GPU and convert to sc16 there. An emitter partition always returns raw i64 I/Q; global reduction precedes exactly one noise/receiver-chain pass and one final output conversion. The designated finalizer owns filter/AGC/LO history in channel order; apply its history or deterministic halos rather than resetting per CUDA chunk. Antenna-port finalization excludes virtual effects.
- `cargo xtask gpu-test`: thousands of seeded random work lists rendered on CPU and GPU must hash identically, including raw sums and final sc16/fc32 outputs, IQ-file paths, both taps, rounding/subnormal boundaries, phase wrap, clock errors and GPU chunks differing from CPU chunks. Test finalization across block boundaries with noise shaping/decimation enabled; reject unsafe accumulation bounds.

GPU tests skip with a clear message when no GPU is present. Record CPU vs GPU throughput on this machine in docs/progress.md. Follow the Definition of Done in AGENTS.md.
```

**Prompt 21: Multi-GPU partitioning and benchmark**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Compute backends and scaling".

- Partitioner: assigns complete receiver/output channels to devices first. Split one channel's emitters only when capacity and shared-link budgets justify it; each partition returns raw i64 I/Q with no noise, receiver effects, clipping or sc16 conversion. Reduce exactly on the host, then finalize once on the CPU or one designated device, preserving per-channel state. A device can be a GPU or the CPU backend.
- Heterogeneous test: GPU plus CPU and two CUDA streams on one GPU match the raw sums and final output of an unsplit run. Enable noise, IQ imbalance, shaping/decimation and clipping (AGC too when implemented) so duplicate effects or early conversion cannot pass unnoticed. Cover both taps and multiple consecutive blocks.
- Memory: size buffers from each device's reported memory, with 4 GB T1000s as the minimum target.
- `sim bench`: synthetic dense and sparse workloads; reports path-samples per second per device, PCIe transfer rates and real-time margin; writes a JSON report.
- Extend prompt 18's resource graph with actual topology/traffic: full-channel sc16 at 100 MS/s is 400 MB/s, whereas each i64 I/Q partition transfers 1.6 GB/s, plus return traffic if GPU finalization is used. Include shared roots, output copies and the active strict/VITA/preview sinks. Reject a known real-time aggregate overload. Benchmark each supported sink at the reference and target rates; record bytes, copy/ACK overhead and observed delivery margin instead of assuming ZMQ or UDP is faster.
- docs/performance.md: how to run the benchmark on the 4x T1000 host and what to record.

Follow the Definition of Done in AGENTS.md.
```

## Phase 8: Terrain

**Prompt 22: Terrain data**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Antennas and propagation" (Terrain). In iqsim-terrain:

- An in-house DTED reader for Levels 0, 1 and 2: UHL, DSI and ACC headers, data records, checksums, latitude-dependent longitude spacing. Validate against the DTED specification.
- A GeoTIFF elevation reader (a pure-Rust TIFF crate is fine; parse the GeoKeys you need in-house).
- A tile index over a directory, a memory-mapped tile cache with a size limit, bilinear elevation queries, and terrain-profile extraction between two points with documented sampling.
- Run metadata records the terrain source, level and resolution. Register all selected tile bytes and relevant CRS/vertical-datum metadata in the run manifest; hash before first use and require matching assets on replay. Record the explicit smooth-Earth fallback when no terrain is loaded.
- Ground-clamped trajectories from prompt 8 now use terrain, and `sim dry-run` reports terrain coverage.

Tests use small synthetic DTED and GeoTIFF files that the test suite generates. Follow the Definition of Done in AGENTS.md.
```

**Prompt 23: Propagation paths**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Antennas and propagation" (Path set per link).

- Write the reference first: a Python script under tests/reference, written from the ITU-R P.526 text before any Rust code, that generates expected knife-edge diffraction losses for a set of test profiles.
- Line of sight over the terrain profile with Earth curvature and a refraction k-factor (default 4/3).
- Diffraction: P.526 multiple knife-edge (state which method you implement) as an amplitude loss on the direct path.
- Ground reflection: find the specular point on the terrain; compute its own delay and phase, Fresnel reflection coefficients by polarization with ground-constant presets from the ITU-R P.527 categories, and a roughness reduction factor. It becomes its own path in the work list.
- Optional Longley-Rice (ITM) excess loss for beyond-line-of-sight links, using the NTIA C++ implementation behind a feature, or a documented hook if you defer it.
- Path updates run at the geometry rate and flow through the block polynomials. Path appearance/disappearance, reflection topology changes and visibility/blockage crossings create explicit segment boundaries through prompts 9/10's refinement API, with amplitude/complex-gain tolerances applied on smooth intervals. Register external ground-constant tables in the manifest.

Tests: flat-earth two-ray interference against the closed form; diffraction within 0.1 dB of the Python reference; line-of-sight masking behind a ridge. Follow the Definition of Done in AGENTS.md.
```

## Phase 9: Hardware in the loop

**Prompt 24: SDR TX through uhd-rs**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Hardware in the loop" (including Device limits) and "Receiver model". In iqsim-hil:

- An SDR TX sink on uhd-rs (libuhd FFI) for the X410 and B205mini, one or more channels: render the antenna-port target using its B_out, output-device timebase and level normalization. Exclude virtual H_rx, gain, clock/LO impairments, noise and ADC effects. Use timed start with UHD time specs and shared 10 MHz/PPS references when configured. Verify actual negotiated device rates against the scenario before starting; do not silently accept rate coercion.
- The device becomes the pacer through UHD backpressure, using the pacing abstraction from prompt 14. Underflows reported by UHD are hard errors.
- Device capabilities: a built-in table per supported radio (channels, tuning range, bandwidth and sample-rate limits, host link), with values cited from the vendor specifications listed in project_plan.md. `sim lint` rejects over-limit mappings and known aggregate real-time link overloads using prompt 18's shared-resource budget (for example four X410 channels at 400 MHz without sufficient host links). Unknown capacity is unverified. Warn when several radios share no 10 MHz and PPS reference.
- Calibration: a table per device serial, channel and frequency that maps digital full scale to dBm at the port, plus per-path losses (matrix ports, cables, external converters). `sim calibrate` steps frequency and level and records values entered from an analyzer or power meter.
- Record calibration bytes, mapping, device-rate/timebase configuration and relevant external converter/loss assets in the manifest. Extend the air-gapped package documentation/checks with pinned UHD runtime and device image prerequisites; CUDA packaging checks from prompt 20 must also remain current.
- Scenario TOML: a hil.tx section mapping simulated receivers or channels to devices and ports.

Write a manual test plan in docs/hil.md: a B205mini transmitting into a second SDR through attenuators; verify power with an analyzer; decode the reference scenario's replies from the captured RF with the decoder from prompt 13. Tests: lint accepts valid mappings and rejects over-limit/aggregate-overload cases; rate coercion fails clearly; antenna-port IQ remains identical when virtual receiver H_rx/gain/noise/clock settings change. Follow the Definition of Done in AGENTS.md.
```

**Prompt 25: SDR RX injection**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Hardware in the loop" (In: SDR RX -> simulation).

- An SDR RX source on uhd-rs that captures IQ from a device and exposes it as a scenario emitter placed on a platform. Reuse the continuous-source/filter/resampler path from prompt 6a and its CUDA port from prompt 20: the selected H_rx or B_out acts before sampling, with retarded source coordinates and fractional delay. Map source device time to the simulator's truth timeline explicitly, while keeping output-reported timestamps separate.
- Record the exact IQ samples accepted into simulation as SigMF, with source rate/frequency/level metadata, device timestamps, timeline mapping and gap/overrun/stop decisions. Add finalized bytes and timing records to the manifest. Replay uses the same source interface and recorded decisions; it verifies all hashes before rendering and never substitutes recaptured hardware input.
- The output runs a fixed latency behind real time; capture jitter beyond the latency budget is a hard error.

Tests: replaying a recorded live-input run matches the original sample/canonical-truth hashes; changed recording bytes or timestamp/gap records reject replay; with no hardware, a file-backed fake device exercises timing alignment, capture jitter and the same error decisions. Follow the Definition of Done in AGENTS.md.
```

## Phases 10–12: Waveforms, satellite and editor

These prompts open with a planning step and span several sessions; refine them once phases 1–9 have landed.

**Prompt 26: Waveform expansion**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Emitters, behaviors and waveforms" (Library roadmap). Work one family per session, in this order, each with an independent decoder or demodulator test. Before coding, propose a sub-plan for this session's family and wait for approval.

1. Extend the continuous-waveform path from prompts 6a/20 for generated waveforms: select/filter the source spectrum with the selected tap's H_rx or B_out in source-frequency coordinates, then perform output-frame frequency translation and retarded-coordinate rate conversion/Farrow delay without an aliased intermediate. Generate each emitter once at its native rate and share source windows across paths. Preserve bit-exact CPU/CUDA behavior, filter history, clock mapping and the two tap contracts; extend the existing implementation rather than adding a second resampler.
2. Mode S and ADS-B: 1090ES extended squitters with CRC, and Mode S replies; DF17 position and velocity encoded from truth.
3. DME interrogator and transponder pulse pairs.
4. Generic pulsed radar: PRI patterns, pulse-compression codes, scan.
5. AM and FM; generic PSK and QAM with root-raised-cosine shaping.
```

**Prompt 27: Satellite**

```text
Read AGENTS.md, docs/progress.md, and project_plan.md "Antennas and propagation" (Light time, Relay nodes) and "Emitters, behaviors and waveforms" (Library roadmap). Plan first and wait for approval; split into sessions as needed.

1. SGP4 trajectories from TLE and OMM (in-house or a vendorable crate), converted from TEME into the simulator's frames.
2. Relay nodes: the link graph becomes a per-block DAG. Bent-pipe transponder with receive filter, frequency translation, amplifier nonlinearity (Saleh or similar), and uplink noise and interference carried through.
3. DVB-S2-structured carriers: PL framing, pilots, symbol rate, rolloff, random payload. Tests detect the PL headers with an independent detector.
4. Dense-rendering performance on the T1000 host, compared with the capacity estimate in project_plan.md.
```

**Prompt 28: Map-based scenario editor**

```text
Read AGENTS.md, docs/progress.md, project_plan.md and docs/control.schema.json. Plan first and wait for approval.

Build a web scenario editor served by `sim serve`. It works fully offline: a DTED shaded-relief basemap (no tile server); place and edit platforms; draw routes; attach library templates; save TOML that passes `sim lint`; run dry-run and show its report; start a run and show live telemetry. Add an HTTP/JSON and WebSocket adapter over the transport-independent handlers from prompt 16; browser clients reuse command IDs, acknowledgements, commit-boundary admission and status/snapshot semantics. They do not connect to native ZMQ sockets or create a second command implementation. Keep operator truth telemetry separate from consumer-IQ endpoints and label raw spectrum previews as best effort.

Acceptance: the reference scenario can be built and run without editing files by hand.
```

## Phase 13: External physics validation

These prompts extend the design. Each starts by proposing the project_plan.md changes it needs and waits for approval. They use two open-source receivers as independent physics oracles: GNSS-SDR (a GPS receiver whose pseudoranges, carrier phase, Doppler, clock and position solution test light time, frames, motion, clocks, antennas and the atmosphere) and krakensdr_doa (a coherent five-channel direction finder that tests array geometry, mounts, patterns, polarization and attitude). Both are GPL-3.0. They run only as external processes from `cargo xtask validate …`: never vendored, linked or copied, never part of `cargo xtask ci`, and skipped with a clear message when not installed. Run each prompt once its listed prerequisites have landed.

**Prompt 29: Atmospheric propagation (troposphere and ionosphere)**

```text
Read AGENTS.md, docs/progress.md, docs/contracts.md §5.6, §12 and §14 (light time and the exact model), and project_plan.md "Antennas and propagation" (Light time, Path set per link) and "Validation strategy". Prerequisite: prompt 23 (its k-factor line of sight must stay consistent with this model). This prompt extends the design: before writing code, propose an "Atmosphere" paragraph for "Antennas and propagation" and the validation rows below, and wait for approval.

Every path gains an excess delay added to its geometric light time. Put the models in iqsim-geo (module `atmosphere`) unless a new crate is justified. Either way, record the dependency-graph impact. The default is no atmosphere, so existing golden hashes do not change.

1. Troposphere. It is non-dispersive, so group delay and phase delay are equal.
   - General model, used for every link: excess delay 10⁻⁶·∫N ds along the straight ray between the two phase centres. N(h) comes from the ITU-R P.835/P.453 reference atmosphere or from scenario surface met data (pressure, temperature, relative humidity), with documented hydrostatic and wet scale heights. Use fixed-order Gauss–Legendre quadrature with a stated error bound. It must work for ground–ground, air–ground and ground–space links down to the horizon. Ray bending is not modelled (declared); explain how this stays consistent with prompt 23's k-factor line of sight.
   - A closed-form GNSS model, used for comparison and to match a receiver's own correction: Saastamoinen zenith hydrostatic and wet delays with a mapping function you name (for example Niell, or the simple form GNSS-SDR's PVT uses; confirm which from its source), selectable per scenario.
2. Ionosphere. It is dispersive: a group delay of +I and a carrier-phase advance of −I, with I = 40.3·TEC/f² at the emitter carrier. The envelope (delay and retarded-coordinate polynomials) uses τ_geo + τ_trop + I. The phase polynomial uses τ_geo + τ_trop − I. This changes contracts §14.3, where phase is −f_e·τ of the same τ: update it deliberately. Dispersion across one channel's bandwidth is not modelled. Declare the bound (the differential group delay across the widest supported channel at the lowest supported carrier).
   - Models: `none`; Klobuchar (IS-GPS-200 §20.3.3.5.2.5) from the eight α/β coefficients, scaled from L1 by (f_L1/f)²; and IONEX TEC maps, an external asset hashed in the manifest, with a thin-shell mapping at a configurable shell height and documented space and time interpolation.
   - Klobuchar and IONEX need local time and an absolute epoch. If the scenario has no absolute epoch, add one (GPS time, plus a leap-second offset for UTC) and record how it maps to truth time 0.
   - With a thin shell, a path whose straight segment does not cross the shell height carries no ionospheric delay. Document the rule. The Mode A/C reference links are then unaffected, because none of them has an end above the shell.
3. "Truth" and "broadcast" atmospheres are separate. The scenario chooses the physical models that render the paths (for example IONEX, or met-driven troposphere). Independently, it chooses the coefficients that emitters broadcast (prompt 30 puts Klobuchar α/β in the GPS navigation message). Their difference is the residual a receiver sees after correcting.
4. Fold the excess delays into the geometry engine's exact model. They vary slowly and go through the existing fit and refinement with unchanged budgets. Evaluate them at each node's actual acquisition instant and endpoint states. Light time stays the geometric solution: state whether the emission instant uses the geometric or the total delay, and bound the difference.
5. Truth log: per path, at the entity-state rate, the geometric delay, tropospheric delay, ionospheric group delay, slant TEC and elevation. Consumer-visible metadata gets none of this.
6. Scenario TOML: an atmosphere section (model choices, met data, IONEX asset, shell height). Regenerate the JSON Schema. Add lint rules (Klobuchar or IONEX without an absolute epoch; an IONEX file that does not cover the run).

Tests: first write the references as Python scripts under tests/reference, from the published texts and before any Rust: IS-GPS-200 Klobuchar, Saastamoinen with the chosen mapping, and IONEX interpolation with thin-shell mapping. Compare the Rust against them within stated tolerances. The refractivity integral agrees with Saastamoinen plus mapping within a stated tolerance above 15° elevation and stays finite down to the horizon. Zenith tropospheric delay at sea level in the reference atmosphere is about 2.3–2.4 m. A CW link through the ionosphere shows code-minus-carrier divergence of 2·I over a satellite pass (rendered phase against envelope delay). A link entirely below the shell is bit-identical with the ionosphere on or off. Hashes are stable across thread counts. Changed IONEX bytes reject replay. Follow the Definition of Done in AGENTS.md.
```

**Prompt 30: GPS L1 C/A constellation emitter**

```text
Read AGENTS.md, docs/progress.md, docs/contracts.md §5.6, §12, §14 and the atmosphere section from prompt 29, and project_plan.md "Emitters, behaviors and waveforms" (Rendering paths, Library roadmap). Prerequisites: prompt 26 step 1 (generated continuous waveforms) and prompt 29. This extends the design: first propose a Library roadmap entry and a "GNSS constellation" paragraph for project_plan.md, and wait for approval.

Cite IS-GPS-200 (revision and section) for every constant and algorithm.

1. Broadcast-ephemeris trajectory in iqsim-geo. Parse GPS navigation files in RINEX 2.11 and 3.x in-house (a documented subset; an external asset hashed in the manifest). Compute satellite position, velocity and acceleration with the IS-GPS-200 user algorithm and its own constants (μ = 3.986005·10¹⁴ m³/s², Ω̇_e = 7.2921151467·10⁻⁵ rad/s, the ICD's value of π). Produce ECEF and hand it to the simulator's frames per §12.1. Bound the effect of §12.1's ω_E differing from Ω̇_e over light time. Select the ephemeris valid at each instant, and make each switch a trajectory knot. Satellite attitude: nadir pointing, with the yaw-steering law documented or simplified (declared). The satellite antenna phase-centre offset is optional (declared).
2. Satellite clock as a transmitter clock. The emission timeline follows af0 + af1·Δt + af2·Δt², plus the relativistic eccentricity term and T_GD, exactly as the navigation message states. A receiver that applies the broadcast corrections then recovers GPS time. Allow an optional extra clock error, deterministic or Philox-driven, that the message does not describe: a residual no receiver can correct.
3. Signal: C/A Gold codes for PRN 1–32 (from the G2 delay table), 1.023 Mchip/s, BPSK on 1575.42 MHz, combined modulo-2 with LNAV data at 50 bit/s.
   - Generate LNAV subframes 1–5 with correct TLM and HOW (TOW count), parity (IS-GPS-200 §20.3.5) and week number.
   - Encode the ephemeris and clock words from the same RINEX record, quantised exactly as the ICD scales them. The trajectory uses the quantised values, so the receiver and the simulator compute the same orbit.
   - Subframe 4 page 18 carries the scenario's broadcast Klobuchar α/β and UTC parameters.
   - Render through the generated continuous-waveform path. The chip sequence is the native source, the code phase is the retarded waveform coordinate, and the chip transitions are band-limited by the source reconstruction response and the target's H_rx. Add no second resampler.
4. Power: by default, the minimum received power from IS-GPS-200, through a parametric satellite antenna pattern (declared) and RHCP transmit polarization, feeding the existing link chain (receiver patterns, mounts, blockage, polarization mismatch).
5. Constellation helper: a scenario section that creates every satellite from a RINEX file (or a listed subset). It culls, per block, satellites below each receiver's horizon or elevation mask.
6. A "gnss-l1" receiver profile: one channel at 1575.42 MHz, a documented sample rate (for example 4.092 MS/s), noise figure, and a TCXO-like ClockMap. Example scenario: examples/gnss_static.toml.
7. Independent CI checks under tests/tools that import neither iqsim-waveform nor iqsim-geo:
   - a C/A acquisition (parallel code-phase search) that finds the visible PRNs, with code phase and Doppler matching truth within stated bounds;
   - an LNAV decoder that checks preamble, parity and TOW and recovers the ephemeris words bit-exactly.
8. A GNSS-SDR smoke test: `cargo xtask validate gnss --smoke`. Run GNSS-SDR on the example's data file with a checked-in configuration (File_Signal_Source, item_type matching the output format, sampling_frequency). Assert that it acquires and tracks every visible satellite and decodes the ephemeris. Pin and record the GNSS-SDR version tested.

Tests: Gold-code first chips against the ICD table; satellite positions against a Python reference (tests/reference, written from the ICD) within 1 mm; a RINEX navigation fixture checked into examples/gnss, with its provenance and license recorded; hashes stable across thread counts and block splits; replay rejects a changed RINEX file. Record render cost per satellite in docs/progress.md. Follow the Definition of Done in AGENTS.md.
```

**Prompt 30a: Parallel block building for constellations**

```text
Read AGENTS.md, docs/progress.md, docs/history/prompt-30.md (render cost), docs/contracts.md §2, §5.2, §5.6, §14, §26.7 and §33.7, and project_plan.md "Compute backends and scaling" and "Time, numerics and determinism" (Blocks and latency). Prerequisite: prompt 30.

Problem: building a block's work list (SceneBuilder::build_block_with in iqsim-runtime) fits every path and runs stage 1 of the resampler for every source, one after the other on one control thread. A GPS satellite costs about 1.0 s of CPU per second of signal at 4 MS/s, about half in path fits and half in stage 1, so 13 satellites render about 13 times slower than real time. `--threads` and a GPU only speed up stage 2 and change nothing here. Prompt 31 needs long GNSS runs and one hour in real time.

Goal: do this work on several CPU threads without changing one output bit of any scenario. GPU work is out of scope except for the report in step 5.

1. Measure first. Add per-stage timings of block building (path fits, stage 1, arena assembly, the rest) to the run telemetry, outside every canonical hash. Record a baseline for examples/gnss_static.toml, the reference Mode A/C scenario and one scenario with an IQ file, at 1 and 8 threads. Then propose the design (threading, ownership, error rule, step 4) and wait for approval.
2. Fit links in parallel. Results go into the slot of their link, never in completion order.
   - Terrain survey and track caches belong to one link and advance in block order. Keep one owner per link per block.
   - Edge-table and kernel caches are shared. Building an entry twice must be harmless and must not hold a lock during the build.
   - When several links fail, report the one a serial run would report.
3. Run stage 1 in parallel per source window. A source behind SharedSource is locked while it is read, so read the halo under the lock and filter outside it. Append windows to the arena in today's group order.
4. Stage 1 computes every grid point of a window, but stage 2 reads six per output sample: at U = 64 and 4 MS/s, at most 24 of 65.5 million points per second. Investigate computing only the points that are read. Check what depends on the others: the window's peak (headroom and culling), the work-list hash, the arena layout and window sharing between paths. Implement it only if every sample hash stays the same. If it needs a contract change, propose that first.
5. Report whether stage 1 should move to the GPU next: operation counts, a measured f64 add rate on both local GPUs, transfer sizes, and an estimate for 13 and 32 satellites. Rounding must stay identical (f64 sums in tap order, no contraction, rounded once to f32). Change no kernel in this prompt.

Constraints:
- Blocks last about 1 ms, so the cost of starting and joining threads counts. Compare std::thread::scope per block with a persistent pool, and choose by measurement. No new dependency without the justification AGENTS.md asks for, and no unsafe code.
- `--threads` is the total budget: block building, stage 2 and receiver work share it and do not oversubscribe the machine. `--threads 1` stays serial.
- A scenario with few links must not get slower. Run small blocks inline below a measured threshold.
- The commit boundary, command admission, block order and replay stay as they are.

Tests:
- Every existing golden hash is unchanged. No blessing in this prompt.
- Work lists and samples are identical at 1, 2, 7 and 16 threads for: the constellation; a moving receiver across an ephemeris change; terrain propagation with reflection; an IQ file shared by several emitters; a live retune.
- With two failing links, the error is the same at every thread count.
- CPU and both GPUs give the same hashes, and `cargo xtask gpu-test` passes.
- The reference scenario's real-time margin is no worse than the baseline, within the measured noise.

Targets on the 8-core development machine with 13 satellites: at least 5 times faster at 8 threads than at 1, and at most 2.5 times slower than real time. These come from estimates. If one is missed, report the measured figure and the reason; do not relax determinism to reach it.

Record before and after figures per stage in docs/progress.md, and settle its open question on parallel stage 1. Update docs/contracts.md if threading rules or §5.6 change. Follow the Definition of Done in AGENTS.md.
```

**Prompt 30b: Stage 1 of the resampler on the GPU, and a real-time estimate**

```text
Read AGENTS.md, docs/progress.md, docs/history/prompt-30a.md, docs/contracts.md §1.4, §2, §5.2, §5.6, §8, §19, §21, §23, §24, §33.4 and §33.7, and project_plan.md "Compute backends and scaling" and "Time, numerics and determinism". Prerequisite: prompt 30a, committed. Needs both development GPUs.

Problem: with 13 satellites at 4 MS/s, 1 s of signal takes 1.93 s on 8 CPU threads, 2.56 s with the RTX 3060 and 3.74 s with the GTX 1660 SUPER. Stage 1 runs on the CPU (5.0 of 13.3 ms of worker time per 1 ms block), and its windows (6.8 MB per block) are uploaded every block. With the receiver chain on the GPU, the serial ordered stage takes 2.55 ms per block, which alone rules out real time. Prompt 31 needs a constellation in real time for one hour.
Nothing warns the user either: `sim dry-run --realtime examples/gnss_static.toml` reports no errors for a scenario that renders 1.93 times too slowly, because the plan counts only stage 2 path-samples against each device's rate.

Goal: render chip sources (§33.4) with stage 1 on the GPU, so that 13 satellites run in real time with either development GPU and 8 threads. No sample bit of any scenario changes. The CPU backend keeps its own stage 1 and stays the golden reference.
Second goal: tell the user before a run whether this machine can render the scenario in real time, and if not, what limits it and what would fix it.

1. Measure first, on both GPUs: where a block's time goes today (upload, launch, kernel, download, waiting for the device), and why the ordered stage takes 2.55 ms for 4000 samples. Then propose the design for steps 2 to 5 and 7 and wait for approval.
2. Settle the window peak. The headroom proof (§2) and the cull after stage 1 need max|z| before anything renders, and with stage 1 on the GPU the host does not have it. Choose one:
   - Use the bound Σ|K|·factor·max|x| that the cull before stage 1 already uses (recommended). It needs no round trip. Culling is lossless, so a larger bound changes no sample, but a scene near the 2⁶² limit could be refused where it renders today. Use the same bound on every backend, so that they refuse the same scenes, and measure how much headroom it costs.
   - Read the peak back from the GPU before rendering.
   Record the choice in §2 and §5.6.
3. Work list: let a window carry its inputs in place of its points: chips (packed), first grid index, length, level factor and the identity of its kernel. Propose where kernel tables live, following the edge-table arena and its GPU cache (§24.3).
   - `validate()`, `content_hash()`, `split_work` and the memory check before upload must cover the new form.
   - Decide whether the CPU backend gets the same form and filters it itself, or whether the builder chooses the form by device. A stream split over CPU and GPU must work either way.
4. Kernel: compute only the points stage 2 reads. Compare filtering inside the stage 2 loop with a separate pass into device memory, and choose by measurement.
   - Rounding is that of §5.6: f64 sums in tap order in groups of eight, the level factor, one rounding to f32, --fmad=false.
   - Windows whose taps do not all read ±1 (before the signal starts, zero padding) use single taps, as on the CPU, or stay on the host. Say which.
   - A value outside the f32 range is an error on the CPU. Report the same error for the same block.
5. Fix the ordered stage for low sample rates. Compare finalizing on the host (`--finalize host`: 2.45 and 3.14 s per second of signal today) with cheaper GPU finalization. The finalizer never changes output, so a default that depends on the planned load is allowed. It must follow from the scenario and the declared devices, never from a live measurement (§24.2), and the manifest records it.
6. Update the memory plan (§24.3), the transfer table and budget (§24.4), `sim dry-run` and `sim bench` (a chip workload) for windows that no longer cross PCIe and for resident kernel tables. A satellite's Doppler selects a new kernel during a long run, so bound the tables on the GPU and test eviction.
7. Real-time estimate. Do this last, so that it describes the new pipeline.
   - Model: from the dry run's work lists, estimate the load of every resource that can limit a run, as a share of real time: the `--threads` workers together (path fits, terrain queries, stage 1 on the CPU, CPU rendering, receivers); each stage that handles one block at a time (the ordered stage, fits and source reads, behavior); each GPU (stage 1, stage 2, finalization); PCIe; GPU memory; and the sinks (§8). Judge the busiest stretch that the latency budget cannot absorb, not only the average.
   - Rates: `sim bench` measures every rate the model needs and writes a machine profile, which the user passes on the command line. Keep it out of the scenario, which is hashed into the manifest. `[[devices]] path_rate` keeps feeding device placement as today; propose which one the estimate uses when both exist. Without a profile, use documented defaults and label the result as an estimate for an unmeasured machine.
   - Result: yes, marginal or no, with the load of each resource and the one that limits. Propose the thresholds.
   - When the answer is no, say why and what would fix it, in the user's terms, for example: "No: 1.75 times too slow. Path fits need 175 % of 8 threads. A second GPU would not help. Reduce the satellites from 32 to 15, or use 15 threads." (Invented numbers.) Consider fewer satellites or emitters, more threads, a faster or second GPU, a lower sample rate, fewer channels, reflection off, and the receiver chain on the host.
   - Suggest a change only if the model says it is enough. Compute its size by evaluating the model again, not by scaling one number. If no single change is enough, give a combination or say that none was found. Say so when an obvious change would not help, such as a GPU when the CPU limits.
   - Show it in `sim dry-run` (text and `--json`), in the map editor before a run, and at the start of `sim run --realtime`. Propose whether a clear no refuses the run or only warns (recommended: warn, because it is an estimate; the known overloads of §8 and §24.4 still refuse).
   - The estimate and the profile never change a sample, a device assignment, a manifest hash or a canonical log.
8. Report, without implementing:
   - Sampled sources (IQ files, generated waveforms): operation counts, transfer sizes and an estimate for moving their stage 1 as well.
   - Path fits, which will then dominate (0.34 ms per satellite and block): what would halve them, and what 32 satellites would then need.
   - An estimate for the 4× T1000 host, marked as unmeasured.

Known from 30a (a throwaway kernel, not a run): sparse stage 1 took 0.17 ms per block on the RTX 3060 and 0.33 ms on the GTX 1660 SUPER for 13 satellites, with the CPU's bits on random tables and chips. Chips are about 14 kB per block, tables 0.65 MB per satellite. Measured f64 adds: 92.7 and 73.8 G/s, against 3.1 G/s needed. Estimated total: about 0.8 s per second of signal.

Constraints:
- No golden of samples, truth or manifests changes. Only the text goldens of `sim dry-run` may be blessed, for step 7, and their text must not depend on the machine. Nothing without chip sources changes its work lists or kernels' results, or gets slower beyond the measured noise.
- `--threads` stays the whole CPU budget, and the block order, slot and error rules of §19.2 hold.
- A build without the cuda feature behaves as today.
- No new dependency without the justification AGENTS.md asks for. No unsafe code outside iqsim-render-cuda.

Tests:
- CPU and both GPUs give the same sample hashes for: the constellation; a turning receiver across an ephemeris change; terrain propagation with reflection; satellites together with an IQ file and CW in one channel; a run that starts before a signal arrives; a channel split over both GPUs; and one split over CPU and GPU.
- The same hashes at 1, 2, 7 and 16 threads and for several GPU chunk lengths.
- Random chip windows in `cargo xtask gpu-test`, CPU against GPU: U from 16 to 256, all branches, runs across native-sample boundaries, all-±1 and mixed taps.
- The same error on the CPU and the GPUs for a malformed window, a missing kernel and a scene over the headroom limit.
- The estimate: unit tests of the model with fixed rates, one per limiting resource, each checking the verdict, the named limit and that the suggested change turns the answer to yes when it is applied. Bad profiles are rejected with a clear message.
- The estimate against measured runs (outside `ci`): 4, 8, 13 and 32 satellites, the reference scenario and the IQ-file example, on the CPU and on each GPU, at 1, 4 and 8 threads. Record predicted and measured times.
- A run recorded on a GPU replays on the CPU, and the reverse. `cargo xtask ci` and `cargo xtask gpu-test` pass.

Targets, 13 satellites, 8 threads, each GPU alone: at most 0.85 s per second of signal, measured without startup, and a paced `sim run --realtime` of 60 s without an underrun. These come from estimates. If one is missed, report the measured figure and the reason, and do not relax determinism to reach it. Also report 32 satellites (a receiver above the constellation); they have no target.
Target for the estimate, with a measured profile: within 25 % of the measured time in every case above, and never yes for a run that is slower than real time.

Record before and after figures per stage in docs/progress.md, and settle its open question on stage 1 on the GPU. Update the contracts sections that change, and describe the estimate and the machine profile in docs/performance.md and docs/quickstart.md. Follow the Definition of Done in AGENTS.md.
```

**Prompt 31: GNSS-SDR physics validation campaign**

```text
Read AGENTS.md, docs/progress.md, docs/contracts.md (clocks, atmosphere and the GNSS sections) and project_plan.md "Validation strategy". Prerequisites: prompts 15 (receiver clocks, raw ZMQ preview), 29 and 30.

Build `cargo xtask validate gnss`, which uses GNSS-SDR as an external physics oracle, and write docs/validation.md describing it. The rules from prompt 30 apply: external process only, pinned version, a clean skip when it is absent, and never part of `cargo xtask ci`.

Harness:
- Run a scenario, then feed GNSS-SDR from the SigMF data file (File_Signal_Source) or live from the raw ZMQ preview (ZMQ_Signal_Source, item type matching the preview), with a checked-in GNSS-SDR configuration per case. Check every configuration key against the pinned version's documentation, especially the PVT ionosphere and troposphere model options.
- Collect GNSS-SDR's outputs: RINEX observation and navigation files, and the PVT solution in a machine-readable form (choose one and document it). Score them against the truth export with an independent scorer under tests/tools that imports no iqsim crate. The scorer recomputes the expected pseudoranges, carrier phase and Doppler from truth positions and the RINEX navigation data, using its own IS-GPS-200 implementation.
- Self-test the harness first, so harness errors are separated from simulator errors: run GNSS-SDR on a gps-sdr-sim capture (an external tool, used if installed) and score it the same way.

Cases. Propose each pass criterion before running, then settle it and record it in docs/progress.md:
1. Static receiver, no atmosphere in the simulator, GNSS-SDR corrections off. Position error and per-satellite pseudorange residuals (after removing the common clock term) are within the code noise predicted from C/N0. Carrier-phase residuals and Doppler are within stated bounds. No cycle slips over 10 minutes.
2. Atmosphere.
   - The simulator renders with the same Klobuchar and Saastamoinen models GNSS-SDR applies, and GNSS-SDR corrections are on: the residuals match case 1.
   - Corrections off: each satellite's pseudorange excess equals its truth-logged slant delays within a stated bound, and the position bias (mostly vertical) matches a least-squares prediction from those delays.
   - The truth ionosphere is IONEX and the broadcast model is Klobuchar: each satellite's residual matches IONEX minus Klobuchar.
   - Carrier minus code drifts at 2·dI/dt for each satellite.
3. Motion: a car route, and an aircraft route with turns, climbs and a 60° bank. PVT position and velocity track truth within stated bounds, and the tracking loops hold through the manoeuvres.
4. Clock.
   - A sampling-oscillator frequency offset and drift (ppm level) appear in GNSS-SDR's receiver clock-drift estimate within a stated bound.
   - A timestamp-clock offset alone changes nothing in the solution, because GNSS-SDR counts samples. This confirms the clock separation.
5. Antennas and placement: RHCP patches on top of and under an aircraft.
   - Banked turns mask low satellites on one side.
   - Per-satellite C/N0 follows the truth-logged link gain within a stated bound, and lock is lost at the predicted times.
   - A 10 m lever arm moves the solution to the phase centre, not the platform origin.
   - Airframe blockage appears as C/N0 steps.
6. Real time: one hour of the case 3 aircraft streamed through ZMQ to a live GNSS-SDR on the target host. Zero underruns, continuous lock, and the same scores as the offline run. The preview is best effort, so count subscriber-side gaps: any gap fails the run.
7. Determinism: case 1 output hashes are identical across thread counts, and across CPU and GPU once prompt 20 has landed.

Add these cases to project_plan.md "Validation strategy" (proposed and approved first, unless prompt 29 or 30 already added them). Record measured scores, the GNSS-SDR version and the host in docs/progress.md. Follow the Definition of Done in AGENTS.md.
```

**Prompt 32: KrakenSDR direction-finding validation**

```text
Read AGENTS.md, docs/progress.md, docs/contracts.md §3, §5, §7 and §15, and project_plan.md "Receiver model" (Structure, Clock model), "Antennas and propagation" (Pattern representation through When gains are evaluated) and "Interfaces" (IQ outputs). Prerequisites: prompts 10, 14, 15 and 16. This extends the design with a new consumer-visible output. First propose additions to project_plan.md ("Interfaces": a HeIMDALL-compatible sink; "Validation strategy": the cases below), and wait for approval.

Goal: drive the open-source krakensdr_doa DSP with simulated coherent array IQ. The bearings it measures then test antenna placement, array geometry, patterns, polarization, platform attitude and motion. It runs as an external process only, at a pinned version.

1. Array receivers: a receiver whose M coherent channels each take a distinct antenna mount on the same platform. If prompt 10's model already allows this, show how; otherwise extend it.
   - The channels share the sampling oscillator and the LO (prompt 15). Optional per-channel phase, delay and gain offsets are explicit receiver impairments.
   - A "krakensdr" receiver profile: 5 channels, the KrakenSDR tuning range, the sample rate and bandwidth after HeIMDALL decimation (confirm these from its source), optional 8-bit ADC quantisation before decimation, and a noise figure.
2. A HeIMDALL-compatible sink in iqsim-io that emulates the HeIMDALL DAQ Ethernet output: IQ frames on TCP 5000 and control on TCP 5001.
   - Frame layout: a 1024-byte header (sync word, frame type, channel count, RF and sampling rates, CPI length and index, timestamp, gains, sync and calibration flags, header version), then per-channel cf32 payload. Derive it from the HeIMDALL documentation PDF and source, write the format down in docs/transport.md with citations, and write the code from that description. Do not copy GPL code.
   - Emit data frames flagged as delay- and IQ-synchronised. The simulator represents an ideally calibrated array unless per-channel impairments are injected. Declare that no calibration frames or noise-source bursts are produced, or implement them if the DSP requires them.
   - Reported timestamps come from the timestamp clock. There are no truth fields.
   - Control: answer the subset the DSP sends at startup. Reject retune or gain commands that disagree with the scenario, with a logged error. Open question: should they map onto the control plane?
   - The real-time pipeline paces the sink. A slow DSP is a deadline failure, as for other required sinks.
3. Run krakensdr_doa headless against the sink, configured for the scenario's array (type, radius or spacing, element count, frequency) and DoA algorithm. Find the machine-readable bearing output it supports (for example its DoA data file or API) and document it. `cargo xtask validate doa` runs the cases and scores the bearings against truth azimuths, computed from truth positions by an independent scorer under tests/tools that imports no iqsim geometry. Skip cleanly when the DSP is not installed; never part of `cargo xtask ci`.
4. Emitters: CW, plus narrowband continuous sources (FM, once prompt 26 has landed). Pulsed 1030/1090 MHz sources are a stretch case, using the DSP's squelch mode.

Cases. Propose each pass criterion first, then settle it and record it in docs/progress.md:
1. A static circular array with the emitter at a known azimuth, swept through 360° by rotating the receiver platform's yaw (this tests body-to-antenna frames and mount lever arms): bearing error within a stated bound for each configured algorithm.
2. A moving emitter on an aircraft route: the bearing track follows truth over time, in real time.
3. Placement: perturb one element's lever arm in the scenario but not in the DSP configuration. The bearing bias matches an independently predicted bias. An array-radius mismatch does the same.
4. Patterns and polarization: vertical dipole elements against a horizontally polarized emitter (SNR drop as predicted); a mast or airframe blockage on some of the elements.
5. Receiver impairments: a per-channel phase offset biases the bearing as predicted, and removing it restores case 1. Antenna-port output stays unchanged (tap isolation).
6. Multipath (after prompt 23): a ground reflection produces the predicted bearing error against emitter height.
7. Real time: 30 minutes at real-time pace with zero underruns.

Record the krakensdr_doa and HeIMDALL versions, the host and the measured scores in docs/progress.md. Follow the Definition of Done in AGENTS.md.
```

## Phase 14: Tracking

**Prompt 33: Multi-scan, multi-SSR tracker**

```text
Read AGENTS.md, docs/progress.md (the prompt 13 entry and its Codex review), docs/contracts.md §17 and §18, and project_plan.md "Purpose and scope" (Reference scenario) and "Validation strategy". Prerequisites: prompt 13 (decoder, consumer knowledge, the per-burst bistatic estimator) and prompt 15 (impaired receiver clocks). This extends the design: first propose a "Validation strategy" row for tracking and the scenario variant below, and wait for approval.

Goal: replace prompt 13's one-fix-per-burst baseline with a tracker that follows each aircraft across scans and across SSRs. It lives in iqsim-testtools under the same rules: consumer view only (receiver IQ, ordinary SigMF metadata, consumer/knowledge.json), no iqsim dependency, truth read only after estimation to score.

1. Scenario: a long variant of the reference (for example 60 s, so each SSR sweeps every aircraft several times) whose maneuvers really progress: a full turn, a climb that crosses several Mode C levels, and a speed change. Add stressing cases: two aircraft on crossing tracks; two aircraft squawking the same code (1200/7000); one with altitude reporting off; dense fruit and overlapping replies. Keep a short variant for `cargo xtask ci`. Run the long one from a release-only command (for example `cargo xtask validate track`), or justify its cost in CI. Record render time.
2. Measurements: per burst, the decoded range sum, beam-centre azimuth (with the time it refers to), Mode C level and Mode A identity, each with the uncertainty from prompt 13's declared budget. Keep these as measurements, not fixes. Where prompt 13 rejects a burst as `AmbiguousGeometry`, keep both roots as hypotheses.
3. Tracker:
   - State: ECEF or local-ENU position and velocity, plus vertical rate. Motion models: constant velocity and coordinated turn. IMM, or justify a single model.
   - Filter: EKF or UKF whose measurement model is the bistatic geometry directly (range sum to SSR and receiver, azimuth from the SSR, height from Mode C with its quantization). Do not feed it fixes.
   - Data association across scans and SSRs: identity when unambiguous, otherwise gated statistical distance (GNN or JPDA; justify the choice), so duplicate squawks and missing altitude are handled.
   - Track management: initiation, confirmation, coasting through missed scans, and deletion.
   - Optional (declare it either way): estimate SSR survey bias and receiver clock bias as extra states, using prompt 15's impaired clocks.
4. Output: a track file (per update: time, state, covariance, the bursts used, identity) in a documented format, consumer-side only.
5. Scoring, after estimation, against the truth Parquet tables:
   - OSPA or GOSPA over time;
   - position and velocity RMSE per track;
   - NEES/NIS consistency of the declared covariances;
   - track continuity and purity (breaks, swaps), false and missed tracks;
   - the comparison against prompt 13's per-burst baseline on the same runs.
   Settle each pass criterion before running, derived from the declared assumptions and not from truth, and score a held-out seed once the tracker's parameters are frozen.

Tests: unit tests for the filter and association on synthetic measurements (no simulator); the short variant end to end in CI; noiseless, seeded noise, survey-error and impaired-clock cases; identical tracks across thread counts and replay. Record the scenario, render time, metric results and thresholds in docs/progress.md. Follow the Definition of Done in AGENTS.md.
```

