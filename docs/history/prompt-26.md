# Prompt 26 — Waveform expansion

## Step 1 — Generated continuous waveforms (2026-12-21)

The user approved one family this session, with scenario-configurable multitone as the initial generator. The follow-up approval for the remaining families is recorded below.

### Implementation

- [Example](../../examples/multitone.toml) and [§5.7](../contracts.md#57-generated-periodic-sources-prompt-26-step-1). Strict scenario and preset support, regenerated scenario schema, resolver 15. Signed integer bins on an explicit period make exact repetition possible at any supported rational native rate. Each tone has amplitude 1 / count. Power refers to their coherent peak. The bounds of 64 tones and 2²⁰ native samples limit generation work and storage to 16 MiB of native IQ per emitter. The generated period can be much shorter than a block.
- `iqsim_waveform::MemorySource::generate` visits each index once. `multitone` uses integer phase reduction and core sincos. `RunPlan` creates one shared native period for all paths, taps and epochs. The source timeline supplies zero padding before onset and periodic samples thereafter, including halo reads. No stage-1 history depends on render scheduling. Existing §5.6 source-frequency filtering, §14 Doppler and retarded ClockMap coordinates, §26.9 window grouping, headroom proof, CPU and CUDA kernels are unchanged. Reflections retain separate filtered windows.
- `Pipeline` reserves the maximum source lead across multitone and live RX in addition to the target horizon. Both the total budget and live latency admission use the common pipeline minimum. Private truth carries multitone timing. Replay and bundles use resolved settings with no fabricated asset. No new dependencies, edges, work-list changes or golden changes.
- This first generator targets periodic sources. Future long nonperiodic waveforms will need bounded history behind `ContinuousSource`. The reconstruction transition attenuates bins beyond 0.4 of the native rate as specified in §5.7.

### Review and measurements

Gemini reviewed the diff through `agy`. Added coverage of compatible path sharing, distinct tap selectivity, fractional rates, the 3.2 MHz image, oversized bin lists, conflicting source tables and preset overrides. Documented the reconstruction passband, added scratch cleanup and made a missing GPU explicit in the CUDA test. The schema was generated separately. The extra source lead appears once in the latency estimate and once in the actual dependency reservation. A common budget for mixed live and generated sources is conservative.

- Unit checks cover generation order, signed odd-period tones, invalid samples, looping and halo reads. Scenario checks cover invalid settings and library expansion.
- `crates/iqsim-runtime/tests/multitone.rs` independently demodulates final SigMF bytes. Native ±700 kHz at +4.5 MHz gives +3.8 MHz and an out-of-band +5.2 MHz at 10 MS/s. Port level 0.01155517, alias at −4.8 MHz 9.35 × 10⁻⁸ relative to the wanted amplitude, largest tested native image 1.01 × 10⁻⁸. Receiver level 0.115547, alias 6.43 × 10⁻⁶ and image 7.28 × 10⁻⁴ including receiver noise. The 2.1 MS/s, 21-sample version preserves tone phase and level. A 50 ns receiver clock offset shifts receiver phase by 1.194 rad. Narrowing H_rx rejects the in-band tone. Neither change affects port bytes.
- The same configuration replays exactly across thread counts and from a bundle. Changing the block from 1 ms to 375.1 µs changes §14 fit nodes. Across 30,000 samples, the largest port difference was 1.17 × 10⁻⁹ full scale and three receiver samples differed by one code. Tested all components within 10⁻⁶ of tone amplitude or one ADC count, including the partial final block.
- `cargo xtask ci` passed with 905 tests passed and 8 ignored. Localhost sockets required running outside the sandbox. One serial run reproduced the known quickstart block 0 acknowledgement timeout, then the default run passed without changing deadlines.
- `cargo xtask gpu-test` passed on the RTX 3060 and GTX 1660 SUPER. The final example with explicit isotropic mounts also passed the focused CPU-to-CUDA replay test on both GPUs and the runtime demodulation tests. `sim lint examples/multitone.toml` is clean. The 4× T1000 host remains untested.

## Steps 2–5 — Waveform library (2026-12-21)

The user approved the four remaining sub-plans together for this session. Implemented them in prompt order. [Contracts §29](../contracts.md#29-waveform-expansion-prompt-26) defines the model boundaries, field conventions and references. Resolver 16 covers the new family settings, with no changes to the manifest, work list, truth schema or numeric contract version. No new dependencies, internal crate edges or blessed hashes.

### Step 2 — Mode S and ADS-B

- [Example](../../examples/mode_s.toml). `iqsim-waveform::mode_s` encodes airborne DF17 TC11 even/odd CPR, TC19 ground velocity subtypes 1 and 2, and DF4 pressure altitude. The CRC runs MSB first with address overlay for DF4. The encoder reproduces the published even-position frame 8D40621D58C382D690C8AC2863A7.
- `iqsim-behavior::mode_s` wraps the existing timers and link-level responder. Touching PPM pulses merge. The behavior calls `Ctx::aircraft` through `LinkQuery` at transmission. The runtime uses the platform origin, the run's pressure-altitude model and the trajectory's ECEF velocity projected into local NED. Operators retain the existing enable, retirement, power and retune behavior.
- The independent receiver detects the preamble in exported cf32, compares half slots, divides each complete word by the generator and decodes global CPR, 25 ft altitude and velocity. It recovered four squitters and one DF4 reply for ABC123 at 51.1556°, −0.857°, FL100, flying east at 250 kt. Raising sensitivity to −5 dBm leaves the four squitters unchanged and suppresses DF4.
- This subset uses an accelerated example cadence, an explicit link trigger for the uplink, no receiver contention and Q-bit altitude. Out-of-range altitude is unavailable. Broadcast and reply may share an address and platform as separate emitters.

### Step 3 — DME

- [Example](../../examples/dme.toml). `waveform = "dme"` uses the existing periodic and responder behaviors. Lint and resolution check matching X or Y modes, room for the pair, and first-pulse reply delay. The carrier is explicit. The pulse is a linear-edge approximation with 3.5 µs half-voltage width.
- The receiver measured 12/12 µs X and 36/30 µs Y spacings and widths within one 10 MS/s sample. With the 50/56 µs offsets removed the excess flight times agree to the sample. A separate behavior test checks the exact X delay from arrival, the causal reference and suppression below threshold. No squitter fill, station ID or automatic RF channel assignment.

### Step 4 — Pulsed radar

- [Example](../../examples/radar.toml). `iqsim_behavior::library::Staggered` advances the cyclic PRI schedule on each tick. `RunPlan` rotates the mounted antenna with the existing scan. `pipeline.rs` gives one scheduled train of contiguous signed chips to the pulse renderer. Each phase transition uses the target's own edge response. Radar is binary phase coded, with [1] for an unmodulated pulse.
- The receiver observed two cycles of 400, 300 and 500 µs intervals, the beam maximum at the 1.2 ms crossing and Barker-13 matched-filter peak to largest sidelobe above 11. Disabling the 421 µs emission and re-enabling at 720 µs preserved the next scheduled time of 721 µs.

### Step 5 — AM, FM, PSK and QAM

- [Example](../../examples/modulation.toml). `iqsim_waveform::modulation` generates a sinusoidally modulated carrier or a periodic sequence of explicit constellation indices. Digital interpolation is circular with root-raised-cosine support ±8 symbols and peak normalization. A single resolved `Generator` enum also carries step 1's multitone parameters. All generators share the same native buffer, filter, retarded-coordinate computation, source lookahead and replay path. No CUDA changes were needed.
- Native tests exercise the modulation bounds, RRC limits, zero-energy rejection and wrap equivalence. The independent receiver measured AM depth 0.599999998 and FM index 1.99999197 using envelope projections and phase differences. Its matched filter uses numerical inversion of the square root of the raised-cosine spectrum. Across 64 symbols after sample timing search and complex gain fitting, normalized residuals were 1.1613% for QPSK and 0.9809% for 16-QAM (limit 1.8%). The finite filter and sample-grid timing search leave residual error.

### Review and verification

Gemini reviewed the four sub-plans through `agy` using the signed-in terminal session. Applied its suggestions on adjacent PPM slots, signed radar transitions, integer-cycle tone periods, circular shaping, link sensitivity and independent receive checks. Dead time, garbling, Gaussian DME pulse shaping, full protocol coverage and nonperiodic payload streams remain outside the approved models. The device planner conservatively charges these new scheduled classes as continuously active. There are no outstanding decisions for this prompt.

- All examples lint clean. Regenerated the scenario schema. Scenario tests reject invalid addresses, timings, mismatched DME modes, invalid chips, overlapping radar PRIs, invalid scan settings and invalid modulation parameters.
- `crates/iqsim-runtime/tests/waveforms.rs` verifies exported IQ independently of simulator encoders, with replay across thread counts. Two additional tests check the underlying event schedule and causal links. All six passed.
- `cargo xtask gpu-test` passed, including 3000 randomized lists and CPU-to-CUDA replay of all five prompt 26 examples on both the RTX 3060 and GTX 1660 SUPER. The four-T1000 target remains untested.
- All four new examples passed `sim dry-run --offline --json`. The Mode S example has one expected advisory because it records only the 1090 MHz downlink. Its 1030 MHz timing trigger is intentionally outside that passband.
- `cargo xtask ci` passed with 913 tests passed and 8 ignored, including the quickstart, rustdoc and dependency checks. The two schedule checks added after the workspace test binary compiled passed in the focused six-test run. Workspace clippy, formatting and `git diff --check` passed on the final files.
