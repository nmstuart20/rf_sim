<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 12: SSR interrogator and Mode A/C transponder (2026-12-16)

**Built** (contracts §17; §6, §9, §11.4, §15.4, §16.4 updated)

- `iqsim-waveform::mode_ac`: the standard Mode A/C timings as integer-ps constants, each citing ICAO Annex 10 Vol IV §3.1.1 in a comment. Also linear-edge pulses placed by their half-amplitude points (`LinearPulse`), parameterized edges (`Edges`, checked: each edge 0–1 µs, rise + fall ≤ 2 × duration), the interrogation sum (P1, P3) and control (P2) layouts for Modes A and C, `ReplyBits` (squawk ↔ the 12 code bits, slot positions), the reply layout (F1, code pulses, F2, SPI), and `decode_reply`.
- `iqsim-antenna::link::Scan`: an installation can rotate about body z with a period and a start azimuth. The angle comes from the exact instant (integer ps mod period plus the fraction), so whole turns repeat exactly. `Installation::view` evaluates it at the emission instant (TX) or receive instant (RX), so the link query and the renderer see the same rotating beam.
- `iqsim-behavior`:
  - Engine: `EntitySpec.aux_antennas` (channels 1, 2, …), `Ctx::emit_on(channel, …)`, `Ctx::antenna_on`, `Emission.channel`; `LinkQuery::pressure_altitude_ft` (default: an error) and `Ctx::pressure_altitude_ft`.
  - `mode_ac::SsrInterrogator`: PRI from the PRF, a stagger pattern, Philox jitter, the Mode A/C interlace, P1/P3 on the sum channel and P2 on the control channel; `SetEnabled`.
  - `mode_ac::ModeAcTransponder`: P1/P3 vs MTL, SLS at P2 (suppress at P2 ≥ P1, always reply at P1 − P2 ≥ 9 dB, a linear-in-dB reply probability in between, drawn from Philox), a 35 µs suppression window, dead time after each reply, a reply at P3 + 3 µs + Philox jitter, Mode A squawk with SPI inside ident windows, Mode C from Gillham of the platform's pressure altitude (framing pulses only without altitude), and per-reason counters in its state.
- `iqsim-scenario`: `[emitters.ssr_interrogator]` and `[emitters.mode_ac_transponder]` tables with defaults matching typical equipment, plus lint (§11.4). The schema is regenerated.
- `iqsim-runtime`:
  - `plan`: `ResolvedInterrogator` and `ResolvedTransponder` (defaults, a check through the behavior configs, and a per-unit carrier offset drawn at resolution); `RESOLVER_VERSION` 6.
  - The interrogator becomes two scene emitters: the sum on its mount with the scan, and `<name>.control`, which uses the same mount and scan with the control antenna and power. `RunPlan.channels` and `channel_name` map them back.
  - `StaticWaveform::Scheduled { entity, channel }`; `LinkModel` answers pressure altitude through the run's `AltitudeModel`; the pipeline builds the new entities with their auxiliary antennas.
  - Truth: emissions carry `channel` when it is not 0.
- `examples/mode_ac.toml`: an LVA-type SSR (2.4° sum and control patterns, 4.8 s scan starting at 27°, 400 Hz with a three-step stagger and ±5 µs jitter, A/C interlace), two aircraft at FL100 and FL180 (squawks 4321 with ident, and 7000), and a receiver with 1030 and 1090 MHz channels. `sim lint`, `sim run` (0.9 s for 120 ms of two 10 MS/s channels, release) and `sim replay` pass.
- Tests:
  - waveform: 4 unit tests (layouts, one-hot code positions, code round trip, decoder);
  - antenna: 1 (scan pointing);
  - behavior: 16 in `tests/mode_ac.rs` (6 of them added after the review);
  - scenario: 1 new (`mode_ac_tables`, 19 + 10 messages) and the examples list;
  - runtime: 5 in `tests/mode_ac.rs` (1 added after the review).

  Measured:
  - **Standard timing (engine):** every P1/P2/P3 and reply pulse has its half-amplitude leading edge and duration exactly as specified (0.8 µs; 2, 8 and 21 µs; 0.45 µs on the 1.45 µs grid; 20.3 µs; SPI at +4.35 µs). The reply's F1 sits 3 µs ± jitter after P3, and the jitter stays within its bound and matches the Philox draws.
  - **Sidelobes (engine):** P2 at 0 dB or +3 dB relative to P1 gives 0 replies out of 8. P2 9 or 20 dB below gives 8 out of 8. Between those, every decision matches its draw, `u < margin/9`.
  - **Suppression and dead time (engine):** a second interrogator 20 µs after a suppressing pair is blocked, and one 60 µs after is answered. Interrogations 80 µs apart lose the second to the 100 µs dead time; 200 µs apart, both are answered; with zero dead time, both are answered.
  - **MTL boundary:** −74.0 dBm replies; −74.1 dBm does not.
  - **Through the runtime, with the real rotating patterns:** in 120 ms the beam sweeps both aircraft. Out of 48 interrogations, ac1 made 15 replies and ac2 made 15. Every reply was made with the beam within 2° of the aircraft. Every interrogation that arrived above MTL with a margin of at least 9 dB was answered. More than 20 sidelobe interrogations per aircraft arrived above MTL with P2 ≥ P1 and were suppressed. Codes decode to the squawks, SPI is present only for ac1, and Mode C replies carry the Gillham code of FL100 and FL180.
  - **IQ against truth:** every interrogation and reply pulse at ≥ 30 dB SNR was timed in the rendered receiver output (138 uplink and 201 downlink pulses; garbled reply pairs skipped). Each half-amplitude leading edge is within 15 ns of truth arrival + group delay (σ ≈ 4 ns), and each width is within 20 ns of the nominal width; the test tolerances are 20 ns and 30 ns. Pulses too weak to time are the sum pattern's back-lobe P1/P3.
  - **Determinism:** identical sample, truth and deterministic-manifest hashes with 1 and 6 threads, and replay passes. Carrier offsets are reproducible per seed, differ between units and between seeds, and stay within the spread.

**Golden hashes**

- New: `runtime/mode_ac_truth`, `runtime/mode_ac_rx_uplink`, `runtime/mode_ac_rx_downlink`. I blessed them on the new test, then re-blessed them with `cargo xtask bless` after the review fixes. Per-pulse link queries moved replies by 1–5 ps: the aircraft closes at ≈ 64 m/s, so P3's light time is 2 ps (Mode A) or 5 ps (Mode C) shorter than P1's. Rounding the reply time once removed ½ ps more. In the IQ, the downlink changed, and one uplink sample changed by 1 LSB, one sample before an ac2 reply: the reply's leakage into the 1030 MHz channel. Interrogation emissions and all counters are unchanged.
- **No existing golden changed.** The new resolved-scenario keys are omitted when absent, `channel` appears in truth only when it is not 0, and the earlier links render unchanged.

**Contracts changed** (numeric contract still version 0)

- New §17: pulses and layouts, scan, interrogator, transponder, tests.
- §6: resolver 6 (truth and manifest schemas unchanged).
- §9: placement, the new internal edge, and `libm` in iqsim-behavior.
- §11.4: lint for the new tables; what `sim run` supports.
- §15.4: scanning installations.
- §16.4: channels and auxiliary antennas; the pressure-altitude query.

**New dependencies**

- **Internal edge iqsim-behavior → iqsim-waveform (design change).** The transponder needs the same pulse layouts and code tables that rendering uses. Duplicating them in behavior would let the decision logic and the radiated waveform drift apart. iqsim-waveform depends only on core and worklist, so no cycle is possible; `cargo xtask deps` passes.
- `libm` in iqsim-behavior: already a workspace dependency (MIT/Apache-2.0, no transitive dependencies). It is used for log10 of the SLS margin, so behavior stays off std transcendentals.

**Decisions and deviations**

- **P2 is a separate emission on a second channel**, made at the same instant as P1/P3. A single emission carries one antenna and one link, but P2 radiates on the control pattern. The scene renders each (entity, channel) as its own link, and the truth names it `<emitter>.control`.
- **The scan is configured on the interrogator table but applied to the mount plan of both channels.** Rotation is a property of the installation, and the control antenna shares the sum antenna's phase centre and turret. A control antenna on a separate mount is not supported (lint requires the interrogator's mount; the control channel copies it).
- **SLS in the 0–9 dB band.** The standard fixes the endpoints only: suppress at P2 ≥ P1, reply at P1 − P2 ≥ 9 dB. In between, a reply probability that rises linearly in dB (one Philox draw per decision) is my choice. Tell me if you would rather use a hard threshold.
- **Decisions at the half-amplitude arrivals:** SLS at P2, then the reply decision at P3. Suppression and dead time block a pair when they extend past its P1. This is a link-level model: no pulse-shape or garble decoding (§17.4).
- **Defaults:** scan 4.8 s, start azimuth 0, interlace A/C, control power = emitter power, MTL −74 dBm, reply delay 3 µs, reply jitter ±50 ns, dead time 100 µs, suppression 35 µs, carrier spread ±1 MHz, ident 18 s, interrogation and reply edges 75/100 ns.
- **Carrier offset at resolution.** The offset is drawn once per unit from Philox (instance 2) and recorded in the resolved scenario. The emitter's carrier is therefore fixed for the run and the scene builder needs no per-emission carrier.
- **Mode C without altitude** (altitude reporting off, or outside the Gillham range) sends framing pulses only and is counted. It is not suppressed.
- **`interrogators` omitted = every SSR, `[]` = none.** The field is `Option<Vec<…>>`, so the two cases are distinct.
- **Citations.** I confirmed these values from secondary sources: the reply delay (3.1.1.7.10, 3 ± 0.5 µs with 0.1 µs jitter), the suppression window (35 ± 10 µs) and the MTL (nominally −71 dBm, limits −69 to −77 dBm). The sources are a reproduction of Annex 10 Vol IV §3.1.1, an ICAO APAC SURICG-9 information paper, FAA TSO-C74c, 14 CFR 43 App. F, MIT LL ATC-9 and DTIC ADA010473. The Codex review gave different sub-paragraphs for pulse shapes, suppression and dead time than mine, and neither set could be checked against a primary text (the copy it cited refused automated fetches). So those constants now cite the enclosing paragraph (3.1.1.4 or 3.1.1.7) and its subject. Annex 10 Vol IV Amendment 92 applies from June 2026. Every paragraph number must be checked against the edition in force.
- **Default MTL −74 dBm.** This is more sensitive than the standard's nominal −71 dBm but inside its limits, for typical equipment. The constant's comment used to call −74 dBm nominal; the review corrected that.

**Open questions**

- A runtime squawk, ident and altitude-reporting command belongs to prompt 16 (`SetEnabled` already works for both behaviors).
- Should the transponder model pulse-level decoding of overlapping interrogations, and garbling between replies at the receiver? That is beyond link level; today replies simply sum in the IQ.
- Is a control antenna on a separate mount (a different phase centre) needed?

**Codex review** (read-only, after the first CI pass; every finding fixed, each with a regression test)

- **P1, per-pulse link budgets.** P1, P2 and P3 used the link at the interrogation's emission instant, so a beam or geometry change between P1 and P3 was invisible. Fix: each pulse gets its own link query at its own emission instant (`ModeAcTransponder::pulse_at`). Test: a beam that fades between P1 and P3 leaves P3 below MTL and gets no reply; before the fix it was answered.
- **P1, reply delay ± jitter.** Lint accepted `reply_delay = "2.5 us"` with the default ±50 ns jitter, which allows 2.45 µs. Fix: lint and `TransponderConfig::check` require delay ± jitter (defaults included) within 3 ± 0.5 µs.
- **P1, PRI overflow.** Only the shortest interval was checked, so a huge stagger overflowed the interval sum. Fix: PRF ≥ 0.1 Hz, and every stagger entry and the jitter within ±1/prf, in lint and in `InterrogatorConfig::check` (PRI ≤ 10 s). Every interval then stays within 30 s.
- **P1, lint panic.** `rise = "9223372036854775807 ps"` overflowed `r + f` inside lint. Fix: the sum is computed in i128. Lint tests cover these three values.
- **P2, equal-time suppression.** A suppressing P2 at exactly another pair's P3 lost to the reply if the reply's decision had been scheduled first. Fix: the decision runs at t_P3 + 1 ps, and suppression is a list of windows [start, end). A window counts when start ≤ t_P3 and end > t_P1. Test: P2 1 ps before or exactly at P3 suppresses, 1 ps after does not. Deciding at t_P3 instead fails the test (mutation-checked).
- **P2, phantom dead time.** A reply cancelled by a disable still set dead time. Fix: a planned reply only holds `busy_until`, which is cleared on cancel; dead time starts when a reply is radiated, and so do the reply and altitude counters. Test: disable between P3 and F1, re-enable 20 µs later, and the next interrogation is answered.
- **P2, `interrogators = []`** meant every SSR. Fix: `Option`; omitted = all, `[]` = none. A runtime test resolves both.
- **P2, interrogator carrier unchecked.** A 915 MHz SSR could trigger a transponder, because reception has no frequency selectivity. Fix: 1030 ± 0.2 MHz in lint and config check (and 1090 ± 3 MHz in the transponder check).
- **P2, generic responder and P2.** With an SSR as its source, a zero-delay `responder` could answer the control emission before P2 arrived. Fix: the responder answers only its source's primary channel (§16.4). Test: one reply per interrogation, each caused by the sum emission.
- **P3:** the reply time was rounded twice, 1 ps early with odd rises; it is now rounded once, and the test is now exact (≤ ½ ps). Lint now also checks a positive MTL and ident-window end overflow. Citations and the MTL wording are fixed (see Citations above). A one-hot test now pins all 12 code positions to independently written values, since the round trip could not catch a permutation shared by encoder and decoder. Boundary tests were added: the exact end of the dead time (P1 at the end answered, 1 ps earlier not) and the coincident P2/P3 above.
- Codex found no issue in: the layouts, slot order, X slot, SPI and Gillham mapping, half-amplitude conversion, sum/control association, scan direction and instants, multi-channel windows, lookahead, retirement, scene channel filtering, Philox keying, determinism, carrier offsets, or replay.
