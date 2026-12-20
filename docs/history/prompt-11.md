<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 11: Behavior engine and truth log (2026-12-15)

**Built** (contracts §4, §16)

- `iqsim-core::commit`: `CommitBoundary` (C, `reserve`, `reserve_ceil` onto the 1 ps grid, `effective = max(requested, C)`) and `StreamKind::Behavior` (code 2) in the Philox registry.
- `iqsim-behavior` (from an empty crate):
  - `Engine`: a discrete-event engine. Events are ordered by `(time, lane, id, seq)`: at equal times commands come first, ordered by ingress sequence, then entity events, ordered by entity id and per-entity scheduling sequence. Handlers (`Behavior::handle`) see only their state, the event and a `Ctx` (time, timers, `emit`, link queries, Philox streams).
  - Lookahead: `advance` checks the latency budget, reserves `[C, until)` at the shared boundary and only then processes events before `until`. `emissions_for(rx, from, to)` hands a block every emission whose arrival window meets it. The window comes from two link queries (first pulse start, last pulse end), the target's filter lead and lag, and a 1 µs margin. It refuses below the horizon `to + lead`, so a block can never be built from an incomplete set. `retire` drops emissions that can no longer reach any receiver.
  - Admission: `admit` (atomic; t_eff = max(requested, C); next ingress sequence; unknown targets rejected but numbered and logged) and `insert_logged` (replay with logged t_eff and ingress, never recomputed). Command: `SetEnabled`.
  - `LinkQuery` / `LinkRequest` / `LinkReport` (arrival, delay, range, free-space factor, TX/RX gain, polarization, shadow, blocked flags, received power), a trait implemented by the runtime.
  - `TruthLog`: emissions with causes and triggers, arrivals, receptions, admissions, applied commands and entity states at a configurable interval.
  - Library: `Periodic` and `Responder` (generic vehicles; see Decisions).
- `iqsim-runtime`:
  - `link::LinkModel`: the link query over the renderer's own geometry. It solves light time forward from the emission (`solve_emit`) between phase centres, evaluates `LinkAntennas` and gives P·(λ/4πR)²·|c|².
  - `pipeline::Pipeline`: the v1 commit actor, block-major. Per block it takes every stream's acquisition interval, advances behavior to the largest horizon, builds each rendered stream's work list with its emissions, renders, runs the chain or port, and retires. `status()` reports C, the behavior horizon and per-stream render progress separately. `admit` and `insert_logged` pass through.
  - `scene`: `StaticWaveform::Scheduled { entity }` and `build_block_with(b, emissions)`. Per block, the entity's emissions become one pulse train whose coordinate origin is the block's first acquisition floored to the sample grid (after review; see below), and an empty block is not fitted. `block_span`.
  - `plan`: behaviors, pulses, schedules, responders, emitter entity ids (collisions rejected) and `truth_state_interval_ps`; `RESOLVER_VERSION` 5; `RunPlan.emitters`.
  - `offline`: `render_all` now drives the `Pipeline`; truth schema 4 adds the `behavior` section (`behavior_record`); `RunError::Behavior`.
- `iqsim-scenario`: emitter `pulse`, `periodic` and `responder` tables, top-level `[truth] state_interval`, and lint for all of them (§11.4). The schema is regenerated.
- `examples/behavior.toml`: a ground radar (1 µs pulse at 1030 MHz every 2.5 ms) and an aircraft responder (450 ns at 1090 MHz, 3 µs after each arrival above −74 dBm), heard by a two-channel receiver. `sim lint`, `sim run` (0.48 s for 20 ms of two 8 MS/s channels, release) and `sim replay` pass.
- Tests:
  - behavior: 8 (`tests/engine.rs`) and 1 unit test (emission extents);
  - core: 2 (commit) and the registry;
  - scenario: 1 new (behaviors and tables, 19 messages), the examples list;
  - runtime: 8 in `tests/behavior.rs` (4 of them added after the review), and 1 rejection case added to `validation.rs`.

  Measured:
  - **Tie ordering:** six insertion orders of three entities, with same-instant timers, give identical truth and the order (time, entity, scheduling). Commands at equal times precede entity events and follow ingress order.
  - **Lookahead, engine level (adversarial):** 5 ms and ≈10 ms paths, a three-stage reply chain (replies made milliseconds after their cause), 250 µs blocks and leads and lags on two receivers. Every emission whose exact footprint meets a block is in that block's set (> 200 block/emission pairs checked), and a request 1 ps short of the horizon fails.
  - **Lookahead, through the renderer:** 30 ms with 4.7 ms and 9.3 ms paths, a 0.7 ms interval, 20–30 µs pulses and 250 µs blocks. Every block rendered from the engine's set is bit-identical, on both channels, to the same block rendered with every emission of the run. A mutation (windows ignoring emission duration) fails both lookahead tests.
  - **Commit boundary:** a command requested for 2 ms after behavior reached 10 ms takes effect at C = 10 ms and runs before the entity's own 10 ms event. Committed emissions are untouched. A stale boundary, an over-budget advance and a logged admission behind C are refused.
  - **Command causality (validation table):** in the pipeline, a disable requested for 2 ms is admitted after block 32 (C ≈ 8 ms, render progress 32 000 samples on both streams). Emissions before C are identical to the baseline. Every sample stays identical until the first suppressed interrogation would arrive, so the interrogations in flight at C are still rendered. The logged admission, inserted before the run, replays to identical samples and truth. At engine level, live admission and replay with 250 µs, 3 ms and 20 ms advance steps give identical truth.
  - **Determinism:** `examples/behavior.toml` gives identical sample, truth and deterministic-manifest hashes with 1 and 5 threads, and replays.
  - **Truth against IQ:** 8 interrogations at 0.2 + 2.5k ms, each answered exactly 3 µs after its reception. Every pulse sits at the truth arrival sample, > 30 dB above the noise, with nothing in the 26 samples before it. Received power at the aircraft is −66 dBm.
  - **Link model:** the receive-side solution at the reported arrival returns the emission instant within 2 ps; power equals Friis with the reported gains to 10⁻¹²; a mounted dipole's gain equals the antenna module's own evaluation.

**Golden hashes (re-blessed with `cargo xtask bless`, each explained)**

- `runtime/minimal_truth`, `runtime/moving_truth`, `runtime/iq_file_truth`: truth schema 4, which adds the `behavior` section (empty for always-on emitters). I checked each new truth file: deleting the section and setting the schema back to 3 reproduces the old digest byte for byte.
- **No sample hash changed.** Always-on links take the old path, and the pipeline renders them identically.
- New: `runtime/behavior_truth`, `runtime/behavior_rx_uplink`, `runtime/behavior_rx_downlink`.

**Contracts changed** (numeric contract still version 0)

- §4: ordering settled (commands first at equal times, by ingress sequence; then entity id, then per-entity sequence); latency defaults; the implementation note.
- New §16: engine, ordering and boundary; emissions, windows, lookahead and the pipeline; the link query; library behaviors; truth schema 4.
- §1.5: `StreamKind::Behavior`, emitter entity ids.
- §6: resolver 5, truth schema 4.
- §9: placement.
- §11.4: behavior fields and lint; what `sim run` supports.

**Decisions and deviations**

- **Generic `periodic` and `responder` behaviors.** The prompt asks for causal links and emissions wired into rendering but defines no behavior before prompt 12. I added the two smallest generic behaviors that exercise scheduling, link-budget reception and causal links end to end. They draw no random numbers and are not SSR or Mode A/C models. Tell me if you would rather keep them test-only.
- **The link query is a trait in `iqsim-behavior`, implemented by the runtime.** `iqsim-behavior` does not depend on `iqsim-antenna` (the fixed graph), so this avoids a new edge and keeps behavior and rendering on one geometry.
- **Emissions happen at the handler's time.** A delayed reply is a timer, then an emission. So every emission at t_e < H exists once events before H are processed, and a command at C can still suppress a reply that is scheduled but not yet emitted.
- **Arrival windows use the exact link-query light time**, not a static maximum-delay bound. That is tighter and cannot be wrong for any geometry; the renderer's precise activity test still runs inside.
- **Event ids are per entity**, so truth does not depend on insertion order, admission timing or advance chunking. The first version used a global scheduling counter, and the replay test caught it.
- **Block-major offline pipeline.** All streams advance block by block through one commit actor. Before this, each stream ran to the end in turn, which cannot share behavior or a boundary.
- **Latency budget** = one block + the largest stream filter lead + 100 ms depth, measured from the start of the block being rendered. A fixed 100 ms would have rejected blocks longer than 100 ms. Without the lead, a narrow filter would have been rejected too (review finding 5).
- **Emission parameters.** Each emission keeps its own carrier and power. The scene scales amplitude by √(P_e/P_emitter) but rejects a carrier that differs from the emitter's. Per-emission carriers come with runtime frequency changes (prompt 16).
- **Truth covers behavior up to the final horizon** (last block end plus the largest lead), recorded as `processed_ps`. Streams without sinks still take part in the horizons, so truth does not depend on which streams render.
- **Lint skips library-path behaviors and waveforms** (containing `/` or `.`), as before; resolution rejects them.
- **No durable event log yet**: admission returns the record, and logging, fsync and acks arrive with prompt 16. Continuous (`always_on`) emitters are not engine entities, so commands to them are rejected rather than ignored.

**Dependencies**

- No new crates and no new internal edges (`cargo xtask deps` passes). `iqsim-behavior` still depends only on core, units, contracts, scenario and geo.

**Independent review (Codex CLI, read-only) and fixes**

Codex reviewed the whole change and reported 9 findings. Each fix has a regression test, and each test was checked to fail without its fix.

1. **P1, trajectory span.** Link queries can look past the render end: the last emissions, plus their pulse length, plus the light time. A moving responder 4.7 ms away from an interrogation made at 9.9 ms failed the run with an out-of-span error. Fix: with scheduled emitters, trajectories now extend by the longest pulse plus 2 s (`BEHAVIOR_SPAN_MARGIN_PS`, §16.3). Test: `link_queries_past_the_render_end_stay_inside_the_trajectories` (it failed before the fix with exactly that error).
2. **P1, overlapping edges.** `EmissionSpec::extent` accepted a rise lasting past the fall start, and the renderer would then draw past the end the windows were computed from. Fix: it now requires `start + rise ≤ fall_start` and edges of 0 to 1 ms (`MAX_EDGE_PS`). Resolution checks the same. Test: the unit test in `emission.rs`.
3. **P2, receive-side dependencies past C.** A link report computed at emission time describes the receiver at arrival, which can be after C. No change in v1: trajectories, mounts and antennas are fixed, and `SetEnabled` is read when the reception is handled. The rule for prompt 16 commands that change geometry or gains is now written in §16.1, and listed in the open questions below.
4. **P2, scene origin.** The coordinate origin of a scheduled link was the earliest emission handed to the block, so a pulse's floored Q32.32 coordinate could depend on which other emissions were in the set. Fix: the origin is now the block's first acquisition, floored to the sample grid, so it is independent of the set and consistent across blocks (§16.2). Test: `windowed_work_lists_equal_exhaustive_ones` compares work lists field for field. It fails at block 21 with the old origin, while the sample-level test did not catch it.
5. **P2, budget for CW-only scenarios.** A 1 kS/s antenna port at 900 Hz (≈ 120 ms response) exceeded the 100 ms depth with no behavior at all. Fix: the budget includes the largest filter lead. Test: `a_long_filter_lead_does_not_exceed_the_latency_budget` (it fails with `LatencyBudget` if the lead is removed).
6. **P2, no streams.** A lint-clean scenario with emitters but no receiver channel or antenna port ran zero blocks and produced an empty truth log. Fix: behavior now runs over the render duration in nominal blocks. Test: `behavior_runs_without_any_stream`.
7. **P3, replay state.** `insert_logged` consumed an ingress number before rejecting an invalid record, and `u64::MAX` overflowed. Fix: every check now runs before any state changes, with checked increments (also in `admit`). Test: added to the replay engine test.
8. **P3, lint versus resolution.** Lint accepted a 20 ns width with the default 50 ns rise, and edges over the renderer's 1 ms limit. Fix: lint checks the effective defaults and the 1 ms limit (§11.4). The schema was regenerated (doc text only). Test: 3 new messages in `behaviors_and_their_tables`.
9. **P3, test bug.** The command-causality test compared complex sample counts against interleaved `f32` vectors, so it checked only half the span. Fixed. The full span is unchanged.

Codex also suggested a near-zero-delay lookahead case with filter lead, a clock offset and a partial last block. `windowed_work_lists_equal_exhaustive_ones` now covers it (all 16 stream-blocks busy). The behavior goldens did not change through any of these fixes.

**Open questions**

- Commands that change geometry, antennas or gains (prompt 16) must respect the §16.1 receive-side rule: either re-query receptions at their arrival, or hold the change until every in-flight arrival it affects. Which one?
- Should `always_on` emitters become engine entities, so enable/disable and parameter commands produce `Boundary` splits in the continuous paths (the prompt 10 API)? I left that for prompt 16.
- Antenna selection per pulse: SSR P2 radiates on the control pattern (prompt 12). An emission currently has one antenna. Prompt 12 can either add a per-pulse antenna or model the control channel as a second entity.
- The truth log is JSON for now; Parquet comes with prompt 13.
