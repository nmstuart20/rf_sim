<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 16 — Control plane, durable event log and replay (2026-12-18)

**Built**

- `iqsim-contracts::control` defines the v1 operator protocol, `CommandHandler`, `StatusProvider` and the service interface. As confirmed by the user, the envelope is `{schema_version, msg_type, client_session_id, id, payload}`. Updated contracts §§1.5, 4, 6, 7, 9, 10 and 16. `cargo xtask schema` writes [control.schema.json](../control.schema.json) and the existing scenario schema. A test rejects a stale published control schema.
- `sim run --realtime … --control ENDPOINT [--telemetry ENDPOINT]` and its offline counterpart bind a mandatory ROUTER and optional operator PUB in `iqsim-control`. The CLI wires the adapter to the runtime. The run waits for Start after sink setup. [Operator examples](../transport.md#operator-control) cover requests, retry and recovery. Status returns the last publication sequence, optional original ack, entity states, recent reception powers, separate render and behavior progress, C, command delay, delivery margins, failed sends and underruns.
- The scheduler serializes global ingress, semantic validation, append and sync, insertion and the bounded reply attempt with reservations. A failed reply leaves the result available by session and id. Rejected commands and duplicates also get durable records. A failed journal is fatal. The manifest identifies the complete privileged `run/events.jsonl`, including pending changes, final C and delivered output boundaries. Uncontrolled runs keep their existing format. Replay verifies hashes and preflights the journal with behavior before any render call. It restores accepted actions at their logged reservation count, effective time and ingress number. This reproduces the same immutable work inputs at a different pace. Canonical truth includes unique commands and outcomes. Wall timings and retry diagnostics stay separate.
- Scheduled behaviors support enable, disable, removal, primary power and carrier changes. Mode A squawks can change at runtime. A retune splits the transmit timeline so one receive block can contain pulse trains at both frequencies. Every train keeps its own parameters. Continuous paths split on emission-side boundaries mapped by light time. New named sources can be CW or band-limited Gaussian noise using Philox stream kind 5. Maneuvers append straight, speed or turn-to-heading primitives to a flight. The engine updates unprocessed receptions and stored arrival windows with the revised link model, preserving event identities. Already reserved jobs retain their scene and emissions.

**Decisions and deviations**

- The handler traits and schema live in contracts, concrete admission in runtime, and sockets in control, consistent with §9. There is no runtime ↔ control edge.
- Dynamic entities in v1 are emitters attached to an existing platform origin. Sensor channels, platform creation and arbitrary behavior plugins are outside this command format. Names remain reserved after removal. Stop closes admissions, drains whole blocks through the first commit horizon reaching the requested stop, and reports exclusive per-stream output indices. A started run includes at least one block. Accepted changes at or beyond final C stay pending. The configured scenario duration stays in the manifest and the drained counts are in truth and output records.
- The first scripted retune missed a delivery deadline while rebuilding pulse tables inside admission. A run now shares immutable response data by complete response key. Frequency changes and noise injection warm caches before entering admission. The actor validates again against the latest C and accepted timeline. A fitted Doppler offset distinct from the prepared nominal and initial offsets gets its own table during work-list preparation as in §19.
- No golden file changed. Replay with a log incurs a behavior preflight pass. Each admission validates the prospective timeline including already accepted future changes, which favors correctness over high command rates.

**Verification**

- The CLI integration test uses real DEALER and SUB sockets during a three-worker paced run, retunes a scheduled source after lookahead, retries an ack, recovers the result by status, applies equal-time changes in order, rejects an unknown target and stops with a future disable pending. A single-worker replay matches the recorded sample, canonical truth and export hashes. Missing and changed journal bytes, a rehashed inconsistent ingress, changed scenario bytes and an incomplete run fail. Existing replay tests cover changed and missing external assets.
- Runtime tests exercise a failed reply followed by concurrent retries and reservation, permanent removal, a retune with more than 20 ms of propagation, unchanged committed trajectory samples, valid and invalid squawks, CW addition and removal, power changes and reproducible noise. Strict decoding tests cover malformed envelopes and payloads. The 13 documented requests were decoded with the native adapter.
- `cargo xtask schema`, `cargo xtask ci` and `git diff --check` passed. Local IPC and loopback tests needed execution outside the socket-restricted sandbox.

**Dependencies**

No new packages or internal edges. All direct additions reuse pinned workspace crates with zero additional transitive packages. `schemars` 1.2.3 (MIT) in contracts derives the public schema from the Rust types to avoid manual schema drift. `serde_json` 1.0.154 (MIT or Apache-2.0) in control uses the existing typed JSON codec. `zmq` 0.10.0 (MIT or Apache-2.0) in control and as a CLI test dependency supplies native routing, socket deadlines and a real reference peer without implementing ZMTP. The vendored libzmq license and build footprint remain as recorded for prompt 15.

**Open questions**

The range tool and target-host command load have yet to be measured. Operator sockets assume a trusted interface. The cost of large command histories, cold response tables and durable sync under simultaneous full-rate delivery should be measured on the deployment machine.

## Prompt 16 review — Admission, switching and replay (2026-12-18)

**Fixes and decisions**

- Dropped empty emission intervals before preparing scenes. The regression for a CW power command at `i64::MAX` failed on block zero before the fix. Both taps now match the uncontrolled run for all ten blocks of `minimal.toml`, the power stays unchanged and the journal counts the pending command. Future requests remain valid.
- Exact retries return the original durable ack. The same session and ID with a different decoded action, parameter or requested time now returns a protocol error. It leaves the journal, original result and next ingress untouched. Replay rejects a mismatched duplicate even if it carries the original ack. Updated contracts §§4, 6 and 7 and the operator guide. The wire shapes are unchanged.
- Released the commit lock and reservation priority gate before the reply callback. Sync, final validation, in-flight link refresh and insertion remain serialized with reservations. Ordered rendering and delivery now report progress through a separate lock. Each scene revision prepares initial pulse tables once per channel and carrier per stream, since power changes share the same geometry and edge shapes. Added operator lock times to privileged telemetry (§19).
- Tightened operator-supplied power to 0–1 MW and turn bank magnitude to 0.01–60° (§7). The power ceiling reduces peak voltage at the old limit by a factor of 1,000 while allowing the reference radar powers. The bank ceiling limits the coordinated-turn lateral acceleration to about 1.73 g. This keeps admission bounded compared with simulating every future block. Geometry refinement, aggregate headroom and antenna-port clipping remain scene-dependent and can still fail at render time.
- **Declared approximation to pre-sampling filtering (§5.1).** For CW and continuous sources the tap response applies within each interval. Add, injection, enable, disable, power, retune and removal still gate the filtered segments abruptly at the retarded sample boundary. This can alias and omits the response transient. The operator guide flags the limitation for spectral measurements. A full transition model would need the response across the boundary, including its lead and tail. Scheduled pulses retain their edge tables.
- Raised the injected Gaussian peak to 6.72 for the lossless pre-filter cull (§1.5). CLI help now lists control and telemetry under both pacing modes.

**Validation and measurements**

- `cargo xtask ci` and `git diff --check` passed. The IPC and loopback tests required local socket access outside the sandbox.
- Two distinct power changes race a reservation, with ingress and effective time checked against the observed boundary. Verified journal replay reproduces all sample blocks and behavior truth. Tests also cover the released lock in a failed reply callback, command limits, the noise bound, conflicting ID reuse, replay rejection, CLI help and telemetry. The native DEALER test confirms an attempted Stop under a retune ID fails and the original ack is still recoverable.
- Run `cargo test --release --locked -p iqsim-runtime --test realtime reference_control_admission -- --ignored --nocapture` alone. The harness uses the operator handler, a synced journal, eight workers and real SigMF delivery for the 1.2 s reference scenario with two 10 MS/s channels, 1 ms blocks and default deadlines. Excluding Start, it issues 50 squawks, 48 power changes, one cold retune and one maneuver, one command per ten delivered blocks. Preparation can leave several commands due at once.
- Early attempts hit delivery timeouts during the burst after the retune. Separate progress reporting and eliminating repeated Doppler warmup across power epochs let three consecutive local arm64 release runs complete all 1,200 blocks. Across those runs the commit lock held for 5.14–5.43 ms at p50, 8.61–10.62 ms at p99 and 10.19–12.45 ms maximum. The retune took 113–135 ms including speculative preparation, of which 5.56–7.37 ms held the lock. A single admission still spans multiple block periods. The measurement excludes socket delivery and is specific to this host and storage.

**Dependencies and deviations**

No new dependencies, internal edges or golden changes. Prompt 16 made a deliberate exception to the one-crate heavy-dependency rule for `zmq` 0.10.0. Both `iqsim-io` (IQ transport) and `iqsim-control` (operator sockets) own native adapters. The CLI uses it directly only for tests. Sharing the existing pinned binding keeps the adapters independent and avoids a new dependency between them. The license and vendored build footprint remain as recorded for Prompt 15.

**Open questions**

Measure longer command histories and storage sync latency on the deployment host. Determine whether operator switching requires filtered transients for the intended spectral measurements.

## Prompt 16 review follow-up — Group commit and admission duty cap (2026-12-18)

**Measured first**

- Instrumenting admission in the release reference harness showed where the lock time goes: `sync_all` on the journal took 6.4 ms at p50 and up to 16 ms (on macOS it is a full device flush), `Changes::prepare` 0.66 ms at p50 and the write about 17 µs. The sync is required by contracts §4, so the fix had to bound how often it runs and how much of wall time admission can take, not remove it.
- A flood harness (one command per poll, as fast as admission answered) failed the unmodified reference run with `DeliveryTimeout` at block 86 after 41 commands. Admissions had priority over reservations, so back-to-back commands starved the block producer.
- The first command after Start held the lock for about 620 ms: it built the cold pulse edge tables under the lock, racing the scheduler's own warm-up. The earlier harness hid this because its first command came after ten delivered blocks.

**Built**

- **Group commit.** `CommandHandler::handle_batch` (contracts, default: one at a time) takes requests already queued. The runtime admits them in lock holds and makes one `sync_all` per hold, before releasing the lock and before any reply, so the §4 ordering is unchanged: durable before an ack, and before any stage advances across an effective time. `Session::append` now only writes and `Session::sync` makes everything written durable, including the final record at sealing. A failed sync turns that hold's acks into errors and poisons the run. A hold stops taking requests after 2 ms; the remainder use later holds.
- **Duty cap.** The next operator hold waits until the previous hold's duration has passed since it ended (`duty_cap_wait`), so admission takes at most half of wall time and reservations take the lock freely in between.
- **ZMQ adapter.** Each poll drains up to `MAX_BATCH` = 16 already queued requests without waiting, answers malformed ones immediately and passes the rest to `handle_batch`.
- **Early table warm-up.** The initial pulse tables (`prepare_tables`, shared with the scheduler) are built before the control socket is polled.
- **Telemetry.** `admission_lock_ns` is now per lock hold (one sync each). New `journal_syncs`. `admission_ns` stays per command.
- **Scene invariants.** `debug_assert!`s in `SceneBuilder::set_epoch` (no empty epoch) and before the per-block epoch filter (a continuous epoch without split points must span the whole run). With the empty-interval filter in `Changes::prepare` commented out, the `i64::MAX` regression test now panics on the assertion.

**Results (release, development Mac, reference scenario, eight workers, three runs each)**

- Flood, one request per poll: completes all 1,200 blocks with 93–94 commands; hold p50 5.7 ms, max 10–19 ms; minimum delivery margin 42 ms. The same flood failed before at block 86.
- Flood, 16 requests per poll: 225 commands in 79–81 syncs; hold p50 7.2 ms, max 12.6 ms; minimum delivery margin 43 ms.
- Scripted admission harness (100 commands at one per ten delivered blocks): 75 holds for 100 commands; hold p50 5.3–5.4 ms, max 9.8–12.5 ms. The harness now hands every due command to `handle_batch`, as the adapter does with a backlog. Sent one at a time it fell behind schedule (94 of 101 by the end of the run), because a strictly synchronous client is now limited to about one command per two hold durations.
- Trade-off: wall-clock admission latency per command rose from about 6 ms to 12 ms at p50, because of the duty-cap gap. Effective times are unaffected, since C is already ahead by the latency budget.

**Tests**

- `queued_requests_share_one_sync_and_reply_after_release`: one batch of two admissions, a conflicting id, a malformed request and a status query against a real journal file gets one reply per request, one sync for the hold, both records on disk before either ack, and the lock released during replies.
- `duty_cap_leaves_the_lock_free_for_as_long_as_it_was_held` covers the wait computation.
- The CLI test pipelines three commands over a real DEALER socket without waiting, and checks consecutive ingress numbers and that the conflicting-id hold needed no sync.
- `reference_control_flood` (ignored, release, run alone) runs both flood modes.
- `cargo xtask ci` passed.

**Open questions**

- Measure `fdatasync`-backed `sync_all` on the RHEL 9 target storage. The 2 ms hold budget and the one-half duty ratio are conservative defaults for this host, not tuned values.
- The sync-failure path (acks converted to errors) is covered by inspection only; injecting a failing sync would need a test hook in the journal.
