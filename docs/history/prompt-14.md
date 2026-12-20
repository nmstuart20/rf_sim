<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 14 — Real-time pipeline and pacer (2026-12-16)

**Built**

- `iqsim_runtime::pipeline::Scheduler` runs behavior and atomic admission, ordered geometry and work-list construction, a configurable pool of CPU render workers, ordered receiver owners, pacing and required delivery. All queues, workers and out-of-order completions share one block limit. A slot returns on delivery. Offline recording and replay use the same scheduler with `Unpaced`. Manual `Pipeline::step` uses the same stage functions.
- The commit actor reserves each whole block and filter lead before passing immutable emission snapshots to geometry. Waiting admissions take priority at the next reservation. The latency budget includes acquisition skew, filter support and noise lookahead. Status separates C, behavior progress, reservation number and per-stream render progress.
- `iqsim-receiver` splits immutable stages 0–4 from the channel owner. Adjacent noise outputs accumulate together with unchanged tap order. The single owner validates each prepared block and keeps decimation history, AGC and clip counts. The CPU backend already sums all paths with checked i64 adds in one partition. Its complete sum reaches the tap once. Workers use 256-sample chunks to skip empty regions in sparse pulse trains.
- `Pacer`, `WallClock`, `Unpaced`, `RequiredSink`, timed completion and close acknowledgements, and a bounded nonblocking preview sender. SigMF flushes checked writes at each block. A late producer reports the stage, block and lateness. Underruns and delivery timeouts exit 3 and 4 respectively. Neither writes a success manifest.
- `sim run --realtime <file> --out <dir> [--threads N]` and `run_realtime`. The CLI requires an explicit pacing flag, which takes precedence over the scenario mode. Resolver 8 adds optional `[render]` durations `latency_budget` and `delivery_timeout`. Regenerated the schema. Updated README and contracts §§4, 6, 9, 11, 16 and 19.
- `run/telemetry.json` contains per-block readiness and delivery margins, stage times, four queue depths, C, sizing, preview drops, admission time and effective command delay. It is privileged and excluded from every canonical hash.

**Measurements**

The unmodified `examples/reference_modeac.toml` ran on the Apple M2 MacBook Air, release build, eight workers, two 10 MS/s ci16 channels, 12,000,000 complex samples each. The automatic budget was 101.0122 ms including 12.2 µs lookahead, with 101 blocks in flight at most. Each run released 1,200 blocks at 1 ms intervals with zero underruns or delivery timeouts.

| Run | Minimum readiness margin | Minimum required delivery margin |
| --- | ---: | ---: |
| Isolated release acceptance test | 85.995 ms | 44.501 ms |
| Release CLI recording | 89.779 ms | 44.696 ms |

- CLI mean per-block wall times were 108 µs for behavior, 284 µs for geometry, 57 µs for render and reduction, 1,113 µs for the stateless receiver on a worker, 125 µs for ordered processing and 279 µs for delivery. Workers overlap across blocks. Mean readiness margin was 101.38 ms, including blocks prepared during initial buffering.
- The CLI recorded 2.115 s overall in the manifest for 1.2 s of paced IQ. This includes scenario and table preparation, buffering, file synchronization and exports. Offline took 1.250 s overall. Both runs matched all three existing reference goldens. The real-time recording replayed successfully with three workers.
- Reproduce the host measurement with `cargo test --release --locked -p iqsim-runtime --test realtime reference_realtime -- --ignored --nocapture`. The host timing test passed separately to avoid competing with workspace CI. `cargo xtask ci` passed. Regular CI covers a shorter paced run, identical offline and paced sample, truth and export records, a partial last block, replay without telemetry, injected slow rendering, stuck delivery and close, stalled preview, insufficient latency, admission with a full pipeline, logged command replay, receiver handoff and the CLI deadline failure path.

**Decisions and deviations**

- Early runs missed block zero and then block 103 during cold pulse-table construction. The scheduler now reserves block zero and prepares nominal and initial Doppler tables from configured edges before starting the output clock. The actual fit still chooses each segment's table. No scenario parameters or golden hashes changed.
- Required block delivery defaults to 50 ms from scheduled release. An early run delivered all 1,200 blocks but the final durable file sync exceeded the same timeout. The SigMF close operation now has an independent five-second deadline. An OS call still in progress at timeout can finish later. The run fails and the scheduler stops sending work to that sink.
- Counter-indexed noise consumes no future truth event. Its extra reads count against queue capacity while C retains the signal and response horizon from prompt 11. The existing truth hashes stay valid.
- No new dependencies, internal edges, manifest schema changes or golden updates. The implementation uses standard-library threads, channels and synchronization.

**Open questions**

The 1.2 s host measurement establishes local pacing for this workload. Sustained multi-hour performance on the target T1000 host, network sink throughput and device backpressure remain for their planned validation phases. Live command persistence and transport adapters remain in prompts 15–16.
