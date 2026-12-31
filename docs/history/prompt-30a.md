# Prompt 30a: parallel block building for constellations (2026-12-30)

Block building (path fits, stage 1 of the resampler, work-list assembly) now runs on the `--threads` workers. No output bit of any scenario changed. The user approved the design before implementation, including the §5.6 contract change (points no path reads are not computed) and strict `--threads 1`.

**Result** for 13 satellites (`examples/gnss_static.toml`, i7-9700KF, 8 threads): 1.93 s of wall time per second of signal, from 13.8. One thread takes 11.2, so 8 threads are 5.8 times faster. Both targets (at least 5 times, at most 2.5 s/s) are met.

## What was built

- **Telemetry:** `geometry_stages` in `run/telemetry.json` (path fits, stage 1, arena, other), outside every hash.
- **Staged builder** (`iqsim-runtime/src/scene/build.rs`): `begin`, `prepare_link`, `plan_windows`, `WindowPlan::filter`, `assemble`. `build_block_with` runs them serially. The scheduler runs the same functions on its workers.
- **Worker pool** (`iqsim-runtime/src/pipeline/pool.rs`): one pool for the whole run does block building, CPU rendering, receiver stages and the ordered stage. It replaces the geometry thread, the render workers and the ordered thread. Rules in contracts §19.1 to §19.3.
- **Stage 1 in pieces** (`iqsim-waveform/src/continuous.rs`): `read_window` is the only part that needs the source and its lock. `filter_points` and `filter_runs` compute any part of the window.
- **Only the points stage 2 reads** (§5.6): for chips with at least 12 grid points per output sample. `read_runs` steps the kernel's own integer polynomials. Other points are stored as zero, and the window's peak covers the computed points.
- **Grid-cell memo** (§33.7): a satellite link keeps its last fitted cell, because blocks of 4000 samples end inside cells of 2048. This saves about a third of the fits.

## Design choices, by measurement

- **Persistent pool, not a scope per block:** handing out 8 empty tasks cost 56 µs with `std::thread::scope` per block and 3 µs with the pool.
- **Thresholds:** links are fitted in batches worth at least 0.1 ms by their last measured cost. Windows are cut into pieces of about 0.4 ms. A block below both is built inline by one worker. The thresholds affect timing only.
- **Smaller chip tables for short runs:** computing few points from the full table of eight-chip sums was no faster than computing all of them, because 13 satellites' tables do not fit the 12 MB L3 cache. Short runs use sums of the first six taps plus two single taps, in the same order and so with the same bits. At one thread this is slower than the full table (4.1 against 3.2 ms per block). At 8 threads it is faster (4.9 against 6.9 ms), so it was kept.

## Before and after

Milliseconds of worker time per 1 ms block, from telemetry. GNSS stages are from 200 ms runs, whose "other" is mostly the kernels built in the first block (0.12 to 0.14 ms in a later block). Wall times are for the whole run.

| Scenario | Threads | Fits | Stage 1 | Arena | Other | Stage 2 | Receiver | Ordered |
|---|---|---|---|---|---|---|---|---|
| GNSS, 13 satellites, before | 1 and 8 | 6.15 | 5.60 | 1.90 | 1.53 (400 ms run) | 1.89 | 0.73 | 0.08 |
| after | 1 | 4.11 | 4.06 | 0.38 | 2.92 | 1.81 | 0.69 | 0.08 |
| after | 8 | 4.44 | 4.97 | 0.61 | 7.36 | 2.09 | 0.73 | 0.09 |
| Reference Mode A/C, before | 1 | 0.42 | 0 | 0 | 0.11 | 0.10 | 1.90 | 0.41 |
| before | 8 | 0.43 | 0 | 0 | 0.12 | 0.14 | 2.11 | 0.44 |
| after | 1 | 0.40 | 0 | 0 | 0.08 | 0.10 | 1.74 | 0.40 |
| after | 8 | 0.44 | 0 | 0 | 0.12 | 0.10 | 1.87 | 0.44 |
| IQ file, before | 1 and 8 | 0.08 | 6.88 | 0.13 | 0.00 | 0.68 | 0.97 | 0.12 |
| after | 1 | 0.08 | 6.13 | 0.02 | 0.00 | 0.67 | 0.89 | 0.12 |
| after | 8 | 0.08 | 6.75 | 0.02 | 0.00 | 0.72 | 0.94 | 0.12 |

| Run | Before, 1 thread | Before, 8 | After, 1 | After, 8 |
|---|---|---|---|---|
| GNSS, s per s of signal without startup | – | 13.8 | 11.2 | 1.93 (1.89 to 1.94) |
| Reference, 1.2 s, wall (median of 3) | 3.49 s | 1.76 s | 4.37 s | 1.67 s |
| IQ file (`iq_file.toml`), 1 s, wall | 8.07 s | 8.08 s | 8.91 s | 2.07 s |

- **`--threads 1` is slower than before** for scenarios that need little CPU: it used to run block building, rendering and the ordered stage on three threads. It now means one worker, as the prompt asks and the user approved.
- **Reference real-time margin**, 8 threads, 4 runs each. Render margin: median 98.6 to 98.7 ms, from 97.2; minimum 93.9 to 95.5 ms, from 85.2 to 92.6. Delivery margin: minimum 46.9 to 48.8 ms, from 40.8 to 49.4 (three of the four earlier runs had 49.4). Of the 50 ms allowance this is up to 2.5 ms less in the usual run. I did not find out whether the pool causes it.
- 8 workers spend 13.3 ms of worker time per block and could finish one every 1.67 ms. The measured 1.93 ms includes waiting: fits and source reads belong to one block at a time.

## Should stage 1 move to the GPU next?

**Yes, for constellations, but it is not enough alone for every case.** With it, 13 satellites should render slightly faster than real time on this machine. 32 satellites would also need cheaper path fits.

Today a GPU makes a constellation slower. The hashes are the same.

| 13 satellites, 8 threads | s per s of signal |
|---|---|
| CPU | 1.93 |
| RTX 3060 | 2.56 (2.45 with `--finalize host`) |
| GTX 1660 SUPER | 3.74 (3.14 with `--finalize host`) |

Two things cost time there: the window arena is uploaded for every block, and with the receiver chain on the GPU the ordered stage takes 2.55 ms per 1 ms block.

**Operations.** Per satellite and second of signal at 4 MS/s: 24 million points, each five table rows with two sums, so 240 million f64 adds. (All 65.5 million points would need 655 million.)

**Measured f64 rates** (dependent adds, `--fmad=false`), and a throwaway kernel that does the sparse stage 1 with real access patterns. Its f32 output had the same bits as the same code on the CPU, on random tables and chips.

| | RTX 3060 | GTX 1660 SUPER |
|---|---|---|
| f64 adds | 92.7 G/s | 73.8 G/s |
| Needed for 13 / 32 satellites | 3.1 / 7.7 G/s | the same |
| Stage 1 per 1 ms block, 13 / 32 satellites | 0.17 / 0.42 ms | 0.33 / 0.80 ms |
| Upload of the window arena, 13 / 32 (6.8 / 16.8 MB per block, today) | 0.52 / 1.28 ms | 2.28 / 5.65 ms |
| Upload of the chips instead, 13 / 32 (14 / 35 kB per block) | 3 / 5 µs | 8 / 15 µs |
| Stage 2, from prompt 27's 529 and 255 M path-samples/s, 13 / 32 | 0.10 / 0.24 ms | 0.20 / 0.50 ms |

The kernel tables (0.65 MB per satellite) are uploaded once. The GTX 1660 SUPER has a slow PCIe link here (3.0 GB/s, the RTX 3060 has 13.1).

**Estimate.** The CPU keeps the fits (0.34 ms per satellite and block), and about 1 ms for the receiver chain and the rest. On 8 workers, at today's 86 % efficiency:

| Satellites | CPU, s/s | GPU, s/s | Real time? |
|---|---|---|---|
| 13 | about 0.8 | 0.3 (3060), 0.5 (1660) | Yes, with little margin |
| 32 | about 1.75 | 0.7 (3060), 1.3 (1660) | No, until fits cost about half |

These are estimates from separate measurements, not a run. The open sky shows 8 to 14 satellites. 32 is a receiver above the constellation.

**Rounding** can stay identical: f64 adds in tap order (groups of eight), the level factor, one rounding to f32, no contraction. The coordinates are already integers. The host would still need each window's peak for the headroom proof before rendering: read it back, or use the bound Σ|K|·max|x|, which is larger and changes the culling input, so it needs a decision.

## A bug found by the full test run

`capture_faults_never_publish_a_manifest` failed once in CI. The streams of one block now read a shared source at the same time, but the live SDR capture handed out its fault only once. If the second stream took it, the run reported "RX capture stopped" instead of the cause. The capture (`rx.rs`) now remembers its fault for every reader, with a unit test. Contracts §19.2 states the rule. The original test then passed 18 of 18 runs, six at a time.

## Tests

- New `iqsim-runtime/tests/parallel_build.rs`: work lists and samples at 1, 2, 7 and 16 threads equal each other and, except for the retune, the serial `Pipeline::step`. Cases: the constellation, a turning aircraft across an ephemeris change, terrain with reflection (two scenes), one recording shared by three emitters, a live retune of two emitters through the control interface. Of two failing links, the serial run's error is reported at every thread count (five orderings). Unread points are overwritten with large values and no sample changes.
- Unit tests: windows in pieces and runs have the same bits, `read_runs` against a direct count, the cell memo, result slots.
- Every golden is unchanged. Nothing was blessed.
- `cargo xtask ci` passed (1028 passed, 9 ignored). An earlier full run found the bug above.
- `cargo xtask gpu-test` passed (73 passed, 1 ignored). The constellation runs of 200 ms and 1.2 s had the same sample hashes on the CPU, the RTX 3060, the GTX 1660 SUPER and both together.
- `live_retry_drain_and_verified_replay` failed once under parallel load, as the progress log already describes, and passed 8 of 8 runs alone.

## Deviations and limits

- **Work-list hashes** of chip windows changed, because unread points are zero and the peak is over fewer points. Only tests compare these hashes. No scenario can set the cull threshold, so the smaller peak cannot change a sample.
- **Real time is not reached.** 13 satellites are 1.93 times slower.
- The behavior and delivery threads are not counted in `--threads`, as before.
- A stream split over several devices still starts one short-lived thread per device and block (§24, unchanged).

## Dependencies

None. No crate edge, GPU kernel, schema or version changed.

## Open questions

- Move stage 1 to the GPU, and with it the peak question above? Drafted as prompt 30b in `agent_prompts.md`.
- Make path fits cheaper for satellites (19 light-time solves per cell of 2048 samples)? This is the larger lever for 32 satellites.
