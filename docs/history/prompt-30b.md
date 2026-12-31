# Prompt 30b: stage 1 on the GPU and a real-time estimate (2026-12-30)

For sources of chips, a GPU now computes stage 1 of the resampler itself. `sim` says before a run whether the machine can keep up. No golden of samples, truth or manifests changed. The user approved the design before implementation, including the change of §19.2 to one fit order per link.

**Result** (13 satellites, `examples/gnss_static.toml`, 8 threads, seconds of wall time per second of signal without startup): 0.69 to 0.71 on the RTX 3060 and 0.71 to 0.73 on the GTX 1660 SUPER, from 2.52 and 3.78. The target was 0.85. A paced `sim run --realtime` of 60 s had no underrun on either card, and both recordings have the same hash.

## What was built

- **Peak bound:** a chip window's peak is Σ|K| times the level factor, known before any point exists (§2, §5.6). It is 1.0008 times the largest point in the median.
- **Chips in the work list:** `ChipWindow` and packed chips in `iqsim-worklist`, kernel tables in `iqsim_core::ChipTables`. `ChipFilter` in `scene/build.rs` decides per stream: the device when only GPUs render it, otherwise the workers.
- **Kernel:** stage 1 inside the render kernel (§23.3), with a cache of kernel tables on the device (128 MiB, §24.3). Default chunks are 1 to 32 samples by block length. They were always 32.
- **Receiver front:** stages 0 to 4 on the GPU run in the parallel stage (`prepare_receiver`, `ReceiverFront`). Only stages 5 to 7 are ordered (§23.4).
- **Fit order per link:** `FitOrder` in `pipeline/pool.rs` (§19.2). An expensive link is a batch of its own.
- **Warm start:** the workers fill the link caches before pacing starts (§19.2). Without this, a paced run of 13 satellites missed block 0 by about 120 ms, also before this prompt and also on the CPU.
- **Estimate and machine profile:** `iqsim-runtime/src/estimate/` (§34), shown by `sim dry-run`, the map editor and `sim run --realtime`. `sim bench --profile <FILE>` measures a machine in about 28 s.
- **Telemetry:** `delivered_ns` per block.

## Design choices, by measurement

- **Inline or a separate pass** for stage 1, µs per 1 ms block at 4 / 20 / 100 MS/s: RTX 3060 183 / 364 / 999 inline and 294 / 701 / 947 separate. GTX 1660 SUPER 230 / 588 / 1631 and 421 / 1055 / 1881. Inline won in five of six cases.
- **Receiver chain on the GPU or the host,** wall ms at 4 / 10 / 20 / 40 / 100 MS/s: RTX 3060 436 / 388 / 443 / 636 / 1105 and 319 / 391 / 526 / 780 / 1677. GTX 1660 SUPER 378 / 430 / 538 / 647 / 1242 and 366 / 439 / 570 / 822 / 1710. The GPU stays the default, and at 4 MS/s the host is faster.

## Before and after

Both builds measured the same way: `(wall of 1.5 s − wall of 0.4 s) / 1.1 s`, one run at a time. Stages are ms of worker time per 1 ms block at 8 threads.

| Scenario, device | | s per s | Fits | Stage 1 | Arena | Other | Render | Receiver | Ordered |
|---|---|---|---|---|---|---|---|---|---|
| 13 satellites, CPU | before | 1.91 | 4.39 | 4.95 | 0.53 | 0.14 | 2.10 | 0.78 | 0.09 |
| | after | 1.62 | 4.45 | 4.51 | 0.58 | 0.15 | 2.19 | 0.81 | 0.09 |
| 13 satellites, RTX 3060 | before | 2.52 | 4.43 | 5.83 | 0.69 | 0.16 | 4.20 | – | 2.54 |
| | after | **0.71** | 4.32 | 0.08 | 0.00 | 0.12 | 0.33 | 0.47 | 0.17 |
| 13 satellites, GTX 1660 SUPER | before | 3.78 | 4.38 | 5.16 | 0.62 | 0.15 | 7.81 | – | 3.56 |
| | after | **0.73** | 4.33 | 0.08 | 0.00 | 0.13 | 0.39 | 0.50 | 0.18 |
| Reference, CPU | before | 0.70 | 0.43 | 0 | 0 | 0.11 | 0.10 | 2.13 | 0.47 |
| | after | 0.64 | 0.45 | 0 | 0 | 0.13 | 0.11 | 2.31 | 0.46 |
| Reference, RTX 3060 | before | 0.65 | 0.42 | 0 | 0 | 0.15 | 1.69 | – | 0.52 |
| | after | 0.67 | 0.42 | 0 | 0 | 0.16 | 1.72 | 0.45 | 0.47 |
| Reference, GTX 1660 SUPER | before | 0.85 | 0.42 | 0 | 0 | 0.14 | 2.61 | – | 0.71 |
| | after | 0.82 | 0.42 | 0 | 0 | 0.14 | 2.62 | 0.60 | 0.64 |

The reference scenario has no chips. Its changes of −9 to +3 % are single runs that also write to disk, so they are read as noise.

**32 satellites** (receiver above the constellation, 30 in view, no target): 3.57 s per second on the CPU, 1.25 and 1.26 on the GPUs. Path fits are 8.5 of about 10 ms of worker time per block.

## Estimate against measurement

Predicted over measured time with this machine's profile, at 8 threads:

| Scenario | CPU | RTX 3060 | GTX 1660 SUPER |
|---|---|---|---|
| 4 satellites | 0.497 s/s (1.08) | 0.285 (1.08) | 0.286 (1.07) |
| 8 satellites | 0.924 (1.05) | 0.383 (1.05) | 0.389 (1.05) |
| 13 satellites | 1.575 (0.99) | 0.689 (0.95) | 0.714 (0.93) |
| 32 satellites | 3.572 (0.94) | 1.251 (1.05) | 1.264 (1.06) |
| Reference | 0.447 (0.83–0.91) | 0.457 (0.96–1.14) | 0.634 (1.00–1.19) |
| IQ file | 1.076 (1.06) | 0.904 (1.01) | 0.954 (0.99) |
| Terrain | 0.697 (0.99) | 0.353 (0.90) | 0.377 (0.91) |
| 13 satellites with reflection | 14.27 (0.97) | 12.78 (1.01) | 12.92 (1.00) |

The ranges are repeated profiles. At 1 and 4 threads, 36 more cases gave 0.80 to 1.21. Every case is within the 25 % target, and no run slower than real time was called yes. These runs used the build before the kernel-memory fix below, which changes no timing path.

## Step 8: reported, not implemented

**Sampled sources (IQ files, generated waveforms).** The IQ-file example (2 MS/s native, U = 16, 148 taps, two targets) needs 64 010 points and 9.5 million complex taps per 1 ms block. That is 76 million f64 operations, because both the samples and the kernel are complex and no table of sums applies.

- At the measured 92.7 and 73.8 G f64 adds per second, a GPU needs about 0.8 ms (RTX 3060) or 1.0 ms (GTX 1660 SUPER) per 1 ms block. Eight workers need 0.84 ms (6.75 ms of worker time).
- Upload would fall from 512 kB to about 9 kB of ci16 samples per block. That copy takes about 0.04 ms on a 13 GB/s link, so it is not the bottleneck.
- On these cards the port gains little for one source and would use up the GPU. It could pay off on a card with several times their f64 rate (see the L40 below). Fewer taps, or f32 with a new error budget, would help every device but would change samples.

**Path fits** are now the limit: about 35 light-time solves per satellite and block, 0.33 ms. A probe timed one solve at 6.9 µs. 5.5 µs of that is five orbit evaluations (a first guess, three iterations, the final state), and 1.4 µs is antenna gains and clock. The fit adds about 2.6 µs per solve.

| Change | Fits become | Risk |
|---|---|---|
| Cells of 2 ms in place of 1 ms (§33.7) | about 0.5 | The residual checks decide whether it holds during fast turns. Changes the GNSS sample golden |
| Start each solve from the neighbouring node's delay and rate | about 0.75 | Last-bit changes of τ. Changes the golden |
| Both | about 0.4 | |

With fits halved, 32 satellites would need about 0.7 s per second of signal on 8 threads and a GPU: just inside "yes".

**The target host, unmeasured.** The user corrected its GPUs on 2026-12-30: four L40s, not four T1000s. (L40 and L40S differ by about 1 % in FP32 and have the same memory, so either reading gives the same estimate.)

| | L40 | RTX 3060 (measured here) |
|---|---|---|
| FP32 | 90.5 TFLOPS | about 12.7 |
| Memory bandwidth | 864 GB/s | about 360 GB/s |
| FP64, assuming 1:64 of FP32 on both | about 1.4 TFLOPS | about 0.2 (93 G adds per second measured) |
| Memory | 48 GB | 12 GB |
| Kernels | `sm_86` machine code (compute capability 8.9) | the same |

- **GPUs would not be the limit.** One RTX 3060 is loaded to 34 % by 13 satellites and 58 % by 32, so one L40 should stay below that. How far is unknown, because launches, copies and waits do not shrink with the card.
- **The processor decides.** With 8 workers as fast as this i7-9700KF, 13 satellites on one L40 are a yes (65 % of real time) and 32 are a no (132 %). 32 would need about 15 such workers. The host's processor is not known.
- More GPUs help only with more channels. Each channel with its own satellites also adds its own path fits.
- Run `sim-cuda bench --profile` there before relying on any of this.

Sources: [NVIDIA L40 datasheet](https://www.pny.com/File%20Library/Company/Support/Product%20Brochures/NVIDIA%20Data%20Center%20GPUs/pny-nvidia-l40-datasheet.pdf), [L40 and L40S compared](https://hmc-tech.com/gpus/nvidia-l40-vs-nvidia-l40s). They give no FP64 rate.

## A regression found by the new tests

The first memory plan reserved the kernel tables for every worker, at the largest oversampling any target could need. 13 satellites with reflection were then refused on the 6 GB card at 16 threads, although the last commit ran them. The plan now counts the shared cache once, one kernel per link for each block in flight, and only the oversampling that the target's band needs (§24.3).

## Tests

- `iqsim-cli/tests/backend.rs`: four scenes with satellites on both GPUs at 1, 2, 7 and 16 threads, split over both GPUs and over CPU and GPUs, replay both ways, the same headroom error; the machine profile from `bench` to `dry-run`, and bad profiles.
- `iqsim-render-cuda/tests/gpu.rs`: random chip windows, chunk lengths, eviction, malformed windows. `iqsim-render/tests/chips.rs`: the CPU side.
- `iqsim-runtime/src/estimate/tests.rs`: one scenario per limiting resource with fixed rates. The suggested change is applied to the counts or the machine and must give a yes. Also the busiest stretch and profile checks.
- `partition.rs`, `pool.rs` and `scene/build.rs`: memory of the tables, fit order, batches.
- **Blessed:** the ten `cli/dry_run_*` text goldens. They only gained the "Real time" section, whose text uses the documented default rates and does not depend on the machine.
- `cargo xtask ci` passed (1049 passed, 9 ignored). `cargo xtask gpu-test` passed on both cards (79 passed, 1 ignored).
- In one earlier full run, `quickstart.rs` step 6 missed its acknowledgement deadline, the known flake in the progress log. It passed alone and in the final CI.

## Deviations and limits

- A stream with a part on the CPU keeps stage 1 on the workers for every part, since the CPU would filter a window again for each path-sample.
- The estimate at the start of `sim run --realtime` surveys at most about 1 s of wall time and adds about that to startup. For 13 satellites it covers the first 0.09 s of signal. `sim dry-run` covers the whole scenario.
- The estimate judges memory bandwidth only through the thread count of the profile (§34.4).

## Dependencies

None added. No new crate edge, schema, resolver or manifest version.

## Open questions

- Halve the path fits, and with which of the two changes? Either one changes the GNSS golden.
- Which processor does the L40 host have? It decides what the host can do in real time.
