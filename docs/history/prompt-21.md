<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 21 — Multi-GPU partitioning and benchmark (2026-12-19)

Machine: as prompt 20 (RHEL 9.8, i7-9700KF, RTX 3060 sm_86 12 GB and GTX 1660 SUPER sm_75 6 GB, driver CUDA 13.4). The 4× T1000 target host was not available. `docs/performance.md` says how to measure it.

**Built** (contracts §24)

- **Devices (`iqsim_render::device`).**
  - `RenderDevice` is the one interface for the CPU backend (`CpuDevice`), a CUDA GPU and a CUDA stream of a GPU. Its methods: `render_resident` (raw sums kept on the device), `render_raw`, `upload`, `finalize_port`, `finalize_receiver`. `DeviceDesc` holds id, kind, physical device, name and reported memory.
  - `Assignment` is parts (device, weight) plus a finalizer (`Host` or `Device(d)`), and it is validated.
  - `split_work` groups paths by emission and balances them greedily by Σ segment length per weight, using exact integer comparison. Each part retains the full tables and the original indices.
  - `reduce_exact` does checked i64 adds. An overflow is an error.
  - `render_assigned` renders the parts concurrently with scoped threads, reduces on the host, and places the sum on the finalizer (uploaded to a device, or kept on the host). A whole stream that its finalizer renders stays resident.
  - The free functions `finalize_port`/`finalize_receiver` finalize wherever the sums are.
  - New `RenderError::Assignment`.
- **Synthetic workloads (`iqsim_render::synthetic`).** These are deterministic dense blocks (whole-block CW, plus 1 in 8 an IQ-file window through the Farrow kernel) and sparse blocks (four short pulses per path). They are valid and stay well inside the headroom proof. `sim bench` and the equivalence harness use them.
- **CUDA (`iqsim-render-cuda`).**
  - `impl RenderDevice for CudaBackend`.
  - `on_stream(i)` gives a device pinned to one CUDA stream, sharing the context, module and caches (id `cuda:N/sI`). `streams()` and `memory()` (`cuMemGetInfo`) are new.
  - `DeviceSums` carries its ordinal. A finalizer refuses another GPU's sums, and the trait path moves them first (`with_local`).
  - `parse_devices` and `open_devices`: `auto` opens every usable GPU and otherwise falls back with the reason; a list opens exactly what it names.
- **Runtime.**
  - **`partition`**:
    - the planner (`PartitionPolicy` auto, channels or split; `FinalizePolicy` owner or host): whole channels first; a split only when no device can carry a channel and the added transfers overload no new resource;
    - load estimates from emitter duty;
    - the memory plan from reported device memory (4 GiB when unknown);
    - per-assignment PCIe transfers;
    - `[[devices]]` declarations;
    - `plan_run`.
  - **Pipeline and scheduler**: `DeviceSet` and `run_with_devices`.
    - Antenna-port blocks are finalized where their sums are, in the parallel compute stage.
    - Receiver blocks are finalized in the ordered stage, through the stream's one `ReceiverChannelState`, on the host or the designated device.
    - The window depth is capped by the memory plan.
  - **`offline`**: `RunBackend` now carries a device list and the two policies.
    - `record` plans the opened devices and refuses a real-time run whose budget, device transfers included, has an error, before anything is opened.
    - Replay plans its own devices.
    - The manifest records devices, assignments and `max_inflight_blocks`.
  - **Dry run**: a "Devices" section and JSON `devices` (plan over the scenario's `[[devices]]`), with the transfers in the budget.
  - **`bench`**: per-device throughput on dense and sparse work (resident, and with download), H2D/D2H copy rates of a block of sums, and margins at 10 and 100 MS/s.
- **Sinks benchmark (`iqsim_io::bench`, written by a Codex subagent and reviewed here).** All four sinks run paced at a given rate over loopback or a temp directory. It reports bytes, ACK bytes and messages, copies, overhead, delivery and margin percentiles, late blocks, the unpaced rate and the consumer's loss count.
- **Scenario and budget.**
  - `[[devices]]` (name `cpu`/`cuda:N`, PCIe `resources`, measured `path_rate`).
  - `[[resources]] via` (a shared root behind a link), with lint rules: name, duplicates, cpu without resources, PCIe-only, positive rate, unknown `via`, `via` cycles.
  - `DeviceTraffic` with `TransferKind` (partition, sums, output, finalize).
  - `budget_with(…, transfers)` charges each transfer and each sink on every resource of its `via` chain (`crossed`).
  - `Budget.partitions` became `transfers`. The dry-run JSON key `partitions` became `transfers`.
- **CLI.**
  - `--backend auto|<list of cpu, cuda, cuda:N>`, `--partition auto|channels|split` and `--finalize owner|host` on run, replay and bench.
  - `sim bench [--out FILE] [--no-sinks] [--block N] [--repeats N] [--sink-blocks N]` prints a summary and writes the JSON report.
  - The default build accepts `cpu`/`auto` only, as before.
- **Docs.** Contracts §24 is new. §8 (device transfers, `via`), §9 (new edge), §23.2 and §23.4 (auto opens every GPU, device finalization scheduled) and the contents list were updated. `docs/performance.md` is new. `schema/scenario.schema.json` was regenerated.

**Tests**

- `iqsim-render/tests/device.rs` (5) and the shared harness `tests/support/hetero.rs`:
  - Three CPU devices with different threads and chunk lengths, across whole, host-finalized, split 2-way and 3-way (unequal weights), split device-finalized, and render-here-finalize-there assignments.
  - Each is compared against an unsplit render and the CPU chain. That covers 4 consecutive blocks of varying length (the last partial), for 4 full receiver chains (noise, coupled LO, IQ, decimation by 3, AGC on and off, a clipping 12-bit ADC, ci16 and cf32) on ideal and perturbed clocks, and antenna ports in ci16 and cf32.
  - Raw sums, output bytes, history bits and clip totals are compared. The harness asserts that the ADC really clipped.
  - Also tested: emissions never split, weight balance, deterministic splits, overflow as an error, malformed assignments, empty partitions.
- `iqsim-render-cuda/tests/multi.rs` (gpu-test): the same harness on two streams of the RTX 3060, the CPU and the GTX 1660 SUPER, with 9 assignments. These include two streams of one GPU, GPU + CPU finalized on the GPU or the host, a CPU sum finalized on a GPU, all devices together, and a second GPU finalizing a sum from all of them. 40 blocks, 1873 clips: all bit-exact.
- `iqsim-runtime/tests/devices.rs`:
  - A 12-block scenario (a full receiver chain, a plain channel and an antenna port; CW and pulsed emitters) split over 2 and 3 CPU devices, or placed by channel, matches the plain run's output, truth and deterministic manifest hashes and replays on the plain CPU.
  - GPU-kind test devices check three cases: the real-time refusal of 76.8 Gb/s of partitions through a 64 Gb/s shared root (before any output), the same run offline matching the CPU, and refusal of a 270 MiB device.
- `iqsim-runtime/tests/dry_run.rs`: a declared-device plan, output transfers of 3.2 Gb/s per 100 MS/s stream, and an undersized root as a real-time error.
- `iqsim-scenario/tests/advise.rs`:
  - The `via` chains through a shared root carry both links and a NIC's VITA traffic, and the root (not the links) overloads.
  - Real time errors and offline warns.
  - Every new lint error has a help line.
- `iqsim-cli/tests/backend.rs`:
  - Bad `--partition`/`--finalize`/lists exit 2.
  - `sim bench` writes a valid CPU report.
  - With the feature, `cpu,cuda:0,cuda:1` under split (host and owner), channels, and `auto` match the CPU hashes and replay on the CPU, and the bench measures every GPU with copy rates.
- Unit tests: planner (8), memory, the bench JSON, the synthetic lists.
- `cargo xtask ci` and `cargo xtask gpu-test` pass. No golden hash changed.
- By hand: the reference scenario's manifest hash `c6815a41…` is identical on `cpu`, `cuda:0`, `auto` (both GPUs, owner finalization), `cpu,cuda:0,cuda:1`, and `cpu,cuda:0,cuda:1 --partition split`.

**Measurements** (this machine, release, `sim bench --repeats 5 --sink-blocks 100`; details in `docs/performance.md`):

| | dense 64 paths | sparse 512 paths | H2D | D2H |
| --- | --- | --- | --- | --- |
| CPU 8 workers | 3.2·10⁸ | 7.9·10⁸ | – | – |
| RTX 3060 | 2.3·10⁹ | 3.9·10¹⁰ | 9.5 GB/s | 5.6 GB/s |
| GTX 1660 SUPER | 1.1·10⁹ | 2.8·10¹⁰ | 2.9 GB/s | 2.0 GB/s |

Sinks at 100 MS/s sc16:

- `zmq_preview` kept up.
- `sigmf` to /tmp, `zmq_framed` over loopback with one ACK per block, and `vita49` over loopback were late on every block: unpaced 268, 233 and 166 MB/s against the 400 MB/s needed.
- At 10 MS/s all four kept up, except 22 late VITA blocks out of 100.

End to end, the sparse reference scenario takes 1.8 s on 8 CPU threads, 2.0 s on `cuda:0`, 2.3 s on `cpu,cuda:0,cuda:1` and 2.6 s on `auto` (both GPUs).

**Deviations**

- **`auto` opens every usable GPU, and not the CPU as well.** The CPU joins only when listed (`--backend cpu,cuda:0,…`). The prompt says a device "can be a GPU or the CPU backend", and this lets you choose. The default keeps CPU workers free for behavior, geometry and sinks.
- **The planner uses declared or default throughput, not live measurement.** `path_rate` comes from `[[devices]]` (copied from `sim bench`), otherwise 3·10⁷ per CPU worker or 10⁹ per GPU. This keeps plans reproducible and the dry run equal to the run. Assignments never change output.
- **The load estimate is duty-based** (always-on 1, pulses and Mode A/C by duty). Placement only needs an ordering and rough sizes. The dry run's path-count estimate is more precise, but it needs geometry that the run's planner does not have before rendering.
- **The dry run plans `auto`/`owner` over the declared devices.** It has no `--partition`/`--finalize` options, and memory is unknown, so it plans at 4 GiB.
- **Device transfers are charged only to resources a `[[devices]]` entry names.** An opened GPU with no declaration adds no PCIe traffic to the budget, and is not reported as unverified. The prompt 18 rule "unknown is unverified" applies to resources, and a device without a declaration has no resource identity.
- **Splitting over CUDA streams of one GPU is supported (`on_stream`) but never planned automatically.** `--backend` names devices, not streams. The streams form is for tests and future batching.
- **Port blocks finalize in the compute stage and receiver blocks in the ordered stage.** A port block has no carried state, so it can finalize as soon as its sums exist. Receiver blocks must go in block order through one state.
- **New internal edge `iqsim-render → iqsim-receiver`** (contracts §9). The device interface finalizes through the one `ReceiverChannelState`. receiver depends only on core, units and contracts, so no cycle can form, and `cargo xtask deps` needed no rule change.
- The sink benchmark's framed pass sends a zero-sample DATA message after each paced group. This forces the sender to process the last payload ACK before the timer stops. Its header and ACK are counted (documented in the module).

**Dependencies**: none new. Cargo.lock gains only the iqsim-render → iqsim-receiver entry.

**Open questions**

- **Sparse scenarios are still slower on GPUs** (above). Each work list is still a synchronous upload, launch and download per (stream, block), and AGC is one device thread. Should `auto` include the CPU and let the planner keep low-load streams there? Or should GPU work be batched per block across streams, which is a larger scheduler change?
- At 100 MS/s, the file sink (/tmp on this machine), the strict framed sink (one ACK per block) and VITA-49 over loopback could not sustain 400 MB/s here. On the target host, should the strict sink allow a deeper ACK window, and should recordings go to a declared fast volume? Measure there first.
- The quickstart step-6 delivery timeout flaked once more during `cargo xtask ci` (see prompt 20). It passed alone 3 of 3 times and in the CI rerun.

## Prompt 21 review fixes (2026-12-19)

Reviewed the findings against 04cef8b. The following changes supersede the original prompt 21 entry where it describes device declarations and benchmark measurements.

**File safety and benchmarks**

- Removed recursive cleanup of the CLI’s PID-based directory. The SigMF recorder exclusively creates its own child under the supplied parent and retries collisions. A regression keeps a prior recording in the colliding child. A separate CLI check pre-created both the old PID directory and the first candidate child with marker files, ran the benchmark and verified both files survived with no extra directories.
- Enforced `MAX_BLOCK_LEN` before workload generation. Synthetic phases now cover the band. Switched the benchmark from SplitMix64 to the project’s Philox streams to honor the repository invariant. For each workload a single golden CPU render checks both resident and host paths on every device. The test suite includes a device returning zeros.
- Timed synchronized H2D and D2H copies using preallocated buffers, outside initialization and verification. Both directions report their channel limits. Sink rates use actual elapsed time and accepted bytes. Preview reports sender rejection separately from framing overhead and consumer loss.
- Repeated the release benchmark on the RTX 3060 and GTX 1660 SUPER with eight CPU workers, five repeats and 100 sink blocks. H2D/D2H were 5.80/4.07 and 2.66/2.86 GB/s respectively. All four sinks met the 10 MS/s deadlines in this run. At 100 MS/s only the preview publisher met its deadlines. See `docs/performance.md` for the measurements.

**Planning, admission and execution**

- Lint and dry-run share declared-device placement and budget diagnostics. The CLI holds a single `PreparedRun` across control and telemetry binding. It checks memory and all transfers before binding, prints aggregate warnings to stderr, and keeps host diagnostics outside the manifest. The offline test checks the named shared root and 1.33× slowdown.
- Charge each transfer once on the union of its PCIe routes. The dry-run JSON uses `budget.transfers[].resources` in place of the singular field. Unknown routes preserve traffic and warn with the device, stream, rate and configuration step. Scenario declarations require canonical ordinals. Editing a declaration changes source and manifest identity while resolved and output hashes stay independent of it.
- The planner returns an error on invalid dimensions and loads. Automatic splits compare overloaded resource names against a complete whole-channel baseline, including later streams in each projection. Pulse duty uses i128 for the duration sum. The resolver rejects the review’s maximum pulse width when computing trajectory coverage, so the boundary test sets it directly on a resolved plan.
- Revised contracts §§8 and 24. The old fixed per-sample estimate omitted variable device buffers. The planner reserves stage-1 windows at maximum upsampling, per-part scratch for concurrent streams sharing each physical GPU, the overlapping ordered receiver stage, and resident sums. It bounds retained CUDA edge tables. A pre-upload check and the dry-run survey compare actual lists, including full arenas, to the reservation. Memory refusal has its own `devices.memory_error` diagnostic. This conservative plan can refuse a workload that would fit with fewer or shared windows. Dynamic work exceeding its reservation fails before that block uploads.
- Split rendering validates the original list before allocation and checks component counts. It assigns whole emissions in first appearance order by current weighted load. The regression checks repeated CW, pulse and continuous segments and the full path multiset. The CLI and runtime share a five-CW plus pulser fixture with both taps, a full receiver chain and a partial final block. Dry-run tests verify exact owners, per-link rates and the shared root. Both new integration crates forbid unsafe code.
- CUDA probing isolates failed ordinals. Direct tests cover same-GPU producer-stream finalization, foreign GPU rejection and migration through the trait. The hardware equivalence run covered 40 blocks with 174 clipped components and six split assignments.

**Dependencies and open questions**

No new dependencies, graph edges, lockfile or golden changes. Regenerated the scenario schema for the corrected identity documentation. The four-card T1000 host still needs its own capacity and sustained real-time measurements.

**Verification**

Both `cargo xtask ci` and `cargo xtask gpu-test` passed, including 3000 randomized work lists on the development GPUs, the multi-device harness, CLI device admission before control binding, and replay on the CPU. No golden files were blessed.
