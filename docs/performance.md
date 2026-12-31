# Performance: benchmarking a multi-GPU host

How to measure a render host with `sim bench`, and what to record. The target host has four NVIDIA L40 cards: Ada, compute capability 8.9, 48 GB each, PCIe 4.0 x16. (Older text says four T1000s, corrected 2026-12-30.) The steps work on any host. Contracts §24 defines what is measured.

Throughput never changes output. A run on any set of devices gives the same bits as the CPU (contracts §24.6). These measurements decide only whether a scenario keeps up in real time.

## 1. Before you start

- Install the package and use `sim-cuda`, the binary with the `cuda` feature (contracts §23.7). The driver must support CUDA 13.0 or later (R580+). No toolkit is needed.
- Leave the host idle: no other GPU jobs, no desktop session on the cards, no background copies to the output disk.
- Set the GPUs to persistence mode so the first context is not slow: `sudo nvidia-smi -pm 1`.
- Check that every card is found and has machine code:

  ```sh
  sim-cuda backend
  ```

  Each L40 should show as `sm_89`. It runs the `sm_86` machine code. A card that is missing or reports no machine code is not used.

## 2. Record the host

Save the output of each command beside the report:

```sh
mkdir -p bench-$(hostname)-$(date +%F) && cd bench-$(hostname)-$(date +%F)
sim-cuda --version          > version.txt
sim-cuda backend --json     > backend.json
lscpu                       > lscpu.txt
free -g                     > memory.txt
nvidia-smi -q               > nvidia-smi.txt
nvidia-smi topo -m          > topology.txt      # which GPUs share a PCIe switch or root
sudo lspci -vv              > lspci.txt         # LnkCap / LnkSta: negotiated width and speed
lspci -tv                   > lspci-tree.txt    # the PCIe tree: shared roots and switches
uname -r                    > kernel.txt
```

Check the negotiated link of each card in `lspci.txt` (`LnkSta`). A card that trained at x4 or at 2.5 GT/s has a fraction of the expected bandwidth, and the report will show it.

## 3. Run the benchmark

```sh
sim-cuda bench --out bench.json | tee bench.txt
```

This measures the CPU and every GPU, one device at a time, and then every software sink at 10 and 100 MS/s. It takes a few minutes. Options:

| Option | Default | Use |
| --- | --- | --- |
| `--backend cpu,cuda:0,…` | `auto` (every GPU) | measure a subset, for example a single card |
| `--threads N` | min(cores, 8) | CPU render workers. Use the value the runs will use |
| `--block N` | 100 000 | samples per block. Use the scenario's block length at its rate |
| `--repeats N` | 10 | timed renders per device and workload. Raise it to 50 on a noisy host |
| `--sink-blocks N` | 500 | blocks per sink run (0.5 s at 1 ms blocks) |
| `--no-sinks` | | skip the sink benchmark |

Run it three times and keep all three reports. Report the median.

### Shared links under load

`sim bench` measures one device at a time. To see whether the cards share a PCIe root or switch, run one benchmark per card at the same time and compare the transfer rates with the single-card run:

```sh
for n in 0 1 2 3; do
  sim-cuda bench --backend cuda:$n --no-sinks --repeats 50 --out concurrent-$n.json > concurrent-$n.txt &
done
wait
```

If the concurrent D2H rates add up to much less than four times the single-card rate, the cards share a link. Declare that link as a `via` root (section 5).

### End-to-end checks

Using the reference scenario or your own:

```sh
sim-cuda dry-run --realtime scenario.toml                                 # device plan and budget
sim-cuda run --offline scenario.toml --out run-cpu --backend cpu
sim-cuda run --offline scenario.toml --out run-gpu                        # auto: every GPU
sim-cuda run --offline scenario.toml --out run-split --partition split    # every stream split
sim-cuda replay run-gpu/run/manifest.json --backend cpu
sim-cuda run --realtime scenario.toml --out run-rt
```

The three offline runs must print the same output hashes. The real-time run must finish without an underrun (exit status 3 is an underrun). Keep each `run/manifest.json`: its `backend` section records the devices, the assignments and the in-flight window that device memory allowed.

## 4. What to record

Put this table in the host's notes, filled in from `bench.json` (medians of three runs):

| Item | Where in `bench.json` | CPU | cuda:0 | cuda:1 | cuda:2 | cuda:3 |
| --- | --- | --- | --- | --- | --- | --- |
| Dense path-samples/s | `devices[i].render[0].path_samples_per_s` | | | | | |
| Dense, with download | `…render[0].path_samples_per_s_with_download` | | | | | |
| Satellite path-samples/s | `…render[2].path_samples_per_s` | | | | | |
| Satellite paths at 100 MS/s | `margins[1].render[2].max_paths` | | | | | |
| Sparse path-samples/s (dense-equivalent) | `…render[1].path_samples_per_s` | | | | | |
| H2D GB/s (one block of sums) | `devices[i].transfer.h2d_bytes_per_s` | – | | | | |
| D2H GB/s | `devices[i].transfer.d2h_bytes_per_s` | – | | | | |
| Concurrent D2H GB/s | `concurrent-N.json` | – | | | | |
| Max dense paths at 10 MS/s | `margins[0].render[0].max_paths` | | | | | |
| Max dense paths at 100 MS/s | `margins[1].render[0].max_paths` | | | | | |
| Max 100 MS/s partitions per link | `margins[1].transfer.max_partition_channels` | – | | | | |
| Max 100 MS/s finalizations per link | `margins[1].transfer.max_finalize_channels` | – | | | | |
| Reported memory | `devices[i].memory_bytes` | – | | | | |

For each sink, at 10 and 100 MS/s (`sinks[]`), record:

- the actual paced rate (`sent_bytes_per_s`), sent bytes, ACK bytes, rejected payload (`sender_rejected_bytes`) and overhead fraction of accepted payload
- the delivery margin at p50 and p99 (`margin_ns`);
- the late blocks;
- the unpaced rate;
- the consumer's loss count.

Delivery margin is the block period minus the time from dispatch to completion: 1 ms per block in this benchmark. A negative p99, or any late block, means the sink cannot sustain that rate on this host. `consumer_lost` above zero on `vita49` or `zmq_preview` means datagrams or messages were dropped. Those sinks are best effort by design (contracts §7).

Also record:

- whether the three offline runs and the replay matched;
- the real-time run's result;
- the `max_inflight_blocks` from its manifest;
- anything unusual: a link trained below x16, thermal throttling in `nvidia-smi -q` ("Clocks Event Reasons"), or a large spread between repeats.

## 5. Feed the measurements back into scenarios

The planner and the budget use declared numbers, never live measurements, so a run's checks are reproducible. Copy the medians into the scenario:

```toml
# One PCIe root behind all four cards (if section 3 showed they share it):
[[resources]]
name = "cpu_root"
kind = "pcie"
capacity = "12 GB/s"          # the measured aggregate, not the slot's nominal rate

[[resources]]
name = "gpu0_link"
kind = "pcie"
capacity = "12 GB/s"          # slower of the two measured directions
via = "cpu_root"
# … gpu1_link to gpu3_link alike

[[devices]]
name = "cuda:0"
resources = ["gpu0_link"]
path_rate = 9.0e8             # dense path_samples_per_s from bench.json
# … cuda:1 to cuda:3 alike

[[devices]]
name = "cpu"
path_rate = 2.4e8             # the CPU's dense figure at the run's --threads

# A NIC on the same root carries the strict and VITA-49 sinks:
[[resources]]
name = "data_nic"
kind = "nic"
capacity = "10 Gb/s"          # iperf3 between this host and the consumer
via = "cpu_root"
```

Then `sim-cuda dry-run --realtime scenario.toml` shows how the planner places each stream, the transfers on every link and root, and whether real-time pacing fits. `sim-cuda run --realtime` refuses a scenario whose budget fails before it opens anything (contracts §24.4). Measure NICs with `iperf3` and disks with `fio` (contracts §8). `sim bench` measures only the GPUs' links and the sinks' software path.

## 6. Will a scenario keep up?

```sh
sim-cuda bench --no-sinks --repeats 1 --profile machine.json            # about half a minute, on an idle host
sim-cuda dry-run --profile machine.json --backend cuda:0 --threads 8 scenario.toml
```

`machine.json` is a machine profile: how long each unit of work takes on this processor and on every GPU that `--backend` opens (contracts §34). Keep it with the host's notes and measure again after a change of hardware, driver or `sim` version. It belongs to the machine and never goes into a scenario. `dry-run` opens no GPU, so you can ask about a host from another computer with that host's profile.

An answer looks like this:

```text
Real time (with the measured machine profile; contracts §34)
  No: 1.32 times too slow. The 8 threads need 132 % of real time, 87 % of that for path fits.
  To add a second GPU like the first would not help.
  Any one of these is enough:
    - reduce the satellites in view from 30 to 16
    - use 15 threads, which needs a processor with 15 cores (8 here)
```

- **Loads** are the time each resource needs as a share of real time: on average, and in the busiest stretch that the latency budget cannot absorb. The largest one decides. Yes is at most 75 %, marginal at most 100 %.
- **One thing at a time.** Four loads do not shrink with more threads, because they handle one block after the other: the slowest link's path fits, reading sources, the ordered stage and delivery to the sinks.
- **Accuracy.** On the development machine the predicted time was between 0.80 and 1.21 times the measured one in 60 cases. Other programs on the host, thermal throttling and an undeclared shared PCIe root are not in the model.
- **Without a profile** the rates are those of the development machine (i7-9700KF, RTX 3060). Do not rely on them for the target host.
- The estimate only warns. The planner still places streams by `path_rate`, and the budget still refuses what it refused before.

## 7. Reading the numbers

- **Render margin** at a rate is `1 − rate × paths / measured`. 0.25 means a quarter of the device is idle. Below 0 it cannot keep up with that many paths, and the planner (which fills devices to 80 %) spreads the streams or splits a channel.
- **Sparse versus dense.** Sparse blocks report dense-equivalent path-samples: block samples × paths, though most of each block is skipped. Use the dense figure for `path_rate` for a mixed load. For sampled carriers use the satellite figure. Pulsed scenarios get the sparse figure's headroom on top.
- **With download** includes copying the raw sums to the host: the cost of a partition or of host finalization. A whole channel finalized on its GPU pays only for its output.
- **Transfers.** A 100 MS/s partition returns 1.6 GB/s and a 100 MS/s sc16 output 400 MB/s (contracts §24.4). `max_partition_channels` is how many 100 MS/s partitions one link carries. `max_finalize_channels` gives the reverse limit for uploads. These are synchronized copies between reusable buffers. Use the slower measured direction for a shared capacity setting. On a shared root, divide the concurrent figure among the cards.
- **Memory.** Every GPU keeps 256 MiB in reserve, then 15 % headroom. The planner charges concurrent partitions, IQ source windows, work-list data, overlapping receiver scratch and 16 B per resident sample. Check `devices.memory_error` and `devices.max_inflight_blocks` in the dry-run JSON (contracts §24.3).

## Example: development machine (not the target)

Measured 2026-12-19 with a release build, `--repeats 5 --sink-blocks 100`, on the development machine: RTX 3060 (sm_86, 12 GB) and GTX 1660 SUPER (sm_75, 6 GB), driver CUDA 13.4, 8 CPU workers. One run only, so a rough indication:

| Device | Dense (64 paths) | Sparse (512 paths) | H2D | D2H | Dense margin at 10 / 100 MS/s |
| --- | --- | --- | --- | --- | --- |
| CPU (8 workers) | 3.02·10⁸ | 6.82·10⁸ | – | – | −112 % / −2022 % |
| RTX 3060 | 1.54·10⁹ | 3.63·10¹⁰ | 5.80 GB/s | 4.07 GB/s | +58 % / −316 % |
| GTX 1660 SUPER | 8.26·10⁸ | 2.88·10¹⁰ | 2.66 GB/s | 2.86 GB/s | +22 % / −675 % |

The review rerun used the full-band Philox workloads. All four sinks had zero late blocks at 10 MS/s. At 100 MS/s sc16 the offered payload was 400 MB/s. The paced column includes application framing and uses actual elapsed time. Preview measures publisher handoff and does not guarantee subscriber delivery.

| Sink | Paced sent MB/s | Unpaced payload MB/s | Median margin (ms) | Late blocks out of 100 |
| --- | ---: | ---: | ---: | ---: |
| SigMF | 212 | 264 | −0.516 | 100 |
| Framed ZMQ | 110 | 224 | −2.693 | 100 |
| VITA-49 | 171 | 156 | −1.364 | 100 |
| Preview | 404 | 2604 | +0.914 | 0 |

An L40 has about 7 times the FP32 rate and 2.4 times the memory bandwidth of the RTX 3060. Launches and copies do not shrink with the card, so measure it rather than assume.

## Satellite workload (prompt 27)

`sim-cuda bench --no-sinks --block 100000 --repeats 10 --out bench.json` includes a `satellite` row on every device. Use the `workload` field to select it. All 64 paths run the six-tap Farrow kernel on independent, precomputed windows, with one window sample per output sample. Each work list includes about 51.2 MB of sample data. The timed render includes work-list upload. The second rate includes raw-sum download as well. Neither includes SGP4, relay CPU work, stage-1 window generation, receiver processing or sink delivery.

| Development host, 2026-12-21 | Million path-samples/s | Including download | Equivalent paths at 100 MS/s |
| --- | ---: | ---: | ---: |
| CPU, 8 workers | 173.9 | 174.0 | 1.74 |
| RTX 3060 | 529.1 | 523.3 | 5.29 |
| GTX 1660 SUPER | 255.1 | 253.0 | 2.55 |

These figures come from one release run. Device results matched the CPU raw sums before timing. Equivalent paths divide throughput by 10⁸ and assume linear scaling from 64 paths. The plan's 10–20 B per path-sample at 864 GB/s gives a 43–86 billion path-sample/s device-memory ceiling for an L40. The upload alone would need 51.2 GB/s at 64 paths and 100 MS/s with this layout, more than PCIe 4.0 x16 carries in one direction. Both development devices fell short of the plan's few dozen carriers per card. Increasing device memory bandwidth alone cannot remove host transfer costs.

On the target host, collect the median of three runs for each card, then use the concurrent measurement in §3 to quantify contention. Compare each rate and the concurrent sum with the plan. Record actual PCIe widths and link speeds. Measure the full scenario separately with the intended sources, receiver and sinks. The T1000 host was unavailable for prompt 27.

## GPS constellation (prompt 30b)

`examples/gnss_static.toml` (13 satellites, one 4 MS/s channel), seconds of wall time per second of signal without startup. Development machine, 8 threads, 2026-12-30:

| Satellites | CPU | RTX 3060 | GTX 1660 SUPER |
| ---: | ---: | ---: | ---: |
| 4 | 0.50 | 0.29 | 0.29 |
| 8 | 0.92 | 0.38 | 0.39 |
| 13 | 1.58 | 0.69 | 0.71 |
| 32 (30 in view, receiver above the constellation) | 3.57 | 1.25 | 1.26 |

On a GPU the path fits on the processor are the limit, so a faster card does not help. A paced run of 60 s with 13 satellites had no underrun on either card.
