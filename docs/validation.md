# Validation against GNSS-SDR

`cargo xtask validate gnss` uses GNSS-SDR, a GPS receiver written by others, to check the simulated GPS constellation (contracts §33). It renders a scenario, lets GNSS-SDR receive the samples, and compares what it measured with the scenario's truth. It is not part of `cargo xtask ci`.

```
cargo xtask validate gnss                    # every case, about three hours with a GPU
cargo xtask validate gnss --case static      # one case; repeat --case for more
cargo xtask validate gnss --keep             # keep the recordings and reuse them next time
cargo xtask validate gnss --smoke            # only: does it decode every satellite? (contracts §33.9)
```

Cases: `self-test`, `static`, `atmosphere`, `motion`, `clock`, `antennas`, `live`, `determinism`. Scores, checks and logs go to `target/validate-gnss/cases/`; `report.json` there holds every number. A recording takes 9.6 GB per 10 minutes and is deleted once it is scored, unless `--keep` is given.

## What it needs

- **podman and the pinned image**, 2.4 GB: `podman pull docker.io/carlesfernandez/docker-gnsssdr@sha256:8d4cd6e0443625f1ddbf62d5b243956819941f37506af71e6c6edc4f8cd58c70` (GNSS-SDR 0.0.22.git-next-e39b75c85). Without them the command says so and succeeds. GNSS-SDR is GPL-3.0: it only ever runs as a separate program, in a container without network access. Nothing of it is linked, copied or shipped.
- **gps-sdr-sim**, optional, for the self-test: in `PATH` or named by `GPS_SDR_SIM`. Without it that case is skipped.
- A CUDA build is used when nvcc is found.

## How it works

1. `sim run` renders a scenario of `tests/gnss-sdr/cases/` to SigMF. The truth export (schema 8) holds the antenna's track, the clock error and every satellite's level over time.
2. GNSS-SDR reads the data file, or the live ZMQ preview, with a configuration of `tests/gnss-sdr/`.
3. The scorer `gnss_score` in `tests/tools` compares GNSS-SDR's files with truth. It imports no iqsim crate: it has its own reader of the navigation file and its own orbit, clock, Earth rotation, ionosphere, troposphere and tracking-noise formulas.
4. `xtask/src/gnss/campaign.rs` holds the limits and compares the scores with them.

| Configuration | Used by | Differences |
|---|---|---|
| `uncorrected.conf` | self-test, static, atmosphere (2b), motion, clock | `PVT.iono_model=OFF`, `PVT.trop_model=OFF` |
| `corrected.conf` | atmosphere (2a, 2c) | `Broadcast` and `Saastamoinen` |
| `antennas.conf` | antennas | Drops a satellite below 33 dB-Hz; records the tracking channels |
| `live.conf` | live | `ZMQ_Signal_Source`, 12 channels |

Every key was checked against the source of the pinned version. Six of its habits matter:

- `PVT.elevation_mask` defaults to 15°. All configurations use 5°.
- `early_late_space_chips=0.5` is the distance from prompt to early, so early and late are 1 chip apart.
- Its C/N0 estimate reads about 31 dB-Hz on noise alone. The default limit of 25 dB-Hz therefore never drops a satellite; the carrier lock test does, after 5 s. This is why `antennas.conf` sets its own limits.
- It does not test for lock during the first 6 s after it acquires a satellite.
- It can lock 500 Hz beside the true Doppler for a while after an acquisition. At that offset the phase turns by half a cycle in each 1 ms integration, which a Costas loop cannot see. The prompt correlator loses 3.92 dB, so C/N0 reads 4 dB low until the receiver finds no data bits and corrects itself. Which acquisitions do this varies between decodes of one recording, because GNSS-SDR's threads are not synchronised.
- `ZMQ_Signal_Source` never ends by itself. The harness stops it with SIGINT, after which it writes its files.

### What the scorer reads

- **RINEX 3.02 observations** (`GSDR*.??O`): pseudorange, carrier phase, Doppler, C/N0 and the receiver clock offset. `uncorrected.conf` and `corrected.conf` write them every 20 ms, because a Doppler mean cannot be measured to 0.05 Hz from one noisy value a second. The other two write one a second.
- **The PVT dump** (`pvt.dat`), at the same 20 ms or ten times a second, chosen as the machine-readable form of the solution: packed little-endian records of 188 bytes, listed in `tests/tools/src/gnss/pvt.rs`.
- **The log and the console output**, for the clock-drift estimate (`RX clock drift`), which is in no file. The console gives the times that belong to the log's values.
- **The tracking dump** (`tracking_*.dat`), for the antennas case only: 112 bytes per record, listed in `tests/tools/src/gnss/dump.rs`.

### Terms

- **Pseudorange error of a satellite**: its average over the run, after the average over all satellites was removed from each epoch. That average is the receiver clock's error, which every satellite shares.
- **Common error**: what that average hides. Doppler and carrier phase common to all satellites are compared with the true oscillator, so a slip or an offset of the whole receiver shows. The average of the satellites is weighted by their predicted noise.
- **Predicted C/N0**: the truth-logged level over the receiver's noise density, to which every other satellite adds 2/(3·1.023 MHz) of its own power. With 12 others near 45 dB-Hz that self-interference costs about 1 dB. It is compared as it stands, without a fitted offset.
- **Coverage**: the share of the time in which a satellite was measured, of the time in which it stood above 5° at 38 dB-Hz or more, leaving out its first 60 s.
- **Predicted noise**: the usual formula for an early-minus-late code loop, from the measured C/N0, the loop bandwidth (2 Hz), the integration time (1 ms) and the correlator spacing (1 chip).
- **Lost satellite**: one that is missing for more than 0.1 s. When a satellite sinks through its elevation mask, GNSS-SDR leaves out one epoch of 20 ms for all satellites and keeps tracking them (seen at 361.8 s of the static and clock cases, again in a second decode). The slip check covers such holes. A satellite that is lost below 5° of elevation, the receiver's own mask, has set and counts as no fault.
- **Position mean**: how far the average fix lies from truth, in three dimensions where the limit names no direction. Single fixes scatter more; the 95 % limits cover that.

## Cases and limits

The limits were proposed and approved before the first run (2026-12-30). What three of them cover was narrowed after it, see [below](#what-the-first-scores-led-to).

| Case | Scenario | Limits |
|---|---|---|
| 0 `self-test` | A 5 min gps-sdr-sim capture, scored in the same way | Pseudorange mean ≤ 1 m; position mean ≤ 2 m |
| 1 `static` | `static`: Boulder, 10 min, no atmosphere | Pseudorange mean ≤ 0.5 m and RMS ≤ 1.5 times the predicted noise; carrier SD ≤ 0.03 cycles, no slips; Doppler mean ≤ 0.05 Hz, and RMS ≤ 3 Hz above 5° of elevation; position mean ≤ 0.5 m horizontal, 1 m vertical |
| 2a `atmosphere` | `klobuchar`: Athens, 10 min, with the models GNSS-SDR corrects for; corrections on | As case 1 |
| 2b `atmosphere` | The same recording, corrections off | Each satellite's excess within 0.3 m of truth; position bias within 0.5 m horizontal and 1 m vertical of a least-squares prediction |
| 2c `atmosphere` | `ionex`: an invented ionosphere map, broadcast Klobuchar | Each residual within 0.3 m of the difference between the models |
| 2d `atmosphere` | The recordings of 2a and 2c | Code minus carrier changes within 0.5 m of 2·ΔI |
| 3 `motion` | `car` and `aircraft`, 5 min each | Position mean ≤ 1 m; 95 % within 5 m horizontal and 8 m vertical; velocity RMS ≤ 1 m/s per axis; carrier SD ≤ 0.05 cycles; no slips, no lost lock |
| 4 `clock` | `clock`: 2 ppm fast, gaining 1 ppm in 10 min; then a timestamp offset alone | Drift estimate within 0.01 ppm; samples byte-identical |
| 5 `antennas` | `antennas`: patches on top of and under a turning aircraft, a shading plate, a 10 m lever arm, 5 min | C/N0 within 1 dB of the predicted level, steps included, once the data bits are found; lock lost within 2 s of the prediction, for satellites whose data bits were found and that were not acquired below the receiver's limit; position within 1 m of the phase centre |
| 6 `live` | `aircraft` twelve times over, 1 h, over ZMQ in real time | No underruns, drops, lost blocks or lost lock; the limits of case 3 |
| 7 `determinism` | The 10 min of case 1 on the CPU and every GPU; 60 s at 1, 3 and 8 threads | Identical hashes |

Two runs are only compared when they last equally long. The last block of a run is fitted to trajectories that end just after it, so the first 60 s of a 10 min run and a 60 s run can differ by one LSB in a few samples of the last millisecond.

Beside these limits every case must be complete, so that a receiver that heard little cannot pass: the first fix within 90 s, no hole in the fixes above 0.5 s, the last fix within 1 s of the end, every satellite that had to be tracked present with a coverage of 0.98, no slip common to all satellites and a common Doppler error of at most 0.05 Hz. The drift case also requires the drift to run from 2 to 3 ppm.

In the live case GNSS-SDR copies every sample that reaches it into a pipe, where the harness counts them. A gap on the subscriber's side is a missing sample.

`tests/gnss-sdr/ionosphere.ionex` is made by `make_ionosphere.py` and is no measurement.

## Results

2026-12-31, GNSS-SDR 0.0.22.git-next-e39b75c85 in the pinned image. Host: RHEL 9.8, i7-9700KF (8 threads), 31 GB, RTX 3060 and GTX 1660 SUPER, driver 615.71.09. Every limit is met, three of them after [what they cover was narrowed](#what-the-first-scores-led-to). The static and antenna scores are from the corrected scorer, the antenna ones the worst of ten decodes. The full campaign took 3 h 11 min.

| Case | Measured (limit) |
|---|---|
| 0 self-test | Pseudorange mean 0.52 m (1); position mean 0.16 m (2) |
| 1 static | Pseudorange mean 0.11 m (0.5), RMS 1.07 times the predicted noise (1.5); carrier SD 0.017 cycles (0.03), no slips; Doppler mean 0.026 Hz (0.05), RMS 2.67 Hz above 5° (3); position mean 0.06 m horizontal (0.5), 0.05 m vertical (1) |
| 2a corrected | Pseudorange mean 0.08 m, RMS ratio 1.01; carrier SD 0.014 cycles, no slips; Doppler mean 0.025 Hz, RMS 2.49 Hz; position mean 0.02 m horizontal, 0.07 m vertical (limits of case 1) |
| 2b uncorrected | Excess within 0.08 m (0.3); position bias within 0.04 m horizontal (0.5), 0.08 m vertical (1) |
| 2c IONEX | Residual within 0.05 m (0.3); position bias within 0.02 m horizontal, 0.01 m vertical |
| 2d code minus carrier | 0.31 m and 0.40 m (0.5) |
| 3 car | Position mean 0.13 m (1); 95 % 4.04 m horizontal (5), 5.65 m vertical (8); velocity RMS 0.63 m/s (1); carrier SD 0.006 cycles (0.05); no slips, no lost lock |
| 3 aircraft | Position mean 0.05 m; 95 % 4.29 m and 5.96 m; velocity RMS 0.63 m/s; carrier SD 0.006 cycles; no slips, no lost lock |
| 4 clock | Drift estimate within 0.0036 ppm (0.01); samples identical with a timestamp offset |
| 5 antenna on top | C/N0 within 0.55 dB of the prediction (1); steps within 0.70 dB (1); lock lost 0.27 to 0.62 s after the prediction (2); position mean 0.29 m (1); 11.9 m from the other antenna |
| 5 antenna underneath | C/N0 within 0.20 dB; lock lost 0.30 to 0.58 s after the prediction |
| 6 live, 1 h, 9 satellites | No underrun, drop or lost block; 14 400 000 000 samples sent and received; position mean 0.02 m; 95 % 3.81 m and 5.93 m; velocity RMS 0.64 m/s; carrier SD 0.031 cycles (0.05); no slips, no lost lock; least delivery margin 37.7 of about 50 ms |
| 7 determinism | 10 min identical on the CPU and both GPUs; 60 s identical at 1, 3 and 8 threads |

### What the first scores led to

The first full scoring missed three limits. The user then agreed to narrow what they cover (2026-12-31). No number was changed.

1. **Doppler RMS counts above 5° of elevation.** Only G15 had missed it, with 4.07 Hz while it sank from 2.1° to 0.3°. Above 5° the worst is 2.67 Hz.
2. **C/N0 counts once GNSS-SDR has found the data bits.** G30 had read 2.34 dB low from 264 to 284.5 s, in the 500 Hz false lock described above. The samples hold the signal at its true Doppler: a separate correlator found it there at 270, 275 and 280 s, and over 4 ms, where a 500 Hz error can no longer hide, at least 22 dB less beside it. `unsynced_s` in the score shows how long each satellite was tracked without data bits.
3. **A lost lock counts once GNSS-SDR had found the data bits**, and not for a satellite that already stood below 33 dB-Hz when it was acquired and never 1 dB above that. A predicted loss must come if the satellite was held with its data bits.

The third rule covers three habits of the receiver, which differ from decode to decode:

- G12 on top stands at 32.2 to 32.4 dB-Hz at the start. GNSS-SDR acquires it now and then and drops it after its 6 s without a lock test.
- A satellite acquired while it hovers at the limit, or just before a predicted loss, is also dropped only after the 6 s: G12 on top at 33.06 dB-Hz (232 to 239 s), G06 and G12 underneath, 2.3 to 4.2 s after the prediction.
- Once, G13 on top was dropped after 16 s at 45 dB-Hz. That stretch had no data bits, which suggests a false lock, but its dump was not kept. The separate correlator found the signal strong and at a steady Doppler from 259 to 277 s, across the drop at 275.2 s.

Ten kept decodes, five per antenna, pass with these rules (two are of an earlier render of the same scenario). Each still counts 16 to 18 losses, 0.27 to 0.62 s after their predictions. What the check no longer sees is a satellite dropped before its data bits are found; `unsynced_s` shows such time but has no limit.

Not measured: the live case on the target host.
