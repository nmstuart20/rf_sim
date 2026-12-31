# Prompt 31: GNSS-SDR physics validation campaign (2026-12-31)

`cargo xtask validate gnss` renders scenarios, lets GNSS-SDR receive them and compares its measurements with truth. [docs/validation.md](../validation.md) describes the harness, the cases and the limits. The user approved the cases, the limits, truth schema 8 and running case 6 on this machine with about ten satellites (2026-12-30).

**Result: every case passes, after the user narrowed what three limits cover.** The first scoring missed these three; see "Follow-up". All scores are in [docs/validation.md](../validation.md#results), measured on 2026-12-31 with GNSS-SDR 0.0.22.git-next-e39b75c85 on the development machine (i7-9700KF, RTX 3060, GTX 1660 SUPER). The harness passes its own check with gps-sdr-sim. The hour of live reception and determinism passed. Missed at first:

| Limit | Measured | Cause |
|---|---|---|
| Static, Doppler RMS ≤ 3 Hz | 4.07 Hz, G15 only | It sets, from 2.1° to 0.3° of elevation, at 38 dB-Hz |
| Antenna on top, C/N0 within 1 dB | 2.34 dB, G30 only | GNSS-SDR held a false lock 500.0 Hz beside the signal for 20 s after acquiring it again. Four more decodes of the same recording did not (worst 0.44 dB) |
| Antenna on top, lock lost within 2 s of the prediction | Two losses without a prediction, G12 only | It was acquired below the 33 dB-Hz limit and dropped after GNSS-SDR's 6 s without a lock test |

## What was built

- **Truth schema 8** (§33.8), only with `[gnss]`: the antenna's track with the oscillator error, and each satellite's level, gain, elevation and blockage over time. No sample changed. Files: `crates/iqsim-runtime/src/gnss.rs`, `offline.rs`.
- **Campaign**: `xtask/src/gnss/campaign.rs` holds the limits, renders, decodes, compares and writes `report.json`. `--smoke` (prompt 30) is unchanged. `mod.rs` holds what both share.
- **Scorer**: `tests/tools/src/gnss/` and `examples/gnss_score.rs`. It imports no iqsim crate. It has its own readers (RINEX observations, `pvt.dat`, tracking dumps, truth) and its own orbit, clock, Earth rotation, Klobuchar, IONEX, Saastamoinen and tracking-noise formulas.
- **Configurations and scenarios**: `tests/gnss-sdr/`. The ionosphere map of case 2c is made up by `make_ionosphere.py`.
- **Kernels before pacing** (§19.2), a defect that the live case found; see below.
- `[profile.dev.package.sha2] opt-level = 2`, so that xtask hashes 10 GB recordings in seconds. No new dependency and no new crate edge.

## A simulator defect that the campaign found

The first live runs underran after 130 to 138 s, always when the aircraft banked to 60°. A resampling kernel is keyed by its Doppler in steps of 24 Hz. The turn changes a satellite's Doppler by up to 89 Hz/s, so nine satellites needed new kernels many times a second, and each takes 47 ms in the median (140 ms at most) to build. In that stretch even an offline run took 14 s for 10 s of signal. A latency budget of 500 ms instead of 100 ms gained 8 s.

A paced run now builds the kernels of its first 2 s before it starts, and one more thread stays up to 10 s ahead of delivery (`crates/iqsim-runtime/src/pipeline/ahead.rs`). Kernels depend only on their key, so no sample changes. Test: `kernels_are_ready_before_the_blocks_of_a_turn`. With it, 5 minutes and then the full hour ran without an underrun. In the hour the least delivery margin was 37.7 of about 50 ms, over 3.6 million blocks.

A first version built the kernels of the whole run before it started. Codex found that a long run would then have kept a network consumer waiting past its 10 s timeout and held an unbounded amount of memory. It was replaced before any result here was measured.

Not covered: edge tables of pulses, reflected paths, relay inputs, an operator's later changes, and `sim dry-run`, whose estimate reads the first part of a run and does not count kernels.

## Deviations and choices

- **Pseudorange mean** is each satellite's average after the average over all satellites was removed from each epoch. That average is weighted by the predicted noise. What it hides is checked separately (common Doppler, common slips).
- **Observations every 20 ms** where Doppler and noise are scored, because one value a second cannot settle a mean of 0.05 Hz.
- **C/N0 needs self-interference.** GNSS-SDR first seemed to read 1 dB low. The prediction was incomplete: every other satellite's C/A code adds 2/(3·1.023 MHz) of its power to the noise density. With it the absolute C/N0 agrees to a few hundredths of a dB in the median, and no offset is fitted.
- **Lock limits of `antennas.conf`**: GNSS-SDR's estimator reads about 31 dB-Hz on noise, so its default limit of 25 never drops a satellite. The file sets 33 dB-Hz and loosens the carrier test, so that the level decides.
- **The patch underneath** hears too few satellites for a position. It is scored by the tracking dump.
- **One missing epoch is no lost satellite.** GNSS-SDR leaves out one 20 ms epoch for every satellite when one sinks through its elevation mask; carrier phase is continuous through it.
- **The timestamp test** renders both runs at the same length. The last block of a run is fitted to trajectories that end just after it, so the first minute of a longer run can differ by one LSB in its last millisecond.
- **Lock in the live case** is also checked by counting samples: GNSS-SDR copies what it receives into a pipe.

## Checks

With the final code: `cargo xtask ci` passed (1081 passed, 9 ignored), `cargo xtask gpu-test` passed on both GPUs (79 passed, 1 ignored), and `cargo xtask validate gnss --smoke` decoded all 13 satellites. The full campaign was not repeated after the follow-up; its static and antenna cases were. No golden changed.

## Review

`agy` contributed to the first version of the scorer until its quota ran out. Codex reviewed the whole diff: 4 P1, 10 P2 and 8 P3 findings. Fixed: all but the following.

- The common term is weighted (P2): documented instead.
- `link_track` does not follow an operator's live changes (P2): documented in §33.8 and listed as deferred.
- The scorer picks the ephemeris by receive time, not transmit time (P3): no data set changes inside any case.
- The oscillator error is read at the next sample (P3): wrong by at most one sample times the clock error.
- Determinism recordings are deleted even with `--keep` (P3): on purpose, they share one directory.

A second Codex review covered only the kernels before pacing: 2 P1, 3 P2 and 2 P3 findings, all against the first version. The thread that replaced it settles all of them; relay inputs and the other gaps are documented in §19.2.

## Open

- **Case 6 on the target host** (four L40s) and with all satellites is still to do.

## Follow-up: narrower limits and a scorer gap (2026-12-31)

The user agreed to apply the Doppler RMS limit above 5° only, C/N0 only after bit synchronisation, and lock losses not to satellites acquired below the limit. The last still failed five of ten decodes, so the user also agreed to ignore losses of satellites whose data bits were never found; all ten then pass. All of it is in the scorer and `campaign.rs`, with tests.

**The gap.** In one decode the scorer left out 35 s of good tracking of G30. It told signal from noise by the mean of the carrier lock test over an arc's records. GNSS-SDR writes a record per 1 ms until it finds the data bits and per 20 ms after, so a few seconds of noise before the signal outweighed a minute of it. In an older decode 62 s of G30 underneath scored 0.36 per record, below the limit of 0.40, but 0.86 over time. The first campaign had lost G06 underneath in the same way. Now the best second of an arc decides, and the noise before it is cut off. Over four decodes 1991 arcs of noise reached 0.24 and the weakest satellite 0.42. Test: `noise_before_the_signal_hides_neither_it_nor_its_start`.

**A second fault**, seen while checking: a C/N0 step was compared with a mean over 4 s even when only the last moments of it had been measured. Now the values must span the window.

**What the gap had hidden**: satellites underneath that are acquired just before a predicted loss and dropped 2.3 to 4.2 s after it. See [validation.md](../validation.md#what-the-first-scores-led-to).
