# Prompt 30: GPS L1 C/A constellation (2026-12-30)

A `[gnss]` section transmits every GPS satellite of a broadcast navigation file, with the orbits, clocks and message that file describes. Contracts §33, design text in `project_plan.md` ("GNSS constellation"). The user approved the design before implementation.

## What was built

- **Orbit and file reader** (`iqsim_geo::gnss`): RINEX 2.10/2.11 and 3.02–3.05 navigation files, quantised message integers, the IS-GPS-200N user algorithm with exact velocity and acceleration, `BroadcastOrbit` with data-set changes as trajectory knots.
- **Signal** (`iqsim_waveform::gps_l1ca`): C/A codes, LNAV encoder with parity and all 25 pages, a ±1 chip source. `ResampleKernel::build_chips` adds the rectangular chip and the satellite's band limit to the existing resampler. Oversampling limit 32 → 256.
- **Power** (`iqsim_antenna::Isoflux`): constant received power over the Earth's disc.
- **Runtime** (`iqsim_runtime::gnss`, `geometry/visibility.rs`): expansion of the constellation, transmit clock, extra clock errors, horizon and elevation mask, truth schema 7, `gnss_navigation` asset, resolver 19.
- **Block independence** (`geometry.rs::fit_on_grid`, `BlockPoly::tail`): satellite paths are fitted on an absolute grid.
- **Library and examples:** `library/receivers/gnss_l1.toml`, [`examples/gnss_static.toml`](../../examples/gnss_static.toml), [navigation files with provenance](../../examples/gnss/README.md).
- **Independent checks:** Python reference in `tests/reference/gnss_reference.py`, a GPS receiver in `tests/tools/src/gnss` and `cargo xtask validate gnss --smoke`.

## User decisions

1. 4 MS/s for the receiver profile, not 4.092 MS/s.
2. A new ephemeris causes a small declared step in position and carrier phase. The example avoids one.
3. The oversampling limit rises to 256. Existing scenarios keep their bits.
4. Truth schema 7 only with `[gnss]`.
5. Example data: a trimmed, labelled NOAA file for 28 June 2024.
6. GNSS-SDR runs from its public container, pinned by digest.

## Tests and measurements

| Check | Result |
| --- | --- |
| 648 orbits and clocks against Python (50-digit) | position 0.13 µm (limit 1 mm), velocity 1.3·10⁻¹¹ m/s, clock 1.1·10⁻¹⁹ s |
| 102 LNAV subframes against Python, week change included | equal, word for word |
| C/A codes, PRN 1 to 32 | equal to Table 3-Ia |
| Acquisition of all 32 PRNs in 100 ms | exactly the 13 visible satellites; worst 0.016 chips and 0.77 Hz |
| Tracking and decoding 20 s of G17 | ephemeris bit-exact, subframe times within 1 µs, C/N0 47.4 dB-Hz (link budget 48.0) |
| Threads 1 and 7; blocks of 0.25, 1, 3 and 20 ms | identical samples |
| Aircraft in a turn, atmosphere, eight satellites changing ephemeris; four block lengths | identical samples |
| Elevation mask crossed during a run | on and off at the stated second |
| Changed RINEX digit; bundle without the originals | replay rejected; bundle replays |
| CPU, RTX 3060, GTX 1660 SUPER | identical |
| GNSS-SDR 0.0.22.git-next-e39b75c85, 45 s | 13 of 13 visible satellites decoded; first fix 40.000°, −105.250°, 1649.9 m (true 1650 m) |

**Goldens:** one new, `runtime/gnss_three_satellites`. No existing golden changed.

**Render cost** (i7-9700KF, release, 1 ms blocks, 4 MS/s): 1.0 s of CPU per satellite and second of signal, the same for 1, 4 and 12 satellites. It is spent on the control thread, so `--threads` and a GPU do not help (four satellites: 4.0 s on the CPU and on the RTX 3060). Of 90 stack samples of that thread, about 46 % were in the path fits and 50 % in stage 1 of the resampler and the copy of its output. Stage 1 also computes 65.5 million points per second of signal, of which stage 2 reads at most 24 million (6 per output sample). A receiver of more than one satellite does not run in real time.

## Findings during the work

- The first kernel build took 4 s and rendering ran 53 times slower than real time for 13 satellites. Factoring the rotations, transposing the taps and summing chips eight at a time brought these to under 1 s and about 13 times.
- Fits made block by block change about 0.06 % of the samples by 1 LSB when the block length changes. This is so for every moving path in the simulator (`examples/moving.toml` shows it). The approved design promises otherwise for satellites, hence `fit_on_grid`.
- The light-time iteration can alternate at an ephemeris change (§14.1).
- During design I told the user that U = 32 just meets the interpolation bound at 4.092 MS/s. It does not; U = 64 is needed.
- agy's lock detector summed 20 ms windows that were not aligned to data bits, so the alternating bits of dummy almanac pages looked like a lost signal. It now sums squares per millisecond.
- GNSS-SDR needs 45 s, not 40 s, of this example. It misses the first subframe 1 while it synchronises.

## Deviations and approximations

- Nadir pointing without Sun-tracking yaw, no antenna phase-centre offset, dummy almanac pages, isoflux antenna model.
- Satellites appear and disappear at whole seconds with a hard edge.
- Relays cannot use these emitters as inputs.

## Dependencies

None. No crate edge or GPU kernel changed. GNSS-SDR is GPL-3.0 and only runs as a separate program in a container.

## How the work was split

agy researched the sources and wrote the Python reference, the receiver in `iqsim-testtools` and the review, from the specification and without sight of the simulator's code for the first two. Claude Code wrote the simulator code, the tests that connect the two, the smoke test and the documents.

## Review round (agy, 2026-12-30)

agy reviewed the whole diff on a copy and confirmed its findings by running them. All were fixed on the same day.

| Finding | Fix |
| --- | --- |
| Panic for a grid cell or split of 1 to 3 samples (4097 samples at 4 MS/s) | The amplitude uses the last fit node, whatever their number |
| Overflow on an absurd GPS week in a RINEX file | A week must be a whole number from 0 to 9999 |
| Subframe 1 kept the old week when a set was held past a week change | It sends the week of the frame. 20.3.3.3.1.1 speaks of the start of the set's transmission, but satellites change sets at every week epoch, so the two readings only differ for a held set |
| Mask and truth used the elevation at the lower end, wrong above the constellation | Elevation above the receiver's horizontal plane |
| `[gnss]` with `[propagation]` failed on satellites behind the Earth | No terrain query for a hidden satellite |
| A run starting exactly on a set after a gap was called uncovered | The earlier set no longer counts at that instant |
| Reflected Doppler in the truth lacked the satellite clock's rate | Added |
| RINEX accepted impossible dates, misnamed a line and read BeiDou leap seconds as GPS | Fixed, with tests |
| A broken documentation link, three inexact sentences in §33, no progress entry yet | Fixed |

Regression tests: `cells_of_a_few_samples_render`, `a_receiver_above_the_constellation_looks_down` and `the_constellation_works_with_terrain_propagation` in `iqsim-runtime/tests/gnss.rs`, and new cases in the unit tests of `rinex.rs`, `orbit.rs` and `gps_l1ca.rs`.

## Final checks

After the review fixes: every step of `cargo xtask ci`, run separately so that the tests could run in parallel (1017 tests passed, 9 ignored; the UHD check is skipped on this machine, which lacks the pinned UHD), and `cargo xtask gpu-test` on the RTX 3060 and GTX 1660 SUPER. The GNSS-SDR smoke test was repeated on the fixed code and passed.
