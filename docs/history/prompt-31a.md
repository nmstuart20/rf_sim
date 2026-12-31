# Prompt 31a: live positions on the map (2026-12-31)

The user asked for this between prompts 31 and 32: press play in the map editor, let another program such as GNSS-SDR receive the IQ live and compute positions, and see those positions on the editor's map as they arrive.

## What was built

The editor could only record files, had no GPS constellation and took no positions. Each part is off unless its option is given.

- **`sim serve --positions ADDRESS:PORT`** (`serve/positions.rs`): a UDP listener for JSON objects and for GNSS-SDR's own `MonitorPvt` messages, so GNSS-SDR needs no helper program. It keeps the last 50,000 fixes, in memory. The page polls `GET /api/positions/{after}` twice a second, draws every track with its latest position, and lists the tracks and rejected reports under **Operator telemetry**. A new run clears them.
- **`--live-iq tcp://HOST:PORT`** (`LiveIq` in `serve/draft.rs`): **IQ output** offers recording, live, or both. Live adds one `zmq_preview` sink per channel on consecutive ports to the saved scenario.
- **`--navigation FILE`** (`Navigation` in `serve/draft.rs`): a **GPS** starter (an aircraft with a `gnss_l1` receiver flying a racetrack) and a **GPS satellites** setting. The epoch is the first reference time in the file from which the most satellites are covered for half an hour.
- `examples/gnss/gnss-sdr-live.conf`, a GNSS-SDR configuration for this. Docs: [quickstart](../quickstart.md#live-positions-on-the-map), [formats](../transport.md#position-reports), contracts §31.

## Design change

Contracts §31 had said that the editor server exposes no IQ sockets and always uses the reference SigMF sink. The request needs live IQ from an editor run, so §31 now allows the preview sinks above. The browser still cannot name an endpoint or a file. Positions are display only: they never reach the scenario, commands, journal, manifest, truth or a hash.

## Choices

- **Preview, not the strict sink:** GNSS-SDR reads only raw ZMQ SUB. A late or slow receiver loses blocks and the run goes on. The strict sink would also need its consumer named before the run.
- **UDP, not HTTP:** GNSS-SDR sends UDP by itself, and a lost fix does not matter.
- **Decoder in house:** four fields of one protocol buffer message take about 50 lines. A protocol buffer crate with a code generator would be a new dependency for them.
- **10° elevation mask in the starter:** 9 satellites are in view, as in the live case of prompt 31, instead of 11 at 5°.
- **1 s of latency budget for live output** (2 s since the second follow-up): see below. The page sets it, and **Buffer** in the run settings changes it. Library callers and `sim run` keep the default of 100 ms.
- **Panel at 4 Hz:** the page redrew its telemetry for each of 40 snapshots a second and formatted the full snapshot even while it was folded. It now draws the latest one four times a second, and the full snapshot only while it is open.

## Verification

End to end on the development machine (i7-9700KF, RTX 3060, GTX 1660 SUPER): `sim serve` built with CUDA, the pinned GNSS-SDR image with the example configuration on the host's network, and headless Firefox pressing **GPS** and **Start run**.

- 75 s of signal: finished without an underrun or a preview drop. 407 fixes arrived, the first after about 34 s of signal. The map showed the track along the flight and through the start of the turn, and still had it after a reload.
- **Underruns before the buffer was raised.** Four runs with the browser failed, after 23.2 to 24.9 s (three) and 52.9 s, 1.7 to 4.8 ms late. The first of them had the 5° mask. Least margin of the 100 ms, one run each: 85 ms from the command line for 26 s, 74 ms (block 2) through the editor's API for 40 s, and 78 ms with GNSS-SDR but no browser for 60 s. With the browser and 1 s of buffer, up to 191 ms were used. The page itself takes about 3 % of a core. Firefox's main process took about 70 %, also after a run had ended. Each run used a fresh profile, so its first-start work is the likely cause, but that was not confirmed.
- A second browser check on the CPU: two JSON tracks at once, a rejected report shown, tracks cleared by a new run (when it is prepared, 1.3 s after the click), both channels of the Mode A/C reference live and recorded, a report during the run kept.
- `live_iq_out_and_positions_back` in `iqsim-cli/tests/editor.rs` does the round trip through the real server with a ZMQ subscriber. Unit tests cover both formats, limits, paging, the starter and the ports.

Not measured: longer runs from the editor, the L40 host, and a receiver on another machine. How well the fixes agree with truth was not scored here (prompt 31 did that for the same signal path).

## Dependencies and versions

None added, and no change of resolver, manifest, truth or numeric versions. `iqsim-cli` now uses `tokio::net::UdpSocket` from the Tokio features Axum already enables. No golden changed.

## Found, not changed

- Firefox rejects the name pattern of the scenario schema (`[A-Za-z0-9_-]` is not valid with the `v` flag that `<input pattern>` uses), so the browser does not check names. The server still does.

## Follow-up: moving aircraft and error ellipses

The user answered the two questions of the first version (2026-12-31): show the simulated aircraft moving, show an error ellipse around the track if possible, and do not save reported positions for now.

- **Platforms.** `StatusProvider::platforms` (`iqsim-contracts`, implemented in `pipeline/control.rs`) evaluates the current flight plans at the last delivered block. `WebService` refreshes them every 200 ms and `GET /api/run` returns them, which the page already polls. The v1 snapshot rejects unknown fields in strict clients, so it did not get a new one. The page keeps the flown path only while it is open.
- **Ellipses.** `positions.rs` turns fields 11 to 16 of `MonitorPvt`, the ECEF covariance, into one-sigma axes on the ground. JSON reports may carry `ellipse`. The map draws 95 % (2.448 sigma) as a band along the track. Pressing a track in the list follows it at a scale where the ellipse is readable.
- **Checked** in a second 75 s run with GNSS-SDR and Firefox on both GPUs: no underrun or preview drop, 407 fixes. Against the flight computed by hand for the 240 fixes of the first straight leg: mean error 0.3 m east and north, RMS 3.0 m and 5.9 m. All 240 true positions lie inside the 95 % ellipse, and also inside the one-sigma one, which should hold 39 %. So GNSS-SDR's covariance is much larger than its real error here. The simulated signal has no atmosphere or multipath, and the drawing does not rescale it. On the CPU, the three aircraft of the Mode A/C reference moved and its fixed sites did not.
- Tests: ellipse axes recovered from ECEF covariances at four places and four directions; platform position, course and the missing satellites through the real server.

## Second follow-up: the atmosphere, and cheaper satellite fits

The user asked why GNSS-SDR's ellipse was larger than its error, and then for a simulated atmosphere in the editor (2026-12-31).

**Why the ellipse was large.** GNSS-SDR (RTKLIB) sums an assumed error budget per satellite and never scales it by the residuals. With its corrections off it adds a fixed allowance for the whole ionosphere and troposphere, which a signal without an atmosphere does not have.

**What was built**

- **Atmosphere** in the run settings (`atmospheres` in `serve/draft.rs`): none, as broadcast, or 50 % stronger than broadcast, made from the navigation file's coefficients. The browser still cannot name a file: `ionex` is refused.
- `examples/gnss/gnss-sdr-live-corrected.conf`, with a test that it differs from `gnss-sdr-live.conf` in the two correction settings only.
- **Starter moved.** Its longitude is now where it is 14:00 at the epoch (30° E for the example file, before 105.25° W). At the old place it was night, when the Klobuchar model is a constant, so the stronger ionosphere changed nothing. Its epoch is 28 s before the message page with the ionosphere coefficients, which comes only every 12.5 minutes.

**Real time.** With the atmosphere the editor's run did not keep up on the development machine (8 cores) next to GNSS-SDR and Firefox: underruns after 20.6, 58, 76.9 and 78.5 s. The simulator took 5.8 cores, mostly for path fits. Two changes:

- `AtmosphereModel` shares the look angles between troposphere and ionosphere, and boundary searches leave out the rates. Samples and truth are bit-identical. Fits 5.0 to 4.6 cores.
- **Grid cells of 8 ms instead of 1 ms** (§33.7). The user approved changing the GNSS reference (open question of prompt 30b). Measured on 8 satellites with atmosphere, at 4 MS/s, with the start of a turn:

| Cell | Fits, cores | CPU for 8 s of signal | Values changed against 1 ms |
| --- | --- | --- | --- |
| 1 ms | 4.26 | 47 s | |
| 2 ms | 2.16 | 30 s | 0.039 %, by 1 LSB |
| 4 ms | 1.09 | 21 s | 0.038 %, by 1 LSB |
| 8 ms | 0.55 | 17 s | 0.038 %, by 1 LSB |
| 16 ms | 0.28 | not measured | 0.038 %, by 1 LSB |

A cos^1.5 patch antenna in a bank failed with cells of 8 ms: 12 halvings no longer reached single samples where its gain changes abruptly. Satellite cells may now be halved 15 times. That case still needs about 5 cores for a few seconds, less than before (8.5), and falls behind real time on this machine, as it did before.

**Golden changed:** `runtime/gnss_three_satellites`, because of the longer cells. GNSS runs recorded by earlier builds do not replay bit for bit. `RESOLVER_VERSION` stays 19, because resolution did not change.

**Verification** with GNSS-SDR and Firefox on the development machine:

- The editor's full 300 s with the stronger atmosphere finished, with no preview drop and 2,716 fixes. The buffer never fell below 1.98 of 2 s. The simulator took about 1.75 cores and GNSS-SDR 0.4 to 1.2.
- Errors of the first straight leg at the new place, 300 fixes each (measured before the cells changed; the stronger case gave the same figures after):

| Atmosphere | East, north RMS | Mean height error, later fixes | One-sigma ellipse | True positions inside it (39 % expected) |
| --- | --- | --- | --- | --- |
| as broadcast | 1.6, 1.9 m | 0.4 m | 5.1 x 3.4 m | 92 % |
| 50 % stronger | 1.4, 2.0 m | 5.3 m | 5.1 x 3.4 m | 95 % |

- At the old place, at night: 58 % inside with atmosphere and corrections, 100 % with neither. So the ellipse fits better with the right corrections, and is still cautious. Multipath and orbit errors, which GNSS-SDR also allows for, are not simulated.

- `cargo xtask ci` passed (1,092 passed, 9 ignored), `cargo xtask gpu-test` (88 passed) and the CUDA build's editor tests too.
- **`cargo xtask validate gnss --smoke` failed:** GNSS-SDR tracked all 13 satellites but missed the ephemeris of G12. The longer cells are not the cause. Over the 45 s recording 0.06 % of the values differ from the earlier build's, all by 1 LSB, 108 dB below the samples. Decoded ten times each, alternating, 4 decodes of the earlier recording and 5 of the new one were incomplete, with different satellites missing. The test is flaky because GNSS-SDR's result depends on its thread timing. Not changed here.

Not measured: the L40 host, 32 satellites with the longer cells, and the full `validate gnss` campaign, which was not repeated.
