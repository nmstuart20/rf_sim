# Quickstart

This page goes from a fresh install to a verified replay and a live strict stream into GNU Radio. It assumes `sim` is installed ([install.md](install.md)) and uses the RPM paths. With the tarball, replace `/usr/share/iqsim` with `<tree>/share/iqsim`. In a source checkout, use the workspace root, which has the same `examples/` and `library/`.

`bash /usr/share/iqsim/quickstart/quickstart-check.sh` runs every step below and stops at the first one that does not behave as described.

```sh
sim --version          # sim 0.1.0
```

## Offline map editor

Start the editor and open the printed address in a local browser.

```sh
sim serve
```

The default address is `http://127.0.0.1:8080/`. Use `--port 0` for an available port. Over SSH, forward the same port on both ends, for example `ssh -L 8080:127.0.0.1:8080 host`, and open the numeric address above. Use a trusted host. Local users can choose server files, set network listeners and control the run.

Open **Editor settings** to change the output directory, libraries, terrain, GPS navigation, live connections, machine profile or rendering options. Command-line options fill in the form. Only `--port` requires a restart. Use absolute paths on the server or paths relative to the directory where you started it. The form does not expand `~`. The default output directory is `iqsim-editor`.

Choose **Apply settings** between runs. Changes last until the server stops. Reload other open tabs to pick them up. Applying keeps the current draft. Clearing the navigation file turns off its satellites and atmosphere. Replacing it updates the GPS epoch, UTC offset and atmosphere preset. Saved revisions keep their original paths, so retain those input files for replay.

1. Choose **Mode A/C** for the reference scenario. The eight platforms include three aircraft, four SSRs and the receiver. Choose **Fit all** after moving the map. Select an aircraft to edit its position, maneuver sequence or transponder. **Run settings** includes duration, seed and pacing.
2. Choose **Save TOML** to lint and save a revision. **Report** shows the path and diagnostics. **TOML** shows the saved source. The three reference transponders intentionally use isotropic antennas at the platform origins. Their warnings are expected.
3. Choose **Dry run**. Expand the panel with ↕ to inspect the link and budget tables. Choose a **Render backend** and **Start run** to record the current draft. Each action saves a fresh revision. The default 1.2 s scenario records about 96 MB of IQ. Real-time pacing requires sufficient host capacity.
4. Watch **Operator telemetry** for commit time, command delay, delivered blocks, per-channel render progress and underruns. Expand the snapshot for entity values and links. While running, **Stop run** replaces **Start run** in the header on every tab. It finishes delivering committed samples and saves the partial run. Wait for **Stopped** (or **Finished** for a complete run) and the manifest path before replay. For example, after the three actions above in a fresh directory, run `sim replay iqsim-editor/scenario-000003/output/run/manifest.json`.

Use the map toolbar to inspect a run.

- **Zoom to track** lists platforms and receiver tracks separately. Choose a name to center and follow its latest position. You can also click the moving arrow, latest fix or a track in **Operator telemetry**. Zoom in or out while following. Pan to release the target.
- **Fit all** shows the draft, flight paths and reported positions together.
- **Reset map** ends following and placement, clears the trails and fixes displayed in this tab and frames the draft again. It preserves your scenario, settings and run. New positions continue to appear. Reloading can restore reports retained by the server.

To build a variant from scratch, choose **New**, then **Place** and click the map. Set a receiver profile such as `dual_1030_1090` on one platform. Place another and choose the emitter preset `ssr_terminal` to attach an SSR and its site template. Place an aircraft, set its altitude to `FL120`, and choose `generic_transport` for a built-in transponder. Select **route** under **Motion**, click waypoints and choose **Finish**. Drag markers to reposition them or expand a waypoint to edit its altitude. The map connects authored waypoints with straight lines. Dry run evaluates the actual flight.

For hillshade, enter a local DTED directory in **Editor settings** or supply one at launch. **Terrain** centers the view on the first tile. The same directory becomes the saved scenario's terrain source. Without tiles the display uses a coordinate grid and the simulation uses smooth Earth.

```sh
sim serve --terrain /data/dted --library ~/iqsim/library --out ~/iqsim/editor
```

`--library` is repeatable and follows the search order of `sim new`. Drafts persist in the browser for the same address. **New** and **Mode A/C** replace that draft. Keep saved revisions for replay. The editor records to SigMF unless you choose [live IQ](#live-positions-on-the-map), and accepts one active run. See [browser control](transport.md#browser-control) for the local API.

### Live positions on the map

Another program can receive the run's IQ while it plays, and send back the positions it computes. The map draws those positions as tracks.

1. Start `sim serve` or `sim-cuda serve` and choose **GPS**. When navigation is unset, the dialog offers the example RINEX file from the checkout or installation. You can also enter your own file.
2. For a local GNSS-SDR receiver, choose **Use GNSS-SDR ports** and then **Apply & load GPS**. This replaces the draft and selects **Live**. For recording only, leave both connections blank. Recording the full five-minute starter takes about 4.8 GB.
3. Start GNSS-SDR with the matching configuration below, then choose **Start run** in the editor.

To configure connections without replacing your draft, use **Editor settings**. Clear either address to disable it. The same settings are available at launch.

| Option | Effect |
| --- | --- |
| `--live-iq tcp://127.0.0.1:5600` | Adds **IQ output**: **Recording**, **Live**, or **Live and recording**. Live channels are raw ZMQ PUB streams of 16-bit I and Q ([preview](transport.md#preview-zmq_preview)). The first channel uses the given port, and each further one the next port. Live output needs real-time pacing. The choice turns that on, with a buffer of 2 s. |
| `--positions 127.0.0.1:1234` | Listens for [position reports](transport.md#position-reports) over UDP. |
| `--navigation FILE` | Adds the **GPS** starter and the **GPS satellites** setting, with orbits from a RINEX navigation file. Turning them on moves the epoch to a time that the file covers. Also adds the **Atmosphere** setting below. |

For example, these commands preconfigure the editor and start GNSS-SDR on the same machine.

```sh
cd /usr/share/iqsim/examples/gnss
sim-cuda serve --out ~/iqsim/editor --navigation brdc1800_24n_subset.24n \
  --live-iq tcp://127.0.0.1:5600 --positions 127.0.0.1:1234
# in another terminal, in a directory you can write to
gnss-sdr --config_file=/usr/share/iqsim/examples/gnss/gnss-sdr-live.conf
```

Choose **GPS**, then **Start run**. GNSS-SDR needs 30 to 40 s of signal for its first fix, so its track begins some way along the flight. **Operator telemetry** lists each track with its latest position and counts rejected reports. **Fit all** includes the tracks.

- **White arrows** are the simulated platforms that move, at the simulated time of the last delivered block, with their true path dashed. They appear in every run, also without `--positions`. A fix trails the arrow by the time the receiver needs, about half a second with GNSS-SDR.
- **The band around a track** is the receiver's own 95 % error ellipse, drawn at each fix, with the latest one outlined. It is often only a few meters wide, so press a track in the list to zoom in and follow it. Panning or **Fit all** ends that. It shows what the receiver expects of itself, not the true error: compare the track with the dashed line for that. With **Atmosphere** at **none**, GNSS-SDR's ellipse is much larger than its real error, because it allows for delays that the signal does not have.

**Atmosphere** in **Run settings** delays the GPS signal as real air does. The receiver has to be told, so start GNSS-SDR with the configuration that matches:

| Atmosphere | Signal | GNSS-SDR configuration |
| --- | --- | --- |
| **none** | no delay | `gnss-sdr-live.conf` |
| **as broadcast** | Saastamoinen troposphere, and the ionosphere that the satellites broadcast. The receiver can correct almost all of it. | `gnss-sdr-live-corrected.conf` |
| **50 % stronger than broadcast** | the same with a stronger daytime ionosphere. The correction falls short, which shows mostly as a height error. | `gnss-sdr-live-corrected.conf` |

The **GPS** starter flies where it is 14:00 local time, when the ionosphere is strongest. At night the broadcast model is a constant, and the last two choices are the same. The starter's epoch also lets the receiver get the ionosphere data within its first half minute. At another epoch it can take up to 12.5 minutes, and until then GNSS-SDR cannot correct with it.

- Start GNSS-SDR anew for every run, because each run starts its signal and its time again. If it runs in a container, use the host's network (`podman run --network=host`).
- For another epoch, set `GNSS-SDR.observation_date` in the configuration to its date.
- Starting a run clears the tracks. They live in the server, up to 50,000 fixes, so reloading the page keeps them. They are not saved with the run.
- GNSS-SDR needs about three processor cores next to the simulator. An underrun ends the run. If that happens, raise **Buffer** in **Run settings** (operator commands take effect that much later) or **GPS elevation mask** (fewer satellites), use a GPU, or run GNSS-SDR on another machine. For that, give `--live-iq` and `--positions` an address that it can reach, on a trusted network.

### Antennas and mounts

Select a platform and open **Antennas & mounts** in **Platform details**. To move the reference aircraft `ac1` transponder to the roof, choose the `generic_transport` platform template first. This adds the airframe and its two blades while keeping the existing `ac1_xpdr` settings. In **Assignments**, choose `top_blade` for that emitter. Choose **Apply changes**, then **Dry run** or **Save TOML**. On a new transport the template supplies the transponder and assigns it to `bottom_blade` by default.

- Use **Add mount** to create another position. Choose a unique name, a placement preset and an antenna pattern. A new mount starts with the built-in isotropic pattern. Assign it explicitly to the desired equipment. Each receiver uses one mount for all its channels. The SSR sum and control patterns share a mount.
- Position is relative to the platform origin in meters. Positive X points forward, Y right and Z down. To put the reference receiver 15 m above the site, select its `mast` and set Z to `-15`. Yaw, pitch and roll are in degrees. The default blade points down and rolling it 180° points it up.
- The three views show the platform body frame. The orange arrow projects the antenna +Z axis before any scan. It disappears when viewed along that axis. The views scale independently. They show the template's fuselage and plates when present. Presets are starting coordinates, with example dimensions where geometry is absent. Check the offsets for your platform. The preview does not compute gain or blockage.
- **Reset to template** clears geometry and antenna overrides on an inherited mount. Reassign equipment before removing a custom mount. **Cancel** leaves the draft unchanged. Apply updates the browser draft. Saving or starting a run creates a new revision.

### GPU rendering in the editor

On a CUDA host use the installed `sim-cuda serve` or launch from the checkout with

```sh
cargo run --release --locked -p iqsim-cli --features cuda -- serve
```

**Auto** opens all usable GPUs on the server. Use **Render backend** to select a single GPU or the CPU for the next run. Automatic placement prefers whole channels and can leave some GPUs idle. After a run, **Operator telemetry** shows which devices rendered each stream. If no GPU can open, Auto uses the CPU and reports the reason. The standard `sim` build is CPU-only.

To select a fixed device list, enter it under **Editor settings → Devices** or set `--backend` at launch. This applies until the next device change. An unavailable explicit device fails startup or leaves the existing settings in place when applied in the browser. Use `sim-cuda backend` to see the ordinals. For example, choose one of these commands.

```sh
sim-cuda serve --backend cuda:0
sim-cuda serve --backend cuda:0,cuda:1 --partition split --finalize owner
```

The second command splits every channel over both GPUs. The server also accepts the same `--threads`, `--partition` and `--finalize` options as `sim run`. Dry run still surveys geometry without rendering. For replay use the same build, for example `sim-cuda replay <manifest> --backend cpu`.

## 1. A first scenario

Scenario templates come with the starter library:

```sh
sim new --list
sim new --template terminal_area ~/iqsim/first
```

This writes `~/iqsim/first/scenario.toml`: a terminal-area SSR, a transport and a business jet with Mode A/C transponders, and a two-channel 1030/1090 MHz receiver 10 km south of the radar, all built from library items, over a 300 ms run. `sim new` makes the library path absolute, so the file can be edited and moved freely.

## 2. First lint

```sh
sim lint ~/iqsim/first/scenario.toml
```

Lint checks the schema, units, references and library resolution. It also prints plausibility advisories and the output budget. Every message says what is wrong, where (`file:line:col`, with the line quoted) and how to fix it (`= help: …`). The template's scratch disk has no declared capacity, so lint warns that its 640 Mb/s is unverified and gives the measurement to make. Warnings exit 0; errors exit 1.

## 3. First dry run

```sh
sim dry-run ~/iqsim/first/scenario.toml
sim dry-run --json ~/iqsim/first/scenario.toml > dry-run.json
```

The dry run runs behavior and geometry without rendering IQ. For each link it reports visibility over time, peak power, SNR and dBFS. It also lists emitters outside every receiver's band, geometry fit splits, the estimated render cost per second of scenario, and the output budget. Use it to check a scenario before spending render time.

The section "Real time" says whether a machine can render the scenario as fast as it plays: yes, marginal or no. It names what limits it and, after a no, what would fix it, such as fewer satellites, more threads or a GPU. Until you measure your machine, this describes a typical 8-core desktop and says so. Measuring takes about half a minute on an idle machine:

```sh
sim bench --no-sinks --profile ~/iqsim/machine.json
sim dry-run --profile ~/iqsim/machine.json ~/iqsim/first/scenario.toml
```

Add `--threads N` and `--backend cuda:0` (with `sim-cuda`) to ask about another setup. `sim run --realtime` shows the same answer when it starts and takes `--profile` too, as does `sim serve`. The estimate never stops a run and never changes its output.

## 4. First offline run and verified replay

```sh
sim run --offline ~/iqsim/first/scenario.toml --out ~/iqsim/run1
sim replay ~/iqsim/run1/run/manifest.json
```

The run writes the consumer-visible recordings to `consumer/` (SigMF, no truth). Truth, exports and the run manifest go to `run/`. Replay checks the manifest, the build, the scenario and every input asset before it renders anything. It then re-renders and requires every output, truth and export hash to match: `replay ok, 2 outputs match`. Add `--threads N` to either command; the output does not depend on it.

## 5. Take the run to another machine

```sh
sim bundle ~/iqsim/run1/run/manifest.json --out ~/iqsim/run1-bundle
sim replay --bundle ~/iqsim/run1-bundle
```

The bundle holds the manifest, the scenario, the library items and input files it permits, and an index of their hashes. It replays on any machine with the same build, without the original files ([install.md](install.md#replaying-a-run-on-an-air-gapped-machine)).

## 6. A strict real-time stream into GNU Radio

`/usr/share/iqsim/examples/gnuradio.toml` paces 10 s of a 2 MS/s channel on the wall clock. It has a CW beacon 250 kHz above the 1090 MHz centre. The channel goes to a strict framed ZMQ sink on `tcp://127.0.0.1:5555` with one consumer named `gnuradio`, and to a raw preview on `tcp://127.0.0.1:5601`. GNU Radio cannot speak the acknowledged framed protocol, so the supplied adapter `sim bridge gnuradio` does. It is a strict consumer that forwards the stream to a ZMQ PUSH socket for a GNU Radio *ZMQ PULL Source*.

Use three terminals. The order does not matter. The bridge waits up to its `--timeout` (default 30 s) for the flowgraph's PULL Source to connect, and only then announces itself to the simulator, which waits up to 60 s for it. Pacing starts once the bridge is announced, so the flowgraph is already reading when the first block arrives. A flowgraph still starting up cannot miss the stream's delivery deadline.

```sh
# 1: the adapter (strict consumer → PUSH), with UHD-style rx_time/rx_rate/rx_freq tags
sim bridge gnuradio tcp://127.0.0.1:5555 --consumer gnuradio --push tcp://127.0.0.1:5600 --tags

# 2: the flowgraph (headless; add --gui --center 1090e6 for a Qt spectrum display)
python3 /usr/share/iqsim/gnuradio/iqsim_rx.py strict tcp://127.0.0.1:5600

# 3: the simulator
sim lint --realtime /usr/share/iqsim/examples/gnuradio.toml
sim run --realtime /usr/share/iqsim/examples/gnuradio.toml --out ~/iqsim/stream
```

The bridge ends with `end of stream confirmed` and the stream's SHA-256, which is the hash the run's manifest records for `tcp://127.0.0.1:5555#rx.ch0`. The flowgraph prints the tags and the tone (`strongest tone +250.000 kHz from the centre`), then `strict: 20000000 samples`.

To build the flowgraph in GNU Radio Companion instead, use a **ZMQ PULL Source** with:

- address `tcp://127.0.0.1:5600`;
- IO type short, vector length 2 (the stream is `ci16_le`; for `cf32_le` use complex, length 1);
- pass tags on.

Follow it with **IShort To Complex** (vector input on, scale factor 32768), then any sink.

If the flowgraph stops reading, the bridge's PUSH queue fills, the bridge stops acknowledging, and the run fails with exit status 4 at its delivery deadline. Samples are never dropped silently. The guarantee ends at the bridge: the last few blocks queued for PUSH (4 messages plus socket buffers) can be confirmed to the simulator and then lost if the flowgraph exits. A consumer that must confirm every sample implements the framed protocol itself. The reference implementation is `sim receive framed`.

Without GNU Radio, `sim receive framed tcp://127.0.0.1:5555 --consumer gnuradio --out ~/iqsim/iq` stands in for terminals 1 and 2. It writes the raw IQ and confirms the end of stream the same way.

## 7. Optional: raw preview with a ZMQ SUB Source

The same run publishes a raw preview. Any number of GNU Radio *ZMQ SUB Source* blocks or spectrum tools can watch it:

```sh
python3 /usr/share/iqsim/gnuradio/iqsim_rx.py preview tcp://127.0.0.1:5601 --rate 2e6
```

In GNU Radio Companion, use a ZMQ SUB Source at `tcp://127.0.0.1:5601`, short with vector length 2, pass tags off. The preview is best effort. A subscriber that joins late misses the start, a slow one loses samples when a queue overflows, and the raw items carry no timing or gap information. Preview loss never affects the strict stream or the run.

## Delivery guarantees

| Sink | Delivery | Who learns of loss | Use for |
| --- | --- | --- | --- |
| `zmq_framed` (strict) | Acknowledged per consumer; the end-of-stream hash is confirmed | The simulator: the run fails (exit 4) on a stall, disconnect, reconnect or mismatch | Consumers that need every sample: geolocation, DSP, GNU Radio through the bridge |
| `vita49` | Paced UDP datagrams with packet counts and timestamps | Only the consumer (`sim receive vita` reports gaps, reordering and duplicates) | Receiver-style consumers that speak VITA-49 |
| `zmq_preview` | Best effort; drops allowed | Partly: only drops in the simulator's own queue | Live looks: GNU Radio SUB Source, spectrum displays |
| `sigmf` | Checked writes with a finalized count and hash | The simulator | Recordings for analysis and replay |

Exit status: 0 success (warnings allowed), 1 lint, dry-run, run, replay or receive failure, 2 usage error, 3 producer underrun in real time, 4 required delivery timeout or strict sink failure. Neither 3 nor 4 leaves a success manifest. [transport.md](transport.md) has the wire formats and every failure case.
