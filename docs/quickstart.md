# Quickstart

This page goes from a fresh install to a verified replay and a live strict stream into GNU Radio. It assumes `sim` is installed ([install.md](install.md)) and uses the RPM paths. With the tarball, replace `/usr/share/iqsim` with `<tree>/share/iqsim`. In a source checkout, use the workspace root, which has the same `examples/` and `library/`.

`bash /usr/share/iqsim/quickstart/quickstart-check.sh` runs every step below and stops at the first one that does not behave as described.

```sh
sim --version          # sim 0.1.0
```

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
