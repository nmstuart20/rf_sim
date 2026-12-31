# iqsim transports

How IQ leaves the simulator (prompt 15). The contract is `docs/contracts.md` §7; this file explains the choices, the wire formats, and what happens at startup, on failure and at shutdown. Measurements are in `docs/progress.md` (prompt 15).

## Choosing a sink

| Need | Sink (`kind`) | Delivery | Sender learns of loss? |
| --- | --- | --- | --- |
| A software consumer that must get every sample (DSP, geolocation) | `zmq_framed` | acknowledged, end-to-end hash confirmed | yes: the run fails |
| A receiver-style consumer that speaks VITA-49 | `vita49` | paced UDP datagrams | no: only the consumer can detect gaps |
| A live look (GNU Radio, a spectrum display) | `zmq_preview` | best effort, drops allowed | partly (only drops at this side's queue) |
| Files for later analysis or replay | `sigmf` | checked writes, finalized count and hash | yes |

Use `zmq_framed` whenever the sender must know that the consumer got the samples. UDP has no delivery guarantee, and nothing a VITA-49 sender does changes that. GNU Radio flowgraphs that need every sample go through the bridge (`sim bridge gnuradio`), which turns a strict stream into a GNU Radio *ZMQ PULL Source* feed.

### Alternatives considered

- **Plain framed TCP** would avoid libzmq, but would need its own reconnection, multiplexing, IPC and backpressure code. ZMQ ROUTER/DEALER gives per-peer routing, `ROUTER_MANDATORY` (a send to an absent peer is an error, not a silent drop), bounded queues, TCP and IPC with one API, and it is what GNU Radio's gr-zeromq uses. The framing is independent of ZMQ (`iqsim_contracts::iqframe` is pure bytes), so a plain-TCP adapter can be added behind the same sink interface.
- **Shared memory** would remove the copy into the socket. It is worth it only once a measured bottleneck says so. At the reference rate the transport is not the bottleneck (see the measurements).
- **DDS/gRPC** bring large dependency trees and no consumer requires them.
- **ZMQ PUB for strict delivery** cannot work: PUB drops silently, per subscriber, when a queue fills.

The decision is kept behind replaceable interfaces: the runtime sees `BlockSink` objects (`iqsim-runtime/src/sinks.rs`), and every wire format lives in `iqsim-contracts` with no I/O.

## Strict framed ZMQ (`zmq_framed`)

Scenario:

```toml
[[sinks]]
name = "strict"
kind = "zmq_framed"
endpoint = "tcp://0.0.0.0:5555"     # or ipc:///run/iqsim/strict.sock
consumers = ["geoloc"]              # every one must connect; each gets its own session
window_blocks = 8                   # unacknowledged blocks per consumer (default 8)
window_bytes = 67108864             # unacknowledged payload bytes per consumer (default 64 MiB)
startup_timeout = "30 s"            # wait for every READY
operation_timeout = "30 s"          # offline: longest wait for room, an ACK or the END_ACK
resources = ["lan"]
```

### Wire format (protocol version 1)

The simulator binds a ROUTER; each consumer connects a DEALER whose routing id is its consumer name. Every message is one or two ZMQ frames. Frame 0 starts with `"IQSF"`, version (u16), type (u16); all integers little-endian; strings are a u16 length and UTF-8.

| Type | Name | Direction | Body |
| --- | --- | --- | --- |
| 1 | READY | consumer → sim | consumer name |
| 2 | ACCEPT | sim → consumer | session id u64, UTC of reported time 0 (i64 s, u32 ns), stream count u16, per stream: index u16, name, context |
| 3 | DATA | sim → consumer | header (below); frame 1 is the raw payload |
| 4 | ACK | consumer → sim | session id, stream u16, next expected block u64 (cumulative) |
| 5 | END | sim → consumer | session id, per stream: index, blocks u64, samples u64 |
| 6 | END_ACK | consumer → sim | session id, per stream: index, blocks, samples, SHA-256 of the received sample bytes |
| 7 | ERROR | either | session id (0 before ACCEPT), code u16, message |
| 8 | CONTEXT | sim → consumer | session id, stream u16, context (a new version) |

DATA header (72 bytes with the preamble): session id u64, stream u16, datatype u8 (1 `ci16_le`, 2 `cf32_le`), byte order u8 (0 = little), context version u32, block sequence u64, first sample index u64, sample count u32, reported first-sample time (UTC seconds i64, picoseconds u64, sub-ps fraction u64 in 2⁻⁶⁴ ps), payload length u32.

Context: version u32, datatype u8, RF reference i64 µHz, rate numerator u64, rate denominator u64, bandwidth i64 µHz (twice the final passband edge), gain i32 mdB (the fixed front-end gain).

The payload is the stream's samples exactly as the SigMF recording stores them, so the END_ACK hash equals the recording's SHA-256. No truth field and no manifest travels on this protocol. The timestamp is the receiver's timestamp clock (contracts §3.2), not truth.

Error codes: 1 unknown consumer, 2 repeated READY, 3 protocol violation, 4 sink failed, 5 discontinuity, 6 consumer abort.

### Startup

1. The sink binds before rendering starts and waits up to `startup_timeout` for a READY from **every** configured consumer. Consumers may connect before the simulator starts (ZMQ retries), so neither side sleeps.
2. A READY from an unknown consumer gets ERROR 1 and is ignored.
3. Each consumer gets an ACCEPT with its own session id, the epoch and every stream's context. Only then does the pipeline start.

### Steady state

- Every block of every attached stream goes to every consumer (explicit fan-out; each consumer has its own window and acknowledgement state).
- A block enters a consumer's window only while that window has room (blocks and bytes). A block larger than `window_bytes` is an error. In a real-time run, the block's delivery deadline (release + `delivery_timeout`) bounds both the wait for room and the block's acknowledgement. Offline, both bounds are `operation_timeout` from the send.
- An acknowledgement counts only if the sender handles it by the block's deadline. The sender handles incoming messages at every block, during every window wait and while finishing, so in a real-time run it looks at least once per block period, which is shorter than the delivery timeout. An ACK handled after the deadline fails the sink exactly as a missing one does.
- Consumers acknowledge cumulatively. A lost ACK is covered by the next one, as long as that arrives before the window fills and before the oldest block's deadline. An ACK beyond what that consumer was sent is a protocol error.
- The reference consumer acknowledges a block when its caller asks for the next one, that is after the caller has handled it, so a slow caller holds the window.
- The reference consumer checks session, stream, contiguous block sequence and first sample index, datatype and context version on every block. On any discontinuity it sends ERROR 5 and stops.

### Failure

Each of these fails the sink, and therefore the run (`sim run` exit 4, no manifest):

- a consumer missing at startup;
- no room in a window by the deadline (slow consumer);
- an acknowledgement past its deadline (stalled consumer or lost ACKs);
- a send to a disconnected consumer (`ROUTER_MANDATORY`), or a dead link found by ZMTP heartbeats (1 s interval, 3 s timeout);
- a second READY from a consumer (a reconnect): **a failed session never resumes**;
- an END_ACK before END, a second END_ACK, or one that does not match;
- an ERROR from a consumer, an ACK for another session or an impossible block;
- a missing or mismatched END_ACK.

On failure the sender sends ERROR 4 to every accepted consumer (best effort), so a consumer does not wait for its own timeout. A failed sender refuses every later call.

**Reconnection: every connection announces itself.** libzmq reconnects a DEALER on its own, which a consumer needs while the simulator is not bound yet. After ACCEPT, though, the route of a reconnected consumer simply comes back under the same identity. So the protocol requires a READY on **every** connection, a reconnect included, and the sender enforces it: it counts successful ZMTP handshakes (a socket monitor) against the READY messages it receives from any peer.

- **Before ACCEPT** a consumer may connect first and send READY when its own setup is done. Only `startup_timeout` bounds it. Connections still silent at ACCEPT are tolerated: only a connection made after ACCEPT can resume a session.
- **After ACCEPT** a new connection still without READY after 2 s (`ANNOUNCE_TIMEOUT`) fails the sink, and so does a READY from an already accepted consumer (a reconnect). `finish` waits out a new connection that is still unannounced, so a reconnect just before END cannot slip through.

A session therefore never resumes over a new connection, whether or not the consumer announces itself. The reference consumer also ends its own session with "connection lost" when its connection drops after ACCEPT (socket monitor and ZMTP heartbeats).

**Operational consequences.**

- **Silent ZMQ peers fail a run.** Any ZMQ client that connects to a strict sink's endpoint after ACCEPT and does not send READY fails the run, even one arriving just before the end of an otherwise confirmed stream. That includes monitoring scripts that open ZMQ connections, a second consumer started with a name that is already connected (the ROUTER refuses the duplicate identity, so its READY never arrives), and a stale consumer process still reconnecting. Keep strict endpoints private to their consumers. A raw TCP connect without a ZMTP handshake, such as a port check or a load-balancer probe, does not count.
- **One reconnect fails the sink for every consumer.** The streams of all consumers end together, as for any other failure of a strict sink.
- **The check matches totals, not connections.** A ROUTER cannot tell which connection a message came from, so the sender compares the number of handshakes with the number of READY messages. Where it is imperfect, it misses a silent reconnect rather than failing a good run. An unknown peer that sends READY twice on one connection, or a connection event that libzmq dropped, would hide one silent reconnect. Neither can hide lost samples: every acknowledgement and the final END_ACK hash are still required.

### Shutdown

After the last block the sender sends END with each stream's block and sample counts. Each consumer checks the counts, sends a final cumulative ACK and an END_ACK with its counts and SHA-256 per stream. The sender requires every END_ACK to match what it sent, within the sink's own `operation_timeout` (a longer allowance of another sink in the same run does not extend it). Only this confirms delivery. Queueing a message proves nothing. The manifest records the stream at `endpoint#stream` with the confirmed count and hash. Replay re-hashes the same samples and compares.

### Reference consumer

```text
sim receive framed tcp://sim-host:5555 --consumer geoloc --out ./iq --timeout 30
```

It prints, per stream, blocks, samples, SHA-256 and the first reported timestamp. It writes raw IQ to `<out>/<stream>.iq`, the same bytes as the SigMF data file. It exits 0 only after END_ACK. The library type is `iqsim_io::zmq_framed::FramedReceiver`.

### GNU Radio adapter

```text
sim bridge gnuradio tcp://sim-host:5555 --consumer gnuradio --push tcp://127.0.0.1:5600 [--stream rx.ch0] [--tags]
```

The bridge is a strict consumer that forwards one stream to a ZMQ PUSH socket that it binds. It waits up to `--timeout` for a PULL Source to connect to that socket before it connects to the simulator and sends READY. A real-time run starts pacing at READY, so a flowgraph that is slow to start cannot miss the first blocks' delivery deadline (prompt 19). In GNU Radio, use *ZMQ PULL Source* with address `tcp://127.0.0.1:5600`, and an item size of 4 bytes for `ci16_le` (short, vector length 2) or `gr_complex` for `cf32_le`. Turn "pass tags" on if and only if `--tags` is given. With tags, the first block carries UHD-style `rx_time` (u64 seconds, f64 fraction, from the reported timestamp), `rx_rate` and `rx_freq`. The bridge acknowledges a block only after its PUSH socket has queued it, and that socket blocks once its 4-message queue is full, so a flowgraph that cannot keep up fails the simulator's required stream rather than losing samples. The strict guarantee ends at the bridge: PUSH has no acknowledgement, so the last few queued blocks (4 messages plus the kernel socket buffers) can be confirmed to the simulator before GNU Radio reads them, and are lost if the flowgraph stops. A consumer that must confirm every sample implements the framed protocol itself. `crates/iqsim-io/tests/gnuradio.rs` runs the real gr-zeromq blocks when GNU Radio is installed.

## VITA-49 over UDP (`vita49`)

```toml
[[sinks]]
name = "vrt"
kind = "vita49"
endpoint = "udp://192.168.10.20:4991"
mtu = 1500                    # 576..9000; default 1500
bind = "0.0.0.0:0"            # local address; default any
context_interval = "1 s"      # context cadence; default 1 s
resources = ["lan"]
```

**Profile `iqsim-vita49-v1`** (`iqsim_contracts::vita49`). VITA 49.2 words, big-endian, no class id and no trailer.

- **Signal data (packet type 1, with stream id).** Header word, stream id, then the timestamps: integer UTC seconds (TSI = 01) and fractional real-time picoseconds (TSF = 10) of the packet's first sample, from the receiver's sampling and timestamp clocks at that sample's own index (sub-ps floored). With an impaired clock, labels follow the clock inside a block; they are not nominal spacing from the block start. Payload: `sc16` one word per sample (I high, Q low), or `cf32` two words (I, Q). Samples per packet ⌊(MTU − 48)/size⌋: 363 `sc16` or 181 `cf32` at MTU 1500. The 48 bytes are 20 of IPv4, 8 of UDP and 20 of VITA header.
- **Context (packet type 4).** CIF0 with the change indicator, bandwidth, RF reference, gain (stage 1, 1/128 dB), sample rate (20-bit fractional Hz) and the payload data-format word (signed fixed 16-bit or IEEE single, complex Cartesian). Sent before the first data packet, every `context_interval` of samples (the packet that contains the interval's first sample ends early so the context precedes it), and on change.
- **Stream id.** The first 4 bytes of SHA-256(`"iqsim.vita49.stream.v1\0"` ‖ stream id), 0 mapped to 1.
- **Counts.** Separate modulo-16 counters for data and context packets of each stream.

**No delivery guarantee.** UDP send success says nothing about reception. The manifest records what was sent (count and hash). Only the consumer can find out what arrived.

**Reference consumer.** `sim receive vita 0.0.0.0:4991 [--strict] [--idle 2]` reports per stream the packets, samples, context packets, gaps, duplicates, reordered (late) packets, count mismatches, and the SHA-256 of the samples it reassembled. It classifies each packet from the packet count, timestamp and payload length together, so count wrap after 16 packets is handled. A packet is in order when its label is within half a sample plus 2⁻⁸ of the predicted spacing: clocks may run up to 2⁻⁹ off nominal (contracts §3), and a lost or repeated packet moves the label by a whole packet. The first data packet is expected at the initial context's label with count 0, so a lost first packet is a gap. `--strict` fails on the first discontinuity. Interoperability is checked against an independent parser and hand-assembled packets in `iqsim-testtools`.

## Preview (`zmq_preview`)

```toml
[[sinks]]
name = "look"
kind = "zmq_preview"
endpoint = "tcp://*:5601"
queue_blocks = 16             # PUB high-water mark in blocks (default 16)
```

There is one PUB socket per channel, so a preview sink is attached to exactly one stream. Each message is one block of raw little-endian samples with no header. That is what GNU Radio's *ZMQ SUB Source* reads (item size 4 for `sc16`, `gr_complex` for `fc32`/`cf32`; "pass tags" off).

The preview never stalls required output. The pipeline hands it blocks through a bounded, non-blocking queue, and a separate thread publishes them without blocking. Drops are allowed. A full hand-off queue counts as `preview_drops`, and the PUB socket's high-water mark as `preview_publisher_drops` (both in `run/telemetry.json`). **Per-subscriber drops inside ZMQ are not observable:** when one subscriber falls behind, PUB drops its messages silently. A subscriber that joins late gets blocks from then on. The preview is not in the manifest.

## Shared resources

Every network sink names its NIC (and every sink its resources). `sim lint` and `sim dry-run` sum traffic per shared resource (contracts §8) and print per-sink rates and resource totals. Real-time runs are refused when a resource is over budget. These are the numbers behind that budget. At the reference load, two 10 MS/s `sc16` channels carry 80 MB/s of payload. The framed headers add 72 bytes per 40 kB block, ACKs add 26 bytes per block, and fan-out multiplies by the number of consumers.

## Operator control

Both pacing modes accept `--control`. The example below binds two local endpoints, prepares the configured sinks and waits for a start command. Connect a DEALER to port 6010 and an optional SUB with an empty subscription to 6011. These privileged sockets have no application authentication. Use a trusted local interface or protected IPC.

```sh
sim run --realtime examples/reference_modeac.toml --out capture \
    --control tcp://127.0.0.1:6010 --telemetry tcp://127.0.0.1:6011
```

Send each line below as one UTF-8 frame. The client picks an opaque session and request IDs, each 1–128 characters. Keep them across retries. The endpoint uses the [published schema](control.schema.json). Preserve 64-bit integers exactly when handling timestamps and microhertz.

```jsonl
{"schema_version":1,"msg_type":"status","client_session_id":"range-7","id":"q1","payload":{}}
{"schema_version":1,"msg_type":"command","client_session_id":"range-7","id":"1","payload":{"requested_ps":0,"action":{"kind":"start"}}}
{"schema_version":1,"msg_type":"command","client_session_id":"range-7","id":"2","payload":{"requested_ps":0,"action":{"kind":"stop"}}}
{"schema_version":1,"msg_type":"status","client_session_id":"range-7","id":"q2","payload":{"command_id":"2"}}
```

A start response looks like this.

```json
{"schema_version":1,"msg_type":"ack","client_session_id":"range-7","id":"1","payload":{"ingress":1,"effective_ps":0,"rejection":null,"final_output":{}}}
```

A null rejection means the action was admitted. Stop reports the planned exclusive sample index per active stream. Check the manifest for successful delivery. Future commands at or beyond the final exclusive commit boundary remain pending and never execute. If a response goes missing, retry the identical request or query its ID while the run is active. Reusing the same session and ID with different command content, including a changed requested time, returns `error` and leaves the original ack available. Use a fresh ID to change a command. Malformed messages and ID conflicts receive no ingress number or journal record. A client may send several requests without waiting. Requests already queued are admitted together under one journal sync, each still answered with its own message carrying its `id`. Under sustained load acknowledgements slow down rather than the IQ output: admission occupies at most half of wall time.

Examples of the `action` object follow. The names refer to `examples/behavior.toml` and `examples/mode_ac.toml`. Choose a run long enough to issue the commands, since the default pipeline can reserve a short scenario in full before the first release.

```jsonl
{"kind":"maneuver","platform":"aircraft","primitive":{"turn":{"heading_deg":45,"bank_deg":10}}}
{"kind":"add_entity","name":"aux","platform":"radar_site","frequency_uhz":1030100000000000,"power_w":1.0}
{"kind":"disable","target":"aux"}
{"kind":"enable","target":"aux"}
{"kind":"set","target":"radar","parameter":{"power_w":50.0}}
{"kind":"set","target":"radar","parameter":{"frequency_uhz":1030100000000000}}
{"kind":"set","target":"ac1_xpdr","parameter":{"squawk":"0123"}}
{"kind":"inject","source":{"name":"noise","platform":"radar_site","frequency_uhz":1030000000000000,"power_w":0.1},"noise_rate_hz":8000000}
{"kind":"remove_entity","target":"aux"}
```

Operator power settings accept 0 to 1,000,000 W and turn bank magnitudes accept 0.01° to 60°. These limits do not guarantee that a particular scene will fit its accumulator or antenna-port scale. CW and continuous-source changes use abrupt switching. For spectral measurements near a switch, see the [switching approximation](contracts.md#51-tap-response-family-settled-prompt-5).

Omit `noise_rate_hz` for a CW jammer. Added sources radiate from an existing platform origin. Each name remains reserved through the end of the run. Operator PUB sends full `telemetry` messages. On a sequence gap, query `status` and resume from the returned `snapshot.sequence`. PUB is best effort and a final message can be lost.

Keep `run/events.jsonl` beside `run/manifest.json`. Replay with `sim replay capture/run/manifest.json` verifies the journal, inputs, output samples, canonical truth and exports without opening operator or IQ network endpoints.

## Browser control

`sim serve` provides [the offline editor](quickstart.md#offline-map-editor) on IPv4 loopback. Use the printed host and port. The server rejects foreign browser origins, requires an exact origin for WebSocket upgrades and accepts POST bodies as `application/json`. There is no authentication between users of the local machine. Anyone with access can configure server paths, devices and network binds. Use a trusted machine.

| Request | Result |
| --- | --- |
| GET `/api/config` | Current `settings`, optional `example_navigation` path, `gps` starter draft (with navigation configured), whether `live` IQ is offered, the UDP address of `positions`. Editable reference draft, platform templates with mounts, emitter defaults and airframe geometry, antenna patterns, emitter presets and receiver profiles, optional map center and ordered `renderers` with `id` and `label`. First is the default. |
| POST `/api/config` | Send the edited `settings` object with its current `revision` between runs. Returns the updated GET response. A failed update keeps the old configuration. |
| POST `/api/relief` | Send south, north, west, east in degrees and width, height in pixels (1–900). Receive one shade byte per pixel, north row first. Zero marks gaps. |
| POST `/api/edit/save` | Send the draft from config with edits, up to 1 MiB. With live IQ configured, an optional top-level `output` of `record` (default), `live` or `both`, here and in the next two requests. Get revision id, file path, validated TOML and warnings. |
| POST `/api/edit/dry-run` | Save the draft and return the CLI text report and its failure flag. |
| POST `/api/edit/prepare` | Save the draft and prepare a controlled run. Optional top-level `backend` selects one advertised renderer id for this run only. The response includes `renderer`, the run id and `live`, a list of `stream` and `endpoint`. Send Start to that id. |
| GET `/api/run` | Null before preparation. Otherwise the current id, selected `renderer`, `live` endpoints, completion flag and `platforms`: latitude, longitude, height above the ellipsoid and course of each platform at the end of the last delivered block, refreshed every 200 ms, without the `[gnss]` satellites. This is operator truth. Success adds the manifest path and its `backend` record with device assignments or fallback. Failure adds `error`. |
| POST `/api/runs/{id}/control` | One v1 request and one reply |
| WS `/api/runs/{id}/ws` | Bidirectional v1 text frames with interleaved best-effort operator telemetry |
| GET `/api/positions/{after}` | With position input configured, up to 5,000 received fixes from number `after` on, with the number of the oldest one kept (`first`), of the first one sent (`from`) and of the `next` one to ask for, and the count of `rejected` reports with the last `error` |

Settings include `out`, ordered extra `library` directories, `terrain`, `navigation`, `live_iq`, `positions`, `profile`, `threads`, `backend`, `partition` and `finalize`. Use the corresponding CLI formats, JSON numbers for threads and revision, and null for disabled optional inputs. With UDP port zero the reply gives the actual bound port. The editor includes the current `settings_revision` in save, dry-run and prepare requests. This optional field guards against changes in another tab. Reload on a stale revision error.

Both transports accept the [same commands and status queries](#operator-control) up to 65,536 bytes. Keep the session and request id when retrying. A reply timeout (30 seconds) can leave the outcome unknown. Query status with that command id. WebSocket writes time out after two seconds. Reconnect and use status on a gap. The latest run's final snapshot and acknowledgements remain available over HTTP until the next run or server exit. Operator data is privileged. Raw spectrum previews on the separate native PUB endpoint are best effort.

### Position reports

The **Position reports** setting or `sim serve --positions ADDRESS:PORT` enables UDP position reports on the map. A datagram holds one of two forms.

**JSON**, one object or several one after the other:

```json
{"track": "rover", "lat": 40.0123, "lon": -105.2511, "alt_m": 1650.0, "time": "2024-06-28T12:26:10Z"}
```

| Field | Meaning |
| --- | --- |
| `track` | Name of the track, 1 to 64 characters. Required. One program can report several, for example one per aircraft. |
| `lat`, `lon` | WGS84 degrees, north and east positive. Required. |
| `alt_m` | Height above the ellipsoid, meters. Optional. |
| `time` | Time of the fix, shown as sent, up to 64 characters. Optional. |
| `ellipse` | Horizontal error as `{"major_m": 9.0, "minor_m": 4.0, "azimuth_deg": 30.0}`: one standard deviation along the two axes, and the direction of the major axis from north through east. The map draws 95 %, which is 2.45 times larger. Optional. |

Other fields are ignored. For a quick check: `echo '{"track":"test","lat":40,"lon":-105}' > /dev/udp/127.0.0.1/1234` in bash.

**GNSS-SDR's position monitor**, the `MonitorPvt` protocol buffer of its [`monitor_pvt.proto`](https://github.com/gnss-sdr/gnss-sdr/blob/main/docs/protobuf/monitor_pvt.proto). Set `PVT.enable_monitor=true`, `PVT.monitor_client_addresses` and `PVT.monitor_udp_port`, and leave `PVT.enable_protobuf` at `true`. The track is called `gnss-sdr:` and the port that it sends from. The ellipse comes from the message's ECEF covariance. [`examples/gnss/gnss-sdr-live.conf`](../examples/gnss/gnss-sdr-live.conf) is a complete configuration.

Reports are for display only. They have no authentication, so anyone who can reach the port can draw on the map. UDP can lose them, and a fix is drawn in the order in which it arrives.
