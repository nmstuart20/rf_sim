//! GNU Radio adapter for strict framed streams (`docs/transport.md`).
//!
//! The bridge is a strict framed consumer ([`FramedReceiver`]): it acknowledges a
//! block only after its ZMQ PUSH socket has queued it, and that socket blocks (up to
//! `push_timeout`) once its small queue is full because GNU Radio is not reading. A
//! slow flowgraph therefore fills the simulator's window and fails a required
//! real-time stream instead of dropping samples. The strict guarantee ends at the
//! bridge: PUSH has no acknowledgement, so the last few queued blocks (the send
//! high-water mark, 4 messages, plus the kernel socket buffers) can be confirmed to the
//! simulator before GNU Radio has read them, and are lost if the flowgraph stops. It forwards one stream to
//! GNU Radio's *ZMQ PULL Source* (which connects to the bridge's bound PUSH endpoint):
//!
//! - item: `ci16_le` → 4 bytes (`short` with vlen 2, or `interleaved short`);
//!   `cf32_le` → `gr_complex` (8 bytes);
//! - with `tags` off, each message is the raw payload ("pass tags" off in GNU Radio);
//! - with `tags` on, each message starts with gr-zeromq's tag header ("pass tags" on):
//!   magic `0x5FF0` (u16), version 1 (u8), the first item's offset (u64) and the tag
//!   count (u64), all little-endian (GNU Radio writes native order); then per tag its
//!   absolute offset (u64) and the PMT serializations of key, value and source id.
//!   The first block carries UHD-style `rx_time` (tuple of u64 whole seconds and f64
//!   fractional seconds, from the reported first-sample timestamp), `rx_rate` (f64 S/s)
//!   and `rx_freq` (f64 Hz); later blocks carry no tags (the stream is contiguous).

use std::time::Duration;

use iqsim_contracts::iqframe::{DataHeader, UtcTime};

use crate::zmq_framed::{FramedError, FramedReceiver, ReceivedStream, ReceiverOptions};

/// gr-zeromq tag-header magic.
pub const GR_HEADER_MAGIC: u16 = 0x5FF0;
/// gr-zeromq tag-header version.
pub const GR_HEADER_VERSION: u8 = 0x01;

/// PMT serialization tags (gnuradio-runtime `pmt_serial_tags.h`).
mod pst {
    pub const FALSE: u8 = 0x01;
    pub const SYMBOL: u8 = 0x02;
    pub const DOUBLE: u8 = 0x04;
    pub const UINT64: u8 = 0x0b;
    pub const TUPLE: u8 = 0x0c;
}

/// A PMT value the bridge emits.
#[derive(Clone, Debug, PartialEq)]
pub enum Pmt {
    /// `#f` (the source id the bridge uses).
    False,
    /// A symbol.
    Symbol(String),
    /// A double.
    Double(f64),
    /// A u64.
    Uint64(u64),
    /// A tuple.
    Tuple(Vec<Pmt>),
}

impl Pmt {
    /// Appends the PMT serialization (big-endian payloads).
    pub fn serialize(&self, out: &mut Vec<u8>) {
        match self {
            Pmt::False => out.push(pst::FALSE),
            Pmt::Symbol(s) => {
                out.push(pst::SYMBOL);
                out.extend_from_slice(&(s.len() as u16).to_be_bytes());
                out.extend_from_slice(s.as_bytes());
            }
            Pmt::Double(x) => {
                out.push(pst::DOUBLE);
                out.extend_from_slice(&x.to_be_bytes());
            }
            Pmt::Uint64(x) => {
                out.push(pst::UINT64);
                out.extend_from_slice(&x.to_be_bytes());
            }
            Pmt::Tuple(v) => {
                out.push(pst::TUPLE);
                out.extend_from_slice(&(v.len() as u32).to_be_bytes());
                for e in v {
                    e.serialize(out);
                }
            }
        }
    }
}

/// A stream tag at an absolute item offset.
#[derive(Clone, Debug, PartialEq)]
pub struct GrTag {
    /// Absolute item offset.
    pub offset: u64,
    /// Key (a symbol).
    pub key: String,
    /// Value.
    pub value: Pmt,
}

/// The gr-zeromq tag header for a message whose first item is `offset`.
pub fn tag_header(offset: u64, tags: &[GrTag]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&GR_HEADER_MAGIC.to_le_bytes());
    out.push(GR_HEADER_VERSION);
    out.extend_from_slice(&offset.to_le_bytes());
    out.extend_from_slice(&(tags.len() as u64).to_le_bytes());
    for t in tags {
        out.extend_from_slice(&t.offset.to_le_bytes());
        Pmt::Symbol(t.key.clone()).serialize(&mut out);
        t.value.serialize(&mut out);
        Pmt::False.serialize(&mut out);
    }
    out
}

/// UHD-style start tags for a stream.
pub fn start_tags(offset: u64, time: UtcTime, stream: &ReceivedStream) -> Vec<GrTag> {
    let c = &stream.context;
    let frac = time.picoseconds as f64 * 1e-12;
    vec![
        GrTag {
            offset,
            key: "rx_time".into(),
            value: Pmt::Tuple(vec![
                Pmt::Uint64(u64::try_from(time.seconds).unwrap_or(0)),
                Pmt::Double(frac),
            ]),
        },
        GrTag {
            offset,
            key: "rx_rate".into(),
            value: Pmt::Double(c.rate_num as f64 / c.rate_den as f64),
        },
        GrTag {
            offset,
            key: "rx_freq".into(),
            value: Pmt::Double(c.rf_reference_uhz as f64 * 1e-6),
        },
    ]
}

/// The inproc endpoint of the bridge's PUSH-socket monitor (one per context).
const BRIDGE_MONITOR_ENDPOINT: &str = "inproc://iqsim-gr-bridge-monitor";

/// Waits until a peer completes the ZMTP handshake on the PUSH socket.
fn wait_for_peer(
    monitor: &zmq::Socket,
    endpoint: &str,
    timeout: Duration,
) -> Result<(), FramedError> {
    let deadline = std::time::Instant::now() + timeout;
    loop {
        let left = deadline.saturating_duration_since(std::time::Instant::now());
        if left.is_zero() {
            return Err(FramedError::Timeout(format!(
                "no GNU Radio ZMQ PULL Source connected to {endpoint} within {:.0} s; start the flowgraph first",
                timeout.as_secs_f64()
            )));
        }
        let ms = i64::try_from(left.as_millis()).unwrap_or(i64::MAX).max(1);
        if monitor.poll(zmq::POLLIN, ms)? == 0 {
            continue;
        }
        let frames = monitor.recv_multipart(0)?;
        let event = frames
            .first()
            .filter(|f| f.len() >= 2)
            .map(|f| u16::from_le_bytes([f[0], f[1]]));
        if event == Some(zmq::SocketEvent::HANDSHAKE_SUCCEEDED as u16) {
            return Ok(());
        }
    }
}

/// Bridge settings.
pub struct BridgeOptions {
    /// The strict framed consumer.
    pub framed: ReceiverOptions,
    /// PUSH bind endpoint for GNU Radio's PULL source.
    pub push_endpoint: String,
    /// The stream to forward (required when the session has more than one).
    pub stream: Option<String>,
    /// Prefix every message with the gr-zeromq tag header.
    pub tags: bool,
    /// Longest wait for GNU Radio to take one message.
    pub push_timeout: Duration,
}

/// Runs the bridge until the framed stream ends (its END_ACK confirms what was
/// forwarded). Returns the session's streams. The bridge first waits up to
/// `push_timeout` for a GNU Radio PULL Source to connect to its PUSH socket, and only
/// then connects to the simulator and sends READY.
pub fn run_bridge(options: BridgeOptions) -> Result<Vec<ReceivedStream>, FramedError> {
    let ctx = zmq::Context::new();
    let push = ctx.socket(zmq::PUSH)?;
    push.set_linger(i32::try_from(options.push_timeout.as_millis()).unwrap_or(i32::MAX))?;
    push.set_sndtimeo(i32::try_from(options.push_timeout.as_millis()).unwrap_or(i32::MAX))?;
    push.set_sndhwm(4)?;
    // Announce to the simulator only once GNU Radio is connected: a real-time run
    // starts pacing at READY, and a PULL Source that connects later would hold the
    // first blocks past their delivery deadline (prompt 19 review).
    push.monitor(
        BRIDGE_MONITOR_ENDPOINT,
        zmq::SocketEvent::HANDSHAKE_SUCCEEDED as i32,
    )?;
    let monitor = ctx.socket(zmq::PAIR)?;
    monitor.connect(BRIDGE_MONITOR_ENDPOINT)?;
    push.bind(&options.push_endpoint)?;
    wait_for_peer(&monitor, &options.push_endpoint, options.push_timeout)?;
    let receiver = FramedReceiver::connect(options.framed)?;
    let selected = match &options.stream {
        Some(name) => receiver
            .streams()
            .iter()
            .position(|s| &s.name == name)
            .ok_or_else(|| {
                FramedError::Protocol(format!("the session has no stream \"{name}\""))
            })?,
        None if receiver.streams().len() == 1 => 0,
        None => {
            return Err(FramedError::Protocol(
                "the session has several streams; choose one with --stream".into(),
            ));
        }
    } as u16;
    let streams_at_start: Vec<ReceivedStream> = receiver.streams().to_vec();
    let mut first = true;
    let tags = options.tags;
    receiver.run(|header: &DataHeader, payload: &[u8]| {
        if header.stream != selected {
            return Ok(());
        }
        let mut msg = Vec::with_capacity(payload.len() + 128);
        if tags {
            let t = if first {
                start_tags(
                    header.first_sample,
                    header.timestamp,
                    &streams_at_start[usize::from(selected)],
                )
            } else {
                Vec::new()
            };
            msg.extend_from_slice(&tag_header(header.first_sample, &t));
        }
        first = false;
        msg.extend_from_slice(payload);
        push.send(msg, 0).map_err(|e| match e {
            zmq::Error::EAGAIN => FramedError::Timeout("GNU Radio did not take a block".into()),
            e => e.into(),
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The bridge announces itself to the simulator only after a PULL peer connects:
    /// with none it fails with a clear error; with one it goes on to the framed
    /// session (which then times out here, as no simulator runs).
    #[test]
    fn the_bridge_waits_for_a_pull_source_before_announcing() {
        let dir = std::env::temp_dir().join(format!("iqgrb-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let push = format!("ipc://{}", dir.join("p.ipc").display());
        let framed = format!("ipc://{}", dir.join("f.ipc").display());
        let options = |push: &str| {
            let mut f = ReceiverOptions::new(framed.clone(), "gnuradio");
            f.timeout = Duration::from_millis(300);
            BridgeOptions {
                framed: f,
                push_endpoint: push.to_owned(),
                stream: None,
                tags: false,
                push_timeout: Duration::from_millis(300),
            }
        };
        let error = run_bridge(options(&push)).unwrap_err().to_string();
        assert!(error.contains("no GNU Radio ZMQ PULL Source"), "{error}");

        let ctx = zmq::Context::new();
        let pull = ctx.socket(zmq::PULL).unwrap();
        pull.set_linger(0).unwrap();
        let push2 = format!("ipc://{}", dir.join("p2.ipc").display());
        pull.connect(&push2).unwrap();
        let mut o = options(&push2);
        o.push_timeout = Duration::from_secs(10);
        let error = run_bridge(o).unwrap_err().to_string();
        assert!(!error.contains("PULL Source"), "{error}");
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn pmt_serialization_matches_gnu_radio_bytes() {
        // Reference bytes from pmt::serialize_str in GNU Radio 3.10.
        let mut out = Vec::new();
        Pmt::Symbol("rx_rate".into()).serialize(&mut out);
        assert_eq!(out, b"\x02\x00\x07rx_rate");
        out.clear();
        Pmt::Double(1.0).serialize(&mut out);
        assert_eq!(out, [0x04, 0x3f, 0xf0, 0, 0, 0, 0, 0, 0]);
        out.clear();
        Pmt::Tuple(vec![Pmt::Uint64(5), Pmt::Double(0.5)]).serialize(&mut out);
        assert_eq!(
            out,
            [
                0x0c, 0, 0, 0, 2, 0x0b, 0, 0, 0, 0, 0, 0, 0, 5, 0x04, 0x3f, 0xe0, 0, 0, 0, 0, 0, 0
            ]
        );
    }

    #[test]
    fn tag_header_layout() {
        let h = tag_header(
            7,
            &[GrTag {
                offset: 7,
                key: "k".into(),
                value: Pmt::Double(2.0),
            }],
        );
        assert_eq!(&h[..3], &[0xf0, 0x5f, 0x01]);
        assert_eq!(u64::from_le_bytes(h[3..11].try_into().unwrap()), 7);
        assert_eq!(u64::from_le_bytes(h[11..19].try_into().unwrap()), 1);
        assert_eq!(u64::from_le_bytes(h[19..27].try_into().unwrap()), 7);
        assert_eq!(&h[27..31], b"\x02\x00\x01k");
        assert_eq!(h[31], 0x04);
        assert_eq!(*h.last().unwrap(), 0x01);
        assert_eq!(h.len(), 27 + 4 + 9 + 1);
    }
}
