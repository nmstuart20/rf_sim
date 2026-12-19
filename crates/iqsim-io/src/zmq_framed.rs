//! Strict framed-IQ delivery over ZMQ ROUTER/DEALER, and its reference consumer
//! (contracts §7, `docs/transport.md`, wire format in [`iqsim_contracts::iqframe`]).
//!
//! # Sender ([`FramedSender`])
//!
//! - Binds a ROUTER with `ROUTER_MANDATORY` (a send to an absent peer is an error,
//!   never a silent drop), `LINGER 0`, bounded high-water marks and ZMTP heartbeats
//!   (1 s interval, 3 s timeout), so a dead link is dropped and the next send to it
//!   fails. Connection loss is detected by that send error or by the block's
//!   acknowledgement deadline, whichever comes first.
//! - [`FramedSender::wait_ready`] waits for a READY from **every** configured
//!   consumer (protocol synchronization, no startup sleeps), then sends each an ACCEPT
//!   with a fresh session id and every stream's context. A READY from an unknown
//!   consumer gets an ERROR and is ignored.
//! - **Every connection announces itself.** The sender counts successful ZMTP
//!   handshakes (socket monitor) against READY messages from any peer. Before ACCEPT
//!   a consumer may take until the startup deadline to send READY. After ACCEPT a new
//!   connection without READY within [`ANNOUNCE_TIMEOUT`] fails the sender, and so
//!   does a READY from an accepted consumer (a reconnect). A consumer therefore cannot resume a
//!   session over a new connection, even when libzmq reconnects it transparently.
//!   [`FramedSender::finish`] also waits out a connection that is still unannounced.
//! - [`FramedSender::send_block`] sends one block to every consumer (explicit fan-out:
//!   each consumer has its own session, window and acknowledgement state). It first
//!   waits, until the send deadline, for room in that consumer's window (outstanding
//!   blocks and bytes; a block larger than the byte window is an error). Each sent
//!   block carries an acknowledgement deadline; an ACK handled after it is a timeout
//!   just as a missing one (the sender handles messages at every block, every
//!   window wait and while finishing). A cumulative ACK beyond what that consumer was
//!   sent is a protocol violation. Any expired acknowledgement, disconnect, consumer ERROR, repeated READY (a reconnect)
//!   or protocol violation fails the sender permanently: a failed session never
//!   resumes as successful.
//! - [`FramedSender::finish`] sends END with each stream's block and sample counts and
//!   requires, by its deadline, an END_ACK from every consumer whose counts and SHA-256
//!   of the received sample bytes equal the sent ones; acknowledgement deadlines of
//!   blocks still outstanding keep running until then. An END_ACK before END, a
//!   second one or one that does not match fails the sender. Only that confirms the
//!   stream: queueing a message proves nothing.
//!
//! # Consumer ([`FramedReceiver`])
//!
//! Connects a DEALER whose routing id is its consumer name, sends READY, waits for
//! ACCEPT, then checks every DATA header (session, stream, contiguous block sequence
//! and first sample index, datatype, context version), hashes the payload, and sends
//! cumulative ACKs. A block is acknowledged when the caller asks for the next event,
//! after it has handled the block, so a slow caller holds the sender's window. On END
//! it checks the counts and replies END_ACK with its hashes. Any discontinuity is an
//! ERROR to the sender and an error to the caller. A connection lost after ACCEPT
//! (reported by a socket monitor, with ZMTP heartbeats on both ends) ends the session
//! with an error, even though libzmq would reconnect on its own: a session never
//! resumes. Sends wait at most the timeout, and the socket lingers that long so the
//! END_ACK leaves before it closes.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use iqsim_contracts::iqframe::{
    DataHeader, Datatype, FrameError, Message, StreamContext, UtcTime, encode_data_header,
    error_code,
};
use sha2::{Digest, Sha256};

/// Failure of a framed-IQ sender or consumer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FramedError {
    /// A ZMQ call failed.
    Zmq(String),
    /// A message did not decode.
    Frame(FrameError),
    /// Not every consumer sent READY in time.
    StartupTimeout {
        /// Consumers still missing.
        missing: Vec<String>,
    },
    /// A consumer disconnected (or was unreachable) during the session.
    Disconnected(String),
    /// A consumer's window stayed full until the send deadline (slow consumer).
    Backpressure {
        /// The consumer.
        consumer: String,
        /// Outstanding blocks at the deadline.
        outstanding: usize,
    },
    /// A block was not acknowledged by its deadline (lost ACK, stalled consumer).
    AckTimeout {
        /// The consumer.
        consumer: String,
        /// Stream index.
        stream: u16,
        /// The oldest unacknowledged block.
        block: u64,
    },
    /// The peer broke the protocol.
    Protocol(String),
    /// The peer reported an error.
    Remote {
        /// Error code.
        code: u16,
        /// Its message.
        message: String,
    },
    /// The END_ACK did not confirm what was sent.
    Mismatch(String),
    /// The sender already failed; it cannot be used again.
    Failed(String),
    /// A consumer timed out waiting for the sender.
    Timeout(String),
}

impl std::fmt::Display for FramedError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Zmq(e) => write!(f, "ZMQ: {e}"),
            Self::Frame(e) => write!(f, "{e}"),
            Self::StartupTimeout { missing } => {
                write!(f, "consumers never sent READY: {}", missing.join(", "))
            }
            Self::Disconnected(c) => write!(f, "consumer {c} disconnected"),
            Self::Backpressure {
                consumer,
                outstanding,
            } => write!(
                f,
                "consumer {consumer} did not drain its window ({outstanding} blocks outstanding) before the deadline"
            ),
            Self::AckTimeout {
                consumer,
                stream,
                block,
            } => write!(
                f,
                "consumer {consumer} did not acknowledge stream {stream} block {block} by its deadline"
            ),
            Self::Protocol(m) => write!(f, "framed-IQ protocol violation: {m}"),
            Self::Remote { code, message } => write!(f, "peer error {code}: {message}"),
            Self::Mismatch(m) => write!(f, "end-of-stream confirmation mismatch: {m}"),
            Self::Failed(m) => write!(f, "the framed sink already failed: {m}"),
            Self::Timeout(m) => write!(f, "timed out: {m}"),
        }
    }
}

impl std::error::Error for FramedError {}

impl From<zmq::Error> for FramedError {
    fn from(e: zmq::Error) -> Self {
        Self::Zmq(e.to_string())
    }
}

impl From<FrameError> for FramedError {
    fn from(e: FrameError) -> Self {
        Self::Frame(e)
    }
}

/// Configuration of a [`FramedSender`].
#[derive(Clone, Debug)]
pub struct FramedConfig {
    /// ROUTER bind endpoint (`tcp://host:port`, `tcp://127.0.0.1:*`, `ipc://path`).
    pub endpoint: String,
    /// Required consumers.
    pub consumers: Vec<String>,
    /// Most unacknowledged blocks per consumer (all streams together).
    pub window_blocks: usize,
    /// Most unacknowledged payload bytes per consumer.
    pub window_bytes: u64,
    /// UTC of reported time 0 (whole seconds, nanoseconds).
    pub epoch: (i64, u32),
    /// (name, context) per stream, in stream-index order.
    pub streams: Vec<(String, StreamContext)>,
}

#[derive(Debug)]
struct Outstanding {
    stream: u16,
    seq: u64,
    bytes: u64,
    deadline: Instant,
}

#[derive(Debug)]
struct Session {
    name: String,
    id: u64,
    ready: bool,
    outstanding: VecDeque<Outstanding>,
    bytes: u64,
    /// Next expected block per stream, as acknowledged.
    acked: Vec<u64>,
    /// Blocks sent to this consumer per stream (its own frontier: a cumulative ACK
    /// beyond it is impossible).
    sent: Vec<u64>,
    end_ack: Option<Vec<StreamConfirmation>>,
}

/// One stream of an END_ACK: (index, blocks, samples, SHA-256).
type StreamConfirmation = (u16, u64, u64, [u8; 32]);

#[derive(Debug)]
struct SentStream {
    blocks: u64,
    samples: u64,
    sha: Sha256,
}

/// Per-stream totals of a finished sender.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FramedSummary {
    /// Stream name.
    pub name: String,
    /// Blocks sent and acknowledged.
    pub blocks: u64,
    /// Samples sent and acknowledged.
    pub samples: u64,
    /// SHA-256 of the sample bytes, confirmed by every consumer.
    pub sha256: [u8; 32],
}

/// Counters of a sender (telemetry; not part of any deterministic hash).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FramedCounters {
    /// DATA messages sent (all consumers).
    pub data_messages: u64,
    /// Payload bytes sent (all consumers).
    pub payload_bytes: u64,
    /// Header bytes sent (all consumers).
    pub header_bytes: u64,
    /// ACK messages received.
    pub acks: u64,
    /// Time spent waiting for window room, ns.
    pub window_wait_ns: u64,
}

/// The strict framed-IQ sender (module docs).
pub struct FramedSender {
    _ctx: zmq::Context,
    socket: zmq::Socket,
    /// Connection events of `socket` (successful ZMTP handshakes).
    monitor: zmq::Socket,
    /// Connections that completed a handshake, and READY messages received (from
    /// any peer): every connection must announce itself.
    handshakes: u64,
    announced: u64,
    /// Connections still unannounced at ACCEPT: tolerated (before ACCEPT a consumer
    /// may take until `startup_timeout` to send READY, and only a connection made
    /// after ACCEPT can resume a session).
    tolerated: u64,
    /// Since when more connections than announcements have been seen.
    unannounced_since: Option<Instant>,
    config: FramedConfig,
    sessions: Vec<Session>,
    streams: Vec<SentStream>,
    failed: Option<FramedError>,
    accepted: bool,
    /// The END_ACK every consumer must return, set when END is sent.
    end_expected: Option<Vec<StreamConfirmation>>,
    counters: FramedCounters,
}

impl std::fmt::Debug for FramedSender {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FramedSender")
            .field("endpoint", &self.config.endpoint)
            .field("consumers", &self.config.consumers)
            .field("failed", &self.failed)
            .finish_non_exhaustive()
    }
}

/// The inproc endpoint of a sender's connection monitor (per context).
const SENDER_MONITOR_ENDPOINT: &str = "inproc://iqsf-sender-monitor";

/// Longest time a connection may go without READY (contracts §7).
pub const ANNOUNCE_TIMEOUT: Duration = Duration::from_secs(2);

/// The inproc endpoint of a receiver's connection monitor (per context).
const MONITOR_ENDPOINT: &str = "inproc://iqsf-monitor";

/// Most incoming messages one service pass handles.
const SERVICE_BATCH: usize = 256;

/// Fails if a record leaves the window after its deadline: an acknowledgement counts
/// only when the sender handles it in time (it services at every block, at every
/// window wait and while finishing).
fn retire_check(name: &str, o: &Outstanding, now: Instant) -> Result<(), FramedError> {
    if o.deadline < now {
        return Err(FramedError::AckTimeout {
            consumer: name.to_owned(),
            stream: o.stream,
            block: o.seq,
        });
    }
    Ok(())
}

fn session_id(index: usize) -> u64 {
    // Unique per run and consumer, never 0. Transport metadata only.
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos());
    let mut h = Sha256::new();
    h.update(now.to_le_bytes());
    h.update(std::process::id().to_le_bytes());
    h.update((index as u64).to_le_bytes());
    let d = h.finalize();
    u64::from_le_bytes(d[..8].try_into().expect("8 bytes")).max(1)
}

impl FramedSender {
    /// Binds the ROUTER. Nothing is sent until [`Self::wait_ready`].
    pub fn bind(config: FramedConfig) -> Result<Self, FramedError> {
        if config.consumers.is_empty() || config.window_blocks == 0 || config.window_bytes == 0 {
            return Err(FramedError::Protocol(
                "a framed sink needs consumers and non-zero windows".into(),
            ));
        }
        let ctx = zmq::Context::new();
        let socket = ctx.socket(zmq::ROUTER)?;
        socket.set_router_mandatory(true)?;
        socket.set_linger(0)?;
        // Room for every window in flight plus control messages; the windows, not
        // the HWM, bound memory.
        let hwm = i32::try_from((config.window_blocks + 16) * 2 * config.streams.len().max(1))
            .unwrap_or(i32::MAX);
        socket.set_sndhwm(hwm)?;
        socket.set_rcvhwm(hwm)?;
        socket.set_heartbeat_ivl(1000)?;
        socket.set_heartbeat_timeout(3000)?;
        // Every connection must send READY (contracts §7), so a reconnect is never
        // silent: count successful handshakes. This context is the sender's own, so
        // the inproc name is unique.
        socket.monitor(
            SENDER_MONITOR_ENDPOINT,
            zmq::SocketEvent::HANDSHAKE_SUCCEEDED as i32,
        )?;
        let monitor = ctx.socket(zmq::PAIR)?;
        monitor.connect(SENDER_MONITOR_ENDPOINT)?;
        socket.bind(&config.endpoint)?;
        let sessions = config
            .consumers
            .iter()
            .enumerate()
            .map(|(i, name)| Session {
                name: name.clone(),
                id: session_id(i),
                ready: false,
                outstanding: VecDeque::new(),
                bytes: 0,
                acked: vec![0; config.streams.len()],
                sent: vec![0; config.streams.len()],
                end_ack: None,
            })
            .collect();
        let streams = config
            .streams
            .iter()
            .map(|_| SentStream {
                blocks: 0,
                samples: 0,
                sha: Sha256::new(),
            })
            .collect();
        Ok(Self {
            _ctx: ctx,
            socket,
            monitor,
            handshakes: 0,
            announced: 0,
            tolerated: 0,
            unannounced_since: None,
            config,
            sessions,
            streams,
            failed: None,
            accepted: false,
            end_expected: None,
            counters: FramedCounters::default(),
        })
    }

    /// The bound endpoint (resolves a wildcard port).
    pub fn endpoint(&self) -> Result<String, FramedError> {
        match self.socket.get_last_endpoint()? {
            Ok(s) => Ok(s),
            Err(_) => Err(FramedError::Zmq("endpoint is not UTF-8".into())),
        }
    }

    /// Telemetry counters.
    pub fn counters(&self) -> FramedCounters {
        self.counters
    }

    fn fail(&mut self, e: FramedError) -> FramedError {
        if self.failed.is_none() {
            // Best effort: tell every consumer the session is over.
            let msg = e.to_string();
            for i in 0..self.sessions.len() {
                let s = &self.sessions[i];
                if s.ready {
                    let m = Message::Error {
                        session: s.id,
                        code: error_code::SINK_FAILED,
                        message: msg.clone(),
                    };
                    let id = s.name.clone().into_bytes();
                    let _ = self.send_frames(&id, &m.encode(), zmq::DONTWAIT);
                }
            }
            self.failed = Some(e.clone());
        }
        e
    }

    fn check_failed(&self) -> Result<(), FramedError> {
        match &self.failed {
            Some(e) => Err(FramedError::Failed(e.to_string())),
            None => Ok(()),
        }
    }

    fn send_frames<F: AsRef<[u8]>>(
        &self,
        identity: &[u8],
        frames: &[F],
        flags: i32,
    ) -> Result<(), zmq::Error> {
        self.socket.send(identity, flags | zmq::SNDMORE)?;
        let last = frames.len() - 1;
        for (i, f) in frames.iter().enumerate() {
            let more = if i < last { zmq::SNDMORE } else { 0 };
            self.socket.send(f.as_ref(), flags | more)?;
        }
        Ok(())
    }

    /// Sends to one consumer, retrying a full queue until `deadline`.
    fn send_to<F: AsRef<[u8]>>(
        &mut self,
        consumer: usize,
        frames: &[F],
        deadline: Instant,
    ) -> Result<(), FramedError> {
        let identity = self.sessions[consumer].name.clone().into_bytes();
        loop {
            match self.send_frames(&identity, frames, zmq::DONTWAIT) {
                Ok(()) => return Ok(()),
                Err(zmq::Error::EAGAIN) => {
                    if Instant::now() >= deadline {
                        return Err(FramedError::Backpressure {
                            consumer: self.sessions[consumer].name.clone(),
                            outstanding: self.sessions[consumer].outstanding.len(),
                        });
                    }
                    self.service(Duration::from_micros(200))?;
                }
                Err(zmq::Error::EHOSTUNREACH) => {
                    return Err(FramedError::Disconnected(
                        self.sessions[consumer].name.clone(),
                    ));
                }
                Err(e) => return Err(e.into()),
            }
        }
    }

    /// Handles pending incoming messages (at most [`SERVICE_BATCH`] per call, so a
    /// flood of messages cannot hold the caller past its own deadline checks),
    /// waiting up to `wait` for the first.
    fn service(&mut self, wait: Duration) -> Result<(), FramedError> {
        let ms = i64::try_from(wait.as_millis()).unwrap_or(i64::MAX);
        // Sub-millisecond waits poll without blocking, then yield briefly.
        let n = self.socket.poll(zmq::POLLIN, ms)?;
        if n == 0 && ms == 0 && !wait.is_zero() {
            std::thread::sleep(wait);
        }
        for _ in 0..SERVICE_BATCH {
            let frames = match self.socket.recv_multipart(zmq::DONTWAIT) {
                Ok(f) => f,
                Err(zmq::Error::EAGAIN) => break,
                Err(e) => return Err(e.into()),
            };
            self.handle(frames)?;
        }
        self.check_announcements(Instant::now())
    }

    /// Counts new handshakes. After ACCEPT, fails if a connection made since then
    /// stays unannounced (no READY) for [`ANNOUNCE_TIMEOUT`]: it can only be a consumer
    /// that reconnected without announcing itself, which would silently resume its
    /// session. Before ACCEPT only `startup_timeout` applies.
    fn check_announcements(&mut self, now: Instant) -> Result<(), FramedError> {
        self.drain_monitor()?;
        if !self.accepted || self.handshakes <= self.announced + self.tolerated {
            self.unannounced_since = None;
            return Ok(());
        }
        let since = *self.unannounced_since.get_or_insert(now);
        if now.duration_since(since) > ANNOUNCE_TIMEOUT {
            return Err(FramedError::Protocol(format!(
                "a connection made after ACCEPT sent no READY within {ANNOUNCE_TIMEOUT:?}: \
                 every connection, a reconnect included, must announce itself, and a \
                 reconnect never resumes a session"
            )));
        }
        Ok(())
    }

    /// Reads pending connection events, counting successful handshakes.
    fn drain_monitor(&mut self) -> Result<(), FramedError> {
        loop {
            match self.monitor.recv_multipart(zmq::DONTWAIT) {
                Ok(frames) => {
                    let event = frames
                        .first()
                        .filter(|f| f.len() >= 2)
                        .map(|f| u16::from_le_bytes([f[0], f[1]]));
                    if event == Some(zmq::SocketEvent::HANDSHAKE_SUCCEEDED as u16) {
                        self.handshakes += 1;
                    }
                }
                Err(zmq::Error::EAGAIN) => return Ok(()),
                Err(e) => return Err(e.into()),
            }
        }
    }

    fn handle(&mut self, frames: Vec<Vec<u8>>) -> Result<(), FramedError> {
        let Some((identity, rest)) = frames.split_first() else {
            return Ok(());
        };
        let refs: Vec<&[u8]> = rest.iter().map(Vec::as_slice).collect();
        let who = String::from_utf8_lossy(identity).into_owned();
        let Some(index) = self
            .sessions
            .iter()
            .position(|s| s.name.as_bytes() == identity.as_slice())
        else {
            // An unknown consumer: tell it, ignore it. Its READY still announces its
            // connection.
            if matches!(Message::decode(&refs), Ok(Message::Ready { .. })) {
                self.announced += 1;
            }
            let m = Message::Error {
                session: 0,
                code: error_code::UNKNOWN_CONSUMER,
                message: format!("consumer \"{who}\" is not configured for this sink"),
            };
            let _ = self.send_frames(identity, &m.encode(), zmq::DONTWAIT);
            return Ok(());
        };
        let msg = Message::decode(&refs)?;
        let s = &mut self.sessions[index];
        match msg {
            Message::Ready { consumer } => {
                self.announced += 1;
                if consumer != s.name {
                    return Err(FramedError::Protocol(format!(
                        "READY names \"{consumer}\" on routing id \"{}\"",
                        s.name
                    )));
                }
                if s.ready {
                    return Err(FramedError::Protocol(format!(
                        "consumer {} sent READY again (a reconnect): a failed session cannot resume",
                        s.name
                    )));
                }
                s.ready = true;
            }
            Message::Ack {
                session,
                stream,
                next_block,
            } => {
                if session != s.id {
                    return Err(FramedError::Protocol(format!(
                        "ACK from {} for session {session:#x}, not {:#x}",
                        s.name, s.id
                    )));
                }
                let st = usize::from(stream);
                let sent = s.sent.get(st).copied().ok_or_else(|| {
                    FramedError::Protocol(format!("ACK for unknown stream {stream}"))
                })?;
                if next_block > sent || next_block < s.acked[st] {
                    return Err(FramedError::Protocol(format!(
                        "ACK from {} for stream {stream} block {next_block} (sent {sent}, acknowledged {})",
                        s.name, s.acked[st]
                    )));
                }
                s.acked[st] = next_block;
                // Release every acknowledged block of that stream, each in time.
                let now = Instant::now();
                for o in s
                    .outstanding
                    .iter()
                    .filter(|o| o.stream == stream && o.seq < next_block)
                {
                    retire_check(&s.name, o, now)?;
                }
                let mut freed = 0;
                s.outstanding.retain(|o| {
                    let keep = !(o.stream == stream && o.seq < next_block);
                    if !keep {
                        freed += o.bytes;
                    }
                    keep
                });
                s.bytes -= freed;
                self.counters.acks += 1;
            }
            Message::EndAck { session, streams } => {
                if session != s.id {
                    return Err(FramedError::Protocol(format!(
                        "END_ACK from {} for another session",
                        s.name
                    )));
                }
                let Some(expected) = &self.end_expected else {
                    return Err(FramedError::Protocol(format!(
                        "END_ACK from {} before END",
                        s.name
                    )));
                };
                if s.end_ack.is_some() {
                    return Err(FramedError::Protocol(format!(
                        "second END_ACK from {}",
                        s.name
                    )));
                }
                if streams != *expected {
                    return Err(FramedError::Mismatch(format!(
                        "consumer {} confirmed {streams:?}, sent {expected:?}",
                        s.name
                    )));
                }
                // A matching confirmation covers every block, each in time.
                let now = Instant::now();
                for o in &s.outstanding {
                    retire_check(&s.name, o, now)?;
                }
                s.end_ack = Some(streams);
                s.outstanding.clear();
                s.bytes = 0;
            }
            Message::Error { code, message, .. } => {
                return Err(FramedError::Remote {
                    code,
                    message: format!("{}: {message}", s.name),
                });
            }
            other => {
                return Err(FramedError::Protocol(format!(
                    "unexpected message from {}: {other:?}",
                    s.name
                )));
            }
        }
        Ok(())
    }

    /// Fails on the first expired acknowledgement deadline.
    fn check_ack_deadlines(&self, now: Instant) -> Result<(), FramedError> {
        for s in &self.sessions {
            if let Some(o) = s.outstanding.iter().find(|o| o.deadline < now) {
                return Err(FramedError::AckTimeout {
                    consumer: s.name.clone(),
                    stream: o.stream,
                    block: o.seq,
                });
            }
        }
        Ok(())
    }

    /// Waits until every consumer has sent READY (or `deadline`), then accepts them.
    pub fn wait_ready(&mut self, deadline: Instant) -> Result<(), FramedError> {
        self.check_failed()?;
        let r = self.wait_ready_inner(deadline);
        r.map_err(|e| self.fail(e))
    }

    fn wait_ready_inner(&mut self, deadline: Instant) -> Result<(), FramedError> {
        while !self.sessions.iter().all(|s| s.ready) {
            let now = Instant::now();
            if now >= deadline {
                return Err(FramedError::StartupTimeout {
                    missing: self
                        .sessions
                        .iter()
                        .filter(|s| !s.ready)
                        .map(|s| s.name.clone())
                        .collect(),
                });
            }
            self.service((deadline - now).min(Duration::from_millis(50)))?;
        }
        // From here on every new connection must announce itself.
        self.drain_monitor()?;
        self.tolerated = self.handshakes.saturating_sub(self.announced);
        for i in 0..self.sessions.len() {
            let m = Message::Accept {
                session: self.sessions[i].id,
                epoch_unix_seconds: self.config.epoch.0,
                epoch_nanos: self.config.epoch.1,
                streams: self
                    .config
                    .streams
                    .iter()
                    .enumerate()
                    .map(|(k, (n, c))| (k as u16, n.clone(), c.clone()))
                    .collect(),
            };
            self.send_to(
                i,
                &m.encode(),
                deadline.max(Instant::now() + Duration::from_secs(1)),
            )?;
        }
        self.accepted = true;
        Ok(())
    }

    /// Sends one block of `stream` to every consumer (module docs). `payload` holds
    /// `sample_count` samples in the stream's datatype. The block must be accepted
    /// into every consumer's window by `send_deadline` and acknowledged by
    /// `ack_deadline`.
    #[allow(clippy::too_many_arguments)]
    pub fn send_block(
        &mut self,
        stream: usize,
        first_sample: u64,
        timestamp: UtcTime,
        payload: &[u8],
        sample_count: u32,
        send_deadline: Instant,
        ack_deadline: Instant,
    ) -> Result<(), FramedError> {
        self.check_failed()?;
        let r = self.send_block_inner(
            stream,
            first_sample,
            timestamp,
            payload,
            sample_count,
            send_deadline,
            ack_deadline,
        );
        r.map_err(|e| self.fail(e))
    }

    #[allow(clippy::too_many_arguments)]
    fn send_block_inner(
        &mut self,
        stream: usize,
        first_sample: u64,
        timestamp: UtcTime,
        payload: &[u8],
        sample_count: u32,
        send_deadline: Instant,
        ack_deadline: Instant,
    ) -> Result<(), FramedError> {
        if !self.accepted {
            return Err(FramedError::Protocol("send_block before wait_ready".into()));
        }
        let ctx = &self
            .config
            .streams
            .get(stream)
            .ok_or_else(|| FramedError::Protocol(format!("unknown stream {stream}")))?
            .1;
        if payload.len() != sample_count as usize * ctx.datatype.sample_bytes() {
            return Err(FramedError::Protocol(
                "payload length does not match the count".into(),
            ));
        }
        let header = DataHeader {
            session: 0,
            stream: stream as u16,
            datatype: ctx.datatype,
            byte_order: 0,
            context_version: ctx.version,
            block_seq: self.streams[stream].blocks,
            first_sample,
            sample_count,
            timestamp,
            payload_len: payload.len() as u32,
        };
        self.service(Duration::ZERO)?;
        self.check_ack_deadlines(Instant::now())?;
        let bytes = payload.len() as u64;
        if bytes > self.config.window_bytes {
            return Err(FramedError::Protocol(format!(
                "a block of {bytes} bytes exceeds the {}-byte window",
                self.config.window_bytes
            )));
        }
        // Count the block as sent before the fan-out: a consumer may acknowledge it
        // while it is still being sent to the next one. Any failure below fails the
        // sender for good, so the count never describes a partly sent block that a
        // later call builds on.
        let st = &mut self.streams[stream];
        st.blocks += 1;
        st.samples += u64::from(sample_count);
        st.sha.update(payload);
        for i in 0..self.sessions.len() {
            // Wait for room in this consumer's window.
            let wait_start = Instant::now();
            loop {
                let s = &self.sessions[i];
                let fits = s.outstanding.len() < self.config.window_blocks
                    && s.bytes + bytes <= self.config.window_bytes;
                if fits {
                    break;
                }
                let now = Instant::now();
                self.check_ack_deadlines(now)?;
                if now >= send_deadline {
                    return Err(FramedError::Backpressure {
                        consumer: s.name.clone(),
                        outstanding: s.outstanding.len(),
                    });
                }
                self.service((send_deadline - now).min(Duration::from_millis(1)))?;
            }
            self.counters.window_wait_ns += wait_start.elapsed().as_nanos() as u64;
            let mut h = header.clone();
            h.session = self.sessions[i].id;
            let head = encode_data_header(&h);
            self.counters.header_bytes += head.len() as u64;
            // ZMQ copies each frame once into its own message; nothing else is copied.
            self.send_to(i, &[head.as_slice(), payload], send_deadline)?;
            self.counters.data_messages += 1;
            self.counters.payload_bytes += bytes;
            let s = &mut self.sessions[i];
            s.outstanding.push_back(Outstanding {
                stream: stream as u16,
                seq: header.block_seq,
                bytes,
                deadline: ack_deadline,
            });
            s.bytes += bytes;
            s.sent[stream] += 1;
        }
        Ok(())
    }

    /// Waits for every acknowledgement, sends END and requires a matching END_ACK from
    /// every consumer by `deadline`.
    pub fn finish(mut self, deadline: Instant) -> Result<Vec<FramedSummary>, FramedError> {
        self.check_failed()?;
        let r = self.finish_inner(deadline);
        r.map_err(|e| self.fail(e))
    }

    fn finish_inner(&mut self, deadline: Instant) -> Result<Vec<FramedSummary>, FramedError> {
        if !self.accepted {
            return Err(FramedError::Protocol("finish before wait_ready".into()));
        }
        self.service(Duration::ZERO)?;
        self.check_ack_deadlines(Instant::now())?;
        let totals: Vec<(u16, u64, u64)> = self
            .streams
            .iter()
            .enumerate()
            .map(|(i, s)| (i as u16, s.blocks, s.samples))
            .collect();
        let hashes: Vec<[u8; 32]> = self
            .streams
            .iter()
            .map(|s| s.sha.clone().finalize().into())
            .collect();
        // Set before END goes out: an END_ACK is valid only after END, and only if it
        // matches.
        self.end_expected = Some(
            totals
                .iter()
                .zip(&hashes)
                .map(|(&(i, b, n), h)| (i, b, n, *h))
                .collect(),
        );
        for i in 0..self.sessions.len() {
            let m = Message::End {
                session: self.sessions[i].id,
                streams: totals.clone(),
            };
            self.send_to(i, &m.encode(), deadline)?;
        }
        while self.sessions.iter().any(|s| s.end_ack.is_none()) {
            let now = Instant::now();
            self.check_ack_deadlines(now)?;
            if now >= deadline {
                let missing: Vec<_> = self
                    .sessions
                    .iter()
                    .filter(|s| s.end_ack.is_none())
                    .map(|s| s.name.clone())
                    .collect();
                return Err(FramedError::Timeout(format!(
                    "no end-of-stream acknowledgement from {}",
                    missing.join(", ")
                )));
            }
            self.service((deadline - now).min(Duration::from_millis(5)))?;
        }
        // A connection still unannounced may be a consumer that reconnected silently:
        // it must announce itself, or the sender fails (`check_announcements`).
        self.check_announcements(Instant::now())?;
        while self.unannounced_since.is_some() {
            let now = Instant::now();
            if now >= deadline {
                return Err(FramedError::Timeout(
                    "a connection is still unannounced at end of stream".into(),
                ));
            }
            self.service((deadline - now).min(Duration::from_millis(5)))?;
        }
        // Every END_ACK was checked against `end_expected` on arrival.
        Ok(self
            .config
            .streams
            .iter()
            .zip(&self.streams)
            .zip(hashes)
            .map(|(((name, _), s), sha256)| FramedSummary {
                name: name.clone(),
                blocks: s.blocks,
                samples: s.samples,
                sha256,
            })
            .collect())
    }
}

/// Options of a [`FramedReceiver`].
pub struct ReceiverOptions {
    /// The sender's endpoint.
    pub endpoint: String,
    /// This consumer's name (its routing id).
    pub consumer: String,
    /// Longest wait for any message from the sender.
    pub timeout: Duration,
    /// Acknowledge every this many blocks per stream (1 = every block). END always
    /// gets a final cumulative ACK first.
    pub ack_every: u64,
    /// Test hook: return false to drop (not send) an ACK `(stream, next_block)`.
    pub ack_filter: Option<Box<dyn FnMut(u16, u64) -> bool + Send>>,
}

impl ReceiverOptions {
    /// Defaults: 10 s timeout, ACK every block, no filter.
    pub fn new(endpoint: impl Into<String>, consumer: impl Into<String>) -> Self {
        Self {
            endpoint: endpoint.into(),
            consumer: consumer.into(),
            timeout: Duration::from_secs(10),
            ack_every: 1,
            ack_filter: None,
        }
    }
}

/// One stream as the consumer sees it.
#[derive(Clone, Debug)]
pub struct ReceivedStream {
    /// Stream index.
    pub index: u16,
    /// Stream name.
    pub name: String,
    /// Current context.
    pub context: StreamContext,
    /// Blocks received.
    pub blocks: u64,
    /// Samples received.
    pub samples: u64,
    /// Timestamp of the first block, if any.
    pub first_timestamp: Option<UtcTime>,
    sha: Sha256,
}

impl ReceivedStream {
    /// SHA-256 of every payload byte received so far.
    pub fn sha256(&self) -> [u8; 32] {
        self.sha.clone().finalize().into()
    }
}

/// What [`FramedReceiver::next_event`] produced.
#[derive(Debug)]
pub enum Received {
    /// A block (checked and hashed; acknowledged, as configured, at the next call).
    Block {
        /// The header.
        header: DataHeader,
        /// The payload.
        payload: Vec<u8>,
    },
    /// The stream ended and END_ACK was sent.
    End,
}

/// The reference strict consumer (module docs).
pub struct FramedReceiver {
    _ctx: zmq::Context,
    socket: zmq::Socket,
    /// Connection events of `socket` (DISCONNECTED only).
    monitor: zmq::Socket,
    options: ReceiverOptions,
    session: u64,
    epoch: (i64, u32),
    streams: Vec<ReceivedStream>,
    ended: bool,
    /// The ACK for the last block returned, sent once the caller asks for the next
    /// event (it has then handled the block).
    pending_ack: Option<(u16, u64)>,
}

impl std::fmt::Debug for FramedReceiver {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FramedReceiver")
            .field("consumer", &self.options.consumer)
            .field("session", &self.session)
            .finish_non_exhaustive()
    }
}

impl FramedReceiver {
    /// Connects, sends READY and waits for ACCEPT.
    pub fn connect(options: ReceiverOptions) -> Result<Self, FramedError> {
        let ctx = zmq::Context::new();
        let socket = ctx.socket(zmq::DEALER)?;
        socket.set_identity(options.consumer.as_bytes())?;
        let timeout_ms = i32::try_from(options.timeout.as_millis()).unwrap_or(i32::MAX);
        // Sends (ACK, END_ACK, ERROR) wait at most the timeout, and a dropped receiver
        // still flushes its final END_ACK for that long.
        socket.set_sndtimeo(timeout_ms)?;
        socket.set_linger(timeout_ms)?;
        socket.set_heartbeat_ivl(1000)?;
        socket.set_heartbeat_timeout(3000)?;
        socket.set_rcvhwm(0)?;
        // libzmq reconnects on its own (needed while the sender is not bound yet), but
        // a connection lost after ACCEPT must end the session: a transparent reconnect
        // would carry the old session on. The monitor reports the loss. This context
        // is this receiver's own, so the inproc name is unique.
        socket.monitor(MONITOR_ENDPOINT, zmq::SocketEvent::DISCONNECTED as i32)?;
        let monitor = ctx.socket(zmq::PAIR)?;
        monitor.connect(MONITOR_ENDPOINT)?;
        socket.connect(&options.endpoint)?;
        let ready = Message::Ready {
            consumer: options.consumer.clone(),
        };
        socket.send_multipart(ready.encode(), 0)?;
        let mut r = Self {
            _ctx: ctx,
            socket,
            monitor,
            options,
            session: 0,
            epoch: (0, 0),
            streams: Vec::new(),
            ended: false,
            pending_ack: None,
        };
        match r.recv()? {
            Message::Accept {
                session,
                epoch_unix_seconds,
                epoch_nanos,
                streams,
            } => {
                r.session = session;
                r.epoch = (epoch_unix_seconds, epoch_nanos);
                r.streams = streams
                    .into_iter()
                    .enumerate()
                    .map(|(k, (index, name, context))| {
                        if usize::from(index) != k {
                            return Err(FramedError::Protocol(
                                "stream indices are not in order".into(),
                            ));
                        }
                        Ok(ReceivedStream {
                            index,
                            name,
                            context,
                            blocks: 0,
                            samples: 0,
                            first_timestamp: None,
                            sha: Sha256::new(),
                        })
                    })
                    .collect::<Result<_, _>>()?;
                Ok(r)
            }
            Message::Error { code, message, .. } => Err(FramedError::Remote { code, message }),
            other => Err(FramedError::Protocol(format!(
                "expected ACCEPT, got {other:?}"
            ))),
        }
    }

    /// The session's streams.
    pub fn streams(&self) -> &[ReceivedStream] {
        &self.streams
    }

    /// The session id.
    pub fn session(&self) -> u64 {
        self.session
    }

    /// UTC of reported time 0.
    pub fn epoch(&self) -> (i64, u32) {
        self.epoch
    }

    fn recv(&mut self) -> Result<Message, FramedError> {
        let ms = i64::try_from(self.options.timeout.as_millis()).unwrap_or(i64::MAX);
        let lost = {
            let mut items = [
                self.socket.as_poll_item(zmq::POLLIN),
                self.monitor.as_poll_item(zmq::POLLIN),
            ];
            if zmq::poll(&mut items, ms)? == 0 {
                return Err(FramedError::Timeout(format!(
                    "no message from the sender within {:?}",
                    self.options.timeout
                )));
            }
            items[1].is_readable()
        };
        // A message already queued is still handled; a lost connection is reported
        // once nothing is left before it.
        if lost && self.socket.poll(zmq::POLLIN, 0)? == 0 {
            let _ = self.monitor.recv_multipart(0);
            return Err(FramedError::Disconnected(
                "connection to the sender lost: the session cannot resume".into(),
            ));
        }
        let frames = self.socket.recv_multipart(0)?;
        let refs: Vec<&[u8]> = frames.iter().map(Vec::as_slice).collect();
        Ok(Message::decode(&refs)?)
    }

    fn send(&self, m: &Message) -> Result<(), FramedError> {
        self.socket.send_multipart(m.encode(), 0)?;
        Ok(())
    }

    fn reject(&self, e: FramedError) -> FramedError {
        let _ = self.send(&Message::Error {
            session: self.session,
            code: error_code::DISCONTINUITY,
            message: e.to_string(),
        });
        e
    }

    fn ack(&mut self, stream: u16, next_block: u64) -> Result<(), FramedError> {
        if let Some(f) = self.options.ack_filter.as_mut()
            && !f(stream, next_block)
        {
            return Ok(());
        }
        self.send(&Message::Ack {
            session: self.session,
            stream,
            next_block,
        })
    }

    /// Acknowledges the previous block (the caller has handled it), then receives and
    /// checks the next block, or completes the stream.
    pub fn next_event(&mut self) -> Result<Received, FramedError> {
        if self.ended {
            return Ok(Received::End);
        }
        if let Some((stream, next)) = self.pending_ack.take() {
            self.ack(stream, next)?;
        }
        match self.recv()? {
            Message::Data { header, payload } => {
                if header.session != self.session {
                    return Err(self.reject(FramedError::Protocol(format!(
                        "DATA for session {:#x}, not {:#x}",
                        header.session, self.session
                    ))));
                }
                let Some(s) = self.streams.get_mut(usize::from(header.stream)) else {
                    return Err(self.reject(FramedError::Protocol(format!(
                        "DATA for unknown stream {}",
                        header.stream
                    ))));
                };
                let problem = if header.block_seq != s.blocks {
                    Some(format!(
                        "stream {} block {} after {} blocks (gap or reorder)",
                        s.name, header.block_seq, s.blocks
                    ))
                } else if header.first_sample != s.samples {
                    Some(format!(
                        "stream {} first sample {} after {} samples",
                        s.name, header.first_sample, s.samples
                    ))
                } else if header.datatype != s.context.datatype
                    || header.context_version != s.context.version
                {
                    Some(format!(
                        "stream {} datatype or context version changed",
                        s.name
                    ))
                } else {
                    None
                };
                if let Some(p) = problem {
                    return Err(self.reject(FramedError::Protocol(p)));
                }
                s.blocks += 1;
                s.samples += u64::from(header.sample_count);
                s.sha.update(&payload);
                if s.first_timestamp.is_none() {
                    s.first_timestamp = Some(header.timestamp);
                }
                let (stream, next) = (header.stream, s.blocks);
                if next % self.options.ack_every.max(1) == 0 {
                    self.pending_ack = Some((stream, next));
                }
                Ok(Received::Block { header, payload })
            }
            Message::Context {
                session,
                stream,
                context,
            } => {
                if session != self.session {
                    return Err(
                        self.reject(FramedError::Protocol("CONTEXT for another session".into()))
                    );
                }
                match self.streams.get_mut(usize::from(stream)) {
                    Some(s) if context.version > s.context.version => s.context = context,
                    _ => {
                        return Err(self.reject(FramedError::Protocol(
                            "CONTEXT for an unknown stream or an old version".into(),
                        )));
                    }
                }
                self.next_event()
            }
            Message::End { session, streams } => {
                if session != self.session {
                    return Err(
                        self.reject(FramedError::Protocol("END for another session".into()))
                    );
                }
                let mine: Vec<(u16, u64, u64)> = self
                    .streams
                    .iter()
                    .map(|s| (s.index, s.blocks, s.samples))
                    .collect();
                if mine != streams {
                    return Err(self.reject(FramedError::Mismatch(format!(
                        "END announces {streams:?}, received {mine:?}"
                    ))));
                }
                // A final cumulative ACK per stream, then the confirmation.
                for i in 0..self.streams.len() {
                    let (idx, b) = (self.streams[i].index, self.streams[i].blocks);
                    self.ack(idx, b)?;
                }
                let confirm = Message::EndAck {
                    session: self.session,
                    streams: self
                        .streams
                        .iter()
                        .map(|s| (s.index, s.blocks, s.samples, s.sha256()))
                        .collect(),
                };
                self.send(&confirm)?;
                self.ended = true;
                Ok(Received::End)
            }
            Message::Error { code, message, .. } => Err(FramedError::Remote { code, message }),
            other => Err(self.reject(FramedError::Protocol(format!("unexpected {other:?}")))),
        }
    }

    /// Receives until END, calling `on_block` for every block. Returns the streams.
    pub fn run(
        mut self,
        mut on_block: impl FnMut(&DataHeader, &[u8]) -> Result<(), FramedError>,
    ) -> Result<Vec<ReceivedStream>, FramedError> {
        loop {
            match self.next_event()? {
                Received::Block { header, payload } => on_block(&header, &payload)?,
                Received::End => return Ok(self.streams),
            }
        }
    }

    /// Sends an ERROR (consumer abort) and drops the session.
    pub fn abort(self, message: &str) {
        let _ = self.send(&Message::Error {
            session: self.session,
            code: error_code::CONSUMER_ABORT,
            message: message.to_owned(),
        });
    }
}

/// The datatype of a sample-format name (`ci16_le`, `cf32_le`).
pub fn datatype_of(name: &str) -> Option<Datatype> {
    match name {
        "ci16_le" => Some(Datatype::Ci16Le),
        "cf32_le" => Some(Datatype::Cf32Le),
        _ => None,
    }
}
