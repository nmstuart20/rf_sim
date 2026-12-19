//! VITA 49.2 IPv4 UDP producer and reference consumer.
//!
//! UDP send success says nothing about reception. Only the strict framed sink
//! provides sender-visible end-to-end confirmation (contracts §7). The receiver
//! can detect discontinuities between observations. Detecting a missing tail
//! additionally requires an expected sample count.

use iqsim_contracts::vita49::{
    ContextPacket, DataPacket, Packet, Payload, Profile, SampleFormat, Timestamp, Vita49Error,
    decode_with_format, packet_stream_id, samples_per_packet,
};
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, BTreeSet, VecDeque},
    fmt, io,
    net::{SocketAddr, UdpSocket},
    time::Duration,
};

const PS: u128 = 1_000_000_000_000;

/// Sender settings fixed for one stream.
#[derive(Clone, Debug)]
pub struct StreamConfig {
    /// Local name used in the summary.
    pub name: String,
    /// Unique wire identifier.
    pub stream_id: u32,
    /// Complex sample representation.
    pub format: SampleFormat,
    /// Exact nominal complex samples per second (numerator, denominator).
    pub sample_rate: (u64, u64),
    /// Receiver bandwidth in Hz.
    pub bandwidth_hz: f64,
    /// RF reference in Hz.
    pub rf_reference_hz: f64,
    /// Receiver gain in dB.
    pub gain_db: f64,
    /// Period in samples. Callers normally use one second of samples.
    pub context_interval_samples: u64,
}

/// Borrowed samples from a single receiver block.
#[derive(Clone, Copy, Debug)]
pub enum SamplesRef<'a> {
    /// Signed 16-bit I/Q.
    Ci16(&'a [[i16; 2]]),
    /// IEEE binary32 I/Q.
    Cf32(&'a [[f32; 2]]),
}

/// UDP or profile failure.
#[derive(Debug)]
pub enum Vita49IoError {
    /// Socket operation failed.
    Io(io::Error),
    /// Packet validation failed.
    Codec(Vita49Error),
    /// Invalid stream, rate, address or interval.
    InvalidConfig(&'static str),
    /// A block or stream changed representation.
    FormatMismatch,
    /// Received data before its context.
    MissingContext(u32),
    /// Strict receiver observed a discontinuity.
    Discontinuity {
        /// Affected wire stream.
        stream_id: u32,
        /// First anomalous observation.
        kind: Continuity,
    },
    /// No datagram arrived before the expected-count read deadline.
    Timeout,
    /// Sample index or time calculation exceeded its range.
    Overflow,
}

impl fmt::Display for Vita49IoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "VITA UDP I/O failed ({e})"),
            Self::Codec(e) => e.fmt(f),
            Self::InvalidConfig(msg) => write!(f, "invalid VITA configuration ({msg})"),
            Self::FormatMismatch => f.write_str("VITA sample format mismatch"),
            Self::MissingContext(id) => write!(f, "missing VITA context for stream {id}"),
            Self::Discontinuity { stream_id, kind } => {
                write!(f, "VITA stream {stream_id} discontinuity ({kind:?})")
            }
            Self::Timeout => f.write_str("VITA receive timed out"),
            Self::Overflow => f.write_str("VITA index or time overflow"),
        }
    }
}
impl std::error::Error for Vita49IoError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            Self::Codec(e) => Some(e),
            _ => None,
        }
    }
}
impl From<io::Error> for Vita49IoError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}
impl From<Vita49Error> for Vita49IoError {
    fn from(e: Vita49Error) -> Self {
        Self::Codec(e)
    }
}
type Result<T> = std::result::Result<T, Vita49IoError>;

/// Exact nominal rate. Split whole seconds before scaling to keep products
/// representable even for unreduced 64-bit ratios.
#[derive(Clone, Copy)]
struct Rate {
    num: u128,
    den: u128,
}
impl Rate {
    fn new((num, den): (u64, u64)) -> Result<Self> {
        if num == 0 || den == 0 {
            return Err(Vita49IoError::InvalidConfig("zero rate component"));
        }
        Ok(Self {
            num: num.into(),
            den: den.into(),
        })
    }
    fn offset(self, samples: u64) -> Result<i128> {
        let n = u128::from(samples) * self.den;
        let whole = (n / self.num)
            .checked_mul(PS)
            .ok_or(Vita49IoError::Overflow)?;
        whole
            .checked_add((n % self.num) * PS / self.num)
            .and_then(|x| x.try_into().ok())
            .ok_or(Vita49IoError::Overflow)
    }
    // Nearest number of samples in a positive gap between UTC labels.
    fn estimate(self, delta: u128) -> u64 {
        let n = delta / PS * self.num;
        let fraction = (n % self.den) * PS + (delta % PS) * self.num;
        let divisor = self.den * PS;
        (n / self.den + (fraction + divisor / 2) / divisor)
            .try_into()
            .unwrap_or(u64::MAX)
    }
    fn half_period(self) -> u128 {
        PS * self.den / (2 * self.num)
    }
}

#[derive(Default)]
struct Recording {
    samples: u64,
    hash: Sha256,
    scratch: Vec<u8>,
}
impl Recording {
    fn append(&mut self, payload: &Payload) -> Result<()> {
        self.samples = self
            .samples
            .checked_add(payload.len() as u64)
            .ok_or(Vita49IoError::Overflow)?;
        self.scratch.clear();
        match payload {
            Payload::Sc16(v) => {
                for item in v.iter().flatten() {
                    self.scratch.extend_from_slice(&item.to_le_bytes())
                }
            }
            Payload::Cf32(v) => {
                for item in v.iter().flatten() {
                    self.scratch.extend_from_slice(&item.to_le_bytes())
                }
            }
        }
        self.hash.update(&self.scratch);
        Ok(())
    }
    fn digest(&self) -> String {
        hex::encode(self.hash.clone().finalize())
    }
}

/// Per-stream production totals in configuration order.
#[derive(Debug, PartialEq, Eq)]
pub struct StreamSummary {
    /// Configured stream name.
    pub name: String,
    /// Wire identifier.
    pub stream_id: u32,
    /// Data datagrams sent.
    pub packets: u64,
    /// Context datagrams sent.
    pub context_packets: u64,
    /// UDP payload bytes across both packet types.
    pub datagram_bytes: u64,
    /// Complex samples sent.
    pub samples: u64,
    /// Lowercase SHA-256 of little-endian sample bytes only.
    pub sha256: String,
}

struct Output {
    config: StreamConfig,
    rate: Rate,
    limit: usize,
    context: ContextPacket,
    data: DataPacket,
    last_interval: Option<u64>,
    packets: u64,
    contexts: u64,
    bytes: u64,
    recording: Recording,
}

/// One UDP socket shared by independently numbered streams.
pub struct Vita49Sender {
    socket: UdpSocket,
    dest: SocketAddr,
    packetizer: Packetizer,
}

struct Packetizer {
    outputs: Vec<Output>,
    bytes: Vec<u8>,
}
fn send(mut emit: impl FnMut(&[u8]) -> io::Result<usize>, bytes: &[u8]) -> Result<u64> {
    let n = emit(bytes)?;
    if n != bytes.len() {
        return Err(io::Error::new(io::ErrorKind::WriteZero, "short VITA datagram").into());
    }
    Ok(n as u64)
}

impl Vita49Sender {
    /// Validate the profile and all stream contexts, then bind an IPv4 socket.
    pub fn new(
        dest: SocketAddr,
        bind: SocketAddr,
        profile: Profile,
        streams: Vec<StreamConfig>,
    ) -> Result<Self> {
        if !dest.is_ipv4() || !bind.is_ipv4() {
            return Err(Vita49IoError::InvalidConfig("IPv4 required"));
        }
        let packetizer = Packetizer::new(profile, streams)?;
        Ok(Self {
            socket: UdpSocket::bind(bind)?,
            dest,
            packetizer,
        })
    }

    /// Send a block using its receiver timestamp clock label. Every offset
    /// is floored once relative to this block's first sample. No label is
    /// extrapolated across blocks. Packets end early at context boundaries,
    /// so each refresh precedes the exact interval sample. Only the first
    /// context is marked changed because settings are immutable.
    ///
    /// A successful return proves nothing about reception. An error can
    /// occur after a prefix of the block has already been transmitted.
    pub fn send_block(
        &mut self,
        stream: usize,
        first_sample: u64,
        timestamp: Timestamp,
        samples: SamplesRef<'_>,
    ) -> Result<()> {
        let rate = self.packetizer.rate(stream)?;
        let mut time_of = |index: u64| Ok(timestamp.add_ps(rate.offset(index - first_sample)?)?);
        self.send_block_clocked(stream, first_sample, samples, &mut time_of)
    }

    /// As [`Self::send_block`], with every data and context packet labelled by
    /// `time_of(index)`, the reported time of absolute sample `index` (its first
    /// sample). Use this when the sampling or timestamp clock is not ideal, so labels
    /// follow the clocks inside a block instead of nominal spacing.
    pub fn send_block_clocked(
        &mut self,
        stream: usize,
        first_sample: u64,
        samples: SamplesRef<'_>,
        time_of: &mut dyn FnMut(u64) -> Result<Timestamp>,
    ) -> Result<()> {
        self.packetizer
            .block(stream, first_sample, samples, time_of, |bytes| {
                self.socket.send_to(bytes, self.dest)
            })
    }

    /// Finalize local production summaries without waiting for any receiver.
    pub fn finish(self) -> Vec<StreamSummary> {
        self.packetizer.finish()
    }
}

impl Packetizer {
    fn new(profile: Profile, streams: Vec<StreamConfig>) -> Result<Self> {
        samples_per_packet(SampleFormat::Sc16, profile.mtu)?;
        let mut ids = BTreeSet::new();
        let mut outputs = Vec::new();
        let mut bytes = Vec::new();
        for config in streams {
            if !ids.insert(config.stream_id) || config.context_interval_samples == 0 {
                return Err(Vita49IoError::InvalidConfig(
                    "duplicate stream ID or zero context interval",
                ));
            }
            let rate = Rate::new(config.sample_rate)?;
            let limit = samples_per_packet(config.format, profile.mtu)?;
            let context = ContextPacket {
                stream_id: config.stream_id,
                count: 0,
                timestamp: Timestamp {
                    integer_s: 0,
                    fractional_ps: 0,
                },
                changed: true,
                bandwidth_hz: config.bandwidth_hz,
                rf_reference_hz: config.rf_reference_hz,
                gain_db: config.gain_db,
                sample_rate_hz: rate.num as f64 / rate.den as f64,
                format: config.format,
            };
            context.encode_into(&mut bytes)?;
            if context.sample_rate_hz * 1_048_576.0 < 0.5 {
                return Err(Vita49IoError::InvalidConfig("rate quantizes to zero"));
            }
            // Keep one payload allocation per stream across packets and blocks.
            let data = DataPacket {
                stream_id: config.stream_id,
                count: 0,
                timestamp: context.timestamp,
                payload: match config.format {
                    SampleFormat::Sc16 => Payload::Sc16(Vec::with_capacity(limit)),
                    SampleFormat::Cf32 => Payload::Cf32(Vec::with_capacity(limit)),
                },
            };
            outputs.push(Output {
                config,
                data,
                rate,
                limit,
                context,
                last_interval: None,
                packets: 0,
                contexts: 0,
                bytes: 0,
                recording: Recording::default(),
            });
        }
        Ok(Self { outputs, bytes })
    }

    /// [`Self::block`] labelled by nominal spacing from `timestamp` (tests).
    #[cfg(test)]
    fn block_nominal(
        &mut self,
        stream: usize,
        first_sample: u64,
        timestamp: Timestamp,
        samples: SamplesRef<'_>,
        emit: impl FnMut(&[u8]) -> io::Result<usize>,
    ) -> Result<()> {
        let rate = self.rate(stream)?;
        let mut time_of = |index: u64| Ok(timestamp.add_ps(rate.offset(index - first_sample)?)?);
        self.block(stream, first_sample, samples, &mut time_of, emit)
    }

    fn rate(&self, stream: usize) -> Result<Rate> {
        self.outputs
            .get(stream)
            .map(|s| s.rate)
            .ok_or(Vita49IoError::InvalidConfig("unknown stream index"))
    }

    fn block(
        &mut self,
        stream: usize,
        first_sample: u64,
        samples: SamplesRef<'_>,
        time_of: &mut dyn FnMut(u64) -> Result<Timestamp>,
        mut emit: impl FnMut(&[u8]) -> io::Result<usize>,
    ) -> Result<()> {
        let s = self
            .outputs
            .get_mut(stream)
            .ok_or(Vita49IoError::InvalidConfig("unknown stream index"))?;
        let len = match (&s.data.payload, samples) {
            (Payload::Sc16(_), SamplesRef::Ci16(v)) => v.len(),
            (Payload::Cf32(_), SamplesRef::Cf32(v)) => v.len(),
            _ => return Err(Vita49IoError::FormatMismatch),
        };
        if len == 0 {
            return Ok(());
        }
        first_sample
            .checked_add((len - 1) as u64)
            .ok_or(Vita49IoError::Overflow)?;
        let cadence = s.config.context_interval_samples;
        let mut start = 0;
        while start < len {
            let index = first_sample + start as u64;
            let interval = index / cadence;
            let time = time_of(index)?;
            if s.last_interval != Some(interval) {
                s.context.timestamp = time;
                s.context.count = (s.contexts & 15) as u8;
                s.context.changed = s.contexts == 0;
                s.context.encode_into(&mut self.bytes)?;
                s.bytes += send(&mut emit, &self.bytes)?;
                s.contexts += 1;
                s.last_interval = Some(interval);
            }
            let size = (cadence - index % cadence).min(s.limit as u64) as usize;
            let end = (start + size).min(len);
            match (&mut s.data.payload, samples) {
                (Payload::Sc16(dst), SamplesRef::Ci16(v)) => {
                    dst.clear();
                    dst.extend_from_slice(&v[start..end]);
                }
                (Payload::Cf32(dst), SamplesRef::Cf32(v)) => {
                    dst.clear();
                    dst.extend_from_slice(&v[start..end]);
                }
                _ => return Err(Vita49IoError::FormatMismatch),
            }
            s.data.count = (s.packets & 15) as u8;
            s.data.timestamp = time;
            s.data.encode_into(&mut self.bytes)?;
            s.bytes += send(&mut emit, &self.bytes)?;
            s.packets += 1;
            s.recording.append(&s.data.payload)?;
            start = end;
        }
        Ok(())
    }

    fn finish(self) -> Vec<StreamSummary> {
        self.outputs
            .into_iter()
            .map(|s| StreamSummary {
                name: s.config.name,
                stream_id: s.config.stream_id,
                packets: s.packets,
                context_packets: s.contexts,
                datagram_bytes: s.bytes,
                samples: s.recording.samples,
                sha256: s.recording.digest(),
            })
            .collect()
    }
}

/// Classification relative to the accepted forward sequence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Continuity {
    /// First packet or both predictions agree.
    InOrder,
    /// Timestamp beyond the tolerance window.
    Gap {
        /// Nearest nominal sample count inferred from the time jump.
        missing_samples_estimate: u64,
        /// Estimate congruent with the observed modulo-16 count jump.
        missing_packets_estimate: u64,
    },
    /// Recent accepted count, time and length repeated.
    Duplicate,
    /// Behind the expected timestamp and outside tolerance.
    Reordered,
    /// Timestamp fits but count disagrees.
    CountMismatch,
}

/// Per-stream data packet classification totals.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct ContinuityTotals {
    /// Initial and contiguous packets.
    pub in_order: u64,
    /// Forward timestamp jumps.
    pub gaps: u64,
    /// Recent repetitions.
    pub duplicates: u64,
    /// Late arrivals.
    pub reordered: u64,
    /// Isolated count failures.
    pub count_mismatches: u64,
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct Observation {
    count: u8,
    time: Timestamp,
    len: u64,
}

/// Pure per-stream checker. Duplicate and late packets never move its
/// prediction backwards. The first observation establishes the baseline, checked
/// against the stream's start (the initial context's timestamp) when known.
pub struct ContinuityChecker {
    rate: Rate,
    tolerance: u128,
    /// Extra tolerance as a power-of-two fraction of the predicted spacing (clock
    /// error); `None` with an explicit tolerance.
    relative_shift: Option<u32>,
    start: Option<Timestamp>,
    recent: VecDeque<Observation>,
    expected_count: u8,
    totals: ContinuityTotals,
}
impl ContinuityChecker {
    /// Set the exact rate and absolute tolerance in ps. None selects half a nominal
    /// sample period, floored to an integer picosecond, plus 2⁻⁸ of the predicted
    /// spacing: the sampling and timestamp clocks may run up to 2⁻⁹ off nominal
    /// (contracts §3), and a lost or repeated packet still moves the label by at
    /// least a whole packet.
    pub fn new(sample_rate: (u64, u64), tolerance_ps: Option<u128>) -> Result<Self> {
        let rate = Rate::new(sample_rate)?;
        Ok(Self {
            rate,
            tolerance: tolerance_ps.unwrap_or_else(|| rate.half_period()),
            relative_shift: if tolerance_ps.is_none() {
                Some(8)
            } else {
                None
            },
            start: None,
            recent: VecDeque::with_capacity(32),
            expected_count: 0,
            totals: ContinuityTotals::default(),
        })
    }

    /// The stream's first data packet is expected at `start` (the timestamp of the
    /// initial context, which precedes it with the same label) with count 0, so the
    /// loss of the first data packets is detected. Ignored once data arrived.
    pub fn expect_start(&mut self, start: Timestamp) {
        if self.recent.is_empty() {
            self.start = Some(start);
        }
    }

    fn tolerance_for(&self, predicted: i128) -> u128 {
        let extra = self
            .relative_shift
            .map_or(0, |k| predicted.unsigned_abs() >> k);
        self.tolerance + extra
    }

    /// The nearest positive packet count consistent with both the modulo-16 residue
    /// and the packet size. Variable packet lengths make this an estimate only.
    fn missing_packets(&self, count: u8, missing_samples: u64, len: u64) -> u64 {
        let residue = u64::from(count.wrapping_sub(self.expected_count) & 15);
        let approx = missing_samples.saturating_add(len / 2) / len.max(1);
        let wraps = approx.saturating_sub(residue).saturating_add(8) / 16;
        let packets = residue + 16 * wraps;
        if packets == 0 { 16 } else { packets }
    }
    /// Snapshot the observations so far.
    pub fn totals(&self) -> ContinuityTotals {
        self.totals
    }

    /// Observe one decoded data packet in arrival order.
    pub fn observe(&mut self, p: &DataPacket) -> Result<Continuity> {
        let current = Observation {
            count: p.count,
            time: p.timestamp,
            len: p.payload.len() as u64,
        };
        if self.recent.contains(&current) {
            self.totals.duplicates += 1;
            return Ok(Continuity::Duplicate);
        }
        let mut kind = Continuity::InOrder;
        if self.recent.is_empty() {
            // The first data packet: expected at the stream start with count 0.
            let late = self.start.map_or(0, |t0| {
                let elapsed = current.time.difference_ps(t0);
                if elapsed > 0 && elapsed.unsigned_abs() > self.tolerance {
                    self.rate.estimate(elapsed.unsigned_abs())
                } else {
                    0
                }
            });
            if late > 0 || current.count != 0 {
                kind = Continuity::Gap {
                    missing_samples_estimate: late,
                    missing_packets_estimate: self.missing_packets(
                        current.count,
                        late,
                        current.len,
                    ),
                };
                self.totals.gaps += 1;
            }
        } else if let Some(prev) = self.recent.back() {
            let elapsed = current.time.difference_ps(prev.time);
            let predicted = self.rate.offset(prev.len)?;
            let distance = elapsed.abs_diff(predicted);
            if distance > self.tolerance_for(predicted) {
                if elapsed < predicted {
                    self.totals.reordered += 1;
                    return Ok(Continuity::Reordered);
                }
                let missing = self.rate.estimate(distance);
                kind = Continuity::Gap {
                    missing_samples_estimate: missing,
                    missing_packets_estimate: self.missing_packets(
                        current.count,
                        missing,
                        prev.len,
                    ),
                };
                self.totals.gaps += 1;
            } else if current.count != self.expected_count {
                kind = Continuity::CountMismatch;
                self.totals.count_mismatches += 1;
            }
        }
        if kind == Continuity::InOrder {
            self.totals.in_order += 1
        }
        // A single corrupted count must not corrupt the next prediction.
        let base = if kind == Continuity::CountMismatch {
            self.expected_count
        } else {
            current.count
        };
        self.expected_count = (base + 1) & 15;
        if self.recent.len() == 32 {
            self.recent.pop_front();
        }
        self.recent.push_back(current);
        Ok(kind)
    }
}

/// End condition for a socket capture.
#[derive(Debug, Clone)]
pub enum ReceiveUntil {
    /// Stop once every listed stream has at least this many accepted samples.
    /// Five seconds without any datagram returns a timeout error.
    ExpectedSamples(BTreeMap<u32, u64>),
    /// Stop successfully after this much socket inactivity.
    Idle(Duration),
}

/// Observations for one wire stream.
#[derive(Debug, Clone, PartialEq)]
pub struct StreamReport {
    /// Data packets seen, including duplicates and late arrivals.
    pub packets: u64,
    /// Samples accepted in increasing time order.
    pub samples: u64,
    /// Number of context datagrams received.
    pub context_packets: u64,
    /// Most recent receiver metadata.
    pub last_context: ContextPacket,
    /// Data continuity classifications.
    pub totals: ContinuityTotals,
    /// SHA-256 of reassembled little-endian sample bytes, in lowercase hex.
    pub sha256: String,
    /// First accepted data timestamp, absent for context-only streams.
    pub first_timestamp: Option<Timestamp>,
}

/// Cumulative reference receiver observations.
#[derive(Debug, Clone, PartialEq)]
pub struct ReceiverReport {
    /// Reports keyed by wire identifier.
    pub streams: BTreeMap<u32, StreamReport>,
}

struct Input {
    context: ContextPacket,
    contexts: u64,
    packets: u64,
    first: Option<Timestamp>,
    checker: ContinuityChecker,
    recording: Recording,
}

/// Stateful UDP reference consumer. A socket-free instance accepts the same
/// datagrams through [Self::feed_datagram].
pub struct Vita49Receiver {
    socket: Option<UdpSocket>,
    strict: bool,
    streams: BTreeMap<u32, Input>,
}
impl Vita49Receiver {
    /// Initialize a socket-free datagram consumer.
    pub fn new(strict: bool) -> Self {
        Self {
            socket: None,
            strict,
            streams: BTreeMap::new(),
        }
    }
    /// Bind the socket immediately, before the producer starts.
    pub fn bind(addr: SocketAddr, strict: bool) -> Result<Self> {
        Ok(Self {
            socket: Some(UdpSocket::bind(addr)?),
            ..Self::new(strict)
        })
    }
    /// Return the actual bound address, including an ephemeral port.
    pub fn local_addr(&self) -> Result<SocketAddr> {
        Ok(self
            .socket
            .as_ref()
            .ok_or(Vita49IoError::InvalidConfig("unbound receiver"))?
            .local_addr()?)
    }

    /// Process one datagram. Context returns None. Strict consumption stops
    /// on the first data anomaly. In permissive mode a gap or corrupted count
    /// resumes at that packet, with no invented samples. Late packets and
    /// duplicates do not enter the reconstructed stream.
    pub fn feed_datagram(&mut self, bytes: &[u8]) -> Result<Option<Continuity>> {
        self.feed_with(bytes, |_, _| {})
    }

    /// As [Self::feed_datagram], also delivering accepted samples in order
    /// without buffering an unbounded recording.
    pub fn feed_with(
        &mut self,
        bytes: &[u8],
        mut consume: impl FnMut(u32, &Payload),
    ) -> Result<Option<Continuity>> {
        let id = packet_stream_id(bytes)?;
        let format = self
            .streams
            .get(&id)
            .map_or(SampleFormat::Sc16, |s| s.context.format);
        match decode_with_format(bytes, format)? {
            Packet::Context(c) => {
                // The binary radix-20 rate is an exact rational on the wire.
                if c.sample_rate_hz <= 0.0 {
                    return Err(Vita49IoError::InvalidConfig("nonpositive context rate"));
                }
                let rate = ((c.sample_rate_hz * 1_048_576.) as u64, 1 << 20);
                if let Some(s) = self.streams.get_mut(&id) {
                    if c.format != s.context.format {
                        return Err(Vita49IoError::FormatMismatch);
                    }
                    if c.sample_rate_hz != s.context.sample_rate_hz {
                        return Err(Vita49IoError::InvalidConfig("stream rate changed"));
                    }
                    s.context = c;
                    s.contexts += 1;
                } else {
                    let mut checker = ContinuityChecker::new(rate, None)?;
                    // The sender's initial context (changed, count 0) carries the
                    // first data packet's label.
                    if c.changed && c.count == 0 {
                        checker.expect_start(c.timestamp);
                    }
                    self.streams.insert(
                        id,
                        Input {
                            context: c,
                            contexts: 1,
                            packets: 0,
                            first: None,
                            checker,
                            recording: Recording::default(),
                        },
                    );
                }
                Ok(None)
            }
            Packet::Data(p) => {
                let s = self
                    .streams
                    .get_mut(&id)
                    .ok_or(Vita49IoError::MissingContext(id))?;
                s.packets += 1;
                let kind = s.checker.observe(&p)?;
                if self.strict && kind != Continuity::InOrder {
                    return Err(Vita49IoError::Discontinuity {
                        stream_id: id,
                        kind,
                    });
                }
                if !matches!(kind, Continuity::Duplicate | Continuity::Reordered) {
                    s.first.get_or_insert(p.timestamp);
                    s.recording.append(&p.payload)?;
                    consume(id, &p.payload);
                }
                Ok(Some(kind))
            }
        }
    }

    /// Snapshot counters and sample digests without ending the capture.
    pub fn report(&self) -> ReceiverReport {
        ReceiverReport {
            streams: self
                .streams
                .iter()
                .map(|(&id, s)| {
                    (
                        id,
                        StreamReport {
                            packets: s.packets,
                            samples: s.recording.samples,
                            context_packets: s.contexts,
                            last_context: s.context,
                            totals: s.checker.totals(),
                            sha256: s.recording.digest(),
                            first_timestamp: s.first,
                        },
                    )
                })
                .collect(),
        }
    }

    /// Receive to the requested boundary and return cumulative observations.
    pub fn receive(&mut self, until: ReceiveUntil) -> Result<ReceiverReport> {
        self.receive_with(until, |_, _| {})
    }

    /// Receive and deliver the reassembled sample sequence incrementally.
    pub fn receive_with(
        &mut self,
        until: ReceiveUntil,
        mut consume: impl FnMut(u32, &Payload),
    ) -> Result<ReceiverReport> {
        let socket = self
            .socket
            .as_ref()
            .ok_or(Vita49IoError::InvalidConfig("unbound receiver"))?
            .try_clone()?;
        let timeout = match until {
            ReceiveUntil::ExpectedSamples(_) => Duration::from_secs(5),
            ReceiveUntil::Idle(d) => d,
        };
        socket.set_read_timeout(Some(timeout))?;
        let mut buf = vec![0; 65536];
        loop {
            if let ReceiveUntil::ExpectedSamples(expected) = &until
                && expected
                    .iter()
                    .all(|(id, n)| self.streams.get(id).map_or(0, |s| s.recording.samples) >= *n)
            {
                break;
            }
            match socket.recv_from(&mut buf) {
                Ok((n, _)) => {
                    self.feed_with(&buf[..n], &mut consume)?;
                }
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                    ) =>
                {
                    if matches!(until, ReceiveUntil::Idle(_)) {
                        break;
                    }
                    return Err(Vita49IoError::Timeout);
                }
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e.into()),
            }
        }
        Ok(self.report())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn config(stream_id: u32, format: SampleFormat) -> StreamConfig {
        StreamConfig {
            name: stream_id.to_string(),
            stream_id,
            format,
            sample_rate: (10_000_000, 3),
            bandwidth_hz: 1e6,
            rf_reference_hz: 1090e6,
            gain_db: 30.5,
            context_interval_samples: 401,
        }
    }

    #[test]
    fn packetizer_to_reference_receiver() {
        let mut tx = Packetizer::new(
            Profile::default(),
            vec![config(1, SampleFormat::Sc16), config(2, SampleFormat::Cf32)],
        )
        .unwrap();
        let mut rx = Vita49Receiver::new(true);
        let start = Timestamp {
            integer_s: 7,
            fractional_ps: 999_999_999_999,
        };
        let sc = [[i16::MIN, 7]; 401];
        let cf = [[1.25, -0.0]; 401];
        for i in 0..35 {
            let t = start.add_ps(i128::from(i) * 401 * 300_000).unwrap();
            for (stream, samples) in [SamplesRef::Ci16(&sc), SamplesRef::Cf32(&cf)]
                .into_iter()
                .enumerate()
            {
                let mut pos = 0;
                let mut context_seen = false;
                tx.block_nominal(stream, i * 401, t, samples, |bytes| {
                    let format = if stream == 0 {
                        SampleFormat::Sc16
                    } else {
                        SampleFormat::Cf32
                    };
                    assert!(bytes.len() <= 1472);
                    match decode_with_format(bytes, format).unwrap() {
                        Packet::Context(c) => {
                            assert!(!context_seen);
                            assert_eq!(
                                (c.count, c.changed, c.timestamp, c.format),
                                ((i % 16) as u8, i == 0, t, format)
                            );
                            context_seen = true;
                        }
                        Packet::Data(p) => {
                            assert!(context_seen);
                            assert_eq!(p.timestamp, t.add_ps(pos * 300_000).unwrap());
                            pos += p.payload.len() as i128;
                        }
                    }
                    rx.feed_datagram(bytes).unwrap();
                    Ok(bytes.len())
                })
                .unwrap();
                assert_eq!(pos, 401);
            }
        }
        let report = rx.report();
        for s in tx.finish() {
            let r = &report.streams[&s.stream_id];
            let (count, pair) = if s.stream_id == 1 {
                (70, &[0, 128, 7, 0][..])
            } else {
                (105, &[0, 0, 160, 63, 0, 0, 0, 128][..])
            };
            assert_eq!(s.sha256, hex::encode(Sha256::digest(pair.repeat(35 * 401))));
            assert_eq!(r.sha256, s.sha256);
            assert_eq!((r.samples, s.samples), (35 * 401, 35 * 401));
            assert_eq!((r.context_packets, s.context_packets), (35, 35));
            assert_eq!((r.packets, s.packets), (count, count));
            assert_eq!(r.totals.in_order, count);
        }
    }

    #[test]
    fn block_relative_fractional_offsets_and_context_crossings() {
        let mut config = config(1, SampleFormat::Sc16);
        config.sample_rate = (7, 3);
        let mut tx = Packetizer::new(Profile { mtu: 576 }, vec![config]).unwrap();
        let start = Timestamp {
            integer_s: 12,
            fractional_ps: 99,
        };
        let mut observed = Vec::new();
        tx.block_nominal(0, 1, start, SamplesRef::Ci16(&[[0, 1]; 401]), |bytes| {
            let (time, count, len) = match iqsim_contracts::vita49::decode(bytes).unwrap() {
                Packet::Context(c) => (c.timestamp, c.count, 0),
                Packet::Data(p) => (p.timestamp, p.count, p.payload.len()),
            };
            observed.push((time.difference_ps(start), count, len));
            Ok(bytes.len())
        })
        .unwrap();
        let expected = [
            (0, 0, 0),
            (0, 0, 132),
            (132, 1, 132),
            (264, 2, 132),
            (396, 3, 4),
            (400, 1, 0),
            (400, 4, 1),
        ];
        assert_eq!(
            observed,
            expected.map(|(offset, count, len)| (offset * 3_000_000_000_000 / 7, count, len))
        );
    }

    #[test]
    fn short_send_and_io_failure_do_not_count_as_data() {
        for short in [true, false] {
            let mut tx =
                Packetizer::new(Profile::default(), vec![config(1, SampleFormat::Sc16)]).unwrap();
            let mut calls = 0;
            let result = tx.block_nominal(
                0,
                0,
                Timestamp {
                    integer_s: 0,
                    fractional_ps: 0,
                },
                SamplesRef::Ci16(&[[0, 0]]),
                |bytes| {
                    calls += 1;
                    if calls == 1 {
                        Ok(bytes.len())
                    } else if short {
                        Ok(bytes.len() - 1)
                    } else {
                        Err(io::ErrorKind::Interrupted.into())
                    }
                },
            );
            assert!(matches!(result, Err(Vita49IoError::Io(_))));
            assert_eq!(calls, 2);
            let s = &tx.finish()[0];
            assert_eq!(
                (s.context_packets, s.packets, s.samples, s.datagram_bytes),
                (1, 0, 0, 60)
            );
        }
    }
}
