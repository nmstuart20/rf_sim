//! The strict framed-IQ protocol, version 1 (contracts §7, `docs/transport.md`).
//!
//! Pure encode/decode: no sockets, threads or files. The transport is a ZMQ
//! ROUTER (simulator) / DEALER (consumer) pair; this module defines the bytes of each
//! ZMQ frame after the ROUTER's routing-identity frame.
//!
//! Every message is one or two frames. Frame 0 starts with the 8-byte preamble
//! `"IQSF"`, version (u16 LE) = [`PROTOCOL_VERSION`], message type (u16 LE), followed by
//! the message body. All integers are little-endian. Strings are a u16 LE byte length
//! then UTF-8. Only [`Message::Data`] has a second frame: the raw sample payload in the
//! header's datatype (`ci16_le`: I then Q as i16 LE; `cf32_le`: I then Q as f32 LE).
//!
//! | Type | Name | Direction | Body |
//! | --- | --- | --- | --- |
//! | 1 | READY | consumer → sim | consumer name |
//! | 2 | ACCEPT | sim → consumer | session id u64, UTC epoch of reported time 0 (i64 s, u32 ns), stream count u16, per stream: index u16, name, [`StreamContext`] |
//! | 3 | DATA | sim → consumer | [`DataHeader`]; frame 1 = payload |
//! | 4 | ACK | consumer → sim | session id u64, stream u16, next expected block sequence u64 (cumulative: every block below it was received contiguously) |
//! | 5 | END | sim → consumer | session id u64, stream count u16, per stream: index u16, blocks u64, samples u64 |
//! | 6 | END_ACK | consumer → sim | session id u64, stream count u16, per stream: index u16, blocks u64, samples u64, SHA-256 of the received sample bytes (32 B) |
//! | 7 | ERROR | either | session id u64 (0 before ACCEPT), code u16, message |
//! | 8 | CONTEXT | sim → consumer | session id u64, stream u16, [`StreamContext`] |
//!
//! No truth fields and no manifest travel on this protocol: the header carries only
//! what the receiver itself would know (its reported timestamp, its tuning, its sample
//! counter).

/// The protocol version in every preamble.
pub const PROTOCOL_VERSION: u16 = 1;
/// The preamble magic.
pub const MAGIC: [u8; 4] = *b"IQSF";
/// Size of [`DataHeader`] on the wire including the preamble, bytes.
pub const DATA_HEADER_LEN: usize = 8 + 8 + 2 + 1 + 1 + 4 + 8 + 8 + 4 + 8 + 8 + 8 + 4;

/// Error decoding a framed-IQ message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FrameError {
    /// Shorter than its fields.
    Short,
    /// Wrong magic.
    Magic,
    /// A different protocol version.
    Version(u16),
    /// Unknown message type.
    UnknownType(u16),
    /// A string is not UTF-8.
    Utf8,
    /// Bytes after the last field.
    Trailing,
    /// Wrong number of frames for the type.
    Frames,
    /// A field is out of range (named).
    Field(&'static str),
}

impl std::fmt::Display for FrameError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Short => f.write_str("framed-IQ message is truncated"),
            Self::Magic => f.write_str("not a framed-IQ message (bad magic)"),
            Self::Version(v) => write!(
                f,
                "framed-IQ protocol version {v} is not supported (this build speaks {PROTOCOL_VERSION})"
            ),
            Self::UnknownType(t) => write!(f, "unknown framed-IQ message type {t}"),
            Self::Utf8 => f.write_str("framed-IQ string is not UTF-8"),
            Self::Trailing => f.write_str("framed-IQ message has trailing bytes"),
            Self::Frames => f.write_str("framed-IQ message has the wrong number of frames"),
            Self::Field(n) => write!(f, "framed-IQ field {n} is out of range"),
        }
    }
}

impl std::error::Error for FrameError {}

/// Sample datatype of a payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Datatype {
    /// Complex int16, little-endian, I then Q (code 1).
    Ci16Le,
    /// Complex float32, little-endian, I then Q (code 2).
    Cf32Le,
}

impl Datatype {
    /// Wire code.
    pub const fn code(self) -> u8 {
        match self {
            Self::Ci16Le => 1,
            Self::Cf32Le => 2,
        }
    }
    /// From a wire code.
    pub fn from_code(c: u8) -> Result<Self, FrameError> {
        match c {
            1 => Ok(Self::Ci16Le),
            2 => Ok(Self::Cf32Le),
            _ => Err(FrameError::Field("datatype")),
        }
    }
    /// Bytes per complex sample.
    pub const fn sample_bytes(self) -> usize {
        match self {
            Self::Ci16Le => 4,
            Self::Cf32Le => 8,
        }
    }
    /// The SigMF-style name.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Ci16Le => "ci16_le",
            Self::Cf32Le => "cf32_le",
        }
    }
}

/// What a consumer needs to interpret a stream (RF context). Changes bump `version`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StreamContext {
    /// Context version, starting at 1; DATA headers name the version they follow.
    pub version: u32,
    /// Payload datatype.
    pub datatype: Datatype,
    /// RF reference (centre) frequency, µHz.
    pub rf_reference_uhz: i64,
    /// Sample rate numerator (exact rational S/s).
    pub rate_num: u64,
    /// Sample rate denominator.
    pub rate_den: u64,
    /// Passband width, µHz.
    pub bandwidth_uhz: i64,
    /// Receiver gain, milli-dB.
    pub gain_mdb: i32,
}

/// A receiver-reported time in UTC: whole seconds since 1970, picoseconds within the
/// second (< 10¹²) and a sub-picosecond fraction in units of 2⁻⁶⁴ ps.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct UtcTime {
    /// Whole seconds since 1970-01-01T00:00:00Z.
    pub seconds: i64,
    /// Picoseconds within the second, < 10¹².
    pub picoseconds: u64,
    /// Fraction of a picosecond, 2⁻⁶⁴ ps units.
    pub frac: u64,
}

impl UtcTime {
    /// UTC of a reported time `ps + frac·2⁻⁶⁴` ps after the scenario epoch
    /// (`epoch_unix_seconds`, `epoch_nanos`). Exact (integer arithmetic).
    pub fn from_reported(
        epoch_unix_seconds: i64,
        epoch_nanos: u32,
        ps: i64,
        frac: u64,
    ) -> Option<Self> {
        let total = i128::from(epoch_unix_seconds) * 1_000_000_000_000
            + i128::from(epoch_nanos) * 1000
            + i128::from(ps);
        let seconds = i64::try_from(total.div_euclid(1_000_000_000_000)).ok()?;
        let picoseconds = total.rem_euclid(1_000_000_000_000) as u64;
        Some(Self {
            seconds,
            picoseconds,
            frac,
        })
    }
}

/// The binary header of one DATA message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DataHeader {
    /// Session id from ACCEPT.
    pub session: u64,
    /// Stream index from ACCEPT.
    pub stream: u16,
    /// Payload datatype (code), repeated for self-description.
    pub datatype: Datatype,
    /// Byte order: 0 = little-endian (the only value in version 1).
    pub byte_order: u8,
    /// Context version this block follows.
    pub context_version: u32,
    /// Block sequence number, from 0, contiguous per stream.
    pub block_seq: u64,
    /// Output-rate index of the first sample.
    pub first_sample: u64,
    /// Complex samples in the payload.
    pub sample_count: u32,
    /// Receiver-reported time of the first sample (its timestamp clock, UTC).
    pub timestamp: UtcTime,
    /// Payload length, bytes (= sample_count × sample size).
    pub payload_len: u32,
}

/// One protocol message (without the ROUTER identity frame).
#[derive(Clone, Debug, PartialEq)]
pub enum Message {
    /// Consumer announces itself.
    Ready {
        /// Consumer name (also its ZMQ routing id).
        consumer: String,
    },
    /// The simulator accepts the session.
    Accept {
        /// Session id (unique per run and consumer).
        session: u64,
        /// UTC of reported time 0, whole seconds.
        epoch_unix_seconds: i64,
        /// UTC of reported time 0, nanoseconds.
        epoch_nanos: u32,
        /// (index, stream name, context) of every stream on this session.
        streams: Vec<(u16, String, StreamContext)>,
    },
    /// One block of samples.
    Data {
        /// The header.
        header: DataHeader,
        /// The payload frame.
        payload: Vec<u8>,
    },
    /// Cumulative acknowledgement.
    Ack {
        /// Session id.
        session: u64,
        /// Stream index.
        stream: u16,
        /// Next expected block sequence.
        next_block: u64,
    },
    /// The final boundary of every stream.
    End {
        /// Session id.
        session: u64,
        /// (stream, blocks, samples).
        streams: Vec<(u16, u64, u64)>,
    },
    /// The consumer confirms the final boundary.
    EndAck {
        /// Session id.
        session: u64,
        /// (stream, blocks, samples, SHA-256 of the received sample bytes).
        streams: Vec<(u16, u64, u64, [u8; 32])>,
    },
    /// A fatal error; the session is over.
    Error {
        /// Session id (0 before ACCEPT).
        session: u64,
        /// Error code (see [`error_code`]).
        code: u16,
        /// Human-readable reason.
        message: String,
    },
    /// A changed stream context.
    Context {
        /// Session id.
        session: u64,
        /// Stream index.
        stream: u16,
        /// The new context.
        context: StreamContext,
    },
}

/// Error codes of [`Message::Error`].
pub mod error_code {
    /// Unknown consumer name.
    pub const UNKNOWN_CONSUMER: u16 = 1;
    /// A second READY on a session: a failed session never resumes.
    pub const REPEATED_READY: u16 = 2;
    /// A protocol violation (bad sequence, session or message).
    pub const PROTOCOL: u16 = 3;
    /// The simulator's required sink failed (deadline, disconnect, missing ACK).
    pub const SINK_FAILED: u16 = 4;
    /// The consumer detected a gap or reordering.
    pub const DISCONTINUITY: u16 = 5;
    /// The consumer is shutting down.
    pub const CONSUMER_ABORT: u16 = 6;
}

struct W(Vec<u8>);

impl W {
    fn new(kind: u16) -> Self {
        let mut v = Vec::with_capacity(64);
        v.extend_from_slice(&MAGIC);
        v.extend_from_slice(&PROTOCOL_VERSION.to_le_bytes());
        v.extend_from_slice(&kind.to_le_bytes());
        Self(v)
    }
    fn u8(&mut self, x: u8) {
        self.0.push(x);
    }
    fn u16(&mut self, x: u16) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn u32(&mut self, x: u32) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn i32(&mut self, x: i32) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn u64(&mut self, x: u64) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn i64(&mut self, x: i64) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn str(&mut self, s: &str) {
        let b = s.as_bytes();
        let n = u16::try_from(b.len()).unwrap_or(u16::MAX);
        self.u16(n);
        self.0.extend_from_slice(&b[..usize::from(n)]);
    }
    fn context(&mut self, c: &StreamContext) {
        self.u32(c.version);
        self.u8(c.datatype.code());
        self.i64(c.rf_reference_uhz);
        self.u64(c.rate_num);
        self.u64(c.rate_den);
        self.i64(c.bandwidth_uhz);
        self.i32(c.gain_mdb);
    }
}

struct R<'a>(&'a [u8]);

impl R<'_> {
    fn take(&mut self, n: usize) -> Result<&[u8], FrameError> {
        if self.0.len() < n {
            return Err(FrameError::Short);
        }
        let (a, b) = self.0.split_at(n);
        self.0 = b;
        Ok(a)
    }
    fn arr<const N: usize>(&mut self) -> Result<[u8; N], FrameError> {
        Ok(self.take(N)?.try_into().expect("length checked"))
    }
    fn u8(&mut self) -> Result<u8, FrameError> {
        Ok(self.take(1)?[0])
    }
    fn u16(&mut self) -> Result<u16, FrameError> {
        Ok(u16::from_le_bytes(self.arr()?))
    }
    fn u32(&mut self) -> Result<u32, FrameError> {
        Ok(u32::from_le_bytes(self.arr()?))
    }
    fn i32(&mut self) -> Result<i32, FrameError> {
        Ok(i32::from_le_bytes(self.arr()?))
    }
    fn u64(&mut self) -> Result<u64, FrameError> {
        Ok(u64::from_le_bytes(self.arr()?))
    }
    fn i64(&mut self) -> Result<i64, FrameError> {
        Ok(i64::from_le_bytes(self.arr()?))
    }
    fn str(&mut self) -> Result<String, FrameError> {
        let n = usize::from(self.u16()?);
        String::from_utf8(self.take(n)?.to_vec()).map_err(|_| FrameError::Utf8)
    }
    fn context(&mut self) -> Result<StreamContext, FrameError> {
        let c = StreamContext {
            version: self.u32()?,
            datatype: Datatype::from_code(self.u8()?)?,
            rf_reference_uhz: self.i64()?,
            rate_num: self.u64()?,
            rate_den: self.u64()?,
            bandwidth_uhz: self.i64()?,
            gain_mdb: self.i32()?,
        };
        if c.rate_num == 0 || c.rate_den == 0 {
            return Err(FrameError::Field("sample rate"));
        }
        Ok(c)
    }
    fn end(&self) -> Result<(), FrameError> {
        if self.0.is_empty() {
            Ok(())
        } else {
            Err(FrameError::Trailing)
        }
    }
}

const READY: u16 = 1;
const ACCEPT: u16 = 2;
const DATA: u16 = 3;
const ACK: u16 = 4;
const END: u16 = 5;
const END_ACK: u16 = 6;
const ERROR: u16 = 7;
const CONTEXT: u16 = 8;

/// Encodes a DATA header (frame 0 of a DATA message).
pub fn encode_data_header(h: &DataHeader) -> Vec<u8> {
    let mut w = W::new(DATA);
    w.u64(h.session);
    w.u16(h.stream);
    w.u8(h.datatype.code());
    w.u8(h.byte_order);
    w.u32(h.context_version);
    w.u64(h.block_seq);
    w.u64(h.first_sample);
    w.u32(h.sample_count);
    w.i64(h.timestamp.seconds);
    w.u64(h.timestamp.picoseconds);
    w.u64(h.timestamp.frac);
    w.u32(h.payload_len);
    debug_assert_eq!(w.0.len(), DATA_HEADER_LEN);
    w.0
}

impl Message {
    /// The message's frames (one, or two for DATA).
    pub fn encode(&self) -> Vec<Vec<u8>> {
        let one = |w: W| vec![w.0];
        match self {
            Self::Ready { consumer } => {
                let mut w = W::new(READY);
                w.str(consumer);
                one(w)
            }
            Self::Accept {
                session,
                epoch_unix_seconds,
                epoch_nanos,
                streams,
            } => {
                let mut w = W::new(ACCEPT);
                w.u64(*session);
                w.i64(*epoch_unix_seconds);
                w.u32(*epoch_nanos);
                w.u16(u16::try_from(streams.len()).unwrap_or(u16::MAX));
                for (i, name, c) in streams {
                    w.u16(*i);
                    w.str(name);
                    w.context(c);
                }
                one(w)
            }
            Self::Data { header, payload } => vec![encode_data_header(header), payload.clone()],
            Self::Ack {
                session,
                stream,
                next_block,
            } => {
                let mut w = W::new(ACK);
                w.u64(*session);
                w.u16(*stream);
                w.u64(*next_block);
                one(w)
            }
            Self::End { session, streams } => {
                let mut w = W::new(END);
                w.u64(*session);
                w.u16(u16::try_from(streams.len()).unwrap_or(u16::MAX));
                for (i, b, s) in streams {
                    w.u16(*i);
                    w.u64(*b);
                    w.u64(*s);
                }
                one(w)
            }
            Self::EndAck { session, streams } => {
                let mut w = W::new(END_ACK);
                w.u64(*session);
                w.u16(u16::try_from(streams.len()).unwrap_or(u16::MAX));
                for (i, b, s, h) in streams {
                    w.u16(*i);
                    w.u64(*b);
                    w.u64(*s);
                    w.0.extend_from_slice(h);
                }
                one(w)
            }
            Self::Error {
                session,
                code,
                message,
            } => {
                let mut w = W::new(ERROR);
                w.u64(*session);
                w.u16(*code);
                w.str(message);
                one(w)
            }
            Self::Context {
                session,
                stream,
                context,
            } => {
                let mut w = W::new(CONTEXT);
                w.u64(*session);
                w.u16(*stream);
                w.context(context);
                one(w)
            }
        }
    }

    /// Decodes a message from its frames (identity frame already removed).
    pub fn decode(frames: &[&[u8]]) -> Result<Self, FrameError> {
        let first = frames.first().ok_or(FrameError::Frames)?;
        let mut r = R(first);
        if r.arr::<4>()? != MAGIC {
            return Err(FrameError::Magic);
        }
        let version = r.u16()?;
        if version != PROTOCOL_VERSION {
            return Err(FrameError::Version(version));
        }
        let kind = r.u16()?;
        let expect_frames = if kind == DATA { 2 } else { 1 };
        if frames.len() != expect_frames {
            return Err(FrameError::Frames);
        }
        let msg = match kind {
            READY => Self::Ready { consumer: r.str()? },
            ACCEPT => {
                let session = r.u64()?;
                let epoch_unix_seconds = r.i64()?;
                let epoch_nanos = r.u32()?;
                let n = r.u16()?;
                let mut streams = Vec::with_capacity(usize::from(n));
                for _ in 0..n {
                    streams.push((r.u16()?, r.str()?, r.context()?));
                }
                Self::Accept {
                    session,
                    epoch_unix_seconds,
                    epoch_nanos,
                    streams,
                }
            }
            DATA => {
                let header = DataHeader {
                    session: r.u64()?,
                    stream: r.u16()?,
                    datatype: Datatype::from_code(r.u8()?)?,
                    byte_order: r.u8()?,
                    context_version: r.u32()?,
                    block_seq: r.u64()?,
                    first_sample: r.u64()?,
                    sample_count: r.u32()?,
                    timestamp: UtcTime {
                        seconds: r.i64()?,
                        picoseconds: r.u64()?,
                        frac: r.u64()?,
                    },
                    payload_len: r.u32()?,
                };
                if header.byte_order != 0 {
                    return Err(FrameError::Field("byte order"));
                }
                if header.timestamp.picoseconds >= 1_000_000_000_000 {
                    return Err(FrameError::Field("timestamp picoseconds"));
                }
                let payload = frames[1];
                let want = u64::from(header.sample_count) * header.datatype.sample_bytes() as u64;
                if u64::from(header.payload_len) != want || payload.len() as u64 != want {
                    return Err(FrameError::Field("payload length"));
                }
                r.end()?;
                return Ok(Self::Data {
                    header,
                    payload: payload.to_vec(),
                });
            }
            ACK => Self::Ack {
                session: r.u64()?,
                stream: r.u16()?,
                next_block: r.u64()?,
            },
            END => {
                let session = r.u64()?;
                let n = r.u16()?;
                let mut streams = Vec::with_capacity(usize::from(n));
                for _ in 0..n {
                    streams.push((r.u16()?, r.u64()?, r.u64()?));
                }
                Self::End { session, streams }
            }
            END_ACK => {
                let session = r.u64()?;
                let n = r.u16()?;
                let mut streams = Vec::with_capacity(usize::from(n));
                for _ in 0..n {
                    streams.push((r.u16()?, r.u64()?, r.u64()?, r.arr::<32>()?));
                }
                Self::EndAck { session, streams }
            }
            ERROR => Self::Error {
                session: r.u64()?,
                code: r.u16()?,
                message: r.str()?,
            },
            CONTEXT => Self::Context {
                session: r.u64()?,
                stream: r.u16()?,
                context: r.context()?,
            },
            other => return Err(FrameError::UnknownType(other)),
        };
        r.end()?;
        Ok(msg)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ctx() -> StreamContext {
        StreamContext {
            version: 1,
            datatype: Datatype::Ci16Le,
            rf_reference_uhz: 1_090_000_000_000_000,
            rate_num: 10_000_000,
            rate_den: 1,
            bandwidth_uhz: 8_000_000_000_000,
            gain_mdb: 30_000,
        }
    }

    fn round(m: Message) {
        let frames = m.encode();
        let refs: Vec<&[u8]> = frames.iter().map(Vec::as_slice).collect();
        assert_eq!(Message::decode(&refs).unwrap(), m);
    }

    #[test]
    fn every_message_round_trips() {
        round(Message::Ready {
            consumer: "geoloc".into(),
        });
        round(Message::Accept {
            session: 0xDEAD_BEEF,
            epoch_unix_seconds: 1_700_000_000,
            epoch_nanos: 5,
            streams: vec![
                (0, "rx.ch0".into(), ctx()),
                (
                    1,
                    "rx.ch1".into(),
                    StreamContext {
                        datatype: Datatype::Cf32Le,
                        ..ctx()
                    },
                ),
            ],
        });
        round(Message::Data {
            header: DataHeader {
                session: 7,
                stream: 1,
                datatype: Datatype::Ci16Le,
                byte_order: 0,
                context_version: 1,
                block_seq: 42,
                first_sample: 420_000,
                sample_count: 2,
                timestamp: UtcTime {
                    seconds: 1_700_000_000,
                    picoseconds: 999_999_999_999,
                    frac: 3,
                },
                payload_len: 8,
            },
            payload: vec![1, 2, 3, 4, 5, 6, 7, 8],
        });
        round(Message::Ack {
            session: 7,
            stream: 1,
            next_block: 43,
        });
        round(Message::End {
            session: 7,
            streams: vec![(0, 10, 100), (1, 10, 80)],
        });
        round(Message::EndAck {
            session: 7,
            streams: vec![(0, 10, 100, [9; 32])],
        });
        round(Message::Error {
            session: 0,
            code: error_code::UNKNOWN_CONSUMER,
            message: "who?".into(),
        });
        round(Message::Context {
            session: 7,
            stream: 0,
            context: StreamContext {
                version: 2,
                ..ctx()
            },
        });
    }

    #[test]
    fn data_header_has_the_documented_length_and_layout() {
        let h = DataHeader {
            session: 1,
            stream: 2,
            datatype: Datatype::Cf32Le,
            byte_order: 0,
            context_version: 3,
            block_seq: 4,
            first_sample: 5,
            sample_count: 1,
            timestamp: UtcTime {
                seconds: 6,
                picoseconds: 7,
                frac: 8,
            },
            payload_len: 8,
        };
        let b = encode_data_header(&h);
        assert_eq!(b.len(), DATA_HEADER_LEN);
        assert_eq!(&b[..8], b"IQSF\x01\x00\x03\x00");
        assert_eq!(&b[8..16], &1_u64.to_le_bytes());
        assert_eq!(&b[16..18], &2_u16.to_le_bytes());
        assert_eq!(b[18], 2); // cf32_le
        assert_eq!(b[19], 0); // little-endian
        assert_eq!(&b[b.len() - 4..], &8_u32.to_le_bytes());
    }

    #[test]
    fn malformed_messages_are_rejected() {
        let ready = Message::Ready {
            consumer: "a".into(),
        }
        .encode();
        let mut bad = ready[0].clone();
        bad[0] = b'X';
        assert_eq!(Message::decode(&[&bad]), Err(FrameError::Magic));
        let mut v2 = ready[0].clone();
        v2[4] = 2;
        assert_eq!(Message::decode(&[&v2]), Err(FrameError::Version(2)));
        let mut unknown = ready[0].clone();
        unknown[6] = 99;
        assert_eq!(
            Message::decode(&[&unknown]),
            Err(FrameError::UnknownType(99))
        );
        assert_eq!(Message::decode(&[&ready[0][..9]]), Err(FrameError::Short));
        let mut trailing = ready[0].clone();
        trailing.push(0);
        assert_eq!(Message::decode(&[&trailing]), Err(FrameError::Trailing));
        assert_eq!(Message::decode(&[&ready[0], &[]]), Err(FrameError::Frames));
        // DATA with a payload that does not match the count.
        let h = DataHeader {
            session: 1,
            stream: 0,
            datatype: Datatype::Ci16Le,
            byte_order: 0,
            context_version: 1,
            block_seq: 0,
            first_sample: 0,
            sample_count: 2,
            timestamp: UtcTime::default(),
            payload_len: 8,
        };
        let hb = encode_data_header(&h);
        assert_eq!(
            Message::decode(&[&hb, &[0; 4]]),
            Err(FrameError::Field("payload length"))
        );
        assert_eq!(Message::decode(&[&hb]), Err(FrameError::Frames));
    }

    #[test]
    fn utc_from_reported_is_exact() {
        let t = UtcTime::from_reported(1_700_000_000, 250_000_000, 1_750_000_000_123, 9).unwrap();
        assert_eq!(
            t,
            UtcTime {
                seconds: 1_700_000_002,
                picoseconds: 123,
                frac: 9
            }
        );
        let t = UtcTime::from_reported(10, 0, -1, 0).unwrap();
        assert_eq!(
            t,
            UtcTime {
                seconds: 9,
                picoseconds: 999_999_999_999,
                frac: 0
            }
        );
    }
}
