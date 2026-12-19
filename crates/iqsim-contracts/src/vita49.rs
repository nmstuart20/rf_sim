//! Pure codec for the iqsim-vita49-v1 VITA 49.2 profile.
//!
//! All words are 32 bits, big-endian, numbered from zero. Multiword fields
//! start with the high word. There is no class ID, padding or trailer.
//!
//! | Word | Bits | Meaning |
//! |---|---|---|
//! | 0 | 31:28 | 1 signal data with stream ID, 4 context |
//! | 0 | 27, 26, 25:24 | C=0, T/reserved=0, both low flags zero (context TSM=0 precise) |
//! | 0 | 23:22, 21:20 | TSI=01 UTC, TSF=10 real time |
//! | 0 | 19:16, 15:0 | count modulo 16 per type and stream, total words |
//! | 1 | 31:0 | stream ID |
//! | 2 | 31:0 | unsigned UTC seconds since 1970 |
//! | 3–4 | 63:0 | unsigned picoseconds within second of first applicable sample |
//! | data 5+n | 31:16, 15:0 | Sc16 signed I, Q |
//! | data 5+2n, 6+2n | 31:0 each | Cf32 IEEE binary32 I, Q |
//! | context 5 | 31 | changed (first context or change) |
//! | context 5 | 29,27,23,21,15 | bandwidth, RF reference, gain, sample rate, payload format present. All other CIF0 bits zero |
//! | 6–7, 8–9, 11–12 | 63:0 each | bandwidth, RF reference, sample rate in Hz, signed with 20 fractional bits |
//! | 10 | 31:16, 15:0 | stage 2 zero, stage 1 signed dB with 7 fractional bits |
//! | 13 | 31, 30:29, 28:24 | processing efficient 0, complex Cartesian 01, signed fixed 0 or IEEE single 14 |
//! | 13 | 23, 22:20, 19:16, 15:12 | repeat, event tag size, channel tag size, fraction size all zero |
//! | 13 | 11:6, 5:0 | packing field width minus one and item width minus one, both 15 or both 31 |
//! | 14 | 31:16, 15:0 | repeat count minus one and vector size minus one, both zero |
//!
//! The common prologue occupies five words ([`HEADER_BYTES`]). A data packet
//! carries `⌊(MTU − 28 − 20) / sample bytes⌋` samples (28 = IPv4 + UDP headers):
//! 363 sc16 or 181 cf32 at MTU 1500. Payload length and the context format
//! determine the sample count.

use sha2::{Digest, Sha256};
use std::fmt;

/// Stable name of this wire profile.
pub const PROFILE: &str = "iqsim-vita49-v1";

/// Bytes of the signal-data header: header word, stream id, integer and two-word
/// fractional timestamp (five 32-bit words).
pub const HEADER_BYTES: usize = 20;
const PS: i128 = 1_000_000_000_000;
const HZ: f64 = 1_048_576.0;
const DB: f64 = 128.0;
const HEADER: usize = 20;
const CONTEXT_WORDS: u16 = 15;
/// Bytes of one context packet of this profile (fifteen words: header, stream id,
/// timestamp, CIF0 and its six fields). The resource budget counts them (contracts §8).
pub const CONTEXT_PACKET_BYTES: usize = CONTEXT_WORDS as usize * 4;
const FLAGS: u32 = (1 << 22) | (2 << 20);
const CIF: u32 = (1 << 29) | (1 << 27) | (1 << 23) | (1 << 21) | (1 << 15);
const CHANGE: u32 = 1 << 31;
const SC: u32 = (1 << 29) | (15 << 6) | 15;
const CF: u32 = (1 << 29) | (14 << 24) | (31 << 6) | 31;

/// Profile validation or packet framing failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vita49Error {
    /// Incomplete header or context.
    ShortPacket,
    /// Word count disagrees with the datagram or fixed context length.
    SizeMismatch,
    /// Packet type outside this profile.
    UnknownPacketType(u8),
    /// Unsupported flags or timestamp mode.
    UnsupportedHeader,
    /// Fraction is at least one second.
    BadFraction,
    /// Invalid epoch or unrepresentable UTC time.
    TimestampRange,
    /// Missing or additional CIF0 fields.
    UnsupportedCif0,
    /// Unsupported payload descriptor.
    UnsupportedFormat,
    /// Stage two must be zero.
    UnsupportedGain,
    /// Empty or partial sample payload.
    PayloadLength,
    /// Packet size exceeds the word counter.
    PacketTooLarge,
    /// Counter exceeds four bits.
    InvalidCount,
    /// Invalid fixed-point field value.
    FixedPointRange,
    /// Path MTU outside 576 through 9000.
    InvalidMtu,
}

impl fmt::Display for Vita49Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{PROFILE} error ({self:?})")
    }
}
impl std::error::Error for Vita49Error {}

/// IPv4 path settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Profile {
    /// Total IPv4 MTU including 20 IP and eight UDP header bytes.
    pub mtu: u16,
}
impl Default for Profile {
    fn default() -> Self {
        Self { mtu: 1500 }
    }
}

/// Complex sample representation carried in a stream's context.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleFormat {
    /// Two signed 16-bit components.
    Sc16,
    /// Two IEEE binary32 components.
    Cf32,
}
impl SampleFormat {
    /// Number of wire bytes per I/Q pair.
    pub fn bytes_per_sample(self) -> usize {
        match self {
            Self::Sc16 => 4,
            Self::Cf32 => 8,
        }
    }
}

/// Maximum complete samples under the profile's 28-byte VRT budget.
pub fn samples_per_packet(format: SampleFormat, mtu: u16) -> Result<usize, Vita49Error> {
    if !(576..=9000).contains(&mtu) {
        return Err(Vita49Error::InvalidMtu);
    }
    // IPv4 (20) + UDP (8) + the five-word signal-data header (20).
    Ok((usize::from(mtu) - 28 - HEADER_BYTES) / format.bytes_per_sample())
}

/// Domain-separated stream identifier. Callers check for collisions.
pub fn stream_id_for(stream_name: &str) -> u32 {
    let hash = Sha256::new()
        .chain_update(b"iqsim.vita49.stream.v1\0")
        .chain_update(stream_name.as_bytes())
        .finalize();
    u32::from_be_bytes(hash[..4].try_into().unwrap()).max(1)
}

/// Receiver-reported UTC instant.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Timestamp {
    /// Whole Unix seconds.
    pub integer_s: u32,
    /// Picoseconds since the start of this second.
    pub fractional_ps: u64,
}
impl Timestamp {
    /// Add a signed receiver clock label to a normalized Unix epoch.
    pub fn from_reported(
        epoch_unix_seconds: i64,
        epoch_nanos: u32,
        reported_ps: i64,
    ) -> Result<Self, Vita49Error> {
        if epoch_nanos >= 1_000_000_000 {
            return Err(Vita49Error::TimestampRange);
        }
        Self::from_ps(
            i128::from(epoch_unix_seconds) * PS
                + i128::from(epoch_nanos) * 1000
                + i128::from(reported_ps),
        )
    }
    fn from_ps(ps: i128) -> Result<Self, Vita49Error> {
        Ok(Self {
            integer_s: ps
                .div_euclid(PS)
                .try_into()
                .map_err(|_| Vita49Error::TimestampRange)?,
            fractional_ps: ps.rem_euclid(PS) as u64,
        })
    }
    fn validate(self) -> Result<(), Vita49Error> {
        if i128::from(self.fractional_ps) >= PS {
            Err(Vita49Error::BadFraction)
        } else {
            Ok(())
        }
    }
    fn ps(self) -> i128 {
        i128::from(self.integer_s) * PS + i128::from(self.fractional_ps)
    }
    /// Shift by a signed number of picoseconds, checking UTC bounds.
    pub fn add_ps(self, delta: i128) -> Result<Self, Vita49Error> {
        self.validate()?;
        Self::from_ps(
            self.ps()
                .checked_add(delta)
                .ok_or(Vita49Error::TimestampRange)?,
        )
    }
    /// Signed picoseconds from earlier to self.
    pub fn difference_ps(self, earlier: Self) -> i128 {
        self.ps() - earlier.ps()
    }
}

/// Decoded complex samples in wire order.
#[derive(Debug, Clone, PartialEq)]
pub enum Payload {
    /// Signed integer I/Q pairs.
    Sc16(Vec<[i16; 2]>),
    /// IEEE single I/Q pairs.
    Cf32(Vec<[f32; 2]>),
}
impl Payload {
    /// Number of complex samples.
    pub fn len(&self) -> usize {
        match self {
            Self::Sc16(v) => v.len(),
            Self::Cf32(v) => v.len(),
        }
    }
    /// Whether the payload has no samples.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// Context descriptor needed for this payload.
    pub fn format(&self) -> SampleFormat {
        match self {
            Self::Sc16(_) => SampleFormat::Sc16,
            Self::Cf32(_) => SampleFormat::Cf32,
        }
    }
}

/// Signal data packet with a stream identifier.
#[derive(Debug, Clone, PartialEq)]
pub struct DataPacket {
    /// Associated context stream.
    pub stream_id: u32,
    /// Four-bit data sequence.
    pub count: u8,
    /// Reported time of first sample.
    pub timestamp: Timestamp,
    /// Unpadded samples.
    pub payload: Payload,
}
/// Full context in descending indicator order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContextPacket {
    /// Associated data stream.
    pub stream_id: u32,
    /// Four-bit context sequence.
    pub count: u8,
    /// Reported time of first affected sample.
    pub timestamp: Timestamp,
    /// First context or fields changed since previous context.
    pub changed: bool,
    /// Receiver bandwidth in Hz.
    pub bandwidth_hz: f64,
    /// RF reference frequency in Hz.
    pub rf_reference_hz: f64,
    /// Stage one gain in dB.
    pub gain_db: f64,
    /// Nominal complex samples per second.
    pub sample_rate_hz: f64,
    /// Data payload representation.
    pub format: SampleFormat,
}
/// A complete VRT packet.
#[derive(Debug, Clone, PartialEq)]
pub enum Packet {
    /// Signal data.
    Data(DataPacket),
    /// Stream context.
    Context(ContextPacket),
}

fn header(
    out: &mut Vec<u8>,
    ty: u32,
    id: u32,
    count: u8,
    time: Timestamp,
    words: u16,
) -> Result<(), Vita49Error> {
    if count > 15 {
        return Err(Vita49Error::InvalidCount);
    }
    time.validate()?;
    out.clear();
    out.reserve(usize::from(words) * 4);
    let first = (ty << 28) | FLAGS | (u32::from(count) << 16) | u32::from(words);
    out.extend_from_slice(&first.to_be_bytes());
    out.extend_from_slice(&id.to_be_bytes());
    out.extend_from_slice(&time.integer_s.to_be_bytes());
    out.extend_from_slice(&time.fractional_ps.to_be_bytes());
    Ok(())
}

impl DataPacket {
    /// Replace the buffer with this packet in network order.
    pub fn encode_into(&self, out: &mut Vec<u8>) -> Result<(), Vita49Error> {
        if self.payload.is_empty() {
            return Err(Vita49Error::PayloadLength);
        }
        let words =
            HEADER / 4 + self.payload.len() * (self.payload.format().bytes_per_sample() / 4);
        header(
            out,
            1,
            self.stream_id,
            self.count,
            self.timestamp,
            words.try_into().map_err(|_| Vita49Error::PacketTooLarge)?,
        )?;
        match &self.payload {
            Payload::Sc16(v) => {
                for item in v.iter().flatten() {
                    out.extend_from_slice(&item.to_be_bytes())
                }
            }
            Payload::Cf32(v) => {
                for item in v.iter().flatten() {
                    out.extend_from_slice(&item.to_be_bytes())
                }
            }
        }
        Ok(())
    }
}

fn hz(v: f64) -> Result<i64, Vita49Error> {
    let scaled = v * HZ;
    // i64::MAX rounds up to 2^63 in binary64. Keep that bound exclusive.
    if !(i64::MIN as f64..-(i64::MIN as f64)).contains(&scaled) {
        return Err(Vita49Error::FixedPointRange);
    }
    Ok(scaled.round() as i64)
}
impl ContextPacket {
    /// Replace the buffer with this context. Radix conversion rounds to
    /// nearest with ties away from zero and rejects unrepresentable inputs.
    pub fn encode_into(&self, out: &mut Vec<u8>) -> Result<(), Vita49Error> {
        let bw = hz(self.bandwidth_hz)?;
        let rf = hz(self.rf_reference_hz)?;
        let rate = hz(self.sample_rate_hz)?;
        let gain = self.gain_db * DB;
        if !(f64::from(i16::MIN)..=f64::from(i16::MAX)).contains(&gain) {
            return Err(Vita49Error::FixedPointRange);
        }
        header(
            out,
            4,
            self.stream_id,
            self.count,
            self.timestamp,
            CONTEXT_WORDS,
        )?;
        let cif = CIF | if self.changed { CHANGE } else { 0 };
        out.extend_from_slice(&cif.to_be_bytes());
        out.extend_from_slice(&bw.to_be_bytes());
        out.extend_from_slice(&rf.to_be_bytes());
        out.extend_from_slice(&u32::from(gain.round() as i16 as u16).to_be_bytes());
        out.extend_from_slice(&rate.to_be_bytes());
        let desc = match self.format {
            SampleFormat::Sc16 => SC,
            SampleFormat::Cf32 => CF,
        };
        out.extend_from_slice(&desc.to_be_bytes());
        out.extend_from_slice(&0u32.to_be_bytes());
        Ok(())
    }
}

// Callers check the enclosing header/context/chunk length first.
fn field<const N: usize>(bytes: &[u8], offset: usize) -> [u8; N] {
    bytes[offset..offset + N].try_into().unwrap()
}

/// Read the stream identifier for a context lookup before decoding data.
pub fn packet_stream_id(bytes: &[u8]) -> Result<u32, Vita49Error> {
    if bytes.len() < HEADER {
        return Err(Vita49Error::ShortPacket);
    }
    Ok(u32::from_be_bytes(field(bytes, 4)))
}

/// Decode context or default Sc16 data. Data headers contain no format bit.
/// Use [decode_with_format] when the stream can carry Cf32.
pub fn decode(bytes: &[u8]) -> Result<Packet, Vita49Error> {
    decode_with_format(bytes, SampleFormat::Sc16)
}

/// Decode a packet using the stream's context for data. Context packets
/// themselves are self-describing and ignore the supplied format.
pub fn decode_with_format(bytes: &[u8], format: SampleFormat) -> Result<Packet, Vita49Error> {
    use Vita49Error::*;
    let stream_id = packet_stream_id(bytes)?;
    let first = u32::from_be_bytes(field(bytes, 0));
    let words = first as u16;
    if usize::from(words) * 4 != bytes.len() {
        return Err(SizeMismatch);
    }
    let ty = (first >> 28) as u8;
    if !matches!(ty, 1 | 4) {
        return Err(UnknownPacketType(ty));
    }
    if first & 0x0ff0_0000 != FLAGS {
        return Err(UnsupportedHeader);
    }
    let count = ((first >> 16) & 15) as u8;
    let timestamp = Timestamp {
        integer_s: u32::from_be_bytes(field(bytes, 8)),
        fractional_ps: u64::from_be_bytes(field(bytes, 12)),
    };
    timestamp.validate()?;
    if ty == 1 {
        let body = &bytes[HEADER..];
        if body.is_empty() || !body.len().is_multiple_of(format.bytes_per_sample()) {
            return Err(PayloadLength);
        }
        let payload = match format {
            SampleFormat::Sc16 => Payload::Sc16(
                body.as_chunks::<4>()
                    .0
                    .iter()
                    .map(|s| {
                        [
                            i16::from_be_bytes(field(s, 0)),
                            i16::from_be_bytes(field(s, 2)),
                        ]
                    })
                    .collect(),
            ),
            SampleFormat::Cf32 => Payload::Cf32(
                body.as_chunks::<8>()
                    .0
                    .iter()
                    .map(|s| {
                        [
                            f32::from_be_bytes(field(s, 0)),
                            f32::from_be_bytes(field(s, 4)),
                        ]
                    })
                    .collect(),
            ),
        };
        return Ok(Packet::Data(DataPacket {
            stream_id,
            count,
            timestamp,
            payload,
        }));
    }
    if words < CONTEXT_WORDS {
        return Err(ShortPacket);
    }
    if words != CONTEXT_WORDS {
        return Err(SizeMismatch);
    }
    let cif = u32::from_be_bytes(field(bytes, 20));
    if cif & !CHANGE != CIF {
        return Err(UnsupportedCif0);
    }
    if bytes[40..42] != [0, 0] {
        return Err(UnsupportedGain);
    }
    let format = match (
        u32::from_be_bytes(field(bytes, 52)),
        u32::from_be_bytes(field(bytes, 56)),
    ) {
        (SC, 0) => SampleFormat::Sc16,
        (CF, 0) => SampleFormat::Cf32,
        _ => return Err(UnsupportedFormat),
    };
    let frequency = |offset| i64::from_be_bytes(field(bytes, offset)) as f64 / HZ;
    Ok(Packet::Context(ContextPacket {
        stream_id,
        count,
        timestamp,
        changed: cif & CHANGE != 0,
        bandwidth_hz: frequency(24),
        rf_reference_hz: frequency(32),
        gain_db: f64::from(i16::from_be_bytes(field(bytes, 42))) / DB,
        sample_rate_hz: frequency(44),
        format,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use Vita49Error::*;
    const TIME: Timestamp = Timestamp {
        integer_s: 123,
        fractional_ps: 456,
    };
    fn context() -> ContextPacket {
        ContextPacket {
            stream_id: 42,
            count: 15,
            timestamp: TIME,
            changed: true,
            bandwidth_hz: 8e6,
            rf_reference_hz: 1090e6,
            gain_db: 30.5,
            sample_rate_hz: 10e6,
            format: SampleFormat::Sc16,
        }
    }

    #[test]
    fn round_trips() {
        let mut bytes = vec![0xff; 800];
        for payload in [
            Payload::Sc16(vec![[i16::MIN, i16::MAX], [-1, 0]]),
            Payload::Cf32(vec![[1.25, -2.5], [f32::MIN, f32::MAX]]),
        ] {
            let format = payload.format();
            for count in [14, 15, 0, 1] {
                let p = DataPacket {
                    stream_id: 42,
                    count,
                    timestamp: TIME,
                    payload: payload.clone(),
                };
                p.encode_into(&mut bytes).unwrap();
                assert_eq!(bytes[1] & 15, count);
                assert_eq!(decode_with_format(&bytes, format), Ok(Packet::Data(p)));
                let c = ContextPacket {
                    format,
                    count,
                    changed: count == 0,
                    ..context()
                };
                c.encode_into(&mut bytes).unwrap();
                assert_eq!(decode(&bytes), Ok(Packet::Context(c)));
            }
        }
    }

    #[test]
    fn radix_limits_and_rounding() {
        let mut bytes = Vec::new();
        for gain_db in [-256.0, -0.0078125, 30.5, 255.9921875] {
            let p = ContextPacket {
                gain_db,
                ..context()
            };
            p.encode_into(&mut bytes).unwrap();
            assert_eq!(decode(&bytes), Ok(Packet::Context(p)));
        }
        let p = ContextPacket {
            gain_db: -0.5 / DB,
            bandwidth_hz: 0.6 / HZ,
            rf_reference_hz: -1.4 / HZ,
            ..context()
        };
        p.encode_into(&mut bytes).unwrap();
        assert_eq!(
            decode(&bytes),
            Ok(Packet::Context(ContextPacket {
                gain_db: -1.0 / DB,
                bandwidth_hz: 1.0 / HZ,
                rf_reference_hz: -1.0 / HZ,
                ..p
            }))
        );
        for bad in [f64::NAN, f64::NEG_INFINITY, f64::INFINITY, 256., -256.1] {
            assert_eq!(
                ContextPacket { gain_db: bad, ..p }.encode_into(&mut bytes),
                Err(FixedPointRange)
            );
        }
        for bad in [
            f64::NAN,
            f64::NEG_INFINITY,
            f64::INFINITY,
            8796093022208.,
            -8796093022209.,
        ] {
            assert_eq!(
                ContextPacket {
                    sample_rate_hz: bad,
                    ..p
                }
                .encode_into(&mut bytes),
                Err(FixedPointRange)
            );
        }
    }

    #[test]
    fn bad_packets() {
        let mut bytes = Vec::new();
        context().encode_into(&mut bytes).unwrap();
        assert_eq!(decode(&bytes[..19]), Err(ShortPacket));
        assert_eq!(decode(&bytes[..59]), Err(SizeMismatch));
        for (index, bit, error) in [
            (0, 0x10, UnknownPacketType(5)),
            (0, 8, UnsupportedHeader),
            (0, 4, UnsupportedHeader),
            (0, 1, UnsupportedHeader),
            (1, 64, UnsupportedHeader),
            (1, 32, UnsupportedHeader),
            (12, 1, BadFraction),
            (20, 1, UnsupportedCif0),
            (23, 1, UnsupportedCif0),
            (40, 1, UnsupportedGain),
            (52, 1, UnsupportedFormat),
            (59, 1, UnsupportedFormat),
        ] {
            let mut b = bytes.clone();
            b[index] ^= bit;
            assert_eq!(decode(&b), Err(error));
        }
        bytes[12..20].copy_from_slice(&(PS as u64).to_be_bytes());
        assert_eq!(decode(&bytes), Err(BadFraction));
        bytes[12..20].fill(0);
        bytes[3] = 6;
        assert_eq!(decode(&bytes[..24]), Err(ShortPacket));
        bytes[0] = 0x10;
        assert_eq!(
            decode_with_format(&bytes[..24], SampleFormat::Cf32),
            Err(PayloadLength)
        );
        bytes[3] = 5;
        assert_eq!(decode(&bytes[..20]), Err(PayloadLength));
    }

    #[test]
    fn sizes_and_id() {
        assert_eq!(stream_id_for("rx"), 0x4af7_b7e6);
        for (mtu, sc, cf) in [(576, 132, 66), (1500, 363, 181), (9000, 2238, 1119)] {
            assert_eq!(samples_per_packet(SampleFormat::Sc16, mtu), Ok(sc));
            assert_eq!(samples_per_packet(SampleFormat::Cf32, mtu), Ok(cf));
        }
        for mtu in [0, 575, 9001] {
            assert_eq!(samples_per_packet(SampleFormat::Sc16, mtu), Err(InvalidMtu))
        }
        let mut bytes = Vec::new();
        let mut p = DataPacket {
            stream_id: 42,
            count: 16,
            timestamp: TIME,
            payload: Payload::Sc16(vec![[0, 1]; 65530]),
        };
        assert_eq!(p.encode_into(&mut bytes), Err(InvalidCount));
        p.count = 0;
        p.encode_into(&mut bytes).unwrap();
        assert_eq!(bytes.len(), 65535 * 4);
        p.payload = Payload::Sc16(vec![[0, 1]; 65531]);
        assert_eq!(p.encode_into(&mut bytes), Err(PacketTooLarge));
    }

    #[test]
    fn time_bounds() {
        let t = Timestamp::from_reported(1, 1, -1001).unwrap();
        assert_eq!(
            t,
            Timestamp {
                integer_s: 0,
                fractional_ps: 999_999_999_999
            }
        );
        assert_eq!(t.add_ps(2).unwrap().difference_ps(t), 2);
        assert_eq!(Timestamp::from_reported(0, 0, -1), Err(TimestampRange));
        assert_eq!(
            Timestamp::from_reported(u32::MAX.into(), 999_999_999, 1000),
            Err(TimestampRange)
        );
        assert_eq!(
            Timestamp::from_reported(1, 1_000_000_000, 0),
            Err(TimestampRange)
        );
        assert_eq!(t.add_ps(i128::MAX), Err(TimestampRange));
    }
}
