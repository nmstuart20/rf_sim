//! Independent VITA 49.2 wire reader for the two complex IQ formats.
//! A data packet needs its associated stream's format supplied separately.

/// Complex component representation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// Signed 16-bit integer.
    Sc16,
    /// IEEE single precision.
    Cf32,
}

/// Parsed prologue and packet contents.
#[derive(Debug, PartialEq)]
pub struct Datagram {
    /// VRT packet type.
    pub packet_type: u8,
    /// Class ID presence flag.
    pub class_id: bool,
    /// Trailer flag (reserved for context).
    pub trailer: bool,
    /// Header bit 25.
    pub reserved: bool,
    /// Header bit 24 (timestamp mode for context).
    pub tsm: bool,
    /// Integer timestamp selector.
    pub tsi: u8,
    /// Fractional timestamp selector.
    pub tsf: u8,
    /// Packet sequence modulo sixteen.
    pub count: u8,
    /// Total word count.
    pub size: u16,
    /// Stream identifier.
    pub stream_id: u32,
    /// UTC seconds since 1970.
    pub integer_s: u32,
    /// Picoseconds within this second.
    pub fractional_ps: u64,
    /// Contents following the timestamps.
    pub body: Body,
}

/// Packet contents after the prologue.
#[derive(Debug, PartialEq)]
pub enum Body {
    /// Signed integer I/Q samples.
    Sc16(Vec<[i16; 2]>),
    /// Floating-point I/Q samples.
    Cf32(Vec<[f32; 2]>),
    /// CIF0 and the indicated fields.
    Context(Context),
}

/// Decoded receiver settings.
#[derive(Debug, PartialEq)]
pub struct Context {
    /// Original context field indicator.
    pub cif0: u32,
    /// Field change flag.
    pub changed: bool,
    /// Field names in transmission order.
    pub fields: Vec<&'static str>,
    /// Bandwidth in Hz.
    pub bandwidth_hz: f64,
    /// RF reference in Hz.
    pub rf_reference_hz: f64,
    /// Gain stages one and two in dB.
    pub gains_db: [f64; 2],
    /// Complex samples per second.
    pub sample_rate_hz: f64,
    /// Sample format decoded from both payload descriptor words.
    pub format: Format,
}

fn descriptor(a: u32, b: u32) -> Result<Format, &'static str> {
    let packing_method = a >> 31;
    let complex = (a >> 29) & 3;
    let item_format = (a >> 24) & 31;
    let repeat = (a >> 23) & 1;
    let event = (a >> 20) & 7;
    let channel = (a >> 16) & 15;
    let fraction = (a >> 12) & 15;
    let packing_bits = ((a >> 6) & 63) + 1;
    let item_bits = (a & 63) + 1;
    let repeats = (b >> 16) + 1;
    let vector = (b & 65535) + 1;
    if packing_method != 0
        || complex != 1
        || repeat != 0
        || event != 0
        || channel != 0
        || fraction != 0
        || repeats != 1
        || vector != 1
    {
        return Err("unexpected packing, tags or repetition");
    }
    match (item_format, packing_bits, item_bits) {
        (0, 16, 16) => Ok(Format::Sc16),
        (14, 32, 32) => Ok(Format::Cf32),
        _ => Err("unknown component format or size"),
    }
}

fn context(w: &[u32]) -> Result<Context, &'static str> {
    if w.len() != 10 {
        return Err("wrong context length");
    }
    let cif0 = w[0];
    let mut fields = Vec::new();
    for bit in (0..31).rev() {
        if (cif0 >> bit) & 1 != 0 {
            fields.push(match bit {
                29 => "bandwidth",
                27 => "rf_reference_frequency",
                23 => "gain",
                21 => "sample_rate",
                15 => "data_packet_payload_format",
                _ => return Err("unknown context field"),
            });
        }
    }
    if fields.len() != 5 {
        return Err("missing context field");
    }
    let hz = |hi: u32, lo: u32| ((i64::from(hi as i32) << 32) | i64::from(lo)) as f64 / 1_048_576.;
    let gains_db = [
        f64::from(w[5] as i16) / 128.,
        f64::from((w[5] >> 16) as i16) / 128.,
    ];
    if gains_db[1] != 0. {
        return Err("nonzero second stage");
    }
    Ok(Context {
        cif0,
        changed: cif0 >> 31 != 0,
        fields,
        bandwidth_hz: hz(w[1], w[2]),
        rf_reference_hz: hz(w[3], w[4]),
        gains_db,
        sample_rate_hz: hz(w[6], w[7]),
        format: descriptor(w[8], w[9])?,
    })
}

/// Read a single UDP payload. Supply the expected format for data packets.
/// Context packets specify their own format.
pub fn parse(bytes: &[u8], format: Format) -> Result<Datagram, &'static str> {
    if bytes.len() < 20 || bytes.len() > 4 * 65535 || !bytes.len().is_multiple_of(4) {
        return Err("invalid datagram length");
    }
    let w: Vec<u32> = bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| u32::from_be_bytes([c[0], c[1], c[2], c[3]]))
        .collect();
    let packet_type = bytes[0] >> 4;
    let class_id = bytes[0] & 8 != 0;
    let trailer = bytes[0] & 4 != 0;
    let reserved = bytes[0] & 2 != 0;
    let tsm = bytes[0] & 1 != 0;
    let tsi = bytes[1] >> 6;
    let tsf = (bytes[1] >> 4) & 3;
    let count = bytes[1] & 15;
    let size = w[0] as u16;
    if class_id
        || trailer
        || reserved
        || tsm
        || tsi != 1
        || tsf != 2
        || usize::from(size) != w.len()
    {
        return Err("invalid packet header");
    }
    let fractional_ps = (u64::from(w[3]) << 32) + u64::from(w[4]);
    if fractional_ps >= 1_000_000_000_000 {
        return Err("invalid fractional timestamp");
    }
    let data = &w[5..];
    if data.is_empty() {
        return Err("empty packet");
    }
    let body = match (packet_type, format) {
        (4, _) => Body::Context(context(data)?),
        (1, Format::Sc16) => {
            Body::Sc16(data.iter().map(|&x| [(x >> 16) as i16, x as i16]).collect())
        }
        (1, Format::Cf32) if data.len().is_multiple_of(2) => Body::Cf32(
            data.as_chunks::<2>()
                .0
                .iter()
                .map(|v| [f32::from_bits(v[0]), f32::from_bits(v[1])])
                .collect(),
        ),
        _ => return Err("unknown packet type or incomplete sample"),
    };
    Ok(Datagram {
        packet_type,
        class_id,
        trailer,
        reserved,
        tsm,
        tsi,
        tsf,
        count,
        size,
        stream_id: w[1],
        integer_s: w[2],
        fractional_ps,
        body,
    })
}

/// Hand-assembled VITA 49.2 reference words shared by the parser tests and
/// external interoperability checks. No encoder participates in these fixtures.
pub mod fixtures {
    /// Two signed integer samples.
    pub const SC16: [u32; 7] = [
        0x1063_0007, // type 1, C/T/flags 0, TSI 01 TSF 10, count 3, 7 words
        0x1234_5678, // stream ID
        0x6553_f100, // UTC 1700000000 seconds
        0x0000_0001, // fractional picoseconds high
        0x0000_0002, // fractional picoseconds low (4294967298 total)
        0x8000_7fff, // signed I = -32768, Q = 32767
        0xffff_0002, // signed I = -1, Q = 2
    ];
    /// Two floating-point samples.
    pub const CF32: [u32; 9] = [
        0x1063_0009, // type 1, C/T/flags 0, TSI 01 TSF 10, count 3, 9 words
        0x1234_5678, // stream ID
        0x6553_f100, // UTC 1700000000 seconds
        0x0000_0001, // fractional picoseconds high
        0x0000_0002, // fractional picoseconds low
        0x3f80_0000, // I0 = 1.0 binary32
        0xc020_0000, // Q0 = -2.5 binary32
        0x3f00_0000, // I1 = 0.5 binary32
        0xbf80_0000, // Q1 = -1.0 binary32
    ];
    /// Full changed context for signed integer data.
    pub const CONTEXT: [u32; 15] = [
        0x4063_000f, // type 4, C/reserved/TSM 0, TSI 01 TSF 10, count 3, 15 words
        0x1234_5678, // stream ID
        0x6553_f100, // UTC 1700000000 seconds
        0x0000_0001, // fractional picoseconds high
        0x0000_0002, // fractional picoseconds low
        0xa8a0_8000, // CIF0 change 31, BW 29, RF 27, gain 23, rate 21, format 15
        0x0000_07a1, // bandwidth high (8000000 Hz times 2^20)
        0x2000_0000, // bandwidth low
        0x0004_0f81, // RF high (1090000000 Hz times 2^20)
        0x4800_0000, // RF low
        0x0000_0f00, // stage 2 zero, stage 1 = 30 dB times 2^7
        0x0000_0989, // sample rate high (10000000 Hz times 2^20)
        0x6800_0000, // sample rate low
        0x2000_03cf, // packing 0, Cartesian 01, signed 0, repeat/tags/fraction 0, widths 15/15
        0x0000_0000, // repeat count and vector length each one, encoded minus one
    ];
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reference_words() {
        for (words, format, body) in [
            (
                &fixtures::SC16[..],
                Format::Sc16,
                Body::Sc16(vec![[-32768, 32767], [-1, 2]]),
            ),
            (
                &fixtures::CF32[..],
                Format::Cf32,
                Body::Cf32(vec![[1., -2.5], [0.5, -1.]]),
            ),
            (
                &fixtures::CONTEXT[..],
                Format::Cf32,
                Body::Context(Context {
                    cif0: 0xa8a08000,
                    changed: true,
                    fields: vec![
                        "bandwidth",
                        "rf_reference_frequency",
                        "gain",
                        "sample_rate",
                        "data_packet_payload_format",
                    ],
                    bandwidth_hz: 8e6,
                    rf_reference_hz: 1090e6,
                    gains_db: [30., 0.],
                    sample_rate_hz: 10e6,
                    format: Format::Sc16,
                }),
            ),
        ] {
            let bytes: Vec<_> = words.iter().flat_map(|v| v.to_be_bytes()).collect();
            assert_eq!(
                parse(&bytes, format).unwrap(),
                Datagram {
                    packet_type: if matches!(body, Body::Context(_)) {
                        4
                    } else {
                        1
                    },
                    class_id: false,
                    trailer: false,
                    reserved: false,
                    tsm: false,
                    tsi: 1,
                    tsf: 2,
                    count: 3,
                    size: words.len() as u16,
                    stream_id: 0x12345678,
                    integer_s: 1700000000,
                    fractional_ps: 4294967298,
                    body
                }
            );
            for n in 0..bytes.len() {
                assert!(parse(&bytes[..n], format).is_err())
            }
        }
    }
}
