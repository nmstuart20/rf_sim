//! Profile interoperability, loopback and controlled arrival sequences.
#![forbid(unsafe_code)]

use iqsim_contracts::vita49::{
    ContextPacket, DataPacket, Packet, Payload, Profile, SampleFormat, Timestamp, decode,
    decode_with_format,
};
use iqsim_io::vita49::{
    Continuity, ContinuityChecker, ContinuityTotals, ReceiveUntil, SamplesRef, StreamConfig,
    Vita49IoError, Vita49Receiver, Vita49Sender,
};
use iqsim_testtools::vita49::{self as independent, Body, Format, fixtures};
use sha2::{Digest, Sha256};
use std::{
    net::{SocketAddr, UdpSocket},
    time::Duration,
};

const START: Timestamp = Timestamp {
    integer_s: 1_700_000_000,
    fractional_ps: 4_294_967_298,
};
const ID: u32 = 0x1234_5678;

fn context() -> ContextPacket {
    ContextPacket {
        stream_id: ID,
        count: 3,
        timestamp: START,
        changed: true,
        bandwidth_hz: 8e6,
        rf_reference_hz: 1090e6,
        gain_db: 30.,
        sample_rate_hz: 10e6,
        format: SampleFormat::Sc16,
    }
}

#[test]
fn field_by_field_interoperability() {
    let data = |payload| {
        Packet::Data(DataPacket {
            stream_id: ID,
            count: 3,
            timestamp: START,
            payload,
        })
    };
    for (words, packet, format) in [
        (
            &fixtures::SC16[..],
            data(Payload::Sc16(vec![[-32768, 32767], [-1, 2]])),
            SampleFormat::Sc16,
        ),
        (
            &fixtures::CF32[..],
            data(Payload::Cf32(vec![[1., -2.5], [0.5, -1.]])),
            SampleFormat::Cf32,
        ),
        (
            &fixtures::CONTEXT[..],
            Packet::Context(context()),
            SampleFormat::Sc16,
        ),
    ] {
        let bytes: Vec<_> = words.iter().flat_map(|v| v.to_be_bytes()).collect();
        assert_eq!(decode_with_format(&bytes, format).unwrap(), packet);
        let mut encoded = Vec::new();
        match &packet {
            Packet::Data(p) => p.encode_into(&mut encoded).unwrap(),
            Packet::Context(c) => c.encode_into(&mut encoded).unwrap(),
        }
        assert_eq!(encoded, bytes);
        let fmt = match format {
            SampleFormat::Sc16 => Format::Sc16,
            SampleFormat::Cf32 => Format::Cf32,
        };
        let parsed = independent::parse(&encoded, fmt).unwrap();
        assert_eq!(
            parsed.packet_type,
            if matches!(packet, Packet::Data(_)) {
                1
            } else {
                4
            }
        );
        assert!(!parsed.class_id && !parsed.trailer && !parsed.reserved && !parsed.tsm);
        assert_eq!((parsed.tsi, parsed.tsf, parsed.count), (1, 2, 3));
        assert_eq!(usize::from(parsed.size), words.len());
        assert_eq!(parsed.stream_id, ID);
        assert_eq!(parsed.integer_s, START.integer_s);
        assert_eq!(parsed.fractional_ps, START.fractional_ps);
        match (packet, parsed.body) {
            (Packet::Data(p), Body::Sc16(v)) => assert_eq!(p.payload, Payload::Sc16(v)),
            (Packet::Data(p), Body::Cf32(v)) => assert_eq!(p.payload, Payload::Cf32(v)),
            (Packet::Context(c), Body::Context(v)) => {
                assert_eq!(v.changed, c.changed);
                assert_eq!(v.cif0, 0xa8a08000);
                assert_eq!(
                    v.fields,
                    [
                        "bandwidth",
                        "rf_reference_frequency",
                        "gain",
                        "sample_rate",
                        "data_packet_payload_format"
                    ]
                );
                assert_eq!(v.bandwidth_hz, c.bandwidth_hz);
                assert_eq!(v.rf_reference_hz, c.rf_reference_hz);
                assert_eq!(v.gains_db, [c.gain_db, 0.]);
                assert_eq!(v.sample_rate_hz, c.sample_rate_hz);
                assert_eq!(v.format, fmt);
            }
            _ => panic!("parser and codec disagree"),
        }
    }
    let mut bytes = Vec::new();
    ContextPacket {
        format: SampleFormat::Cf32,
        gain_db: -0.0078125,
        changed: false,
        ..context()
    }
    .encode_into(&mut bytes)
    .unwrap();
    let Body::Context(c) = independent::parse(&bytes, Format::Sc16).unwrap().body else {
        panic!()
    };
    assert_eq!(c.format, Format::Cf32);
    assert_eq!(c.gains_db, [-0.0078125, 0.]);
    assert!(!c.changed);
}

fn local() -> SocketAddr {
    ([127, 0, 0, 1], 0).into()
}
fn config(stream_id: u32, format: SampleFormat) -> StreamConfig {
    StreamConfig {
        name: format!("rx{stream_id}"),
        stream_id,
        format,
        sample_rate: (10_000_000, 1),
        bandwidth_hz: 8e6,
        rf_reference_hz: 1090e6,
        gain_db: 30.5,
        context_interval_samples: 500,
    }
}
fn digest(bytes: impl Iterator<Item = u8>) -> String {
    hex::encode(Sha256::digest(bytes.collect::<Vec<_>>()))
}

#[test]
fn loopback_both_formats() {
    let mut receiver = Vita49Receiver::bind(local(), true).unwrap();
    let mut sender = Vita49Sender::new(
        receiver.local_addr().unwrap(),
        local(),
        Profile::default(),
        vec![config(7, SampleFormat::Sc16), config(8, SampleFormat::Cf32)],
    )
    .unwrap();
    let sc: Vec<_> = (0..1100_i16).map(|i| [i, -i]).collect();
    let cf: Vec<_> = (0..1100).map(|i| [i as f32 * 0.25, -(i as f32)]).collect();
    assert!(matches!(
        sender.send_block(0, 0, START, SamplesRef::Cf32(&cf)),
        Err(Vita49IoError::FormatMismatch)
    ));
    let mut actual_sc = Vec::new();
    let mut actual_cf = Vec::new();
    for (first, end) in [(0, 400), (400, 750), (750, 1100)] {
        // Independent block clock label, with a small receiver clock offset.
        let t = START
            .add_ps(first as i128 * 100_000 + first as i128)
            .unwrap();
        sender
            .send_block(0, first as u64, t, SamplesRef::Ci16(&sc[first..end]))
            .unwrap();
        sender
            .send_block(1, first as u64, t, SamplesRef::Cf32(&cf[first..end]))
            .unwrap();
        let report = receiver
            .receive_with(
                ReceiveUntil::ExpectedSamples([(7, end as u64), (8, end as u64)].into()),
                |id, p| match p {
                    Payload::Sc16(v) => {
                        assert_eq!(id, 7);
                        actual_sc.extend_from_slice(v)
                    }
                    Payload::Cf32(v) => {
                        assert_eq!(id, 8);
                        actual_cf.extend_from_slice(v)
                    }
                },
            )
            .unwrap();
        for (&id, r) in &report.streams {
            let interval = (end - 1) / 500;
            assert_eq!(r.context_packets, interval as u64 + 1);
            assert_eq!(
                r.last_context,
                ContextPacket {
                    stream_id: id,
                    count: interval as u8,
                    changed: interval == 0,
                    timestamp: t
                        .add_ps((interval * 500 - first) as i128 * 100_000)
                        .unwrap(),
                    gain_db: 30.5,
                    format: if id == 7 {
                        SampleFormat::Sc16
                    } else {
                        SampleFormat::Cf32
                    },
                    ..context()
                }
            );
        }
    }
    assert_eq!(actual_sc, sc);
    assert_eq!(actual_cf, cf);
    let expected = [
        digest(sc.iter().flatten().flat_map(|v| v.to_le_bytes())),
        digest(cf.iter().flatten().flat_map(|v| v.to_le_bytes())),
    ];
    let report = receiver.report();
    for (s, hash) in sender.finish().iter().zip(expected) {
        let r = &report.streams[&s.stream_id];
        assert_eq!(s.sha256, hash);
        assert_eq!(r.sha256, hash);
        assert_eq!((s.samples, r.samples), (1100, 1100));
        assert_eq!((s.context_packets, r.context_packets), (3, 3));
        let (n, size) = if s.stream_id == 7 { (6, 4) } else { (9, 8) };
        assert_eq!((s.packets, r.packets), (n, n));
        assert_eq!(s.datagram_bytes, 3 * 60 + n * 20 + 1100 * size);
        assert_eq!(r.first_timestamp, Some(START));
        assert_eq!(
            r.totals,
            ContinuityTotals {
                in_order: n,
                ..Default::default()
            }
        );
    }
}

#[test]
fn exact_offsets_and_context_order() {
    let rx = UdpSocket::bind(local()).unwrap();
    rx.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
    let mut config = config(1, SampleFormat::Sc16);
    config.sample_rate = (7, 3);
    config.context_interval_samples = 400;
    let mut sender = Vita49Sender::new(
        rx.local_addr().unwrap(),
        local(),
        Profile { mtu: 576 },
        vec![config],
    )
    .unwrap();
    sender
        .send_block(0, 0, START, SamplesRef::Ci16(&[[0, 1]; 401]))
        .unwrap();
    let mut buf = [0; 576];
    for (offset, count, len) in [
        (0, 0, 0),
        (0, 0, 132),
        (132, 1, 132),
        (264, 2, 132),
        (396, 3, 4),
        (400, 1, 0),
        (400, 4, 1),
    ] {
        let n = rx.recv_from(&mut buf).unwrap().0;
        let time = START.add_ps(offset * 3_000_000_000_000 / 7).unwrap();
        match decode(&buf[..n]).unwrap() {
            Packet::Context(c) => {
                assert_eq!(len, 0);
                assert_eq!(
                    (c.timestamp, c.count, c.changed),
                    (time, count, offset == 0)
                );
            }
            Packet::Data(p) => {
                assert_eq!((p.timestamp, p.count, p.payload.len()), (time, count, len))
            }
        }
    }
}

fn data(index: u64) -> DataPacket {
    DataPacket {
        stream_id: ID,
        count: (index % 16) as u8,
        timestamp: START.add_ps(i128::from(index) * 1_000_000).unwrap(),
        payload: Payload::Sc16(vec![[index as i16, -1]; 10]),
    }
}
fn raw(index: u64) -> Vec<u8> {
    let mut bytes = Vec::new();
    data(index).encode_into(&mut bytes).unwrap();
    bytes
}
fn receiver(strict: bool) -> Vita49Receiver {
    let mut r = Vita49Receiver::new(strict);
    let mut bytes = Vec::new();
    context().encode_into(&mut bytes).unwrap();
    assert_eq!(r.feed_datagram(&bytes).unwrap(), None);
    r
}
fn feed(r: &mut Vita49Receiver, index: u64) -> Continuity {
    r.feed_datagram(&raw(index)).unwrap().unwrap()
}

#[test]
fn loss_including_invisible_count_wraps() {
    for lost in [1, 16, 17, 32] {
        let mut r = receiver(false);
        assert_eq!(feed(&mut r, 0), Continuity::InOrder);
        assert_eq!(
            feed(&mut r, lost + 1),
            Continuity::Gap {
                missing_samples_estimate: lost * 10,
                missing_packets_estimate: lost
            }
        );
        assert_eq!(feed(&mut r, lost + 2), Continuity::InOrder);
        assert_eq!(r.report().streams[&ID].totals.gaps, 1);
    }
}

#[test]
fn strict_first_gap() {
    let mut r = receiver(true);
    assert_eq!(feed(&mut r, 0), Continuity::InOrder);
    assert!(matches!(
        r.feed_datagram(&raw(17)),
        Err(Vita49IoError::Discontinuity {
            stream_id: ID,
            kind: Continuity::Gap {
                missing_packets_estimate: 16,
                missing_samples_estimate: 160
            }
        })
    ));
    assert_eq!(r.report().streams[&ID].samples, 10);
}

#[test]
fn duplicates_swap_and_corruption() {
    let mut r = receiver(false);
    assert_eq!(feed(&mut r, 0), Continuity::InOrder);
    assert_eq!(feed(&mut r, 1), Continuity::InOrder);
    assert_eq!(feed(&mut r, 0), Continuity::Duplicate);
    assert!(matches!(feed(&mut r, 3), Continuity::Gap { .. }));
    assert_eq!(feed(&mut r, 2), Continuity::Reordered);
    assert_eq!(feed(&mut r, 4), Continuity::InOrder);
    let mut corrupted = raw(5);
    corrupted[1] ^= 1;
    assert_eq!(
        r.feed_datagram(&corrupted).unwrap(),
        Some(Continuity::CountMismatch)
    );
    assert_eq!(feed(&mut r, 6), Continuity::InOrder);
    let s = &r.report().streams[&ID];
    assert_eq!(s.samples, 60);
    assert_eq!(s.packets, 8);
    assert_eq!(
        s.totals,
        ContinuityTotals {
            in_order: 4,
            gaps: 1,
            duplicates: 1,
            reordered: 1,
            count_mismatches: 1
        }
    );
    let expected = digest(
        [0, 1, 3, 4, 5, 6]
            .into_iter()
            .flat_map(|i| [i, -1_i16].repeat(10))
            .flat_map(i16::to_le_bytes),
    );
    assert_eq!(s.sha256, expected);
}

#[test]
fn four_clean_cycles() {
    let mut r = receiver(true);
    for i in 0..65 {
        assert_eq!(feed(&mut r, i), Continuity::InOrder)
    }
    assert_eq!(
        r.report().streams[&ID].totals,
        ContinuityTotals {
            in_order: 65,
            ..Default::default()
        }
    );
}

#[test]
fn configurable_tolerance_and_missing_context() {
    let mut r = Vita49Receiver::new(false);
    assert!(matches!(
        r.feed_datagram(&raw(0)),
        Err(Vita49IoError::MissingContext(ID))
    ));
    // Default: half a sample (50 000 ps) plus 2⁻⁸ of the 1 000 000 ps spacing.
    for (tol, shift, ok) in [
        (None, 53906, true),
        (None, 53907, false),
        (Some(1), -1, true),
        (Some(1), -2, false),
    ] {
        let mut checker = ContinuityChecker::new((10_000_000, 1), tol).unwrap();
        checker.observe(&data(0)).unwrap();
        let mut next = data(1);
        next.timestamp = next.timestamp.add_ps(shift).unwrap();
        assert_eq!(checker.observe(&next).unwrap() == Continuity::InOrder, ok);
    }
}

/// Review regression: labels come from the clocks at every packet's own first sample,
/// not by nominal spacing from the block start, and a strict receiver accepts a
/// lossless stream whose clock runs 1900 ppm off nominal.
#[test]
fn clocked_labels_follow_the_clock_inside_blocks() {
    let label = |n: u64| START.add_ps(i128::from(n) * 100_190).unwrap();
    let rx = UdpSocket::bind(local()).unwrap();
    rx.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    let mut sender = Vita49Sender::new(
        rx.local_addr().unwrap(),
        local(),
        Profile::default(),
        vec![config(7, SampleFormat::Sc16)],
    )
    .unwrap();
    let sc: Vec<_> = (0..2000_i16).map(|i| [i, -i]).collect();
    for first in [0_usize, 1000] {
        sender
            .send_block_clocked(
                0,
                first as u64,
                SamplesRef::Ci16(&sc[first..first + 1000]),
                &mut |n| Ok(label(n)),
            )
            .unwrap();
    }
    let summary = sender.finish();
    let total = summary[0].packets + summary[0].context_packets;
    let mut strict = Vita49Receiver::new(true);
    let (mut next, mut buf) = (0_u64, [0_u8; 2048]);
    for _ in 0..total {
        let n = rx.recv(&mut buf).unwrap();
        let bytes = &buf[..n];
        match decode(bytes).unwrap() {
            Packet::Context(c) => assert_eq!(c.timestamp, label(next), "context at {next}"),
            Packet::Data(_) => {}
        }
        if let Some(kind) = strict.feed_datagram(bytes).unwrap() {
            assert_eq!(kind, Continuity::InOrder);
            let Packet::Data(p) = decode_with_format(bytes, SampleFormat::Sc16).unwrap() else {
                unreachable!()
            };
            assert_eq!(p.timestamp, label(next), "data at {next}");
            next += p.payload.len() as u64;
        }
    }
    assert_eq!(next, 2000);
    assert_eq!(
        strict.report().streams[&7].totals.in_order,
        summary[0].packets
    );
}

/// Review regression: a lost first data packet is a gap when the initial context
/// (count 0, changed) arrived, judged by its label and the data count.
#[test]
fn initial_data_loss_is_detected() {
    let initial = ContextPacket {
        count: 0,
        ..context()
    };
    let mut bytes = Vec::new();
    initial.encode_into(&mut bytes).unwrap();
    let mut r = Vita49Receiver::new(false);
    assert_eq!(r.feed_datagram(&bytes).unwrap(), None);
    assert_eq!(
        feed(&mut r, 1),
        Continuity::Gap {
            missing_samples_estimate: 10,
            missing_packets_estimate: 1
        }
    );
    // A clean start is in order.
    let mut r = Vita49Receiver::new(true);
    assert_eq!(r.feed_datagram(&bytes).unwrap(), None);
    assert_eq!(feed(&mut r, 0), Continuity::InOrder);
    // Without the initial context, a non-zero first count still shows the loss.
    let mut r = receiver(false);
    assert!(matches!(feed(&mut r, 2), Continuity::Gap { .. }));
}
