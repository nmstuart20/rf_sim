//! Transport measurements (prompt 15), recorded in docs/progress.md. Ignored by
//! default; run with
//! `cargo test --release -p iqsim-io --test throughput -- --ignored --nocapture --test-threads 1`.
//!
//! Reference load: two 10 MS/s ci16 channels in 1 ms blocks (10 000 samples, 40 kB
//! per channel block, 80 MB/s in all). Each test reports the sustained rate unpaced
//! (headroom = rate / 80 MB/s) and per-block latency when paced at the reference rate.

use std::thread;
use std::time::{Duration, Instant};

use iqsim_contracts::iqframe::{Datatype, StreamContext, UtcTime};
use iqsim_contracts::vita49::{Profile, SampleFormat, Timestamp, stream_id_for};
use iqsim_io::vita49::{ReceiveUntil, SamplesRef, StreamConfig, Vita49Receiver, Vita49Sender};
use iqsim_io::zmq_framed::{
    FramedConfig, FramedError, FramedReceiver, FramedSender, ReceiverOptions,
};

const N: usize = 10_000;
const REFERENCE_BYTES_PER_S: f64 = 80e6;

fn ctx() -> StreamContext {
    StreamContext {
        version: 1,
        datatype: Datatype::Ci16Le,
        rf_reference_uhz: 1_090_000_000_000_000,
        rate_num: 10_000_000,
        rate_den: 1,
        bandwidth_uhz: 8_000_000_000_000,
        gain_mdb: 0,
    }
}

fn percentile(v: &mut [f64], p: f64) -> f64 {
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * p) as usize]
}

/// Strict framed: `blocks` 1 ms blocks per channel, two channels, one consumer.
fn framed(
    endpoint: &str,
    blocks: u64,
    window: usize,
    paced: bool,
    ack_every: u64,
) -> (f64, Vec<f64>) {
    let mut tx = FramedSender::bind(FramedConfig {
        endpoint: endpoint.into(),
        consumers: vec!["c".into()],
        window_blocks: window,
        window_bytes: 1 << 30,
        epoch: (0, 0),
        streams: vec![("a".into(), ctx()), ("b".into(), ctx())],
    })
    .unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = thread::spawn(move || {
        let mut o = ReceiverOptions::new(ep, "c");
        o.ack_every = ack_every;
        FramedReceiver::connect(o)?.run(|_, _| Ok(()))
    });
    let far = || Instant::now() + Duration::from_secs(30);
    tx.wait_ready(far()).unwrap();
    let payload = vec![0x5a_u8; N * 4];
    let start = Instant::now();
    let mut lat = Vec::new();
    for b in 0..blocks {
        if paced {
            let due = start + Duration::from_micros(b * 1000);
            while Instant::now() < due {
                std::hint::spin_loop();
            }
        }
        let t = Instant::now();
        for s in 0..2 {
            tx.send_block(
                s,
                b * N as u64,
                UtcTime::default(),
                &payload,
                N as u32,
                far(),
                far(),
            )
            .unwrap();
        }
        lat.push(t.elapsed().as_secs_f64() * 1e6);
    }
    let counters = tx.counters();
    tx.finish(far()).unwrap();
    let elapsed = start.elapsed().as_secs_f64();
    rx.join().unwrap().unwrap();
    let rate = counters.payload_bytes as f64 / elapsed;
    eprintln!(
        "  {} blocks/ch, window {window}, ack every {ack_every}: {:.0} MB/s ({:.1}x reference), {} ACKs for {} DATA, header {:.4}% of payload, window wait {:.1} ms",
        blocks,
        rate / 1e6,
        rate / REFERENCE_BYTES_PER_S,
        counters.acks,
        counters.data_messages,
        100.0 * counters.header_bytes as f64 / counters.payload_bytes as f64,
        counters.window_wait_ns as f64 / 1e6
    );
    (rate, lat)
}

#[test]
#[ignore = "measurement; run explicitly in release mode"]
fn measure_strict_framed_zmq() {
    for endpoint in ["tcp://127.0.0.1:*", "ipc:///tmp/iqsim-throughput.ipc"] {
        eprintln!("strict framed ZMQ over {endpoint}");
        for (window, ack) in [(8, 1), (32, 1), (32, 8)] {
            framed(endpoint, 3000, window, false, ack);
        }
        let (_, mut lat) = framed(endpoint, 2000, 8, true, 1);
        eprintln!(
            "  paced at the reference rate: send_block (2 channels) p50 {:.0} µs, p99 {:.0} µs, max {:.0} µs",
            percentile(&mut lat, 0.5),
            percentile(&mut lat, 0.99),
            percentile(&mut lat, 1.0)
        );
    }
    // Round trip: block sent → its ACK processed, window 1 (one block in flight).
    let mut tx = FramedSender::bind(FramedConfig {
        endpoint: "tcp://127.0.0.1:*".into(),
        consumers: vec!["c".into()],
        window_blocks: 1,
        window_bytes: 1 << 30,
        epoch: (0, 0),
        streams: vec![("a".into(), ctx())],
    })
    .unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = thread::spawn(move || {
        FramedReceiver::connect(ReceiverOptions::new(ep, "c"))?.run(|_, _| Ok(()))
    });
    let far = || Instant::now() + Duration::from_secs(30);
    tx.wait_ready(far()).unwrap();
    let payload = vec![0_u8; N * 4];
    let mut rtt = Vec::new();
    let mut prev = Instant::now();
    for b in 0..1001_u64 {
        // With a window of one, send_block returns when the previous block's ACK
        // freed the window: the interval is one DATA→ACK round trip plus the send.
        tx.send_block(
            0,
            b * N as u64,
            UtcTime::default(),
            &payload,
            N as u32,
            far(),
            far(),
        )
        .unwrap();
        let now = Instant::now();
        if b > 0 {
            rtt.push((now - prev).as_secs_f64() * 1e6);
        }
        prev = now;
    }
    tx.finish(far()).unwrap();
    rx.join().unwrap().unwrap();
    eprintln!(
        "  window 1 over TCP loopback: block-to-block (DATA→ACK round trip) p50 {:.0} µs, p99 {:.0} µs",
        percentile(&mut rtt, 0.5),
        percentile(&mut rtt, 0.99)
    );
}

#[test]
#[ignore = "measurement; run explicitly in release mode"]
fn measure_slow_consumer() {
    // A consumer taking 2 ms per 1 ms block against a 20 ms send/ACK budget.
    let mut tx = FramedSender::bind(FramedConfig {
        endpoint: "tcp://127.0.0.1:*".into(),
        consumers: vec!["slow".into()],
        window_blocks: 8,
        window_bytes: 1 << 30,
        epoch: (0, 0),
        streams: vec![("a".into(), ctx())],
    })
    .unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = thread::spawn(move || {
        FramedReceiver::connect(ReceiverOptions::new(ep, "slow"))?.run(|_, _| {
            thread::sleep(Duration::from_millis(2));
            Ok(())
        })
    });
    tx.wait_ready(Instant::now() + Duration::from_secs(10))
        .unwrap();
    let payload = vec![0_u8; N * 4];
    let start = Instant::now();
    let mut failed = None;
    for b in 0..10_000_u64 {
        let due = start + Duration::from_micros(b * 1000);
        while Instant::now() < due {
            std::hint::spin_loop();
        }
        let d = due + Duration::from_millis(20);
        if let Err(e) = tx.send_block(
            0,
            b * N as u64,
            UtcTime::default(),
            &payload,
            N as u32,
            d,
            d,
        ) {
            failed = Some((b, e));
            break;
        }
    }
    let (b, e) = failed.expect("the slow consumer fails the stream");
    eprintln!(
        "slow consumer (2 ms per 1 ms block, window 8, 20 ms deadline): failed at block {b} after {:.1} ms: {e}",
        start.elapsed().as_secs_f64() * 1e3
    );
    assert!(matches!(
        e,
        FramedError::Backpressure { .. } | FramedError::AckTimeout { .. }
    ));
    let _ = rx.join();
}

#[test]
#[ignore = "measurement; run explicitly in release mode"]
fn measure_vita49_udp() {
    for mtu in [1500_u16, 9000] {
        let mut rx = Vita49Receiver::bind("127.0.0.1:0".parse().unwrap(), false).unwrap();
        let addr = rx.local_addr().unwrap();
        let configs: Vec<StreamConfig> = ["a", "b"]
            .iter()
            .map(|n| StreamConfig {
                name: (*n).into(),
                stream_id: stream_id_for(n),
                format: SampleFormat::Sc16,
                sample_rate: (10_000_000, 1),
                bandwidth_hz: 8e6,
                rf_reference_hz: 1090e6,
                gain_db: 0.0,
                context_interval_samples: 10_000_000,
            })
            .collect();
        let mut tx = Vita49Sender::new(
            addr,
            "127.0.0.1:0".parse().unwrap(),
            Profile { mtu },
            configs,
        )
        .unwrap();
        let blocks = 2000_u64;
        let receiver =
            thread::spawn(move || rx.receive(ReceiveUntil::Idle(Duration::from_millis(500))));
        let samples = vec![[1_i16, -1]; N];
        {
            let start = Instant::now();
            for b in 0..blocks {
                let due = start + Duration::from_micros(b * 1000);
                while Instant::now() < due {
                    std::hint::spin_loop();
                }
                let ts = Timestamp::from_reported(0, 0, (b * 1_000_000_000) as i64).unwrap();
                for s in 0..2 {
                    tx.send_block(s, b * N as u64, ts, SamplesRef::Ci16(&samples))
                        .unwrap();
                }
            }
            let elapsed = start.elapsed().as_secs_f64();
            let summary = tx.finish();
            let report = receiver.join().unwrap().unwrap();
            let sent: u64 = summary.iter().map(|s| s.packets).sum();
            let bytes: u64 = summary.iter().map(|s| s.datagram_bytes).sum();
            let got: u64 = report.streams.values().map(|s| s.samples).sum();
            let gaps: u64 = report.streams.values().map(|s| s.totals.gaps).sum();
            eprintln!(
                "VITA-49 MTU {mtu}, paced at the reference rate: {sent} data packets ({:.0} packets/s), {:.1} MB/s on the wire ({:.2}% header and context), received {:.4}% of samples, {gaps} gap events",
                sent as f64 / elapsed,
                bytes as f64 / elapsed / 1e6,
                100.0 * (bytes as f64 - 2.0 * (blocks * N as u64 * 4) as f64) / bytes as f64,
                100.0 * got as f64 / (2 * blocks * N as u64) as f64
            );
        }
    }
    // Unpaced burst: the sender's maximum and what a loopback receiver keeps up with.
    let mut rx = Vita49Receiver::bind("127.0.0.1:0".parse().unwrap(), false).unwrap();
    let addr = rx.local_addr().unwrap();
    let config = StreamConfig {
        name: "a".into(),
        stream_id: stream_id_for("a"),
        format: SampleFormat::Sc16,
        sample_rate: (10_000_000, 1),
        bandwidth_hz: 8e6,
        rf_reference_hz: 1090e6,
        gain_db: 0.0,
        context_interval_samples: 10_000_000,
    };
    let mut tx = Vita49Sender::new(
        addr,
        "127.0.0.1:0".parse().unwrap(),
        Profile { mtu: 1500 },
        vec![config],
    )
    .unwrap();
    let receiver =
        thread::spawn(move || rx.receive(ReceiveUntil::Idle(Duration::from_millis(500))));
    let samples = vec![[1_i16, -1]; N];
    let blocks = 4000_u64;
    let start = Instant::now();
    for b in 0..blocks {
        let ts = Timestamp::from_reported(0, 0, (b * 1_000_000_000) as i64).unwrap();
        tx.send_block(0, b * N as u64, ts, SamplesRef::Ci16(&samples))
            .unwrap();
    }
    let elapsed = start.elapsed().as_secs_f64();
    tx.finish();
    let report = receiver.join().unwrap().unwrap();
    let got: u64 = report.streams.values().map(|s| s.samples).sum();
    eprintln!(
        "VITA-49 unpaced, MTU 1500: sender {:.0} MB/s ({:.1}x reference); loopback receiver kept {:.2}% of samples",
        (blocks * N as u64 * 4) as f64 / elapsed / 1e6,
        (blocks * N as u64 * 4) as f64 / elapsed / REFERENCE_BYTES_PER_S,
        100.0 * got as f64 / (blocks * N as u64) as f64
    );
}
