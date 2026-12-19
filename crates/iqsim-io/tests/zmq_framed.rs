//! Strict framed ZMQ delivery: a stream completes with every consumer's final
//! acknowledgement and an identical hash, or the sender fails (contracts §7).
//! Startup uses the READY/ACCEPT handshake; no test sleeps for correctness.

use std::thread;
use std::time::{Duration, Instant};

use iqsim_contracts::iqframe::{Datatype, Message, StreamContext, UtcTime};
use iqsim_io::zmq_framed::{
    FramedConfig, FramedError, FramedReceiver, FramedSender, Received, ReceiverOptions,
};
use sha2::{Digest, Sha256};

fn ctx(datatype: Datatype) -> StreamContext {
    StreamContext {
        version: 1,
        datatype,
        rf_reference_uhz: 1_090_000_000_000_000,
        rate_num: 10_000_000,
        rate_den: 1,
        bandwidth_uhz: 8_000_000_000_000,
        gain_mdb: 30_000,
    }
}

fn config(consumers: &[&str], window: usize) -> FramedConfig {
    FramedConfig {
        endpoint: "tcp://127.0.0.1:*".into(),
        consumers: consumers.iter().map(|c| (*c).to_owned()).collect(),
        window_blocks: window,
        window_bytes: 1 << 26,
        epoch: (1_700_000_000, 0),
        streams: vec![
            ("rx.ch0".into(), ctx(Datatype::Ci16Le)),
            ("rx.ch1".into(), ctx(Datatype::Cf32Le)),
        ],
    }
}

/// Block `b` of stream `s`: deterministic bytes, `n` samples.
fn payload(s: usize, b: u64, n: usize) -> Vec<u8> {
    let size = if s == 0 { 4 } else { 8 };
    (0..n * size)
        .map(|i| (i as u64 * 31 + b * 7 + s as u64 * 101) as u8)
        .collect()
}

fn soon(ms: u64) -> Instant {
    Instant::now() + Duration::from_millis(ms)
}

/// Sends `blocks` blocks of `n` samples on both streams with generous deadlines.
fn send_all(tx: &mut FramedSender, blocks: u64, n: usize, ack_ms: u64) -> Result<(), FramedError> {
    for b in 0..blocks {
        for s in 0..2 {
            let ts = UtcTime {
                seconds: 1_700_000_000,
                picoseconds: b * 1_000_000_000,
                frac: 0,
            };
            tx.send_block(
                s,
                b * n as u64,
                ts,
                &payload(s, b, n),
                n as u32,
                soon(ack_ms),
                soon(ack_ms),
            )?;
        }
    }
    Ok(())
}

fn expected_sha(s: usize, blocks: u64, n: usize) -> [u8; 32] {
    let mut h = Sha256::new();
    for b in 0..blocks {
        h.update(payload(s, b, n));
    }
    h.finalize().into()
}

fn spawn_consumer(
    endpoint: String,
    name: &str,
    options: impl FnOnce(&mut ReceiverOptions) + Send + 'static,
) -> thread::JoinHandle<Result<Vec<iqsim_io::zmq_framed::ReceivedStream>, FramedError>> {
    let name = name.to_owned();
    thread::spawn(move || {
        let mut o = ReceiverOptions::new(endpoint, name);
        o.timeout = Duration::from_secs(5);
        options(&mut o);
        FramedReceiver::connect(o)?.run(|_, _| Ok(()))
    })
}

#[test]
fn a_stream_hashes_exactly_and_finishes_with_final_acknowledgement() {
    let mut tx = FramedSender::bind(config(&["geoloc"], 4)).unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = spawn_consumer(ep, "geoloc", |_| {});
    tx.wait_ready(soon(5000)).unwrap();
    send_all(&mut tx, 25, 1000, 5000).unwrap();
    let summary = tx.finish(soon(5000)).unwrap();
    let streams = rx.join().unwrap().unwrap();
    for s in 0..2 {
        assert_eq!(summary[s].blocks, 25);
        assert_eq!(summary[s].samples, 25_000);
        assert_eq!(summary[s].sha256, expected_sha(s, 25, 1000));
        assert_eq!(streams[s].sha256(), summary[s].sha256);
        assert_eq!(streams[s].samples, 25_000);
    }
    assert_eq!(streams[0].first_timestamp.unwrap().seconds, 1_700_000_000);
}

#[test]
fn fan_out_gives_each_consumer_its_own_confirmed_session() {
    let mut tx = FramedSender::bind(config(&["a", "b"], 3)).unwrap();
    let ep = tx.endpoint().unwrap();
    let ra = spawn_consumer(ep.clone(), "a", |_| {});
    let rb = spawn_consumer(ep, "b", |o| o.ack_every = 2);
    tx.wait_ready(soon(5000)).unwrap();
    send_all(&mut tx, 10, 100, 5000).unwrap();
    let summary = tx.finish(soon(5000)).unwrap();
    let a = ra.join().unwrap().unwrap();
    let b = rb.join().unwrap().unwrap();
    for s in 0..2 {
        assert_eq!(a[s].sha256(), summary[s].sha256);
        assert_eq!(b[s].sha256(), summary[s].sha256);
    }
}

#[test]
fn a_missing_consumer_fails_startup() {
    let mut tx = FramedSender::bind(config(&["a", "missing"], 3)).unwrap();
    let ep = tx.endpoint().unwrap();
    // "a" connects and waits for ACCEPT, which never comes.
    let ra = thread::spawn(move || {
        let mut o = ReceiverOptions::new(ep, "a");
        o.timeout = Duration::from_millis(1500);
        FramedReceiver::connect(o).map(|_| ())
    });
    let err = tx.wait_ready(soon(300)).unwrap_err();
    assert_eq!(
        err,
        FramedError::StartupTimeout {
            missing: vec!["missing".into()]
        }
    );
    // A failed sender stays failed.
    assert!(matches!(
        send_all(&mut tx, 1, 10, 100),
        Err(FramedError::Failed(_))
    ));
    assert!(ra.join().unwrap().is_err());
}

#[test]
fn an_unknown_consumer_is_told_and_ignored() {
    let mut tx = FramedSender::bind(config(&["a"], 3)).unwrap();
    let ep = tx.endpoint().unwrap();
    // The sender waits for "a" in its own thread and answers the stranger meanwhile.
    let sender = thread::spawn(move || {
        tx.wait_ready(soon(10_000))?;
        send_all(&mut tx, 3, 10, 5000)?;
        tx.finish(soon(5000))
    });
    let mut o = ReceiverOptions::new(ep.clone(), "stranger");
    o.timeout = Duration::from_secs(5);
    let err = FramedReceiver::connect(o).unwrap_err();
    assert!(matches!(err, FramedError::Remote { code: 1, .. }), "{err}");
    let ra = spawn_consumer(ep, "a", |_| {});
    let summary = sender.join().unwrap().unwrap();
    assert_eq!(ra.join().unwrap().unwrap()[0].sha256(), summary[0].sha256);
}

#[test]
fn a_slow_consumer_fails_the_sender_at_its_deadline() {
    let mut tx = FramedSender::bind(config(&["slow"], 2)).unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = thread::spawn(move || {
        let mut o = ReceiverOptions::new(ep, "slow");
        o.timeout = Duration::from_secs(3);
        let r = FramedReceiver::connect(o)?;
        r.run(|_, _| {
            thread::sleep(Duration::from_millis(100));
            Ok(())
        })
    });
    tx.wait_ready(soon(5000)).unwrap();
    // 20 ms budget per block against a consumer taking 100 ms per block.
    let mut failed = None;
    for b in 0..20 {
        let r = tx.send_block(
            0,
            b * 10,
            UtcTime::default(),
            &payload(0, b, 10),
            10,
            soon(20),
            soon(20),
        );
        if let Err(e) = r {
            failed = Some(e);
            break;
        }
    }
    let e = failed.expect("the slow consumer must fail the sender");
    assert!(
        matches!(
            e,
            FramedError::Backpressure { .. } | FramedError::AckTimeout { .. }
        ),
        "{e}"
    );
    // The consumer learns that the session failed.
    let r = rx.join().unwrap();
    assert!(
        matches!(r, Err(FramedError::Remote { code: 4, .. })),
        "{r:?}"
    );
}

#[test]
fn a_disconnect_fails_the_sender() {
    let mut tx = FramedSender::bind(config(&["quitter"], 8)).unwrap();
    let ep = tx.endpoint().unwrap();
    let (go, wait) = std::sync::mpsc::channel();
    let rx = thread::spawn(move || {
        let mut o = ReceiverOptions::new(ep, "quitter");
        o.timeout = Duration::from_secs(5);
        let mut r = FramedReceiver::connect(o).unwrap();
        for _ in 0..3 {
            assert!(matches!(r.next_event().unwrap(), Received::Block { .. }));
        }
        drop(r); // vanish without END_ACK
        go.send(()).unwrap();
    });
    tx.wait_ready(soon(5000)).unwrap();
    for b in 0..3 {
        tx.send_block(
            0,
            b * 10,
            UtcTime::default(),
            &payload(0, b, 10),
            10,
            soon(2000),
            soon(2000),
        )
        .unwrap();
    }
    wait.recv().unwrap();
    rx.join().unwrap();
    let mut result = Ok(());
    for b in 3..1000 {
        result = tx.send_block(
            0,
            b * 10,
            UtcTime::default(),
            &payload(0, b, 10),
            10,
            soon(500),
            soon(500),
        );
        if result.is_err() {
            break;
        }
    }
    let e = match result {
        Err(e) => e,
        Ok(()) => tx.finish(soon(1000)).map(|_| ()).unwrap_err(),
    };
    assert!(
        matches!(
            e,
            FramedError::Disconnected(_)
                | FramedError::AckTimeout { .. }
                | FramedError::Backpressure { .. }
        ),
        "{e}"
    );
}

#[test]
fn lost_acks_are_covered_by_later_cumulative_ones() {
    // The window has room for the blocks whose ACKs are lost, so a later cumulative
    // ACK arrives before it fills (a full window would turn a lost ACK into a
    // deadline failure, as the next test shows).
    let mut tx = FramedSender::bind(config(&["lossy"], 12)).unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = spawn_consumer(ep, "lossy", |o| {
        // Drop every second ACK and every ACK of stream 1 block 5.
        o.ack_filter = Some(Box::new(|stream, next| {
            next % 2 == 0 && !(stream == 1 && next == 6)
        }));
    });
    tx.wait_ready(soon(5000)).unwrap();
    send_all(&mut tx, 21, 50, 5000).unwrap();
    let summary = tx.finish(soon(5000)).unwrap();
    let streams = rx.join().unwrap().unwrap();
    assert_eq!(streams[1].sha256(), summary[1].sha256);
}

#[test]
fn acks_that_stop_fail_the_sender() {
    // A window of four blocks: once ACKs stop, the window fills and the oldest
    // unacknowledged block's deadline expires.
    let mut tx = FramedSender::bind(config(&["mute"], 4)).unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = spawn_consumer(ep, "mute", |o| {
        o.timeout = Duration::from_secs(3);
        o.ack_filter = Some(Box::new(|_, next| next <= 3));
    });
    tx.wait_ready(soon(5000)).unwrap();
    let r = send_all(&mut tx, 10, 10, 150);
    let e = match r {
        Err(e) => e,
        Ok(()) => tx.finish(soon(2000)).map(|_| ()).unwrap_err(),
    };
    assert!(
        matches!(
            e,
            FramedError::AckTimeout { block: 3, .. } | FramedError::Backpressure { .. }
        ),
        "{e}"
    );
    let r = rx.join().unwrap();
    assert!(r.is_err(), "the consumer must not report success");
}

#[test]
fn a_reconnect_never_resumes_the_session() {
    let mut tx = FramedSender::bind(config(&["flaky"], 8)).unwrap();
    let ep = tx.endpoint().unwrap();
    let (go, wait) = std::sync::mpsc::channel();
    let ep2 = ep.clone();
    let first = thread::spawn(move || {
        let mut o = ReceiverOptions::new(ep2, "flaky");
        o.timeout = Duration::from_secs(5);
        let mut r = FramedReceiver::connect(o).unwrap();
        assert!(matches!(r.next_event().unwrap(), Received::Block { .. }));
        drop(r);
        go.send(()).unwrap();
    });
    tx.wait_ready(soon(5000)).unwrap();
    tx.send_block(
        0,
        0,
        UtcTime::default(),
        &payload(0, 0, 10),
        10,
        soon(2000),
        soon(2000),
    )
    .unwrap();
    wait.recv().unwrap();
    first.join().unwrap();
    // The same consumer comes back.
    let second = thread::spawn(move || {
        let mut o = ReceiverOptions::new(ep, "flaky");
        o.timeout = Duration::from_millis(1500);
        FramedReceiver::connect(o).map(|_| ())
    });
    let mut result = Ok(());
    for b in 1..1000 {
        result = tx.send_block(
            0,
            b * 10,
            UtcTime::default(),
            &payload(0, b, 10),
            10,
            soon(500),
            soon(500),
        );
        if result.is_err() {
            break;
        }
    }
    let e = match result {
        Err(e) => e,
        Ok(()) => tx.finish(soon(1000)).map(|_| ()).unwrap_err(),
    };
    assert!(
        matches!(
            e,
            FramedError::Protocol(_)
                | FramedError::Disconnected(_)
                | FramedError::AckTimeout { .. }
        ),
        "{e}"
    );
    assert!(
        second.join().unwrap().is_err(),
        "the reconnect must not be accepted"
    );
}

#[test]
fn a_missing_end_acknowledgement_fails_finish() {
    let mut tx = FramedSender::bind(config(&["raw"], 8)).unwrap();
    let ep = tx.endpoint().unwrap();
    // A hand-written consumer that acknowledges blocks but never confirms END.
    let rx = thread::spawn(move || {
        let ctx = zmq::Context::new();
        let s = ctx.socket(zmq::DEALER).unwrap();
        s.set_identity(b"raw").unwrap();
        s.set_linger(0).unwrap();
        s.connect(&ep).unwrap();
        s.send_multipart(
            Message::Ready {
                consumer: "raw".into(),
            }
            .encode(),
            0,
        )
        .unwrap();
        let mut session = 0;
        loop {
            if s.poll(zmq::POLLIN, 3000).unwrap() == 0 {
                return;
            }
            let frames = s.recv_multipart(0).unwrap();
            let refs: Vec<&[u8]> = frames.iter().map(Vec::as_slice).collect();
            match Message::decode(&refs).unwrap() {
                Message::Accept { session: id, .. } => session = id,
                Message::Data { header, .. } => {
                    let ack = Message::Ack {
                        session,
                        stream: header.stream,
                        next_block: header.block_seq + 1,
                    };
                    s.send_multipart(ack.encode(), 0).unwrap();
                }
                Message::End { .. } => thread::sleep(Duration::from_millis(800)),
                _ => return,
            }
        }
    });
    tx.wait_ready(soon(5000)).unwrap();
    send_all(&mut tx, 3, 10, 5000).unwrap();
    let e = tx.finish(soon(300)).unwrap_err();
    assert!(matches!(e, FramedError::Timeout(_)), "{e}");
    rx.join().unwrap();
}

fn ts0() -> UtcTime {
    UtcTime {
        seconds: 1_700_000_000,
        picoseconds: 0,
        frac: 0,
    }
}

/// Review regression: an ACK that arrives after its block's deadline fails the
/// sender even when it is handled before the next check (it used to erase the
/// expired record silently).
#[test]
fn an_ack_after_its_deadline_fails_the_sender() {
    let mut tx = FramedSender::bind(config(&["late"], 8)).unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = thread::spawn(move || {
        let mut o = ReceiverOptions::new(ep, "late");
        o.timeout = Duration::from_secs(5);
        let mut r = FramedReceiver::connect(o)?;
        loop {
            match r.next_event()? {
                // Handling takes 300 ms; the ACK follows it.
                Received::Block { .. } => thread::sleep(Duration::from_millis(300)),
                Received::End => return Ok::<_, FramedError>(()),
            }
        }
    });
    tx.wait_ready(soon(5000)).unwrap();
    tx.send_block(0, 0, ts0(), &payload(0, 0, 10), 10, soon(100), soon(100))
        .unwrap();
    // The ACK arrives at ~300 ms; the sender looks again only at 600 ms.
    thread::sleep(Duration::from_millis(600));
    let e = tx.finish(soon(5000)).unwrap_err();
    assert!(matches!(e, FramedError::AckTimeout { block: 0, .. }), "{e}");
    assert!(rx.join().unwrap().is_err());
}

/// Review regression: an END_ACK sent before END never confirms the stream, even
/// with the right counts and hashes.
#[test]
fn an_end_ack_before_end_fails_the_sender() {
    let mut tx = FramedSender::bind(config(&["eager"], 8)).unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = thread::spawn(move || {
        let ctx = zmq::Context::new();
        let s = ctx.socket(zmq::DEALER).unwrap();
        s.set_identity(b"eager").unwrap();
        s.set_linger(1000).unwrap();
        s.connect(&ep).unwrap();
        s.send_multipart(
            Message::Ready {
                consumer: "eager".into(),
            }
            .encode(),
            0,
        )
        .unwrap();
        let mut session = 0;
        loop {
            if s.poll(zmq::POLLIN, 3000).unwrap() == 0 {
                return;
            }
            let frames = s.recv_multipart(0).unwrap();
            let refs: Vec<&[u8]> = frames.iter().map(Vec::as_slice).collect();
            match Message::decode(&refs).unwrap() {
                Message::Accept { session: id, .. } => session = id,
                Message::Data { header, payload } => {
                    // Confirm at once, with exactly what was sent, before END.
                    let empty: [u8; 32] = Sha256::new().finalize().into();
                    let full: [u8; 32] = Sha256::digest(&payload).into();
                    let end_ack = Message::EndAck {
                        session,
                        streams: vec![
                            (0, 1, u64::from(header.sample_count), full),
                            (1, 0, 0, empty),
                        ],
                    };
                    s.send_multipart(end_ack.encode(), 0).unwrap();
                }
                _ => return,
            }
        }
    });
    tx.wait_ready(soon(5000)).unwrap();
    tx.send_block(0, 0, ts0(), &payload(0, 0, 10), 10, soon(5000), soon(5000))
        .unwrap();
    thread::sleep(Duration::from_millis(300));
    let e = tx.finish(soon(5000)).unwrap_err();
    assert!(
        matches!(&e, FramedError::Protocol(m) if m.contains("before END")),
        "{e}"
    );
    rx.join().unwrap();
}

/// Review regression: a block larger than the byte window is refused, even into an
/// empty window.
#[test]
fn a_block_larger_than_the_byte_window_is_refused() {
    let mut c = config(&["geoloc"], 8);
    c.window_bytes = 4096;
    let mut tx = FramedSender::bind(c).unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = spawn_consumer(ep, "geoloc", |_| {});
    tx.wait_ready(soon(5000)).unwrap();
    let e = tx
        .send_block(
            0,
            0,
            ts0(),
            &payload(0, 0, 2000),
            2000,
            soon(5000),
            soon(5000),
        )
        .unwrap_err();
    assert!(
        matches!(&e, FramedError::Protocol(m) if m.contains("exceeds")),
        "{e}"
    );
    assert!(rx.join().unwrap().is_err());
}

/// Review regression: a connection lost after ACCEPT ends the consumer's session with
/// an error, although libzmq would reconnect on its own and a new sender at the same
/// endpoint would accept the connection.
#[test]
fn a_lost_connection_ends_the_consumer_session() {
    let mut tx = FramedSender::bind(config(&["geoloc"], 8)).unwrap();
    let ep = tx.endpoint().unwrap();
    let (got_block, block_seen) = std::sync::mpsc::channel();
    let rx_ep = ep.clone();
    let rx = thread::spawn(move || {
        let mut o = ReceiverOptions::new(rx_ep, "geoloc");
        o.timeout = Duration::from_secs(10);
        let mut r = FramedReceiver::connect(o)?;
        assert!(matches!(r.next_event()?, Received::Block { .. }));
        got_block.send(()).unwrap();
        r.next_event().map(|_| ())
    });
    tx.wait_ready(soon(5000)).unwrap();
    tx.send_block(0, 0, ts0(), &payload(0, 0, 10), 10, soon(5000), soon(5000))
        .unwrap();
    block_seen.recv().unwrap();
    // The sender goes away; another binds the same endpoint at once.
    drop(tx);
    let mut again = config(&["geoloc"], 8);
    again.endpoint = ep;
    let _tx2 = FramedSender::bind(again).unwrap();
    let start = Instant::now();
    let e = rx.join().unwrap().unwrap_err();
    assert!(matches!(e, FramedError::Disconnected(_)), "{e}");
    assert!(start.elapsed() < Duration::from_secs(5));
}

/// Receives one message on a raw DEALER, decoded.
fn raw_recv(s: &zmq::Socket) -> Option<Message> {
    if s.poll(zmq::POLLIN, 5000).unwrap() == 0 {
        return None;
    }
    let frames = s.recv_multipart(0).unwrap();
    let refs: Vec<&[u8]> = frames.iter().map(Vec::as_slice).collect();
    Some(Message::decode(&refs).unwrap())
}

/// A consumer whose connection is replaced (as libzmq does on a transparent
/// reconnect) and that carries on without a fresh READY, acknowledging everything and
/// confirming END correctly, still fails the sender: every connection must announce
/// itself (contracts §7).
#[test]
fn a_silent_reconnect_fails_the_sender() {
    // Window 1: the sender keeps servicing its socket while it waits for room.
    let mut tx = FramedSender::bind(config(&["silent"], 1)).unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = thread::spawn(move || {
        let ctx = zmq::Context::new();
        let dealer = || {
            let s = ctx.socket(zmq::DEALER).unwrap();
            s.set_identity(b"silent").unwrap();
            s.set_linger(1000).unwrap();
            s.connect(&ep).unwrap();
            s
        };
        let mut sha = [Sha256::new(), Sha256::new()];
        let mut counts = [(0_u64, 0_u64); 2];
        let mut socket = dealer();
        socket
            .send_multipart(
                Message::Ready {
                    consumer: "silent".into(),
                }
                .encode(),
                0,
            )
            .unwrap();
        let mut session = 0;
        let mut replaced = false;
        while let Some(m) = raw_recv(&socket) {
            match m {
                Message::Accept { session: id, .. } => session = id,
                Message::Data { header, payload } => {
                    let st = usize::from(header.stream);
                    sha[st].update(&payload);
                    counts[st].0 += 1;
                    counts[st].1 += u64::from(header.sample_count);
                    if !replaced {
                        // The connection goes away before the ACK. A new one, same
                        // identity, carries on with no READY (after the old one is
                        // gone, as a real reconnect: a duplicate identity is refused).
                        socket.set_linger(0).unwrap();
                        drop(socket);
                        thread::sleep(Duration::from_millis(200));
                        socket = dealer();
                        replaced = true;
                    }
                    let ack = Message::Ack {
                        session,
                        stream: header.stream,
                        next_block: counts[st].0,
                    };
                    socket.send_multipart(ack.encode(), 0).unwrap();
                }
                Message::End { .. } => {
                    let end_ack = Message::EndAck {
                        session,
                        streams: (0..2)
                            .map(|i| {
                                let h: [u8; 32] = sha[i].clone().finalize().into();
                                (i as u16, counts[i].0, counts[i].1, h)
                            })
                            .collect(),
                    };
                    socket.send_multipart(end_ack.encode(), 0).unwrap();
                }
                _ => return,
            }
        }
    });
    tx.wait_ready(soon(5000)).unwrap();
    let start = Instant::now();
    tx.send_block(0, 0, ts0(), &payload(0, 0, 10), 10, soon(5000), soon(5000))
        .unwrap();
    // Waits for block 0's ACK over the new connection, then goes to the restored route.
    tx.send_block(0, 10, ts0(), &payload(0, 1, 10), 10, soon(5000), soon(5000))
        .unwrap();
    let e = tx.finish(soon(10_000)).unwrap_err();
    assert!(
        matches!(&e, FramedError::Protocol(m) if m.contains("no READY")),
        "{e}"
    );
    assert!(start.elapsed() < Duration::from_secs(4));
    rx.join().unwrap();
}

/// Review regression: before ACCEPT a consumer may connect and announce itself later
/// (here after 3 s, past the 2 s announcement limit); only `startup_timeout` bounds
/// it. The stream then completes normally.
#[test]
fn a_consumer_may_announce_itself_late_before_accept() {
    let mut tx = FramedSender::bind(config(&["slowstart"], 8)).unwrap();
    let ep = tx.endpoint().unwrap();
    let rx = thread::spawn(move || {
        let ctx = zmq::Context::new();
        let s = ctx.socket(zmq::DEALER).unwrap();
        s.set_identity(b"slowstart").unwrap();
        s.set_linger(1000).unwrap();
        s.connect(&ep).unwrap();
        // Connected, but busy setting up before announcing itself.
        thread::sleep(Duration::from_secs(3));
        s.send_multipart(
            Message::Ready {
                consumer: "slowstart".into(),
            }
            .encode(),
            0,
        )
        .unwrap();
        let mut session = 0;
        let mut sha = [Sha256::new(), Sha256::new()];
        let mut counts = [(0_u64, 0_u64); 2];
        while let Some(m) = raw_recv(&s) {
            match m {
                Message::Accept { session: id, .. } => session = id,
                Message::Data { header, payload } => {
                    let st = usize::from(header.stream);
                    sha[st].update(&payload);
                    counts[st].0 += 1;
                    counts[st].1 += u64::from(header.sample_count);
                    let ack = Message::Ack {
                        session,
                        stream: header.stream,
                        next_block: counts[st].0,
                    };
                    s.send_multipart(ack.encode(), 0).unwrap();
                }
                Message::End { .. } => {
                    let end_ack = Message::EndAck {
                        session,
                        streams: (0..2)
                            .map(|i| {
                                let h: [u8; 32] = sha[i].clone().finalize().into();
                                (i as u16, counts[i].0, counts[i].1, h)
                            })
                            .collect(),
                    };
                    s.send_multipart(end_ack.encode(), 0).unwrap();
                    return;
                }
                _ => return,
            }
        }
    });
    tx.wait_ready(soon(10_000)).unwrap();
    send_all(&mut tx, 3, 10, 5000).unwrap();
    let summary = tx.finish(soon(5000)).unwrap();
    assert_eq!(summary[0].sha256, expected_sha(0, 3, 10));
    rx.join().unwrap();
}
