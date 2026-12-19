//! Network sinks through the full pipeline (prompt 15): strict framed ZMQ, VITA-49 and
//! the preview carry exactly the samples the SigMF recording holds; strict delivery
//! fails the run when a consumer is missing or too slow; the preview never stalls
//! required output; replay re-hashes network streams.

use std::collections::BTreeMap;
use std::fs;
use std::net::UdpSocket;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use iqsim_io::sigmf::read_recording;
use iqsim_io::vita49::{ReceiveUntil, Vita49Receiver};
use iqsim_io::zmq_framed::{FramedReceiver, ReceiverOptions};
use iqsim_io::zmq_preview::PreviewSubscriber;
use iqsim_runtime::{RunError, RunOptions, replay, run_offline, run_realtime};

fn scratch(tag: &str) -> PathBuf {
    // Short: ipc:// paths are limited to about 100 bytes.
    let dir = std::env::temp_dir().join(format!("iqns-{}-{tag}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn example() -> String {
    fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/minimal.toml"))
        .unwrap()
}

/// The minimal example with `duration`, channel sinks `sinks` and extra sink tables.
fn scenario(duration: &str, sinks: &str, extra: &str) -> String {
    let mut s = example()
        .replace(
            "duration = \"10 ms\"",
            &format!("duration = \"{duration}\""),
        )
        .replace("sinks = [\"recording\"]", &format!("sinks = [{sinks}]"));
    s.push_str(extra);
    s.push_str("\n[[resources]]\nname = \"lo\"\nkind = \"nic\"\n");
    s
}

fn framed_sink(name: &str, endpoint: &str, consumers: &str, more: &str) -> String {
    format!(
        "\n[[sinks]]\nname = \"{name}\"\nkind = \"zmq_framed\"\nendpoint = \"{endpoint}\"\nconsumers = [{consumers}]\nresources = [\"lo\"]\n{more}\n"
    )
}

#[test]
fn strict_vita_preview_and_sigmf_carry_the_same_samples_and_replay() {
    let dir = scratch("same");
    let ipc = format!("ipc://{}", dir.join("s.ipc").display());
    let preview = format!("ipc://{}", dir.join("p.ipc").display());
    let udp = UdpSocket::bind("127.0.0.1:0").unwrap();
    let port = udp.local_addr().unwrap().port();
    drop(udp);
    let mut vita =
        Vita49Receiver::bind(format!("127.0.0.1:{port}").parse().unwrap(), true).unwrap();
    let text = scenario(
        "3 ms",
        "\"recording\", \"strict\", \"vita\", \"preview\"",
        &format!(
            "{}\n[[sinks]]\nname = \"vita\"\nkind = \"vita49\"\nendpoint = \"udp://127.0.0.1:{port}\"\nresources = [\"lo\"]\n\n[[sinks]]\nname = \"preview\"\nkind = \"zmq_preview\"\nendpoint = \"{preview}\"\nresources = [\"lo\"]\n",
            framed_sink("strict", &ipc, "\"geoloc\"", "")
        ),
    );
    let file = dir.join("case.toml");
    fs::write(&file, text).unwrap();

    // The consumer connects before the sink binds; READY waits in its queue.
    let consumer = thread::spawn(move || {
        let mut o = ReceiverOptions::new(ipc, "geoloc");
        o.timeout = Duration::from_secs(20);
        let r = FramedReceiver::connect(o)?;
        let epoch = r.epoch();
        let streams = r.run(|_, _| Ok(()))?;
        Ok::<_, iqsim_io::zmq_framed::FramedError>((epoch, streams))
    });
    let vita_thread = thread::spawn(move || {
        let id = iqsim_contracts::vita49::stream_id_for("rx.ch0");
        vita.receive(ReceiveUntil::ExpectedSamples(BTreeMap::from([(
            id, 30_000,
        )])))
        .map(|r| r.streams[&id].clone())
    });
    let out = dir.join("out");
    let m = run_offline(&file, &out, RunOptions::with_threads(2)).unwrap_or_else(|e| panic!("{e}"));
    let (epoch, streams) = consumer.join().unwrap().unwrap();
    let vita = vita_thread.join().unwrap().unwrap();

    let by_sink = |sink: &str| m.outputs.iter().find(|o| o.sink == sink).unwrap();
    let sigmf = by_sink("recording");
    let strict = by_sink("strict");
    let udp = by_sink("vita");
    assert!(
        m.outputs.iter().all(|o| o.sink != "preview"),
        "the preview is not a required output"
    );
    assert_eq!(sigmf.sample_count, 30_000);
    for o in [strict, udp] {
        assert_eq!(
            (o.sample_count, &o.sha256),
            (sigmf.sample_count, &sigmf.sha256)
        );
        assert!(o.path.ends_with("#rx.ch0"), "{}", o.path);
    }
    // What the consumers saw equals what the recording holds.
    assert_eq!(streams.len(), 1);
    assert_eq!(hex::encode(streams[0].sha256()), sigmf.sha256);
    assert_eq!(streams[0].name, "rx.ch0");
    assert_eq!(streams[0].context.rf_reference_uhz, 1_090_000_000_000_000);
    assert_eq!(
        (streams[0].context.rate_num, streams[0].context.rate_den),
        (10_000_000, 1)
    );
    assert_eq!(vita.sha256, sigmf.sha256);
    assert_eq!(
        vita.totals.gaps + vita.totals.duplicates + vita.totals.reordered,
        0
    );
    // Reported first-sample time: the scenario epoch with an ideal clock.
    assert_eq!(epoch, (1_767_225_600, 0));
    let ts = streams[0].first_timestamp.unwrap();
    assert_eq!((ts.seconds, ts.picoseconds), (1_767_225_600, 0));
    let vts = vita.first_timestamp.unwrap();
    assert_eq!((vts.integer_s, vts.fractional_ps), (1_767_225_600, 0));
    // Review regression: consumer knowledge lists only recordings that exist.
    let knowledge: serde_json::Value =
        serde_json::from_slice(&fs::read(out.join("consumer/knowledge.json")).unwrap()).unwrap();
    let recordings = &knowledge["receivers"][0]["channels"][0]["recordings"];
    assert_eq!(
        recordings,
        &serde_json::json!(["recording/rx.ch0.sigmf-data"])
    );
    for r in recordings.as_array().unwrap() {
        assert!(
            out.join("consumer").join(r.as_str().unwrap()).exists(),
            "{r}"
        );
    }
    let rec = read_recording(&out.join("consumer/recording"), "rx.ch0").unwrap();
    assert_eq!(
        rec.meta["captures"][0]["core:datetime"],
        "2026-01-01T00:00:00.000000000000Z"
    );

    let r = replay(&out.join("run/manifest.json"), RunOptions::with_threads(3)).unwrap();
    assert_eq!(r.outputs_matched, m.outputs.len());
}

#[test]
fn a_missing_consumer_fails_the_run_without_a_manifest() {
    let dir = scratch("missing");
    let ipc = format!("ipc://{}", dir.join("s.ipc").display());
    let text = scenario(
        "2 ms",
        "\"recording\", \"strict\"",
        &framed_sink("strict", &ipc, "\"nobody\"", "startup_timeout = \"200 ms\""),
    );
    let file = dir.join("case.toml");
    fs::write(&file, text).unwrap();
    let out = dir.join("out");
    let e = run_offline(&file, &out, RunOptions::with_threads(1)).unwrap_err();
    assert!(
        matches!(&e, RunError::Sink { sink, message } if sink == "strict" && message.contains("nobody")),
        "{e}"
    );
    assert!(!out.join("run/manifest.json").exists());
}

#[test]
fn a_slow_consumer_fails_a_realtime_run() {
    let dir = scratch("slow");
    let ipc = format!("ipc://{}", dir.join("s.ipc").display());
    let text = scenario(
        "200 ms",
        "\"strict\"",
        &framed_sink("strict", &ipc, "\"slow\"", "window_blocks = 2"),
    )
    .replace(
        "[render]",
        "[render]\nlatency_budget = \"50 ms\"\ndelivery_timeout = \"20 ms\"",
    );
    let file = dir.join("case.toml");
    fs::write(&file, text).unwrap();
    let consumer = thread::spawn(move || {
        let mut o = ReceiverOptions::new(ipc, "slow");
        o.timeout = Duration::from_secs(10);
        FramedReceiver::connect(o)?.run(|_, _| {
            thread::sleep(Duration::from_millis(30)); // a 1 ms block every 30 ms
            Ok(())
        })
    });
    let out = dir.join("out");
    let e = run_realtime(&file, &out, RunOptions::with_threads(2)).unwrap_err();
    assert!(
        matches!(e, RunError::Sink { .. } | RunError::DeliveryTimeout { .. }),
        "{e}"
    );
    assert!(!out.join("run/manifest.json").exists());
    // The consumer is told, or times out: it never reports success.
    assert!(consumer.join().unwrap().is_err());
}

#[test]
fn a_stalled_preview_subscriber_never_stalls_required_output() {
    let dir = scratch("preview");
    let ipc = format!("ipc://{}", dir.join("p.ipc").display());
    let text = scenario(
        "40 ms",
        "\"recording\", \"preview\"",
        &format!(
            "\n[[sinks]]\nname = \"preview\"\nkind = \"zmq_preview\"\nendpoint = \"{ipc}\"\nqueue_blocks = 1\nresources = [\"lo\"]\n"
        ),
    );
    let file = dir.join("case.toml");
    fs::write(&file, text).unwrap();
    // One subscriber never reads (its queue holds one block); another reads.
    let stalled = PreviewSubscriber::connect(&ipc, 1).unwrap();
    let reader = {
        let ipc = ipc.clone();
        thread::spawn(move || {
            let sub = PreviewSubscriber::connect(&ipc, 0).unwrap();
            let mut got = Vec::new();
            while let Some(m) = sub.recv(Duration::from_secs(3)).unwrap() {
                got.push(m);
            }
            got
        })
    };
    let out = dir.join("out");
    let m = run_offline(&file, &out, RunOptions::with_threads(2)).unwrap_or_else(|e| panic!("{e}"));
    let got = reader.join().unwrap();
    drop(stalled);
    let sigmf = &m.outputs[0];
    assert_eq!(sigmf.sample_count, 400_000);
    // Whatever arrived is whole blocks of the recording's raw ci16 bytes, in order
    // (late join and drops are allowed).
    let data = fs::read(out.join(&sigmf.path)).unwrap();
    let block = 10_000 * 4;
    let mut last = None;
    for msg in &got {
        assert_eq!(msg.len(), block);
        let k = data
            .chunks_exact(block)
            .position(|b| b == msg.as_slice())
            .expect("a preview message is one recorded block");
        assert!(last.is_none_or(|l| k > l), "blocks arrive in order");
        last = Some(k);
    }
    let t: serde_json::Value =
        serde_json::from_slice(&fs::read(out.join("run/telemetry.json")).unwrap()).unwrap();
    assert!(t["preview_drops"].as_u64().is_some());
    assert!(t["preview_publisher_drops"].as_u64().is_some());
}
