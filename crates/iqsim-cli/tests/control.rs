//! Operator protocol over real sockets and bit-exact manifest replay.
#![forbid(unsafe_code)]
use serde_json::{Value, json};
use std::{fs, process::Command};

fn receive(socket: &zmq::Socket) -> Value {
    serde_json::from_slice(&socket.recv_bytes(0).unwrap()).unwrap()
}
fn send(socket: &zmq::Socket, id: &str, kind: &str, payload: Value) -> Value {
    let req = json!({"schema_version":1,"client_session_id":"range","id":id,"msg_type":kind,"payload":payload});
    socket.send(req.to_string().as_bytes(), 0).unwrap();
    let response = receive(socket);
    assert_eq!(response["id"], id, "{response}");
    assert_ne!(response["msg_type"], "error", "{response}");
    response["payload"].clone()
}

#[test]
fn live_retry_drain_and_verified_replay() {
    let dir = std::env::temp_dir().join(format!("iqsim-operator-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let scenario = dir.join("input.toml");
    let out = dir.join("out");
    let text = include_str!("../../../examples/behavior.toml")
        .replace("20 ms", "900 ms")
        .replace(
            "[render]",
            "[render]\nlatency_budget = \"300 ms\"\ndelivery_timeout = \"250 ms\"",
        )
        .replace("8 MS/s", "1 MS/s")
        .replace("6 MHz", "800 kHz");
    // One static pulse link keeps debug builds comfortably ahead of the pacer.
    let mut text = text;
    let start = text.rfind("[[emitters]]").unwrap();
    text.replace_range(start..text.find("[[receivers]]").unwrap(), "");
    let start = text.rfind("[[receivers.channels]]").unwrap();
    text.replace_range(start..text.find("[[sinks]]").unwrap(), "");
    fs::write(&scenario, text).unwrap();
    let endpoint = format!("ipc:///tmp/iq16-{}", std::process::id());
    let telemetry = format!("{endpoint}-pub");
    let ctx = zmq::Context::new();
    let client = ctx.socket(zmq::DEALER).unwrap();
    let subscriber = ctx.socket(zmq::SUB).unwrap();
    subscriber.set_subscribe(b"").unwrap();
    for socket in [&client, &subscriber] {
        socket.set_rcvtimeo(10000).unwrap();
        socket.set_linger(0).unwrap();
    }
    let mut child = Command::new(env!("CARGO_BIN_EXE_sim"))
        .args(["run", "--realtime"])
        .arg(&scenario)
        .arg("--out")
        .arg(&out)
        .args([
            "--control",
            &endpoint,
            "--telemetry",
            &telemetry,
            "--threads",
            "3",
        ])
        .spawn()
        .unwrap();
    client.connect(&endpoint).unwrap();
    subscriber.connect(&telemetry).unwrap();
    client.send("invalid", 0).unwrap();
    assert_eq!(receive(&client)["msg_type"], "error");
    let first = receive(&subscriber);
    assert_eq!(first["msg_type"], "telemetry");
    let status = send(&client, "query", "status", json!({}));
    assert_eq!(status["state"], "waiting");
    assert!(status["sequence"].as_u64() >= first["payload"]["sequence"].as_u64());
    let command = |id: &str, t: i64, a: Value| {
        send(&client, id, "command", json!({"requested_ps":t,"action":a}))
    };
    assert_eq!(command("start", 0, json!({"kind":"start"}))["ingress"], 1);
    let progress = loop {
        let x = receive(&subscriber)["payload"].clone();
        if x["processed_ps"].as_i64().unwrap() > 10_000_000_000 {
            break x;
        }
    };
    assert_eq!(progress["delivered_blocks"], 0);
    let log = out.join("run/events.jsonl");
    let set =
        json!({"kind":"set","target":"radar","parameter":{"frequency_uhz":1030100000000000_i64}});
    let original = command("retune", 0, set.clone());
    assert!(original["rejection"].is_null(), "{original}");
    assert!(original["effective_ps"].as_i64() >= progress["commit_ps"].as_i64());
    assert_eq!(fs::read_to_string(&log).unwrap().lines().count(), 2);
    // Treat the original ACK as lost and retry with the same identity.
    assert_eq!(command("retune", 0, set), original);
    let conflict = json!({"schema_version":1,"client_session_id":"range","id":"retune",
        "msg_type":"command","payload":{"requested_ps":0,"action":{"kind":"stop"}}});
    client.send(conflict.to_string().as_bytes(), 0).unwrap();
    let error = receive(&client);
    assert_eq!(error["msg_type"], "error");
    assert!(
        error["payload"]["message"]
            .as_str()
            .unwrap()
            .contains("different command")
    );
    assert_eq!(fs::read_to_string(&log).unwrap().lines().count(), 3);
    assert_eq!(
        send(&client, "recover", "status", json!({"command_id":"retune"}))["command"],
        original
    );
    let at = 330_000_000_000;
    for (id, kind) in [("off", "disable"), ("on", "enable")] {
        let ack = command(id, at, json!({"kind":kind,"target":"radar"}));
        assert_eq!(ack["effective_ps"], at);
        assert!(ack["rejection"].is_null());
    }
    let bad = command("bad", 0, json!({"kind":"disable","target":"missing"}));
    assert!(bad["rejection"].as_str().unwrap().contains("unknown"));
    let future = command(
        "future",
        800_000_000_000,
        json!({"kind":"disable","target":"radar"}),
    );
    // Pipeline three requests without waiting. The adapter may hand them to
    // the runtime together (one journal sync); each still gets its own ack.
    for (i, watts) in [10.0, 20.0, 30.0].iter().enumerate() {
        let req = json!({"schema_version":1,"client_session_id":"range","id":format!("p{i}"),
            "msg_type":"command","payload":{"requested_ps":700_000_000_000_i64,
            "action":{"kind":"set","target":"radar","parameter":{"power_w":watts}}}});
        client.send(req.to_string().as_bytes(), 0).unwrap();
    }
    let mut pipelined: Vec<(String, u64)> = (0..3)
        .map(|_| {
            let r = receive(&client);
            assert_eq!(r["msg_type"], "ack", "{r}");
            assert!(r["payload"]["rejection"].is_null(), "{r}");
            (
                r["id"].as_str().unwrap().to_owned(),
                r["payload"]["ingress"].as_u64().unwrap(),
            )
        })
        .collect();
    pipelined.sort();
    let first = future["ingress"].as_u64().unwrap() + 1;
    assert_eq!(
        pipelined,
        [
            ("p0".into(), first),
            ("p1".into(), first + 1),
            ("p2".into(), first + 2)
        ]
    );
    let stop = command("stop", 350_000_000_000, json!({"kind":"stop"}));
    assert!(stop["rejection"].is_null());
    assert!(child.wait().unwrap().success());
    let timing: Value =
        serde_json::from_slice(&fs::read(out.join("run/telemetry.json")).unwrap()).unwrap();
    let holds = timing["admission_lock_ns"].as_array().unwrap();
    let totals = timing["admission_ns"].as_array().unwrap();
    // One entry per command, including Start, the retry and the conflicting id.
    assert_eq!(totals.len(), 12);
    // One hold per admission chunk; pipelined requests may share one.
    assert!((10..=12).contains(&holds.len()), "{holds:?}");
    // The conflicting id appends nothing, so its hold needs no sync.
    assert!(timing["journal_syncs"].as_u64().unwrap() < holds.len() as u64);
    let longest = |v: &[Value]| v.iter().map(|x| x.as_u64().unwrap()).max().unwrap();
    assert!(longest(holds) <= longest(totals));
    let file = out.join("run/manifest.json");
    let mut manifest: Value = serde_json::from_slice(&fs::read(&file).unwrap()).unwrap();
    let truth: Value =
        serde_json::from_slice(&fs::read(out.join("run/truth.json")).unwrap()).unwrap();
    for stream in manifest["outputs"].as_array().unwrap() {
        assert_eq!(
            stream["sample_count"],
            stop["final_output"][stream["stream_id"].as_str().unwrap()]
        );
        assert!(stream["sample_count"].as_u64().unwrap() < 900_000);
    }
    let applied = truth["behavior"]["applied_commands"].as_array().unwrap();
    assert_eq!(
        applied
            .iter()
            .map(|x| x["ingress"].as_u64().unwrap())
            .collect::<Vec<_>>(),
        [2, 3, 4]
    );
    assert!(
        truth["behavior"]["emissions"]
            .as_array()
            .unwrap()
            .iter()
            .any(|e| e["carrier_uhz"] == 1030100000000000_i64)
    );
    let bytes = fs::read_to_string(&log).unwrap();
    assert!(bytes.contains("\"duplicate\":true"));
    assert!(bytes.contains(&format!(
        "\"record\":\"pending\",\"ingress\":{}",
        future["ingress"]
    )));
    let replay = || {
        Command::new(env!("CARGO_BIN_EXE_sim"))
            .arg("replay")
            .arg(&file)
            .args(["--threads", "1"])
            .output()
            .unwrap()
    };
    let result = replay();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    // The controlled run bundles with its event log and replays from the bundle alone
    // (prompt 19); an edited log inside the bundle is rejected.
    let bundle = dir.join("bundle");
    let sim = |args: &[&std::ffi::OsStr]| {
        Command::new(env!("CARGO_BIN_EXE_sim"))
            .args(args)
            .output()
            .unwrap()
    };
    let made = sim(&[
        "bundle".as_ref(),
        file.as_os_str(),
        "--out".as_ref(),
        bundle.as_os_str(),
    ]);
    assert!(
        made.status.success(),
        "{}",
        String::from_utf8_lossy(&made.stderr)
    );
    assert!(String::from_utf8_lossy(&made.stdout).contains("1 event log"));
    assert_eq!(
        fs::read(bundle.join("run/events.jsonl")).unwrap(),
        bytes.as_bytes()
    );
    let from_bundle = || sim(&["replay".as_ref(), "--bundle".as_ref(), bundle.as_os_str()]);
    let result = from_bundle();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    assert!(String::from_utf8_lossy(&result.stdout).contains("bundle replay ok"));
    fs::write(
        bundle.join("run/events.jsonl"),
        bytes.replace("\"ingress\":2", "\"ingress\":9"),
    )
    .unwrap();
    let result = from_bundle();
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("run/events.jsonl"));
    let input = fs::read(&scenario).unwrap();
    fs::write(&scenario, b"changed").unwrap();
    assert!(String::from_utf8_lossy(&replay().stderr).contains("changed since the run"));
    fs::write(&scenario, input).unwrap();
    fs::remove_file(&log).unwrap();
    assert!(!replay().status.success());
    let edited = bytes.replace("\"ingress\":2", "\"ingress\":9");
    fs::write(&log, &edited).unwrap();
    assert!(!replay().status.success());
    manifest["event_log"]["sha256"] = json!(iqsim_contracts::sha256_hex(edited.as_bytes()));
    fs::write(&file, manifest.to_string()).unwrap();
    assert!(!replay().status.success());
    assert!(!out.join("consumer/events.jsonl").exists());
    fs::remove_file(&file).unwrap();
    assert!(String::from_utf8_lossy(&replay().stderr).contains("incomplete controlled run"));
    fs::remove_dir_all(dir).unwrap();
}
