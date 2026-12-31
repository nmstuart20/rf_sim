//! Exercise the offline editor through the same loopback routes a browser uses.
#![forbid(unsafe_code)]

use serde_json::{Value, json};
use std::io::{BufRead, BufReader, Read, Write};
use std::net::TcpStream;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};
use tungstenite::{Message, client::IntoClientRequest};

const SIM: &str = env!("CARGO_BIN_EXE_sim");
const LIMIT: Duration = Duration::from_secs(60);

struct Editor {
    process: Child,
    dir: PathBuf,
    addr: String,
}

impl Drop for Editor {
    fn drop(&mut self) {
        let _ = self.process.kill();
        let _ = self.process.wait();
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

impl Editor {
    fn start(tag: &str, options: &[&str], hide_gpus: bool) -> Self {
        let dir = std::env::temp_dir().join(format!("iqsim-editor-{}-{tag}", std::process::id()));
        std::fs::create_dir(&dir).unwrap();
        let mut command = Command::new(SIM);
        if hide_gpus {
            command.env("CUDA_VISIBLE_DEVICES", "");
        }
        let process = command
            .args(["serve", "--port", "0", "--out"])
            .arg(&dir)
            .args(options)
            .env_remove("IQSIM_LIBRARY_PATH")
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let mut server = Self {
            process,
            dir,
            addr: String::new(),
        };
        let mut url = String::new();
        BufReader::new(server.process.stdout.take().unwrap())
            .read_line(&mut url)
            .unwrap();
        server.addr = url
            .trim()
            .strip_prefix("http://")
            .unwrap()
            .trim_end_matches('/')
            .to_string();
        assert!(server.addr.starts_with("127.0.0.1:"));
        server
    }

    fn stream(&self) -> TcpStream {
        let s = TcpStream::connect(&self.addr).unwrap();
        s.set_read_timeout(Some(LIMIT)).unwrap();
        s
    }

    fn http(&self, path: &str, data: Option<&Value>, origin: &str, code: u16) -> String {
        let mut stream = self.stream();
        let method = if data.is_some() { "POST" } else { "GET" };
        let body = data.map_or(String::new(), Value::to_string);
        write!(stream,"{method} {path} HTTP/1.1\r\nHost: {}\r\nOrigin: http://{origin}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",self.addr,body.len()).unwrap();
        let mut response = String::new();
        stream.read_to_string(&mut response).unwrap();
        let (headers, body) = response.split_once("\r\n\r\n").unwrap();
        assert!(
            headers.starts_with(&format!("HTTP/1.1 {code} ")),
            "{headers} {body}"
        );
        body.to_string()
    }

    fn json(&self, path: &str, data: Option<&Value>) -> Value {
        serde_json::from_str(&self.http(path, data, &self.addr, 200)).unwrap()
    }
}

#[test]
fn editor_links_to_the_offline_wiki() {
    let server = Editor::start("wiki", &[], false);
    let editor = server.http("/", None, &server.addr, 200);
    assert!(editor.contains(r#"href="/wiki" target="_blank""#));
    let wiki = server.http("/wiki", None, &server.addr, 200);
    assert!(wiki.contains("sim serve"));
    assert!(wiki.contains("sim run --offline"));
    assert!(wiki.contains(r#"href="wiki.css""#));
    // Every scenario the wiki runs exists, except the one it tells the reader to make.
    let examples = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/");
    let names: std::collections::BTreeSet<_> = wiki
        .split(|c: char| !(c.is_alphanumeric() || "_-./".contains(c)))
        .filter_map(|w| w.strip_suffix(".toml"))
        .map(|w| w.trim_start_matches("examples/"))
        .filter(|w| !w.contains('/') && *w != "gps-45s")
        .collect();
    assert!(names.contains("reference_modeac") && names.contains("gnss_static"));
    for name in names {
        assert!(
            std::path::Path::new(&format!("{examples}{name}.toml")).is_file(),
            "{name}.toml"
        );
    }
    server.http("/wiki.css", None, &server.addr, 200);
    server.http("/wiki", None, "other.invalid", 403);
}

#[test]
fn reference_from_editor_control_recovery_and_replay() {
    let server = Editor::start("reference", &[], false);
    assert!(
        server
            .http("/", None, &server.addr, 200)
            .contains("/editor.js")
    );
    let config = server.json("/api/config", None);
    assert_eq!(config["renderers"][0]["id"], "auto");
    let draft = &config["reference"];
    assert_eq!(draft["platforms"].as_array().unwrap().len(), 8);
    server.http("/api/edit/save", Some(draft), "other.invalid", 403);
    server.http("/consumer/knowledge.json", None, &server.addr, 404);
    let mut invalid = draft.clone();
    invalid["platforms"][1]["position"]["alt"] = json!("123 apples");
    server.http("/api/edit/save", Some(&invalid), &server.addr, 400);
    assert_eq!(std::fs::read_dir(&server.dir).unwrap().count(), 0);
    // Create a new route on a template with its own transponder. Keep the
    // editable receiver and interrogators so it can actually be surveyed.
    let mut route = draft.clone();
    route["platforms"].as_array_mut().unwrap().push(json!({
        "name":"jet","template":"generic_transport",
        "position":{"lat":52.1,"lon":0.1,"alt":"FL120"},
        "trajectory":{"kind":"route","speed":"200 kt","waypoints":[
            {"lat":52.2,"lon":0.2,"alt":"FL120"},
            {"lat":52.3,"lon":0.4,"alt":"FL120"}
        ]}
    }));
    route["render"]["duration"] = json!("5 ms");
    let survey = server.json("/api/edit/dry-run", Some(&route));
    assert!(survey["report"].as_str().unwrap().contains("jet_xpdr"));
    let save = server.json("/api/edit/save", Some(draft));
    assert!(
        Command::new(SIM)
            .arg("lint")
            .arg(save["file"].as_str().unwrap())
            .output()
            .unwrap()
            .status
            .success()
    );
    let dry = server.json("/api/edit/dry-run", Some(draft));
    assert_eq!(dry["failed"], false);
    assert!(dry["report"].as_str().unwrap().contains("rx.downlink"));
    let saved = server.json("/api/edit/prepare", Some(draft));
    let base = format!("/api/runs/{}", saved["id"].as_str().unwrap());
    let http = |data: &Value| server.json(&format!("{base}/control"), Some(data));
    let mut request = format!("ws://{}{base}/ws", server.addr)
        .into_client_request()
        .unwrap();
    request
        .headers_mut()
        .insert("origin", format!("http://{}", server.addr).parse().unwrap());
    let (mut socket, _) = tungstenite::client(request, server.stream()).unwrap();
    let read = |s: &mut tungstenite::WebSocket<TcpStream>| -> Value {
        serde_json::from_str(s.read().unwrap().to_text().unwrap()).unwrap()
    };
    let first = read(&mut socket);
    assert_eq!(first["msg_type"], "telemetry");
    assert_eq!(first["payload"]["state"], "waiting");
    let command = |id: &str, kind: &str| json!({"schema_version":1,"client_session_id":"operator","id":id,"msg_type":"command","payload":{"requested_ps":0,"action":{"kind":kind}}});
    // A rejection before Start is deterministic even on a busy CI host.
    let stop = command("early", "stop");
    socket.send(Message::text(stop.to_string())).unwrap();
    let ack = loop {
        let msg = read(&mut socket);
        if msg["msg_type"] != "telemetry" {
            break msg;
        }
    };
    assert_eq!(ack["msg_type"], "ack");
    assert!(ack["payload"]["rejection"].is_string());
    assert_eq!(http(&stop), ack);
    assert_eq!(http(&command("early", "start"))["msg_type"], "error");
    let status = json!({"schema_version":1,"client_session_id":"operator","id":"s","msg_type":"status","payload":{"command_id":"early"}});
    assert_eq!(http(&status)["payload"]["command"], ack["payload"]);
    let start = http(&command("go", "start"));
    assert_eq!(start["payload"]["effective_ps"], 0);
    assert!(start["payload"]["rejection"].is_null());
    let deadline = Instant::now() + LIMIT;
    loop {
        assert!(Instant::now() < deadline);
        let msg = read(&mut socket);
        assert_eq!(msg["msg_type"], "telemetry");
        if msg["payload"]["state"] == "finished" {
            break;
        }
    }
    let manifest = loop {
        assert!(Instant::now() < deadline);
        let run = server.json("/api/run", None);
        assert!(run["error"].is_null(), "{run}");
        if run["done"] == true {
            break PathBuf::from(run["manifest"].as_str().unwrap());
        }
        std::thread::sleep(Duration::from_millis(20));
    };
    let final_status = http(&status);
    assert_eq!(final_status["payload"]["command"], ack["payload"]);
    assert_eq!(final_status["payload"]["state"], "finished");
    let record: iqsim_contracts::RunManifest =
        serde_json::from_slice(&std::fs::read(&manifest).unwrap()).unwrap();
    assert_eq!(record.outputs.len(), 2);
    let run = server.json("/api/run", None);
    assert_eq!(run["renderer"], "auto");
    assert_eq!(run["backend"], json!(record.backend));
    if config["renderers"]
        .as_array()
        .unwrap()
        .iter()
        .any(|r| r["id"].as_str().unwrap().starts_with("cuda:"))
    {
        assert_eq!(record.backend.name, "cuda");
    } else {
        assert_eq!(record.backend.name, "cpu");
    }
    for o in record.outputs {
        let file = manifest.parent().unwrap().parent().unwrap().join(o.path);
        iqsim_testkit::assert_golden(
            &format!("runtime/reference_{}", o.stream_id.replace('.', "_")),
            &std::fs::read(file).unwrap(),
        );
    }
    assert!(
        Command::new(SIM)
            .arg("replay")
            .arg(manifest)
            .args(["--backend", "cpu"])
            .status()
            .unwrap()
            .success()
    );
}

impl Editor {
    fn short_run(&self, selector: &str) -> iqsim_contracts::RunManifest {
        self.run_draft(self.json("/api/config", None)["reference"].take(), selector)
    }

    fn run_draft(&self, mut draft: Value, selector: &str) -> iqsim_contracts::RunManifest {
        draft["render"]["duration"] = json!("5 ms");
        draft["backend"] = json!(selector);
        let saved = self.json("/api/edit/prepare", Some(&draft));
        assert_eq!(saved["renderer"], selector);
        assert!(!saved["toml"].as_str().unwrap().contains("backend"));
        let path = format!("/api/runs/{}/control", saved["id"].as_str().unwrap());
        let start = json!({"schema_version":1,"client_session_id":"editor","id":"go","msg_type":"command","payload":{"requested_ps":0,"action":{"kind":"start"}}});
        let ack = self.json(&path, Some(&start));
        assert_eq!(ack["msg_type"], "ack", "{ack}");
        assert!(ack["payload"]["rejection"].is_null());
        let deadline = Instant::now() + LIMIT;
        loop {
            assert!(Instant::now() < deadline);
            let status = self.json("/api/run", None);
            assert!(status["error"].is_null(), "{status}");
            if let Some(path) = status["manifest"].as_str() {
                return serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    }
}

#[test]
fn stop_running_editor_drains_to_acknowledged_counts_and_replays() {
    let server = Editor::start("stop", &["--backend", "cpu"], false);
    let draft = server.json("/api/config", None)["reference"].take();
    let saved = server.json("/api/edit/prepare", Some(&draft));
    let path = format!("/api/runs/{}/control", saved["id"].as_str().unwrap());
    let send = |kind: &str| {
        let command = json!({"schema_version":1,"client_session_id":"editor","id":kind,
            "msg_type":"command","payload":{"requested_ps":0,"action":{"kind":kind}}});
        let reply = server.json(&path, Some(&command));
        assert_eq!(reply["msg_type"], "ack", "{reply}");
        assert!(reply["payload"]["rejection"].is_null(), "{reply}");
        reply
    };
    send("start");
    let deadline = Instant::now() + LIMIT;
    loop {
        let status = server.json(
            &path,
            Some(&json!({"schema_version":1,"client_session_id":"editor",
            "id":"check","msg_type":"status","payload":{}})),
        );
        if status["payload"]["delivered_blocks"].as_u64().unwrap() > 0 {
            break;
        }
        assert!(Instant::now() < deadline, "{status}");
        std::thread::sleep(Duration::from_millis(10));
    }
    let stop = send("stop");
    let manifest = loop {
        let run = server.json("/api/run", None);
        assert!(run["error"].is_null(), "{run}");
        if let Some(path) = run["manifest"].as_str() {
            break PathBuf::from(path);
        }
        assert!(Instant::now() < deadline);
        std::thread::sleep(Duration::from_millis(20));
    };
    let record: iqsim_contracts::RunManifest =
        serde_json::from_slice(&std::fs::read(&manifest).unwrap()).unwrap();
    assert_eq!(record.outputs.len(), 2);
    for stream in record.outputs {
        assert!((1..12_000_000).contains(&stream.sample_count));
        assert_eq!(
            stop["payload"]["final_output"][&stream.stream_id],
            stream.sample_count
        );
    }
    assert!(
        Command::new(SIM)
            .arg("replay")
            .arg(manifest)
            .status()
            .unwrap()
            .success()
    );
}

#[test]
fn mounts_from_template_and_custom_receiver_reach_manifest() {
    let server = Editor::start("mounts", &[], false);
    server.http("/mounts.mjs", None, &server.addr, 200);
    let config = server.json("/api/config", None);
    let lib = &config["library"];
    let jet = &lib["platforms"]["generic_transport"];
    assert_eq!(jet["mounts"][0]["arm"], json!([8., 0., -2.1]));
    assert_eq!(jet["mounts"][0]["angles"], json!([0., 0., 180.]));
    assert_eq!(jet["emitters"][0]["mount"], "bottom_blade");
    assert_eq!(jet["fuselage"]["radius"], 2.);
    assert_eq!(jet["plates"].as_array().unwrap().len(), 3);
    assert!(lib["antennas"]["l_band_blade"]["description"].is_string());
    assert_eq!(lib["emitters"]["ssr_terminal"]["mount"], "lva");

    let mut draft = config["reference"].clone();
    draft["platforms"].as_array_mut().unwrap().push(json!({
        "name":"plane","template":"generic_transport",
        "position":{"lat":52.1,"lon":0.1,"alt":"FL120"},
        "mounts":[{"name":"top_blade","lever_arm":{"y":"0.2 m"},"orientation":{"yaw":"45 deg"}}],
        "emitters":[{"name":"xpdr","mount":"top_blade"}]
    }));
    draft["receivers"][0]["mount"] = json!("roof");
    server.http("/api/edit/save", Some(&draft), &server.addr, 400);
    draft["platforms"][0]["mounts"] = json!([{
        "name":"roof","antenna":"isotropic","lever_arm":{"z":"-17 m"}
    }]);
    let manifest = server.run_draft(draft, "cpu");
    let resolved = &manifest.scenario.resolved;
    let named = |kind: &str, name: &str| {
        resolved[kind]
            .as_array()
            .unwrap()
            .iter()
            .find(|v| v["name"] == name)
            .unwrap()
    };
    let blade = &named("platforms", "plane")["mounts"][0];
    assert_eq!(blade["antenna"], "l_band_blade");
    assert_eq!(blade["lever_arm_m"], json!([8., 0.2, -2.1]));
    assert_eq!(blade["orientation_deg"], json!([45., 0., 180.]));
    assert_eq!(named("emitters", "plane_xpdr")["mount"], "top_blade");
    let streams = resolved["streams"].as_array().unwrap();
    assert_eq!(streams.len(), 2);
    assert!(streams.iter().all(|s| s["mount"] == "roof"));
}

/// Live IQ, positions sent back over UDP and the GPS starter. The live run holds only
/// receiver noise, so real time costs little.
#[test]
fn live_iq_out_and_positions_back() {
    let plain = Editor::start("no-live", &["--backend", "cpu"], false);
    let config = plain.json("/api/config", None);
    assert_eq!(config["gps"], Value::Null);
    assert_eq!(config["positions"], Value::Null);
    plain.http("/api/positions/0", None, &plain.addr, 404);

    let port = std::net::TcpListener::bind("127.0.0.1:0")
        .and_then(|l| l.local_addr())
        .unwrap()
        .port();
    let endpoint = format!("tcp://127.0.0.1:{port}");
    let navigation = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/gnss/brdc1800_24n_subset.24n"
    );
    let options = ["--backend", "cpu", "--navigation", navigation]
        .into_iter()
        .chain(["--live-iq", &endpoint, "--positions", "127.0.0.1:0"])
        .collect::<Vec<_>>();
    let server = Editor::start("live", &options, false);
    let startup = server.json("/api/config", None);
    assert_eq!(startup["settings"]["navigation"], navigation);
    assert_eq!(startup["settings"]["live_iq"], endpoint);
    assert_eq!(startup["settings"]["positions"], startup["positions"]);
    // Enable the same workflow on the running server that started without these flags.
    let server = plain;
    let mut settings = config["settings"].clone();
    settings["navigation"] = config["example_navigation"].clone();
    settings["live_iq"] = json!(endpoint);
    settings["positions"] = json!("127.0.0.1:0");
    let config = server.json("/api/config", Some(&settings));
    assert_eq!(config["gps"], startup["gps"]);
    assert_eq!(config["atmospheres"], startup["atmospheres"]);
    let send = |data: &str| {
        let socket = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let to = config["positions"].as_str().unwrap();
        socket.send_to(data.as_bytes(), to).unwrap();
    };
    let positions = |after: u64, count: usize| {
        let deadline = Instant::now() + LIMIT;
        loop {
            let page = server.json(&format!("/api/positions/{after}"), None);
            if page["fixes"].as_array().unwrap().len() >= count {
                return page;
            }
            assert!(Instant::now() < deadline, "{page}");
            std::thread::sleep(Duration::from_millis(10));
        }
    };
    send(r#"{"track":"old","lat":1,"lon":2}"#);
    assert_eq!(positions(0, 1)["next"], 1);

    // A failed bind must leave both the settings and existing track intact.
    let mut changed = config["settings"].clone();
    let busy = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    changed["positions"] = json!(busy.local_addr().unwrap().to_string());
    server.http("/api/config", Some(&changed), &server.addr, 400);
    assert_eq!(server.json("/api/config", None), config);
    let refreshed = server.json("/api/config", Some(&config["settings"]));
    assert_eq!(positions(0, 1)["fixes"][0]["track"], "old");

    let mut gps = config["gps"].clone();
    gps["render"]["duration"] = json!("5 ms");
    let dry = server.json("/api/edit/dry-run", Some(&gps));
    assert_eq!(dry["failed"], false, "{dry}");
    assert!(dry["report"].as_str().unwrap().contains("gps-g"));

    let mut draft = gps.clone();
    draft.as_object_mut().unwrap().remove("gnss");
    draft["render"]["duration"] = json!("300 ms");
    draft["output"] = json!("live");
    draft["run_mode"] = json!("offline");
    server.http("/api/edit/prepare", Some(&draft), &server.addr, 400);
    draft["run_mode"] = json!("realtime");
    let context = zmq::Context::new();
    let subscriber = context.socket(zmq::SUB).unwrap();
    subscriber.set_subscribe(b"").unwrap();
    subscriber.set_rcvtimeo(LIMIT.as_millis() as i32).unwrap();
    let saved = server.json("/api/edit/prepare", Some(&draft));
    assert_eq!(
        saved["live"],
        json!([{"stream":"rx.l1","endpoint":endpoint}])
    );
    let error = server.http(
        "/api/config",
        Some(&refreshed["settings"]),
        &server.addr,
        400,
    );
    assert!(error.contains("active run"), "{error}");
    // The new run forgot the old track.
    let page = positions(0, 0);
    assert_eq!((&page["first"], &page["next"]), (&json!(1), &json!(1)));
    subscriber.connect(&endpoint).unwrap();
    std::thread::sleep(Duration::from_millis(200));
    let path = format!("/api/runs/{}/control", saved["id"].as_str().unwrap());
    let start = json!({"schema_version":1,"client_session_id":"editor","id":"go","msg_type":"command","payload":{"requested_ps":0,"action":{"kind":"start"}}});
    assert_eq!(server.json(&path, Some(&start))["msg_type"], "ack");
    // One 1 ms block at 4 MS/s, 16-bit I and Q.
    assert_eq!(subscriber.recv_bytes(0).unwrap().len(), 16_000);
    send(r#"{"track":"rover","lat":40.1,"lon":-105.2,"alt_m":4000}"#);
    let page = positions(1, 1);
    assert_eq!(page["fixes"][0]["track"], "rover");
    let deadline = Instant::now() + LIMIT;
    loop {
        let run = server.json("/api/run", None);
        assert!(run["error"].is_null(), "{run}");
        if run["done"] == true {
            assert_eq!(run["live"], saved["live"]);
            // It flies east at 150 m/s, so at most 45 m or 0.00053 degrees.
            let at = &run["platforms"]["aircraft"];
            let value = |key: &str| at[key].as_f64().unwrap();
            assert!((value("lat") - 40.0).abs() < 1e-6, "{at}");
            assert!((value("alt_m") - 4000.0).abs() < 0.1, "{at}");
            assert!((value("course_deg") - 90.0).abs() < 0.1, "{at}");
            let east = value("lon") - 30.0;
            assert!(east > 0.0 && east < 5.4e-4, "{at}");
            break;
        }
        assert!(Instant::now() < deadline);
        std::thread::sleep(Duration::from_millis(20));
    }
    // A finished run keeps its tracks.
    assert_eq!(positions(1, 1)["fixes"], page["fixes"]);

    // Release the listener and turn off live output without restarting.
    let mut off = refreshed["settings"].clone();
    off["positions"] = Value::Null;
    off["live_iq"] = Value::Null;
    let cleared = server.json("/api/config", Some(&off));
    assert_eq!(cleared["live"], false);
    server.http("/api/positions/0", None, &server.addr, 404);
    let deadline = Instant::now() + LIMIT;
    while std::net::UdpSocket::bind(config["positions"].as_str().unwrap()).is_err() {
        assert!(
            Instant::now() < deadline,
            "previous UDP listener still bound"
        );
        std::thread::sleep(Duration::from_millis(10));
    }

    // The satellites are platforms too, but not for the map.
    server.json("/api/edit/prepare", Some(&gps));
    let deadline = Instant::now() + LIMIT;
    loop {
        let run = server.json("/api/run", None);
        let platforms = run["platforms"].as_object().unwrap();
        if !platforms.is_empty() {
            assert_eq!(platforms.keys().collect::<Vec<_>>(), ["aircraft"]);
            let lon = platforms["aircraft"]["lon"].as_f64().unwrap();
            assert!((lon - 30.0).abs() < 1e-9, "{lon}");
            break;
        }
        assert!(Instant::now() < deadline, "{run}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

#[test]
fn settings_update_catalog_terrain_output_and_rendering() {
    use iqsim_terrain::synth::{DtedSpec, dted_bytes};
    let server = Editor::start("settings", &["--backend", "cpu", "--threads", "3"], false);
    let initial = server.json("/api/config", None);
    let original = &initial["settings"];
    assert_eq!(original["threads"], 3);
    assert_eq!(original["backend"], "cpu");
    let mut settings = original.clone();
    server.http("/api/config", Some(original), "other.invalid", 403);
    for (key, bad) in [
        ("navigation", json!("missing.24n")),
        ("terrain", json!("missing-dir")),
        ("library", json!(["missing-dir"])),
        ("profile", json!("missing-profile")),
        ("backend", json!("cuda:99")),
        ("live_iq", json!("bad")),
        ("threads", json!(257)),
    ] {
        let mut invalid = original.clone();
        invalid[key] = bad;
        server.http("/api/config", Some(&invalid), &server.addr, 400);
    }
    assert_eq!(server.json("/api/config", None), initial);
    let out = server.dir.join("new output");
    let profile = server.dir.join("machine.json");
    std::fs::write(
        &profile,
        serde_json::to_vec(&iqsim_runtime::Profile::default()).unwrap(),
    )
    .unwrap();
    let terrain = server.dir.join("terrain");
    std::fs::create_dir(&terrain).unwrap();
    std::fs::write(
        terrain.join("test.dt0"),
        dted_bytes(&DtedSpec::new(0, 51, 0), |_, _| Some(10)),
    )
    .unwrap();
    let antennas = server.dir.join("antennas");
    std::fs::create_dir(&antennas).unwrap();
    std::fs::write(
        antennas.join("custom.toml"),
        "schema_version = 1\n[antenna]\nkind = 'isotropic'\n",
    )
    .unwrap();
    settings["out"] = json!(out);
    settings["library"] = json!([server.dir]);
    settings["terrain"] = json!(terrain);
    settings["profile"] = json!(profile);
    settings["threads"] = json!(2);
    settings["backend"] = json!("auto");
    settings["partition"] = json!("channels");
    settings["finalize"] = json!("host");
    let config = server.json("/api/config", Some(&settings));
    assert_eq!(config["terrain"], json!([51.5, 0.5]));
    assert!(config["library"]["antennas"]["custom"].is_object());
    assert_eq!(config["renderers"][0]["id"], "auto");
    assert_eq!(server.json("/api/config", None), config);
    server.http("/api/config", Some(original), &server.addr, 400);
    let mut draft = initial["reference"].clone();
    draft["settings_revision"] = original["revision"].clone();
    server.http("/api/edit/save", Some(&draft), &server.addr, 400);
    draft["settings_revision"] = config["settings"]["revision"].clone();
    let saved = server.json("/api/edit/save", Some(&draft));
    assert!(std::path::Path::new(saved["file"].as_str().unwrap()).starts_with(out));
    let text = saved["toml"].as_str().unwrap();
    assert!(text.contains(terrain.to_str().unwrap()));
    assert!(!text.contains("settings_revision"));
    let mut next = config["settings"].clone();
    next["terrain"] = Value::Null;
    next["library"] = json!([]);
    let cleared = server.json("/api/config", Some(&next));
    assert!(cleared["terrain"].is_null());
    assert!(cleared["library"]["antennas"]["custom"].is_null());
    assert_eq!(server.short_run("cpu").backend.threads, 2);
}

#[test]
fn server_backend_options_and_unavailable_devices() {
    let server = Editor::start("pinned", &["--backend", "cpu", "--threads", "2"], false);
    let config = server.json("/api/config", None);
    assert_eq!(config["renderers"].as_array().unwrap().len(), 1);
    let mut draft = config["reference"].clone();
    draft["backend"] = json!("cuda:0");
    server.http("/api/edit/prepare", Some(&draft), &server.addr, 400);
    assert_eq!(std::fs::read_dir(&server.dir).unwrap().count(), 0);
    let record = server.short_run("cpu");
    assert_eq!(record.backend.name, "cpu");
    assert_eq!(record.backend.threads, 2);
    let result = Command::new(SIM)
        .args(["serve", "--backend", "cuda:99", "--port", "0"])
        .env("CUDA_VISIBLE_DEVICES", "")
        .output()
        .unwrap();
    assert_eq!(result.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&result.stderr).contains("cuda:99"));
}

#[cfg(feature = "cuda")]
#[test]
fn gpu_choices_split_and_fallback_match_cpu() {
    let fallback = Editor::start("hidden", &[], true).short_run("auto");
    assert_eq!(fallback.backend.name, "cpu");
    assert!(fallback.backend.fallback.is_some());
    let server = Editor::start(
        "gpu",
        &["--partition", "split", "--finalize", "host"],
        false,
    );
    let cpu = server.short_run("cpu");
    let config = server.json("/api/config", None);
    let gpu_ids: Vec<_> = config["renderers"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(|r| r["id"].as_str())
        .filter(|id| id.starts_with("cuda:"))
        .collect();
    for &id in &gpu_ids {
        let run = server.short_run(id);
        assert_eq!(run.backend.name, "cuda");
        assert_eq!(run.backend.devices.len(), 1);
        assert_eq!(run.backend.devices[0].id, id);
        assert_eq!(run.outputs, cpu.outputs);
        assert_eq!(run.truth, cpu.truth);
    }
    if gpu_ids.len() > 1 {
        let devices = gpu_ids.join(",");
        let pinned = Editor::start(
            "multi",
            &[
                "--backend",
                &devices,
                "--partition",
                "split",
                "--finalize",
                "host",
            ],
            false,
        );
        let run = pinned.short_run(&devices);
        assert_eq!(run.backend.assignments.len(), 2);
        for a in &run.backend.assignments {
            assert_eq!(a.parts.len(), gpu_ids.len());
            assert_eq!(a.finalizer, "host");
        }
        assert_eq!(run.outputs, cpu.outputs);
        assert_eq!(run.truth, cpu.truth);

        // Reconfigure this same server, including changes that reuse open handles.
        let mut settings = pinned.json("/api/config", None)["settings"].take();
        assert_eq!(settings["partition"], "split");
        assert_eq!(settings["finalize"], "host");
        settings["partition"] = json!("channels");
        settings["finalize"] = json!("owner");
        let changed = pinned.json("/api/config", Some(&settings));
        let whole = pinned.short_run(&devices);
        for assignment in &whole.backend.assignments {
            assert_eq!(assignment.parts.len(), 1);
            assert_ne!(assignment.finalizer, "host");
        }
        assert_eq!(whole.outputs, cpu.outputs);
        let mut settings = changed["settings"].clone();
        settings["backend"] = json!("cpu");
        let changed = pinned.json("/api/config", Some(&settings));
        assert_eq!(pinned.short_run("cpu").outputs, cpu.outputs);
        let mut settings = changed["settings"].clone();
        settings["backend"] = json!("auto");
        pinned.json("/api/config", Some(&settings));
        assert_eq!(pinned.short_run("auto").backend.name, "cuda");
    }
}
