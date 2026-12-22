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
    }
}
