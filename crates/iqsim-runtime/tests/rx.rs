//! The file-backed radio and UHD enter the same timed capture worker.
use iqsim_runtime::{
    RunOptions, prepare_run, replay, replay_bundle, run_offline,
    rx::{Config, Device},
    write_bundle,
};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{
    fs::{self, File},
    io::Read,
    path::PathBuf,
    time::{Duration, Instant},
};

const ORIGIN: i64 = 7_123_456_789_000;
const LIVE: &str = r#"waveform = "sdr_rx"
[emitters.sdr_rx]
model = "b205mini"
serial = "TEST"
channel = 0
gain = "10 dB"
sample_rate = "1 MS/s"
latency = "500 ms""#;

struct Fixture(PathBuf, std::sync::Arc<std::sync::OnceLock<Instant>>);
impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}
impl Fixture {
    fn new(name: &str) -> Self {
        let p = std::env::temp_dir().join(format!("iqsim-rx-{}-{name}", std::process::id()));
        fs::create_dir(&p).unwrap();
        let text = include_str!("../../../examples/minimal.toml")
            .replace("waveform = \"cw\"", LIVE)
            .replace("10 MS/s", "1 MS/s")
            .replace("8 MHz", "800 kHz");
        fs::write(p.join("scene.toml"), text).unwrap();
        let data: Vec<u8> = (0..10000i16)
            .flat_map(|i| [i, -i])
            .flat_map(i16::to_le_bytes)
            .collect();
        fs::write(p.join("raw"), data).unwrap();
        Self(p, Default::default())
    }
    fn device(&self, fault: &'static str) -> Box<dyn Device> {
        Box::new(Fake {
            file: File::open(self.0.join("raw")).unwrap(),
            armed: self.1.clone(),
            fault,
            next: 0,
        })
    }
}
struct Fake {
    armed: std::sync::Arc<std::sync::OnceLock<Instant>>,
    file: File,
    fault: &'static str,
    next: i64,
}
impl Device for Fake {
    fn start(&mut self, c: &Config) -> Result<(Instant, i64), String> {
        if self.fault != "controlled" {
            assert_eq!(c.samples, 10000);
        }
        let _ = self.armed.set(Instant::now());
        Ok((
            if self.fault == "latency" {
                Instant::now() - Duration::from_secs(1)
            } else {
                Instant::now()
            },
            ORIGIN - 37_093_750,
        ))
    }
    fn receive(&mut self, out: &mut [[i16; 2]]) -> Result<(usize, i64), String> {
        if self.next == 487 {
            std::thread::sleep(Duration::from_millis(2));
        }
        let mut time = ORIGIN + self.next * 1_000_000;
        if self.next != 0 {
            match self.fault {
                "gap" => time += 1_000_000,
                "overrun" => return Err("RX overrun".into()),
                "early stop" => return Ok((0, time)),
                _ => {}
            }
        }
        if self.fault == "controlled" {
            std::thread::sleep(Duration::from_millis(1));
            out.fill([123, -456]);
            self.next += 1000;
            return Ok((1000, time));
        }
        let n = out.len().min(487);
        let mut bytes = vec![0; 4 * n];
        self.file.read_exact(&mut bytes).unwrap();
        for (pair, b) in out.iter_mut().zip(bytes.as_chunks::<4>().0) {
            *pair = [
                i16::from_le_bytes([b[0], b[1]]),
                i16::from_le_bytes([b[2], b[3]]),
            ];
        }
        self.next += n as i64;
        Ok((n, time))
    }
}

#[test]
fn timed_capture_replays_both_taps_and_checks_decisions() {
    let f = Fixture::new("good");
    let dir = &f.0;
    let scene = dir.join("scene.toml");
    let out = dir.join("live");
    let run = out.join("run");
    let manifest = run.join("manifest.json");
    let prepared = prepare_run(&scene, RunOptions::default(), true).unwrap();
    let m = prepared.record_rx(&out, None, f.device("")).unwrap();
    assert!(f.1.get().unwrap().elapsed() >= Duration::from_millis(509));
    let data = run.join("rx.sigmf-data");
    let meta = run.join("rx.sigmf-meta");
    let raw = fs::read(dir.join("raw")).unwrap();
    assert_eq!(fs::read(&data).unwrap(), raw);
    fs::remove_file(dir.join("raw")).unwrap();
    assert_eq!(
        replay(&manifest, RunOptions::default())
            .unwrap()
            .outputs_matched,
        2
    );
    let bundle = dir.join("bundle");
    write_bundle(&manifest, &bundle).unwrap();
    let recorded = fs::read_to_string(&scene).unwrap().replace(
        LIVE,
        r#"waveform = "iq_file"
[emitters.iq_file]
path = "live/run/rx"
normalization = "full_scale"
end = "zero_pad""#,
    );
    let other = dir.join("reference.toml");
    fs::write(&other, recorded).unwrap();
    let reference = run_offline(&other, &dir.join("reference"), RunOptions::default()).unwrap();
    assert_eq!(reference.outputs, m.outputs);
    fs::write(&data, vec![0; raw.len()]).unwrap();
    assert!(replay(&manifest, RunOptions::default()).is_err());
    fs::write(&data, raw).unwrap();
    let original: Value = serde_json::from_slice(&fs::read(&meta).unwrap()).unwrap();
    assert_eq!(original["global"]["iqsim:device_origin_ps"], ORIGIN);
    for field in ["gap", "timestamp"] {
        let mut v = original.clone();
        if field == "gap" {
            v["global"]["iqsim:gap"] = "filled".into()
        } else {
            v["global"]["iqsim:packets"][1]["device_ps"] = 0.into()
        }
        let bytes = serde_json::to_vec(&v).unwrap();
        fs::write(&meta, &bytes).unwrap();
        assert!(replay(&manifest, RunOptions::default()).is_err());
        let mut forged = m.clone();
        forged.rx.as_mut().unwrap().meta_sha256 = hex::encode(Sha256::digest(bytes));
        fs::write(&manifest, forged.to_json()).unwrap();
        assert!(replay(&manifest, RunOptions::default()).is_err());
        fs::write(&manifest, m.to_json()).unwrap();
    }
    replay_bundle(&bundle, RunOptions::default()).unwrap();
}

#[test]
fn capture_faults_never_publish_a_manifest() {
    let f = Fixture::new("bad");
    for fault in ["gap", "overrun", "early stop", "latency"] {
        let out = f.0.join(fault);
        let prepared = prepare_run(&f.0.join("scene.toml"), RunOptions::default(), true).unwrap();
        let error = prepared.record_rx(&out, None, f.device(fault)).unwrap_err();
        assert!(error.to_string().contains(fault), "{error}");
        assert!(!out.join("run/manifest.json").exists());
    }
}

#[test]
fn radio_limits_and_shared_capture_disk_are_admitted_before_open() {
    let f = Fixture::new("limits");
    let path = f.0.join("scene.toml");
    let text = include_str!("../../../examples/sdr_rx.toml");
    for (from, to) in [
        ("channel = 0", "channel = 1"),
        ("915 MHz", "50 MHz"),
        ("1 MS/s", "65 MS/s"),
        ("400 MB/s", "10 MB/s"),
    ] {
        fs::write(&path, text.replace(from, to)).unwrap();
        assert!(
            prepare_run(&path, RunOptions::default(), true).is_err(),
            "{to}"
        );
    }
    fs::write(&path, text).unwrap();
    let report = iqsim_runtime::dry_run(&path, Default::default()).unwrap();
    assert!(!report.has_errors());
    assert!(
        report
            .diagnostics
            .iter()
            .any(|d| d.message.contains("full-scale tone"))
    );
    let p = prepare_run(&path, RunOptions::default(), true).unwrap();
    assert!(p.record(&f.0.join("missing"), None).is_err());
}

#[test]
fn operator_stop_closes_the_recording_after_draining() {
    use iqsim_contracts::control::{
        Action, Command, CommandHandler, ControlService, Envelope, Message, Snapshot, VERSION,
    };
    struct Script(u32);
    impl ControlService for Script {
        fn poll(&mut self, h: &dyn CommandHandler) -> Result<(), String> {
            if self.0 >= 2 {
                std::thread::sleep(Duration::from_millis(1));
                return Ok(());
            }
            let action = if self.0 == 0 {
                Action::Start {}
            } else {
                Action::Stop {}
            };
            let request = Envelope {
                schema_version: VERSION,
                client_session_id: "rx-test".into(),
                id: self.0.to_string(),
                body: Message::Command(Command {
                    requested_ps: 0,
                    action,
                }),
            };
            h.handle_batch(vec![request], &mut |_, m| {
                assert!(
                    matches!(&m,Message::Ack(a) if a.rejection.is_none()),
                    "{m:?}"
                );
                self.0 += 1;
                true
            });
            Ok(())
        }
        fn finish(&mut self, _: Snapshot) -> Result<(), String> {
            Ok(())
        }
    }
    let f = Fixture::new("stop");
    let path = f.0.join("scene.toml");
    let out = f.0.join("controlled");
    fs::write(
        &path,
        include_str!("../../../examples/sdr_rx.toml").replace("10 ms", "5 s"),
    )
    .unwrap();
    let p = prepare_run(&path, RunOptions::default(), true).unwrap();
    let m = p
        .record_rx(&out, Some(&mut Script(0)), f.device("controlled"))
        .unwrap();
    assert!(m.rx.unwrap().data_bytes < 20_000_000);
    let meta: Value =
        serde_json::from_slice(&fs::read(out.join("run/rx.sigmf-meta")).unwrap()).unwrap();
    assert_eq!(meta["global"]["iqsim:stop"], "operator_stop");
    replay(&out.join("run/manifest.json"), RunOptions::default()).unwrap();
}
