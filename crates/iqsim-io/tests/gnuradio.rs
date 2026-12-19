//! Interoperability with GNU Radio's gr-zeromq blocks (prompt 15): the framed-stream
//! bridge feeds a *ZMQ PULL Source* with stream tags, and the preview feeds a *ZMQ SUB
//! Source*. Runs the real GNU Radio Python blocks when they are installed
//! (`IQSIM_GNURADIO_PYTHON`, or the Homebrew 3.10 venv); otherwise each test says it is
//! skipped and passes. GNU Radio is never a build or CI dependency.

use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

use iqsim_contracts::iqframe::{Datatype, StreamContext, UtcTime};
use iqsim_io::gr_bridge::{BridgeOptions, run_bridge};
use iqsim_io::zmq_framed::{FramedConfig, FramedSender, ReceiverOptions};
use iqsim_io::zmq_preview::PreviewPublisher;

fn python() -> Option<PathBuf> {
    let p = std::env::var_os("IQSIM_GNURADIO_PYTHON")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from("/opt/homebrew/Cellar/gnuradio/3.10.12.0_12/libexec/venv/bin/python")
        });
    p.exists().then_some(p)
}

fn scratch(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("iqgr-{}-{tag}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("stub/zmq")).unwrap();
    // gnuradio.zeromq's probe_manager imports pyzmq at load; the C++ blocks do not
    // use it. A stub keeps the test independent of pyzmq being installed.
    std::fs::write(dir.join("stub/zmq/__init__.py"), "").unwrap();
    dir
}

/// Runs `script` with GNU Radio; returns stdout.
fn run_python(py: &Path, dir: &Path, script: &str, args: &[&str]) -> std::process::Child {
    let file = dir.join("flowgraph.py");
    std::fs::write(&file, script).unwrap();
    Command::new(py)
        .arg(&file)
        .args(args)
        .env("PYTHONPATH", dir.join("stub"))
        .current_dir(dir)
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        .spawn()
        .unwrap()
}

const PULL_SCRIPT: &str = r#"
import sys, time, json
from gnuradio import gr, blocks, zeromq
import pmt
addr, n = sys.argv[1], int(sys.argv[2])
tb = gr.top_block()
src = zeromq.pull_source(gr.sizeof_short * 2, 1, addr, 100, True, -1)
sink = blocks.vector_sink_s(2)
tb.connect(src, sink)
tb.start()
t0 = time.time()
while len(sink.data()) < 2 * n and time.time() - t0 < 20:
    time.sleep(0.02)
tb.stop()
tb.wait()
tags = []
for t in sink.tags():
    v = t.value
    if pmt.is_tuple(v):
        val = [pmt.to_python(pmt.tuple_ref(v, i)) for i in range(pmt.length(v))]
    else:
        val = pmt.to_python(v)
    tags.append([t.offset, pmt.symbol_to_string(t.key), val])
print(json.dumps({"data": list(sink.data()), "tags": tags}))
"#;

fn sample(b: u64, k: u64) -> [i16; 2] {
    [(b * 1000 + k) as i16, -((k * 3 + b) as i16)]
}

#[test]
fn gnu_radio_pull_source_reads_the_bridge_with_tags() {
    let Some(py) = python() else {
        eprintln!("skipped: GNU Radio not found (set IQSIM_GNURADIO_PYTHON)");
        return;
    };
    let dir = scratch("pull");
    let framed = format!("ipc://{}", dir.join("f.ipc").display());
    let push = format!("ipc://{}", dir.join("g.ipc").display());
    let (blocks, n) = (6_u64, 1000_u64);
    let context = StreamContext {
        version: 1,
        datatype: Datatype::Ci16Le,
        rf_reference_uhz: 1_090_000_000_000_000,
        rate_num: 10_000_000,
        rate_den: 1,
        bandwidth_uhz: 8_000_000_000_000,
        gain_mdb: 0,
    };
    let mut tx = FramedSender::bind(FramedConfig {
        endpoint: framed.clone(),
        consumers: vec!["gnuradio".into()],
        window_blocks: 2,
        window_bytes: 1 << 20,
        epoch: (1_767_225_600, 0),
        streams: vec![("rx.ch0".into(), context)],
    })
    .unwrap();
    let flowgraph = run_python(&py, &dir, PULL_SCRIPT, &[&push, &(blocks * n).to_string()]);
    let bridge = thread::spawn(move || {
        let mut o = ReceiverOptions::new(framed, "gnuradio");
        o.timeout = Duration::from_secs(30);
        run_bridge(BridgeOptions {
            framed: o,
            push_endpoint: push,
            stream: None,
            tags: true,
            push_timeout: Duration::from_secs(30),
        })
    });
    let soon = || Instant::now() + Duration::from_secs(30);
    tx.wait_ready(soon()).unwrap();
    for b in 0..blocks {
        let bytes: Vec<u8> = (0..n)
            .flat_map(|k| sample(b, k))
            .flat_map(i16::to_le_bytes)
            .collect();
        // Reported first-sample time 1.25 µs after the epoch, then contiguous.
        let ts = UtcTime {
            seconds: 1_767_225_600,
            picoseconds: 1_250_000 + b * n * 100_000,
            frac: 0,
        };
        tx.send_block(0, b * n, ts, &bytes, n as u32, soon(), soon())
            .unwrap();
    }
    let summary = tx.finish(soon()).unwrap();
    bridge.join().unwrap().unwrap();
    let out = flowgraph.wait_with_output().unwrap();
    assert!(out.status.success());
    let v: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    let data: Vec<i64> = v["data"]
        .as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_i64().unwrap())
        .collect();
    let want: Vec<i64> = (0..blocks)
        .flat_map(|b| (0..n).flat_map(move |k| sample(b, k)))
        .map(i64::from)
        .collect();
    assert_eq!(data, want);
    assert_eq!(summary[0].samples, blocks * n);
    let tags = v["tags"].as_array().unwrap();
    let tag = |key: &str| {
        tags.iter()
            .find(|t| t[1] == key)
            .unwrap_or_else(|| panic!("{key}: {tags:?}"))
    };
    assert_eq!(tag("rx_time")[0], 0);
    assert_eq!(tag("rx_time")[2][0], 1_767_225_600_u64);
    assert!((tag("rx_time")[2][1].as_f64().unwrap() - 1.25e-6).abs() < 1e-15);
    assert_eq!(tag("rx_rate")[2], 10e6);
    assert_eq!(tag("rx_freq")[2], 1090e6);
    assert_eq!(tags.len(), 3);
}

const SUB_SCRIPT: &str = r#"
import sys, time, json
from gnuradio import gr, blocks, zeromq
addr, want = sys.argv[1], int(sys.argv[2])
tb = gr.top_block()
src = zeromq.sub_source(gr.sizeof_gr_complex, 1, addr, 100, False, -1)
sink = blocks.vector_sink_c()
tb.connect(src, sink)
tb.start()
print("started", flush=True)
t0 = time.time()
while len(sink.data()) < want and time.time() - t0 < 20:
    time.sleep(0.02)
tb.stop()
tb.wait()
print(json.dumps([[z.real, z.imag] for z in sink.data()]))
"#;

#[test]
fn gnu_radio_sub_source_reads_the_cf32_preview() {
    let Some(py) = python() else {
        eprintln!("skipped: GNU Radio not found (set IQSIM_GNURADIO_PYTHON)");
        return;
    };
    let dir = scratch("sub");
    let ep = format!("ipc://{}", dir.join("p.ipc").display());
    let mut publisher = PreviewPublisher::bind(&ep, 4).unwrap();
    let block = 256_usize;
    let want_blocks = 4;
    let mut child = run_python(
        &py,
        &dir,
        SUB_SCRIPT,
        &[&ep, &(block * want_blocks).to_string()],
    );
    // Publish distinct blocks until the flowgraph has enough (late join is allowed).
    let mut b = 0_u32;
    let deadline = Instant::now() + Duration::from_secs(25);
    while child.try_wait().unwrap().is_none() && Instant::now() < deadline {
        let bytes: Vec<u8> = (0..block)
            .flat_map(|k| [b as f32, k as f32 * 0.5])
            .flat_map(f32::to_le_bytes)
            .collect();
        publisher.publish(&bytes);
        b += 1;
        thread::sleep(Duration::from_millis(20));
    }
    let out = child.wait_with_output().unwrap();
    assert!(out.status.success());
    let text = String::from_utf8(out.stdout).unwrap();
    let json = text.lines().last().unwrap();
    let samples: Vec<(f64, f64)> = serde_json::from_str::<Vec<[f64; 2]>>(json)
        .unwrap()
        .into_iter()
        .map(|[i, q]| (i, q))
        .collect();
    assert!(samples.len() >= block * want_blocks);
    // Whole blocks, each one published block, in order.
    let mut last = None;
    for chunk in samples.chunks(block).take(want_blocks) {
        let id = chunk[0].0;
        for (k, s) in chunk.iter().enumerate() {
            assert_eq!(*s, (id, k as f64 * 0.5));
        }
        assert!(last.is_none_or(|l| id > l));
        last = Some(id);
    }
}
