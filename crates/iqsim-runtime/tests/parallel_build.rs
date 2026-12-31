//! Block building on several workers (prompt 30a, contracts §19.2): the work lists, the
//! samples and the reported error are those of one worker, whatever the thread count.

#![forbid(unsafe_code)]

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use iqsim_contracts::control::{
    self, Action, CommandHandler, ControlService, Envelope, Message, Parameter, Snapshot, VERSION,
};
use iqsim_core::{ClockMap, SampleIndex};
use iqsim_receiver::{ChannelOutput, OutputFormat, ReceiverChannelState, Samples};
use iqsim_render::device::{CpuDevice, DeviceDesc, FinalizeError, RenderDevice, ResidentSums};
use iqsim_render::{Backend, CpuBackend, RenderError};
use iqsim_runtime::partition::{FinalizePolicy, PartitionPolicy};
use iqsim_runtime::pipeline::{OutputBlock, RequiredSink, Scheduler, Unpaced};
use iqsim_runtime::{
    Pipeline, RunBackend, RunError, RunOptions, RunPlan, load_scenario, run_controlled, run_offline,
};
use iqsim_worklist::BlockWorkList;

#[path = "common/propagation.rs"]
mod fixture;

const THREADS: [usize; 4] = [1, 2, 7, 16];
const GNSS: &str = include_str!("../../../examples/gnss_static.toml");
const IQ_FILE: &str = include_str!("../../../examples/iq_file.toml");

/// Copies of the example inputs, laid out as in the repository.
struct Dir(PathBuf);

impl Dir {
    fn new(tag: &str) -> Self {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let n = NEXT.fetch_add(1, Ordering::Relaxed);
        let d =
            std::env::temp_dir().join(format!("iqsim-parallel-{tag}-{}-{n}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        for f in [
            "examples/gnss/brdc1800_24n_subset.24n",
            "library/receivers/gnss_l1.toml",
            "examples/iq/chirp_2msps.sigmf-meta",
            "examples/iq/chirp_2msps.sigmf-data",
        ] {
            fs::create_dir_all(d.join(f).parent().unwrap()).unwrap();
            fs::copy(root.join(f), d.join(f)).unwrap();
        }
        Self(d)
    }

    fn plan(&self, text: &str) -> RunPlan {
        let file = self.0.join("examples/case.toml");
        fs::write(&file, text).unwrap();
        plan(&file)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn plan(file: &Path) -> RunPlan {
    RunPlan::new(load_scenario(file).unwrap().resolved).unwrap()
}

/// `text` with one part replaced.
fn edit(text: &str, from: &str, to: &str) -> String {
    assert_eq!(text.matches(from).count(), 1, "{from}");
    text.replace(from, to)
}

/// Renders on the CPU and records every work list's hash. With `poison`, it first
/// overwrites the window points that are zero.
#[derive(Default)]
struct Recorder {
    poison: bool,
    lists: Mutex<Vec<(u64, [u8; 32])>>,
    /// Window points seen, and how many of them were overwritten.
    points: Mutex<(usize, usize)>,
}

impl Backend for Recorder {
    fn render(&self, work: &BlockWorkList, acc: &mut [i64]) -> Result<(), RenderError> {
        let entry = (work.block, work.content_hash());
        self.lists.lock().unwrap().push(entry);
        if !self.poison {
            return CpuBackend::new(1).render(work, acc);
        }
        let mut work = work.clone();
        let mut windows = (*work.windows).clone();
        let level = windows.headers.iter().map(|h| h.peak).fold(0.0, f32::max) / 2.0;
        let mut seen = self.points.lock().unwrap();
        seen.0 += windows.samples.len();
        for p in windows.samples.iter_mut().filter(|p| **p == [0.0; 2]) {
            *p = [level; 2];
            seen.1 += 1;
        }
        work.windows = windows.into();
        CpuBackend::new(1).render(&work, acc)
    }
}

type Blocks = Vec<Vec<(usize, Samples)>>;

#[derive(Default)]
struct Collect(Blocks);

impl RequiredSink for Collect {
    type Output = Blocks;
    fn deliver(&mut self, b: &OutputBlock, _: Option<Instant>) -> Result<(), RunError> {
        assert_eq!(self.0.len() as u64, b.number);
        self.0.push(b.streams.clone());
        Ok(())
    }
    fn finish(self, _: Option<Instant>) -> Result<Blocks, RunError> {
        Ok(self.0)
    }
}

/// The run's samples and its work-list hashes.
fn run(plan: &RunPlan, threads: usize, poison: bool) -> (Blocks, Vec<(u64, [u8; 32])>, Recorder) {
    let recorder = Recorder {
        poison,
        ..Recorder::default()
    };
    let (blocks, _) = Scheduler::new(plan, threads)
        .unwrap()
        .run_with_backend(&mut Unpaced, Collect::default(), None, &recorder)
        .unwrap();
    let mut lists = std::mem::take(&mut *recorder.lists.lock().unwrap());
    lists.sort_unstable();
    (blocks, lists, recorder)
}

/// Every thread count gives the work lists and samples of the serial path
/// ([`Pipeline::step`]), which uses no worker at all.
fn assert_same_at_every_thread_count(plan: &RunPlan) -> Blocks {
    let mut serial = Pipeline::new(plan).unwrap();
    let mut blocks = Blocks::new();
    while let Some(block) = serial.step(&CpuBackend::new(1)).unwrap() {
        blocks.push(block);
    }
    let (_, lists, _) = run(plan, 1, false);
    assert!(blocks.len() > 2 && lists.len() >= blocks.len());
    for threads in THREADS {
        let (b, l, _) = run(plan, threads, false);
        assert!(lists == l, "work lists at {threads} threads");
        assert!(blocks == b, "samples at {threads} threads");
    }
    blocks
}

#[test]
fn a_constellation_is_the_same_at_every_thread_count() {
    let dir = Dir::new("gnss");
    let plan = dir.plan(&edit(GNSS, "\"100 ms\"", "\"5 ms\""));
    let blocks = assert_same_at_every_thread_count(&plan);

    // Most window points are left out, and no path reads one of those.
    let (poisoned, _, recorder) = run(&plan, 2, true);
    let (all, unread) = recorder.points.into_inner().unwrap();
    assert!(
        2 * unread > all && unread < all,
        "{unread} of {all} points unread"
    );
    assert!(blocks == poisoned, "a path read a point that was left out");
}

#[test]
fn a_moving_receiver_and_an_ephemeris_change_are_the_same_at_every_thread_count() {
    let dir = Dir::new("change");
    let site = GNSS.lines().find(|l| l.starts_with("position = ")).unwrap();
    let text = edit(
        GNSS,
        site,
        "position = { lat = 40.0, lon = -105.25, alt = \"FL100\" }\n\
         trajectory = { kind = \"maneuvers\", heading = \"80 deg\", speed = \"250 kt\", \
         maneuvers = [{ kind = \"turn\", bank = \"25 deg\", direction = \"right\", \
         by = \"30 deg\" }] }",
    );
    // As in tests/gnss.rs: the new sets start two hours early and arrive in this run.
    let text = edit(&text, "12:25:37Z", "13:59:42.074Z");
    let text = edit(&text, "\"100 ms\"", "\"8 ms\"");
    let plan = dir.plan(&text);
    assert_same_at_every_thread_count(&plan);
    // The change is inside the run: some satellite's fit is split at it.
    let mut run = Pipeline::new(&plan).unwrap();
    while run.step(&CpuBackend::new(1)).unwrap().is_some() {}
    let geometry = format!("{:?}", run.finish().geometry);
    assert!(geometry.contains("tx_knot"));
}

#[test]
fn terrain_with_reflection_is_the_same_at_every_thread_count() {
    for valley in [false, true] {
        let (_case, file) = fixture::transition(valley);
        assert_same_at_every_thread_count(&plan(&file));
    }
}

/// The IQ-file example with two more emitters that play its recording.
fn shared_recording() -> String {
    let at = IQ_FILE.find("[[emitters]]").unwrap();
    let end = IQ_FILE.find("[[receivers]]").unwrap();
    let emitter = &IQ_FILE[at..end];
    let second = edit(emitter, "\"recording\"", "\"second\"").replace("0.5 ms", "0.2 ms");
    let third = edit(emitter, "\"recording\"", "\"third\"").replace("1092 MHz", "1089 MHz");
    let text = format!("{}{second}{third}{}", &IQ_FILE[..end], &IQ_FILE[end..]);
    edit(&text, "\"10 ms\"", "\"6 ms\"")
}

/// The IQ-file example's receiver without its antenna port, which halves the kernels.
fn without_port(text: &str) -> String {
    let (port, sinks) = (text.find("[[antenna_ports]]"), text.find("[[sinks]]"));
    let port_sink = text.rfind("[[sinks]]").unwrap();
    let head = &text[..port.unwrap()];
    format!("{head}{}", &text[sinks.unwrap()..port_sink])
}

#[test]
fn a_shared_recording_is_the_same_at_every_thread_count() {
    let dir = Dir::new("shared");
    assert_same_at_every_thread_count(&dir.plan(&shared_recording()));
}

/// A CPU device that records every work list's hash.
struct RecordingDevice(CpuDevice, Mutex<Vec<(u64, [u8; 32])>>);

impl RenderDevice for RecordingDevice {
    fn desc(&self) -> &DeviceDesc {
        self.0.desc()
    }
    fn render_resident(&self, work: &BlockWorkList) -> Result<Box<dyn ResidentSums>, RenderError> {
        let entry = (work.block, work.content_hash());
        self.1.lock().unwrap().push(entry);
        self.0.render_resident(work)
    }
    fn upload(&self, acc: Vec<i64>) -> Result<Box<dyn ResidentSums>, RenderError> {
        self.0.upload(acc)
    }
    fn finalize_port(
        &self,
        sums: &dyn ResidentSums,
        take: usize,
        format: OutputFormat,
    ) -> Result<Samples, FinalizeError> {
        self.0.finalize_port(sums, take, format)
    }
    fn finalize_receiver(
        &self,
        sums: &dyn ResidentSums,
        take: usize,
        state: &mut ReceiverChannelState,
        block: u64,
        first: SampleIndex,
        clock: &dyn ClockMap,
    ) -> Result<ChannelOutput, FinalizeError> {
        self.0
            .finalize_receiver(sums, take, state, block, first, clock)
    }
}

/// An operator who starts the run and retunes two emitters inside block 2.
struct Retune(bool);

impl ControlService for Retune {
    fn poll(&mut self, handler: &dyn CommandHandler) -> Result<(), String> {
        if std::mem::replace(&mut self.0, true) {
            return Ok(());
        }
        let retune = |target: &str, mhz: i64| Action::Set {
            target: target.into(),
            parameter: Parameter::FrequencyUhz(mhz * 1_000_000_000_000),
        };
        let commands = [
            (0, Action::Start {}),
            (2_300_000_000, retune("recording", 1091)),
            (2_600_000_000, retune("third", 1088)),
        ];
        let batch = commands.into_iter().enumerate();
        let batch = batch.map(|(k, (requested_ps, action))| Envelope {
            schema_version: VERSION,
            client_session_id: "test".into(),
            id: format!("cmd-{k}"),
            body: Message::Command(control::Command {
                requested_ps,
                action,
            }),
        });
        handler.handle_batch(batch.collect(), &mut |_, reply| {
            assert!(
                matches!(&reply, Message::Ack(a) if a.rejection.is_none()),
                "{reply:?}"
            );
            true
        });
        Ok(())
    }
    fn finish(&mut self, _: Snapshot) -> Result<(), String> {
        Ok(())
    }
}

#[test]
fn a_live_retune_is_the_same_at_every_thread_count() {
    let dir = Dir::new("retune");
    let file = dir.0.join("examples/case.toml");
    fs::write(&file, without_port(&shared_recording())).unwrap();
    let untouched = run_offline(&file, &dir.0.join("plain"), RunOptions::with_threads(2)).unwrap();
    let (dir, file) = (&dir, &file);
    let retuned = |threads: usize| {
        // Two devices: a lone CPU would be replaced by the scheduler's own backend.
        let devices = ["cpu:0", "cpu:1"].map(|id| {
            Arc::new(RecordingDevice(
                CpuDevice::with_id(CpuBackend::new(1), id),
                Mutex::default(),
            ))
        });
        let options = RunOptions {
            backend: Some(RunBackend {
                devices: devices.iter().map(|d| Arc::clone(d) as _).collect(),
                name: "cpu".into(),
                device: None,
                fallback: None,
                partition: PartitionPolicy::Channels,
                finalize: FinalizePolicy::Owner,
            }),
            ..RunOptions::with_threads(threads)
        };
        let out = dir.0.join(format!("out{threads}"));
        let manifest = run_controlled(file, &out, options, false, &mut Retune(false)).unwrap();
        let hashes: Vec<_> = manifest.outputs.iter().map(|o| o.sha256.clone()).collect();
        let mut lists: Vec<_> = devices
            .iter()
            .flat_map(|d| std::mem::take(&mut *d.1.lock().unwrap()))
            .collect();
        lists.sort_unstable();
        (hashes, lists)
    };
    let runs = std::thread::scope(|scope| {
        let runs = THREADS.map(|threads| scope.spawn(move || retuned(threads)));
        runs.map(|r| r.join().unwrap())
    });
    assert_ne!(runs[0].0[0], untouched.outputs[0].sha256);
    assert_eq!(runs[0].1.len(), 6, "one work list per block");
    for (r, threads) in runs.iter().zip(THREADS) {
        assert_eq!(r.0, runs[0].0, "samples at {threads} threads");
        assert!(r.1 == runs[0].1, "work lists at {threads} threads");
    }
}

/// Two emitters whose recordings end during the run. A serial run meets the lower block
/// first and, inside a block, the lower emitter.
#[test]
fn of_two_failing_links_the_serial_one_is_reported_at_every_thread_count() {
    // (ends of the recordings of emitters 1 and 2 in ms, first failing emitter, its block)
    let cases = [
        ((0.3, 0.6), 1, 0),
        ((0.6, 0.3), 1, 0),
        ((2.7, 2.2), 1, 2),
        ((3.5, 2.2), 2, 2),
        ((1.5, 2.2), 1, 1),
    ];
    std::thread::scope(|scope| {
        for (ends, index, block) in cases {
            scope.spawn(move || failing_run(ends, index, block));
        }
    });
}

fn failing_run((first, second): (f64, f64), index: usize, block: u64) {
    let dir = Dir::new("failing");
    let recording = |file: &str| dir.0.join("examples/iq").join(file);
    let meta = fs::read(recording("chirp_2msps.sigmf-meta")).unwrap();
    let data = fs::read(recording("chirp_2msps.sigmf-data")).unwrap();
    // One carrier, so that a run builds a single kernel.
    let text = without_port(&shared_recording()).replace("1089 MHz", "1092 MHz");
    // Emitter 0 loops and never fails.
    let (head, tail) = text.split_at(text.find("name = \"second\"").unwrap());
    let (two, three) = tail.split_at(tail.find("name = \"third\"").unwrap());
    // A recording that starts at 0 and ends `ms` into the run: 2 MS/s, 4 bytes a sample.
    let stop = |t: &str, start: &str, name: &str, ms: f64| {
        let bytes = 4 * (ms * 2_000.0) as usize;
        fs::write(recording(&format!("{name}.sigmf-meta")), &meta).unwrap();
        fs::write(recording(&format!("{name}.sigmf-data")), &data[..bytes]).unwrap();
        let t = edit(&edit(t, start, "0 ms"), "\"loop\"", "\"stop\"");
        edit(&t, "iq/chirp_2msps", &format!("iq/{name}"))
    };
    let plan = dir.plan(&format!(
        "{head}{}{}",
        stop(two, "0.2 ms", "first", first),
        stop(three, "0.5 ms", "second", second)
    ));
    let mut serial = Pipeline::new(&plan).unwrap();
    let expected = loop {
        match serial.step(&CpuBackend::new(1)) {
            Ok(b) => assert!(b.is_some(), "the run must fail"),
            Err(e) => break e.to_string(),
        }
    };
    assert!(
        expected.contains(&format!("block {block}"))
            && expected.contains(&format!("emitter {index}")),
        "{expected}"
    );
    for threads in THREADS {
        let error = Scheduler::new(&plan, threads)
            .unwrap()
            .run(&mut Unpaced, Collect::default(), None)
            .unwrap_err();
        assert_eq!(error.to_string(), expected, "{threads} threads");
    }
}
