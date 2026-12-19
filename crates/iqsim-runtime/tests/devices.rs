//! Multi-device runs through the real pipeline (contracts §24.6): a scenario rendered
//! with every stream split over several CPU devices (raw partition sums, exact host
//! reduction, one finalization) produces the outputs and manifest hash of the plain
//! CPU run. The receiver channel enables noise, an LO offset, IQ imbalance,
//! decimation, AGC and a clipping ADC; an antenna port covers the other tap; the run
//! has many blocks. The GPU form is in `iqsim-cli/tests/backend.rs`.

use std::fs;
use std::path::PathBuf;
use std::sync::Arc;

use iqsim_core::{ClockMap, SampleIndex};
use iqsim_receiver::{ChannelOutput, OutputFormat, ReceiverChannelState, Samples};
use iqsim_render::device::{
    CpuDevice, DeviceDesc, DeviceKind, FinalizeError, RenderDevice, ResidentSums,
};
use iqsim_render::{CpuBackend, RenderError};
use iqsim_runtime::partition::{FinalizePolicy, PartitionPolicy};
use iqsim_runtime::{RunBackend, RunError, RunOptions, replay, run_offline, run_realtime};
use iqsim_worklist::BlockWorkList;

fn scratch(tag: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("iqsim-devices-{tag}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&d);
    fs::create_dir_all(&d).unwrap();
    d
}

const SCENARIO: &str = r#"
schema_version = 1
epoch = 2026-01-01T00:00:00Z
seed = 21
run_mode = "offline"

[metadata]
name = "devices"

[render]
duration = "12 ms"
block = "1 ms"

[[platforms]]
name = "beacon"
position = { lat = "38°55'00.0\"N", lon = "77°02'11.5\"W", alt = "10 m AGL" }

[[platforms]]
name = "site"
position = { mgrs = "18SUJ2337106519", alt = "25 m MSL" }
mounts = [{ name = "mast", antenna = "isotropic" }]

[[emitters]]
name = "cw_a"
platform = "beacon"
frequency = "1090 MHz"
power = "40 dBm"
behavior = "always_on"
waveform = "cw"

[[emitters]]
name = "cw_b"
platform = "beacon"
frequency = "1091.3 MHz"
power = "37 dBm"
behavior = "always_on"
waveform = "cw"

[[emitters]]
name = "cw_c"
platform = "beacon"
frequency = "1088.2 MHz"
power = "35 dBm"
behavior = "always_on"
waveform = "cw"

[[emitters]]
name = "pulser"
platform = "beacon"
frequency = "1089.5 MHz"
power = "45 dBm"
behavior = "periodic"
waveform = "pulse"
pulse = { width = "1 us", rise = "50 ns", fall = "50 ns" }
periodic = { interval = "0.7 ms", start = "0.1 ms" }

[[receivers]]
name = "rx"
platform = "site"
mount = "mast"

[[receivers.channels]]
name = "ch0"
center_frequency = "1090 MHz"
sample_rate = "10 MS/s"
bandwidth = "8 MHz"
front_end = { gain = "30 dB", noise_figure = "5 dB" }
lo = { model = "fixed_offset", offset = "1.5 kHz" }
iq = { gain_imbalance = "0.5 dB", phase_skew = "2 deg", dc_i = 0.01 }
decimation = { factor = 2 }
agc = { target = "-6 dB" }
adc = { full_scale = "-62 dBm", bits = 10 }
sinks = ["recording"]

[[receivers.channels]]
name = "ch1"
center_frequency = "1090 MHz"
sample_rate = "10 MS/s"
bandwidth = "8 MHz"
front_end = { gain = "30 dB", noise_figure = "5 dB" }
adc = { full_scale = "-50 dBm", bits = 12 }
sinks = ["recording"]

[[antenna_ports]]
name = "port"
platform = "site"
mount = "mast"
center_frequency = "1090 MHz"
sample_rate = "10 MS/s"
bandwidth = "8 MHz"
full_scale = "-20 dBm"
sinks = ["recording"]

[[sinks]]
name = "recording"
kind = "sigmf"
"#;

fn cpu_devices(n: usize) -> Vec<Arc<dyn RenderDevice>> {
    (0..n)
        .map(|i| -> Arc<dyn RenderDevice> {
            Arc::new(CpuDevice::with_id(
                CpuBackend::new(1).with_chunk_len(64 + 37 * i as u64),
                &format!("cpu:{i}"),
            ))
        })
        .collect()
}

fn options(devices: Vec<Arc<dyn RenderDevice>>, partition: PartitionPolicy) -> RunOptions {
    RunOptions {
        backend: Some(RunBackend {
            devices,
            name: "cpu".into(),
            device: None,
            fallback: None,
            partition,
            finalize: FinalizePolicy::Owner,
        }),
        ..RunOptions::with_threads(3)
    }
}

#[test]
fn split_devices_reproduce_the_plain_run() {
    let dir = scratch("split");
    let file = dir.join("scenario.toml");
    fs::write(&file, SCENARIO).unwrap();
    let plain = run_offline(&file, &dir.join("plain"), RunOptions::with_threads(2)).unwrap();
    for (tag, n, policy) in [
        ("split3", 3, PartitionPolicy::Split),
        ("split2", 2, PartitionPolicy::Split),
        ("channels", 3, PartitionPolicy::Channels),
    ] {
        let m = run_offline(&file, &dir.join(tag), options(cpu_devices(n), policy)).unwrap();
        assert_eq!(m.outputs.len(), plain.outputs.len());
        for (a, b) in m.outputs.iter().zip(&plain.outputs) {
            assert_eq!(a.sha256, b.sha256, "{tag}: {} differs", a.stream_id);
        }
        assert_eq!(m.truth.sha256, plain.truth.sha256, "{tag}: truth differs");
        assert_eq!(
            m.deterministic_sha256(),
            plain.deterministic_sha256(),
            "{tag}"
        );
        // The manifest records the devices and every stream's assignment.
        assert_eq!(m.backend.devices.len(), n);
        assert_eq!(m.backend.assignments.len(), 3);
        if policy == PartitionPolicy::Split {
            assert!(m.backend.assignments.iter().all(|a| a.parts.len() == n));
            assert!(m.backend.assignments.iter().all(|a| a.finalizer == "host"));
        } else {
            assert!(m.backend.assignments.iter().all(|a| a.parts.len() == 1));
        }
        // A split run replays on the plain CPU backend.
        replay(
            &dir.join(tag).join("run/manifest.json"),
            RunOptions::with_threads(2),
        )
        .unwrap();
    }
    // The ADC path clipped, so a duplicated gain or early conversion would show.
    let clipped: u64 = plain.outputs.iter().map(|o| o.adc_clipped_components).sum();
    assert!(clipped > 0, "the ADC did not clip");
    let _ = fs::remove_dir_all(&dir);
}

/// A CPU device that reports itself as a GPU (`cuda:N`, 4 GiB): drives the planner,
/// memory plan and resource graph exactly as a GPU would, without one.
struct FakeGpu {
    inner: CpuDevice,
    desc: DeviceDesc,
}

impl FakeGpu {
    fn device(n: usize, memory_bytes: u64) -> Arc<dyn RenderDevice> {
        Arc::new(Self {
            inner: CpuDevice::new(CpuBackend::new(1)),
            desc: DeviceDesc {
                id: format!("cuda:{n}"),
                kind: DeviceKind::Gpu,
                physical: format!("cuda:{n}"),
                name: format!("fake GPU {n}"),
                memory_bytes: Some(memory_bytes),
            },
        })
    }
}

impl RenderDevice for FakeGpu {
    fn desc(&self) -> &DeviceDesc {
        &self.desc
    }
    fn render_resident(&self, work: &BlockWorkList) -> Result<Box<dyn ResidentSums>, RenderError> {
        self.inner.render_resident(work)
    }
    fn upload(&self, acc: Vec<i64>) -> Result<Box<dyn ResidentSums>, RenderError> {
        self.inner.upload(acc)
    }
    fn finalize_port(
        &self,
        sums: &dyn ResidentSums,
        take: usize,
        format: OutputFormat,
    ) -> Result<Samples, FinalizeError> {
        self.inner.finalize_port(sums, take, format)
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
        self.inner
            .finalize_receiver(sums, take, state, block, first, clock)
    }
}

/// Two GPUs behind one PCIe root, 100 MS/s, every stream split: 2 × 3 streams of raw
/// sums (1.6 GB/s each) cross the root.
const TOPOLOGY: &str = r#"
[[resources]]
name = "root"
kind = "pcie"
capacity = "8 GB/s"

[[resources]]
name = "g0"
kind = "pcie"
capacity = "16 GB/s"
via = "root"

[[resources]]
name = "g1"
kind = "pcie"
capacity = "16 GB/s"
via = "root"

[[devices]]
name = "cuda:0"
resources = ["g0"]

[[devices]]
name = "cuda:1"
resources = ["g1"]
"#;

fn fast_scenario(realtime: bool) -> String {
    SCENARIO
        .replace("10 MS/s", "100 MS/s")
        .replace("8 MHz", "80 MHz")
        .replace("duration = \"12 ms\"", "duration = \"2 ms\"")
        .replace(
            "run_mode = \"offline\"",
            if realtime {
                "run_mode = \"realtime\""
            } else {
                "run_mode = \"offline\""
            },
        )
        + TOPOLOGY
}

/// Plan "Output/resource budget" (prompt 21): a known real-time aggregate overload
/// on a shared PCIe root is refused before rendering; the same scenario offline runs,
/// and a run whose whole channels stay on their GPUs fits.
#[test]
fn a_realtime_overload_on_a_shared_root_is_refused() {
    let dir = scratch("overload");
    let file = dir.join("scenario.toml");
    fs::write(&file, fast_scenario(true)).unwrap();
    let gpus = || vec![FakeGpu::device(0, 4 << 30), FakeGpu::device(1, 4 << 30)];
    let with = |partition, finalize| RunOptions {
        backend: Some(RunBackend {
            devices: gpus(),
            name: "cuda".into(),
            device: None,
            fallback: None,
            partition,
            finalize,
        }),
        ..RunOptions::with_threads(2)
    };
    // 3 streams × 2 GPUs × 12.8 Gb/s = 76.8 Gb/s back through a 64 Gb/s root.
    let err = run_realtime(
        &file,
        &dir.join("split"),
        with(PartitionPolicy::Split, FinalizePolicy::Host),
    )
    .unwrap_err();
    let text = err.to_string();
    assert!(matches!(err, RunError::Budget(_)), "{text}");
    assert!(text.contains("\"root\""), "{text}");
    assert!(text.contains("partition"), "{text}");
    assert!(!dir.join("split").exists(), "refused before creating the output");

    // Offline the overload is a warning: the run renders and matches the plain CPU.
    let offline = dir.join("offline.toml");
    fs::write(&offline, fast_scenario(false)).unwrap();
    let plain = run_offline(&offline, &dir.join("plain"), RunOptions::with_threads(2)).unwrap();
    let split = run_offline(
        &offline,
        &dir.join("split-offline"),
        with(PartitionPolicy::Split, FinalizePolicy::Host),
    )
    .unwrap();
    assert_eq!(split.deterministic_sha256(), plain.deterministic_sha256());
    assert_eq!(split.backend.devices.len(), 2);
    // Host finalization keeps no sums resident on a GPU: the window is not bounded.
    assert_eq!(split.backend.max_inflight_blocks, None);

    // Whole channels finalized on their GPUs move only output (plus LO phases): fits.
    let owner = run_offline(
        &offline,
        &dir.join("owner"),
        with(PartitionPolicy::Channels, FinalizePolicy::Owner),
    )
    .unwrap();
    assert_eq!(owner.deterministic_sha256(), plain.deterministic_sha256());
    assert!(owner.backend.assignments.iter().all(|a| a.parts.len() == 1));
    // Memory: the plan was sized from the reported 4 GiB and bounded the window
    // (resident sums of owner-finalized channels per block in flight).
    assert!(owner.backend.max_inflight_blocks.is_some_and(|n| n >= 2));
    assert!(
        owner
            .backend
            .assignments
            .iter()
            .all(|a| a.finalizer.starts_with("cuda:"))
    );
    let _ = fs::remove_dir_all(&dir);
}

/// A device whose reported memory cannot hold two blocks in flight is refused: 270 MiB
/// leaves 11.9 MiB after the 256 MiB reserve and 15 % headroom, less than two render
/// calls on 100 000-sample blocks need (12.8 MB).
#[test]
fn a_device_too_small_for_two_blocks_is_refused() {
    let dir = scratch("memory");
    let file = dir.join("scenario.toml");
    fs::write(&file, fast_scenario(false)).unwrap();
    let options = RunOptions {
        backend: Some(RunBackend {
            devices: vec![FakeGpu::device(0, 270 << 20)],
            name: "cuda".into(),
            device: None,
            fallback: None,
            partition: PartitionPolicy::Auto,
            finalize: FinalizePolicy::Owner,
        }),
        ..RunOptions::with_threads(2)
    };
    let err = run_offline(&file, &dir.join("out"), options).unwrap_err();
    assert!(matches!(err, RunError::Budget(_)), "{err}");
    assert!(err.to_string().contains("cuda:0 reports 270 MiB"), "{err}");
    assert!(!dir.join("out").exists(), "refused before creating the output");
    let _ = fs::remove_dir_all(&dir);
}
