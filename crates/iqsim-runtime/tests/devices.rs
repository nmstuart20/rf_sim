#![forbid(unsafe_code)]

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

#[path = "devices/propagation.rs"]
mod propagation;

fn scratch(tag: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("iqsim-devices-{tag}-{}", std::process::id()));
    fs::create_dir(&d).unwrap();
    d
}

const SCENARIO: &str = include_str!("devices.toml");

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
    zero_resident: bool,
}

impl FakeGpu {
    fn device(n: usize, memory_bytes: u64) -> Arc<dyn RenderDevice> {
        Arc::new(Self {
            inner: CpuDevice::new(CpuBackend::new(1)),
            zero_resident: false,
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
        if self.zero_resident {
            return self.inner.upload(vec![0; 2 * work.len as usize]);
        }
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
        .replace("duration = \"11.5 ms\"", "duration = \"2 ms\"")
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
    let preflight = iqsim_runtime::check_realtime_budget(
        &file,
        &with(PartitionPolicy::Split, FinalizePolicy::Host),
    )
    .unwrap_err();
    assert!(preflight.to_string().contains("root"));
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
    assert!(
        !dir.join("split").exists(),
        "refused before creating the output"
    );

    // Offline the overload is a warning: the run renders and matches the plain CPU.
    let offline = dir.join("offline.toml");
    fs::write(&offline, fast_scenario(false)).unwrap();
    let plain = run_offline(&offline, &dir.join("plain"), RunOptions::with_threads(2)).unwrap();
    let prepared = iqsim_runtime::prepare_run(
        &offline,
        with(PartitionPolicy::Split, FinalizePolicy::Host),
        false,
    )
    .unwrap();
    let warnings = prepared.budget_warnings();
    assert!(
        warnings.contains("root") && warnings.contains("1.33"),
        "{warnings}"
    );
    let split = prepared.record(&dir.join("split-offline"), None).unwrap();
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
/// leaves 11.9 MiB after the 256 MiB reserve and 15 % headroom, less than the concurrent render
/// and receiver scratch buffers alone.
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
    assert!(matches!(
        iqsim_runtime::check_realtime_budget(&file, &options),
        Err(RunError::Budget(_))
    ));
    let err = run_offline(&file, &dir.join("out"), options).unwrap_err();
    assert!(matches!(err, RunError::Budget(_)), "{err}");
    assert!(err.to_string().contains("cuda:0 reports 270 MiB"), "{err}");
    assert!(
        !dir.join("out").exists(),
        "refused before creating the output"
    );
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn benchmark_rejects_zero_sums() {
    let bad = FakeGpu {
        zero_resident: true,
        inner: CpuDevice::new(CpuBackend::new(1)),
        desc: FakeGpu::device(0, 4 << 30).desc().clone(),
    };
    let config = iqsim_runtime::bench::BenchConfig {
        block_len: 64,
        repeats: 1,
        ..Default::default()
    };
    let err = iqsim_runtime::bench::bench_device(&bad, &config).unwrap_err();
    assert!(err.contains("CPU reference"), "{err}");
}

#[test]
fn pulse_duty_handles_maximum_width() {
    // The scenario resolver reserves trajectory time after a pulse and would
    // reject this horizon before the planner sees it. Exercise the planner directly.
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/devices.toml");
    let mut plan =
        iqsim_runtime::RunPlan::new(iqsim_runtime::load_scenario(&path).unwrap().resolved).unwrap();
    plan.resolved
        .emitters
        .iter_mut()
        .find_map(|e| e.pulse.as_mut())
        .unwrap()
        .width_ps = i64::MAX;
    assert_eq!(iqsim_runtime::partition::stream_loads(&plan)[0], 6e7);
}
