//! `sim bench` (contracts §24.5): render throughput of every device on synthetic dense
//! and sparse work, all-continuous satellite carriers, chips that a GPU filters itself,
//! host↔device transfer rates, the real-time margin they give at the reference and target rates, and the software sinks' delivery
//! ([`iqsim_io::bench`]). Wall-clock measurements: never part of a run, a manifest or
//! a hash.
//!
//! Path-samples are block samples × paths (a sparse figure is dense-equivalent). A
//! device's margin at rate R with P paths is `1 − R·P / measured`: 0.25 means a quarter
//! of the device is idle, negative means it cannot keep up. A transfer's margin is
//! `1 − needed / measured` for a partition's raw sums (16 B/sample, D2H) and the
//! sums uploaded for finalization (16 B/sample, H2D).

use std::sync::Arc;
use std::time::Instant;

use iqsim_render::device::{DeviceKind, RenderDevice};
use iqsim_render::synthetic::{Workload, work_list};
use serde_json::{Value, json};

/// What to measure.
#[derive(Clone, Debug)]
pub struct BenchConfig {
    /// Block length in samples (default 100 000: 1 ms at the 100 MS/s target).
    pub block_len: u64,
    /// Paths per dense block.
    pub dense_paths: usize,
    /// Paths per sparse block.
    pub sparse_paths: usize,
    /// Timed renders per device and workload (after one untimed warm-up).
    pub repeats: u32,
    /// Rates the margins are given at, with their labels (reference and target).
    pub rates: Vec<(String, u64)>,
}

impl Default for BenchConfig {
    fn default() -> Self {
        Self {
            block_len: 100_000,
            dense_paths: 64,
            sparse_paths: 512,
            repeats: 10,
            rates: vec![
                ("reference".into(), 10_000_000),
                ("target".into(), 100_000_000),
            ],
        }
    }
}

/// One device and workload.
#[derive(Clone, Debug)]
pub struct RenderResult {
    /// `dense`, `sparse`, `satellite` or, on GPUs, `chips`.
    pub workload: &'static str,
    /// Paths per block.
    pub paths: usize,
    /// Path-samples per second, rendering into device-resident sums.
    pub path_samples_per_s: f64,
    /// Path-samples per second including the copy of the sums to the host.
    pub path_samples_per_s_with_download: f64,
}

/// Host↔device copy rates of a block of raw sums.
#[derive(Clone, Copy, Debug)]
pub struct TransferResult {
    /// Bytes per copy (16 × block length).
    pub bytes: u64,
    /// Host to device, bytes/s.
    pub h2d_bytes_per_s: f64,
    /// Device to host, bytes/s.
    pub d2h_bytes_per_s: f64,
}

/// Everything measured on one device.
#[derive(Clone, Debug)]
pub struct DeviceBenchResult {
    /// Device id (`cpu`, `cuda:0`, …).
    pub id: String,
    /// `cpu` or `gpu`.
    pub kind: &'static str,
    /// Human-readable name.
    pub name: String,
    /// Reported memory in bytes, when known.
    pub memory_bytes: Option<u64>,
    /// Dense and sparse throughput.
    pub render: Vec<RenderResult>,
    /// Copy rates (GPUs only).
    pub transfer: Option<TransferResult>,
}

fn seconds(start: Instant) -> f64 {
    start.elapsed().as_secs_f64().max(1e-9)
}

/// Measures one device against the golden CPU backend.
pub fn bench_device(
    device: &dyn RenderDevice,
    config: &BenchConfig,
) -> Result<DeviceBenchResult, String> {
    Ok(measure(&[device], config)?.remove(0))
}

fn measure(
    devices: &[&dyn RenderDevice],
    config: &BenchConfig,
) -> Result<Vec<DeviceBenchResult>, String> {
    if !(16..=iqsim_core::MAX_BLOCK_LEN).contains(&config.block_len)
        || config.repeats == 0
        || config.dense_paths == 0
        || config.sparse_paths == 0
        || config.sparse_paths > u32::MAX as usize / 4
        || config.dense_paths > u32::MAX as usize
        || config.dense_paths as u64 * (config.block_len + 8) > u64::from(u32::MAX)
        || config.rates.iter().any(|(_, r)| *r == 0)
    {
        return Err("invalid benchmark dimensions, repeat count or rate".into());
    }
    let mut results: Vec<_> = devices
        .iter()
        .map(|d| {
            let desc = d.desc();
            DeviceBenchResult {
                id: desc.id.clone(),
                kind: desc.kind.name(),
                name: desc.name.clone(),
                memory_bytes: desc.memory_bytes,
                render: Vec::new(),
                transfer: None,
            }
        })
        .collect();
    let cpu = cpu_device(1);
    for (kind, paths) in [
        (Workload::Dense, config.dense_paths),
        (Workload::Sparse, config.sparse_paths),
        (Workload::Satellite, config.dense_paths),
        (Workload::Chips, config.dense_paths),
    ] {
        // The CPU filters chips on its workers instead (contracts §5.6), so only GPUs
        // render windows that hold them.
        let renders =
            |d: &dyn RenderDevice| kind != Workload::Chips || d.desc().kind == DeviceKind::Gpu;
        if !devices.iter().any(|d| renders(*d)) {
            continue;
        }
        let work = work_list(kind, config.block_len, paths, 21);
        let reference = cpu.render_raw(&work).map_err(|e| e.to_string())?;
        for (&device, result) in devices
            .iter()
            .zip(&mut results)
            .filter(|(d, _)| renders(**d))
        {
            let desc = device.desc();
            let fail = |e: iqsim_render::RenderError| format!("{}: {e}", desc.id);
            let resident = device
                .render_resident(&work)
                .map_err(fail)?
                .download()
                .map_err(fail)?;
            if resident != reference || device.render_raw(&work).map_err(fail)? != reference {
                return Err(format!(
                    "{}: {} sums differ from CPU reference",
                    desc.id,
                    kind.name()
                ));
            }
            drop(resident);
            let repeats = config.repeats;
            let start = Instant::now();
            for _ in 0..repeats {
                let sums = device.render_resident(&work).map_err(fail)?;
                drop(sums);
            }
            let resident = seconds(start);
            let start = Instant::now();
            for _ in 0..repeats {
                drop(device.render_raw(&work).map_err(fail)?);
            }
            let with_download = seconds(start);
            let path_samples = work.len as f64 * paths as f64 * f64::from(repeats);
            result.render.push(RenderResult {
                workload: kind.name(),
                paths,
                path_samples_per_s: path_samples / resident,
                path_samples_per_s_with_download: path_samples / with_download,
            });
        }
    }
    for (&device, result) in devices.iter().zip(&mut results) {
        let desc = device.desc();
        if desc.kind != DeviceKind::Gpu {
            continue;
        }
        let fail = |e: iqsim_render::RenderError| format!("{}: {e}", desc.id);
        let acc: Vec<i64> = (0..2 * config.block_len as i64).collect();
        let bytes = 16 * config.block_len;
        let repeats = config.repeats;
        let mut back = vec![0; acc.len()];
        let mut resident = device.upload(vec![0; acc.len()]).map_err(fail)?;
        resident.copy_to_host(&mut back).map_err(fail)?;
        let start = Instant::now();
        for _ in 0..repeats {
            resident.copy_from_host(&acc).map_err(fail)?;
        }
        let h2d = seconds(start);
        let start = Instant::now();
        for _ in 0..repeats {
            resident.copy_to_host(&mut back).map_err(fail)?;
        }
        let d2h = seconds(start);
        if back != acc {
            return Err(format!("{}: sums changed in a round trip", desc.id));
        }
        let total = bytes as f64 * f64::from(repeats);
        result.transfer = Some(TransferResult {
            bytes,
            h2d_bytes_per_s: total / h2d,
            d2h_bytes_per_s: total / d2h,
        });
    }
    Ok(results)
}

/// `1 − needed / capacity`.
pub fn margin(needed: f64, capacity: f64) -> f64 {
    if capacity > 0.0 {
        1.0 - needed / capacity
    } else {
        f64::NEG_INFINITY
    }
}

/// The JSON of one device, with its margins at every configured rate.
pub fn device_json(r: &DeviceBenchResult, config: &BenchConfig) -> Value {
    let margins: Vec<Value> = config
        .rates
        .iter()
        .map(|(label, rate)| {
            let rate = *rate as f64;
            let render: Vec<Value> = r
                .render
                .iter()
                .map(|w| {
                    json!({
                        "workload": w.workload,
                        "paths": w.paths,
                        "needed_path_samples_per_s": rate * w.paths as f64,
                        "margin": margin(rate * w.paths as f64, w.path_samples_per_s),
                        "max_paths": (w.path_samples_per_s / rate).floor(),
                    })
                })
                .collect();
            let transfer = r.transfer.map(|t| {
                json!({
                    "partition_d2h_bytes_per_s": 16.0 * rate,
                    "partition_d2h_margin": margin(16.0 * rate, t.d2h_bytes_per_s),
                    "finalize_h2d_bytes_per_s": 16.0 * rate,
                    "finalize_h2d_margin": margin(16.0 * rate, t.h2d_bytes_per_s),
                    "max_finalize_channels": (t.h2d_bytes_per_s / (16.0 * rate)).floor(),
                    "max_partition_channels": (t.d2h_bytes_per_s / (16.0 * rate)).floor(),
                })
            });
            json!({ "label": label, "rate_sps": rate as u64, "render": render, "transfer": transfer })
        })
        .collect();
    json!({
        "id": r.id,
        "kind": r.kind,
        "name": r.name,
        "memory_bytes": r.memory_bytes,
        "render": r.render.iter().map(|w| json!({
            "workload": w.workload,
            "paths": w.paths,
            "path_samples_per_s": w.path_samples_per_s,
            "path_samples_per_s_with_download": w.path_samples_per_s_with_download,
        })).collect::<Vec<_>>(),
        "transfer": r.transfer.map(|t| json!({
            "bytes": t.bytes,
            "h2d_bytes_per_s": t.h2d_bytes_per_s,
            "d2h_bytes_per_s": t.d2h_bytes_per_s,
        })),
        "margins": margins,
    })
}

/// Benchmarks every device in turn (one at a time, so they do not share the host).
pub fn bench_devices(
    devices: &[Arc<dyn RenderDevice>],
    config: &BenchConfig,
) -> Result<Vec<DeviceBenchResult>, String> {
    measure(&devices.iter().map(Arc::as_ref).collect::<Vec<_>>(), config)
}

/// The CPU backend on `threads` workers, as a device (`sim bench` always measures it).
pub fn cpu_device(threads: usize) -> Arc<dyn RenderDevice> {
    Arc::new(iqsim_render::device::CpuDevice::new(
        iqsim_render::CpuBackend::new(threads.max(1)),
    ))
}

/// A text summary of device results.
pub fn summary(results: &[DeviceBenchResult], config: &BenchConfig) -> String {
    let mut out = String::new();
    for r in results {
        out.push_str(&format!("{} ({}):\n", r.id, r.name));
        for w in &r.render {
            out.push_str(&format!(
                "  {:6} {:4} paths: {:.3e} path-samples/s ({:.3e} with download)",
                w.workload, w.paths, w.path_samples_per_s, w.path_samples_per_s_with_download
            ));
            for (label, rate) in &config.rates {
                out.push_str(&format!(
                    "; {label} margin {:+.0}%",
                    100.0 * margin(*rate as f64 * w.paths as f64, w.path_samples_per_s)
                ));
            }
            out.push('\n');
        }
        if let Some(t) = r.transfer {
            out.push_str(&format!(
                "  transfer {} B: H2D {:.2} GB/s, D2H {:.2} GB/s\n",
                t.bytes,
                t.h2d_bytes_per_s / 1e9,
                t.d2h_bytes_per_s / 1e9
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use iqsim_render::CpuBackend;
    use iqsim_render::device::CpuDevice;

    #[test]
    fn dimensions_checked_before_workload_generation() {
        for block_len in [0, iqsim_core::MAX_BLOCK_LEN + 1, u64::MAX] {
            assert!(
                bench_devices(
                    &[],
                    &BenchConfig {
                        block_len,
                        ..Default::default()
                    }
                )
                .is_err()
            );
        }
    }

    #[test]
    fn a_cpu_device_reports_all_workloads_and_margins() {
        let config = BenchConfig {
            block_len: 2000,
            dense_paths: 4,
            sparse_paths: 16,
            repeats: 2,
            ..BenchConfig::default()
        };
        let r = bench_device(&CpuDevice::new(CpuBackend::new(2)), &config).unwrap();
        assert_eq!(r.kind, "cpu");
        assert!(r.transfer.is_none());
        assert_eq!(r.render.len(), 3);
        assert_eq!(r.render[2].workload, "satellite");
        assert!(r.render.iter().all(|w| w.path_samples_per_s > 0.0));
        let j = device_json(&r, &config);
        assert_eq!(j["margins"].as_array().unwrap().len(), 2);
        assert_eq!(j["margins"][1]["rate_sps"], 100_000_000);
        assert!(j["margins"][0]["render"][0]["margin"].is_number());
        assert!(summary(&[r], &config).contains("dense"));
        assert_eq!(margin(50.0, 100.0), 0.5);
        assert!(margin(1.0, 0.0) < -1e300);
    }
}
