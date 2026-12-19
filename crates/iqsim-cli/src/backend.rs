//! `--backend` and `sim backend` (contracts §23.4). With the `cuda` feature the
//! default is `auto`: CUDA device 0 when a driver and device are found, otherwise the
//! CPU backend, logged on stderr and recorded in the manifest. Without it, only `cpu`
//! (and `auto`, which is then the CPU) exist.

use std::ffi::OsString;

use iqsim_runtime::RunOptions;

/// Why `--backend` was refused.
pub enum Refusal {
    /// A malformed option (exit status 2).
    Usage(String),
    /// The requested GPU cannot be used (exit status 1).
    Unavailable(String),
}

/// Takes `--backend <B>` out of `args` and sets `options.backend` (logging a fallback).
pub fn take_backend(args: &mut Vec<OsString>, options: &mut RunOptions) -> Result<(), Refusal> {
    let mut choice = None;
    while let Some(i) = args.iter().position(|a| a == "--backend") {
        let value = args
            .get(i + 1)
            .and_then(|v| v.to_str())
            .ok_or_else(|| Refusal::Usage("--backend needs auto, cpu, cuda or cuda:N".into()))?
            .to_owned();
        if choice.replace(value).is_some() {
            return Err(Refusal::Usage("--backend given twice".into()));
        }
        args.drain(i..i + 2);
    }
    options.backend = select(choice.as_deref().unwrap_or("auto"))?;
    Ok(())
}

#[cfg(feature = "cuda")]
fn select(choice: &str) -> Result<Option<iqsim_runtime::RunBackend>, Refusal> {
    use iqsim_render_cuda::BackendRequest;
    let request: BackendRequest = choice.parse().map_err(Refusal::Usage)?;
    if request == BackendRequest::Cpu {
        return Ok(None);
    }
    let s = iqsim_render_cuda::select(request)
        .map_err(|e| Refusal::Unavailable(format!("--backend {choice}: {e}")))?;
    let fallback = s.fallback.as_ref().map(ToString::to_string);
    match (&s.device, &fallback) {
        (Some(d), _) => eprintln!("sim: rendering on CUDA {}", d.describe()),
        (None, Some(why)) => eprintln!("sim: CUDA unavailable ({why}); using the CPU backend"),
        (None, None) => {}
    }
    Ok(Some(iqsim_runtime::RunBackend {
        backend: s.backend,
        name: s.name.to_owned(),
        device: s
            .device
            .as_ref()
            .map(iqsim_render_cuda::DeviceInfo::describe),
        fallback,
    }))
}

#[cfg(not(feature = "cuda"))]
fn select(choice: &str) -> Result<Option<iqsim_runtime::RunBackend>, Refusal> {
    match choice {
        "auto" | "cpu" => Ok(None),
        "cuda" => Err(Refusal::Unavailable(
            "--backend cuda: this sim was built without the cuda feature (sim-cuda has it)".into(),
        )),
        other
            if other
                .strip_prefix("cuda:")
                .is_some_and(|n| n.parse::<usize>().is_ok()) =>
        {
            Err(Refusal::Unavailable(format!(
                "--backend {other}: this sim was built without the cuda feature (sim-cuda has it)"
            )))
        }
        other => Err(Refusal::Usage(format!(
            "unknown backend {other:?}: expected auto, cpu, cuda or cuda:N"
        ))),
    }
}

/// Registers the embedded kernels with the runtime's build identity.
pub fn register_build() {
    #[cfg(feature = "cuda")]
    if let Some(info) = iqsim_render_cuda::build_info() {
        let record = iqsim_contracts::CudaBuildRecord {
            toolkit: info.toolkit.to_owned(),
            fatbin_sha256: info.fatbin_sha256.to_owned(),
            architectures: info.architectures.iter().map(|a| (*a).to_owned()).collect(),
        };
        // Only this call registers, so it cannot conflict.
        let _ = iqsim_runtime::register_cuda_build(record);
    }
}

/// `sim backend [--json]`: the build's CUDA support and the devices found.
pub fn info(args: &[OsString]) -> Result<String, String> {
    let json = match args {
        [] => false,
        [a] if a == "--json" => true,
        _ => return Err("backend: takes only --json".into()),
    };
    let report = report();
    Ok(if json {
        serde_json::to_string_pretty(&report).unwrap_or_default()
    } else {
        text(&report)
    })
}

fn text(r: &serde_json::Value) -> String {
    let mut out = String::new();
    match r.get("cuda_build") {
        Some(serde_json::Value::Null) | None => {
            out.push_str("built without the cuda feature: CPU backend only\n");
        }
        Some(b) => {
            out.push_str(&format!(
                "cuda build: {} (fatbin sha256 {}, architectures {})\n",
                b["toolkit"].as_str().unwrap_or(""),
                b["fatbin_sha256"].as_str().unwrap_or(""),
                b["architectures"]
                    .as_array()
                    .map(|a| a
                        .iter()
                        .filter_map(|x| x.as_str())
                        .collect::<Vec<_>>()
                        .join(", "))
                    .unwrap_or_default()
            ));
            match r.get("unavailable").and_then(|v| v.as_str()) {
                Some(why) => out.push_str(&format!("no CUDA device usable: {why}\n")),
                None => {
                    for d in r["devices"].as_array().into_iter().flatten() {
                        out.push_str(&format!(
                            "device {}\n",
                            d["describe"].as_str().unwrap_or("")
                        ));
                    }
                }
            }
        }
    }
    out.push_str(&format!(
        "default backend: {}",
        r["default"].as_str().unwrap_or("cpu")
    ));
    out
}

#[cfg(feature = "cuda")]
fn report() -> serde_json::Value {
    use serde_json::json;
    let build = iqsim_render_cuda::build_info().map(|b| {
        json!({
            "toolkit": b.toolkit,
            "fatbin_sha256": b.fatbin_sha256,
            "nvcc_flags": b.nvcc_flags,
            "architectures": b.architectures,
            "min_driver_cuda": format!(
                "{}.{}",
                iqsim_render_cuda::MIN_DRIVER_VERSION / 1000,
                iqsim_render_cuda::MIN_DRIVER_VERSION % 1000 / 10
            ),
        })
    });
    match iqsim_render_cuda::probe() {
        Ok(devices) if !devices.is_empty() => json!({
            "cuda_build": build,
            "devices": devices.iter().map(|d| json!({
                "ordinal": d.ordinal,
                "name": d.name,
                "compute_capability": format!("{}.{}", d.compute_capability.0, d.compute_capability.1),
                "total_memory_bytes": d.total_memory_bytes,
                "driver_cuda": format!("{}.{}", d.driver_version / 1000, d.driver_version % 1000 / 10),
                "machine_code": d.has_machine_code(),
                "describe": d.describe(),
            })).collect::<Vec<_>>(),
            "default": "cuda:0",
        }),
        Ok(_) => json!({
            "cuda_build": build,
            "devices": [],
            "unavailable": "no CUDA device present",
            "default": "cpu (fallback)",
        }),
        Err(e) => json!({
            "cuda_build": build,
            "devices": [],
            "unavailable": e.to_string(),
            "default": "cpu (fallback)",
        }),
    }
}

#[cfg(not(feature = "cuda"))]
fn report() -> serde_json::Value {
    serde_json::json!({ "cuda_build": null, "devices": [], "default": "cpu" })
}
