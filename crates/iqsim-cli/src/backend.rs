//! `--backend` and `sim backend` (contracts §23.4). With the `cuda` feature the
//! default is `auto`: every usable CUDA device, otherwise the
//! CPU backend, logged on stderr and recorded in the manifest. Without it, only `cpu`
//! (and `auto`, which is then the CPU) exist.

use std::ffi::OsString;

use iqsim_runtime::RunOptions;
use iqsim_runtime::partition::{FinalizePolicy, PartitionPolicy};

/// Why `--backend` was refused.
pub enum Refusal {
    /// A malformed option (exit status 2).
    Usage(String),
    /// The requested GPU cannot be used (exit status 1).
    Unavailable(String),
}

/// Takes the value of option `name` out of `args` (at most once).
fn take_value(
    args: &mut Vec<OsString>,
    name: &str,
    expect: &str,
) -> Result<Option<String>, Refusal> {
    let mut choice = None;
    while let Some(i) = args.iter().position(|a| a == name) {
        let value = args
            .get(i + 1)
            .and_then(|v| v.to_str())
            .ok_or_else(|| Refusal::Usage(format!("{name} needs {expect}")))?
            .to_owned();
        if choice.replace(value).is_some() {
            return Err(Refusal::Usage(format!("{name} given twice")));
        }
        args.drain(i..i + 2);
    }
    Ok(choice)
}

/// Takes `--backend <B>`, `--partition <P>` and `--finalize <F>` out of `args` and
/// sets `options.backend` (logging the devices or a fallback). Return the requested selector.
pub fn take_backend(args: &mut Vec<OsString>, options: &mut RunOptions) -> Result<String, Refusal> {
    let choice = take_value(
        args,
        "--backend",
        "auto, or a comma-separated list of cpu, cuda and cuda:N",
    )?;
    let partition: PartitionPolicy = take_value(args, "--partition", "auto, channels or split")?
        .as_deref()
        .unwrap_or("auto")
        .parse()
        .map_err(Refusal::Usage)?;
    let finalize: FinalizePolicy = take_value(args, "--finalize", "owner or host")?
        .as_deref()
        .unwrap_or("owner")
        .parse()
        .map_err(Refusal::Usage)?;
    let choice = choice.unwrap_or_else(|| "auto".into());
    options.backend = select(&choice, partition, finalize)?;
    Ok(choice)
}

#[cfg(feature = "cuda")]
pub(super) fn select(
    choice: &str,
    partition: PartitionPolicy,
    finalize: FinalizePolicy,
) -> Result<Option<iqsim_runtime::RunBackend>, Refusal> {
    let request = iqsim_render_cuda::parse_devices(choice).map_err(Refusal::Usage)?;
    if request.as_deref() == Some(&[iqsim_render_cuda::DeviceRequest::Cpu][..]) {
        return Ok(None);
    }
    let s = iqsim_render_cuda::open_devices(request.as_deref())
        .map_err(|e| Refusal::Unavailable(format!("--backend {choice}: {e}")))?;
    let fallback = s.fallback.as_ref().map(ToString::to_string);
    let gpus: Vec<&iqsim_render_cuda::DeviceInfo> = s.infos.iter().flatten().collect();
    match (&gpus[..], &fallback) {
        ([], Some(why)) => eprintln!("sim: CUDA unavailable ({why}); using the CPU backend"),
        ([], None) => {}
        _ => {
            for d in &s.devices {
                match d.desc().kind.name() {
                    "gpu" => eprintln!("sim: rendering on CUDA {}", d.desc().name),
                    _ => eprintln!("sim: rendering on the CPU backend"),
                }
            }
        }
    }
    Ok(Some(iqsim_runtime::RunBackend {
        name: if gpus.is_empty() { "cpu" } else { "cuda" }.to_owned(),
        device: match &gpus[..] {
            [one] if s.devices.len() == 1 => Some(one.describe()),
            _ => None,
        },
        devices: s.devices,
        fallback,
        partition,
        finalize,
    }))
}

#[cfg(not(feature = "cuda"))]
pub(super) fn select(
    choice: &str,
    partition: PartitionPolicy,
    finalize: FinalizePolicy,
) -> Result<Option<iqsim_runtime::RunBackend>, Refusal> {
    let _ = finalize;
    let mut cpu = false;
    for item in choice.split(',') {
        match item {
            "auto" | "cpu" if !cpu => cpu = true,
            "auto" | "cpu" => {
                return Err(Refusal::Usage(format!("backend {item:?} is listed twice")));
            }
            "cuda" => {
                return Err(Refusal::Unavailable(
                    "--backend cuda: this sim was built without the cuda feature (sim-cuda has it)"
                        .into(),
                ));
            }
            other
                if other
                    .strip_prefix("cuda:")
                    .is_some_and(|n| n.parse::<usize>().is_ok()) =>
            {
                return Err(Refusal::Unavailable(format!(
                    "--backend {other}: this sim was built without the cuda feature (sim-cuda has it)"
                )));
            }
            other => {
                return Err(Refusal::Usage(format!(
                    "unknown backend {other:?}: expected auto, or a comma-separated list of cpu, cuda and cuda:N"
                )));
            }
        }
    }
    if partition == PartitionPolicy::Split {
        eprintln!("sim: --partition split has one device to split over (the CPU)");
    }
    Ok(None)
}

/// Registers the embedded kernels with the runtime's build identity.
pub fn register_build() {
    #[cfg(feature = "uhd")]
    iqsim_runtime::register_uhd_build();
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
            "default": if devices.len() > 1 { "every CUDA device (auto)".to_owned() } else { format!("cuda:{}",devices[0].ordinal) },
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
