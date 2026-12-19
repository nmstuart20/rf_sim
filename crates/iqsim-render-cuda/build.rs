//! Builds the CUDA kernels into one fatbin when the `cuda` feature is on (contracts §23).
//!
//! `nvcc` compiles `src/kernels/iqsim.cu` for sm_75 and sm_86 (machine code for both,
//! plus compute_86 PTX so newer GPUs can JIT it) with the determinism flags of
//! contracts §1.4: `--fmad=false -ftz=false -prec-div=true -prec-sqrt=true`, never
//! `--use_fast_math`. The fatbin goes to `$OUT_DIR/iqsim.fatbin` and is embedded with
//! `include_bytes!`. The build also records the nvcc release line and the fatbin's
//! SHA-256 for the run manifest.
//!
//! nvcc is found at `$NVCC`, then `$CUDA_HOME/bin/nvcc` (or `$CUDA_PATH`), then
//! `/usr/local/cuda/bin/nvcc`, then on `PATH`. If none runs, the build fails with a
//! message saying what to install. Without the feature this script does nothing, so
//! the default build needs no CUDA toolkit. It never touches the network.

use std::env;
use std::path::{Path, PathBuf};
use std::process::Command;

use sha2::{Digest, Sha256};

/// nvcc flags. Changing any of them can change output bits (contracts §1.4).
const NVCC_FLAGS: &[&str] = &[
    "--fatbin",
    "-O3",
    "--fmad=false",
    "-ftz=false",
    "-prec-div=true",
    "-prec-sqrt=true",
    "-std=c++17",
    "-Werror",
    "all-warnings",
    "-gencode",
    "arch=compute_75,code=sm_75",
    "-gencode",
    "arch=compute_86,code=sm_86",
    "-gencode",
    "arch=compute_86,code=compute_86",
];

fn candidates() -> Vec<PathBuf> {
    let mut out = Vec::new();
    if let Some(p) = env::var_os("NVCC") {
        out.push(PathBuf::from(p));
    }
    for var in ["CUDA_HOME", "CUDA_PATH"] {
        if let Some(home) = env::var_os(var) {
            out.push(Path::new(&home).join("bin").join("nvcc"));
        }
    }
    out.push(PathBuf::from("/usr/local/cuda/bin/nvcc"));
    out.push(PathBuf::from("nvcc"));
    out
}

fn find_nvcc() -> Option<(PathBuf, String)> {
    for c in candidates() {
        let Ok(o) = Command::new(&c).arg("--version").output() else {
            continue;
        };
        if !o.status.success() {
            continue;
        }
        let text = String::from_utf8_lossy(&o.stdout);
        let release = text
            .lines()
            .find(|l| l.contains("release"))
            .unwrap_or("unknown release")
            .trim()
            .to_owned();
        return Some((c, release));
    }
    None
}

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/kernels");
    for var in ["NVCC", "CUDA_HOME", "CUDA_PATH", "PATH"] {
        println!("cargo:rerun-if-env-changed={var}");
    }
    if env::var_os("CARGO_FEATURE_CUDA").is_none() {
        return;
    }
    let Some((nvcc, release)) = find_nvcc() else {
        panic!(
            "\n\niqsim-render-cuda: the `cuda` feature needs the CUDA toolkit's nvcc at build \
             time, and none was found (tried $NVCC, $CUDA_HOME/bin/nvcc, $CUDA_PATH/bin/nvcc, \
             /usr/local/cuda/bin/nvcc and PATH).\nInstall CUDA toolkit 13.x (tested with 13.4), \
             or set NVCC to its nvcc, or build without `--features cuda`.\nOnly the build \
             needs nvcc: the built binary needs just an NVIDIA driver at run time, and falls \
             back to the CPU backend without one (docs/install.md).\n\n"
        );
    };
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("cargo sets it"));
    let source = manifest.join("src/kernels/iqsim.cu");
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").expect("cargo sets it"));
    let fatbin = out_dir.join("iqsim.fatbin");
    let output = Command::new(&nvcc)
        .args(NVCC_FLAGS)
        .arg("-o")
        .arg(&fatbin)
        .arg(&source)
        .output()
        .unwrap_or_else(|e| panic!("iqsim-render-cuda: running {}: {e}", nvcc.display()));
    if !output.status.success() {
        panic!(
            "iqsim-render-cuda: nvcc failed ({}):\n{}{}",
            output.status,
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
    }
    let bytes = std::fs::read(&fatbin).expect("nvcc wrote the fatbin");
    let digest = Sha256::digest(&bytes);
    let hex: String = digest.iter().map(|b| format!("{b:02x}")).collect();
    println!("cargo:rustc-env=IQSIM_CUDA_TOOLKIT={release}");
    println!("cargo:rustc-env=IQSIM_FATBIN_SHA256={hex}");
    println!("cargo:rustc-env=IQSIM_NVCC_FLAGS={}", NVCC_FLAGS.join(" "));
}
