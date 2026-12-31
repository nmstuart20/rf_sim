//! Workspace maintenance commands.
//! Implements offline CI, architectural dependency checks, golden blessing,
//! the future GPU-test entry point from the plan's "Validation strategy", and the
//! air-gapped packaging from "Requirements" (Easy installation): `package`,
//! `vendor` and `container-test` ([`package`]).
//!
//! Dependencies: `serde_json` (reads `cargo metadata`), `sha2` and `hex` (artifact
//! checksums), all already vendored for the simulator itself.

#![forbid(unsafe_code)]

mod gnss;
mod package;
mod tar;

use std::env;
use std::error::Error;
use std::io::{self, Write};
use std::path::Path;
use std::process::{Command, ExitCode};

const USAGE: &str = "Usage: cargo xtask <COMMAND>

Commands:
  ci                  Check formatting, lints, tests, docs, and dependencies
  deps                Check architectural dependency boundaries
  bless [TEST ARGS]   Regenerate golden hashes and show changed goldens
  schema              Regenerate scenario and control schemas
  gpu-test            CUDA backend: clippy and rustdoc with the cuda feature, CPU-vs-GPU
                      equivalence tests on every GPU, the CLI backend tests and a
                      throughput report (skips without nvcc; the tests skip without a
                      GPU). IQSIM_GPU_CASES sets the random work-list count (3000)
  validate gnss       Score GNSS-SDR's measurements of simulated GPS signals against truth
    [--case NAME]...  (docs/validation.md; about three hours with a GPU). --keep keeps
    [--keep]          and reuses recordings. --smoke only checks that it decodes every
    [--smoke]         satellite. Needs podman and its pinned image; never part of ci
  package [--no-rpm]  Release build, then a tarball, an RPM (Linux with rpmbuild) and
    [--cuda] [--uhd]  SHA256SUMS in <target>/package (docs/install.md); --cuda also
                      adds bin/sim-cuda (needs nvcc), --uhd adds bin/sim-uhd (UHD 4.6.0.0)
  vendor [DIR]        cargo vendor every locked crate into DIR (default vendor/) for
                      an air-gapped build (.cargo/vendored.toml)
  container-test      Build the RPM offline in a RHEL 9-compatible container, install
    [--base IMAGE]    it in a clean one and run the quickstart (needs podman; skips
    [--jobs N]        without it). --cuda: package with sim-cuda here, install it on
    [--cuda]          a clean image without a driver and check the CPU fallback
  help                Print help";

type TaskResult = Result<(), Box<dyn Error>>;

fn workspace_root() -> &'static Path {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("xtask must be a direct child of the workspace root")
}

fn cargo() -> Command {
    let mut command = Command::new(env::var_os("CARGO").unwrap_or_else(|| "cargo".into()));
    command
        .current_dir(workspace_root())
        .env("CARGO_NET_OFFLINE", "true");
    command
}

fn header(label: &str) -> io::Result<()> {
    println!("\n== {label} ==");
    io::stdout().flush()
}

fn run(label: &str, command: &mut Command) -> TaskResult {
    header(label)?;
    let status = command.status()?;
    if !status.success() {
        return Err(io::Error::other(format!("{label} failed: {status}")).into());
    }
    Ok(())
}

fn ci() -> TaskResult {
    run(
        "cargo fmt --all -- --check",
        cargo().args(["fmt", "--all", "--", "--check"]),
    )?;
    run(
        "cargo clippy --workspace --all-targets --offline --locked -- -D warnings",
        cargo().args([
            "clippy",
            "--workspace",
            "--all-targets",
            "--offline",
            "--locked",
            "--",
            "-D",
            "warnings",
        ]),
    )?;
    run(
        "cargo test --workspace --offline --locked",
        cargo().args(["test", "--workspace", "--offline", "--locked"]),
    )?;
    run(
        "cargo doc --workspace --no-deps --offline --locked (RUSTDOCFLAGS=-D warnings)",
        cargo()
            .args(["doc", "--workspace", "--no-deps", "--offline", "--locked"])
            .env("RUSTDOCFLAGS", "-D warnings"),
    )?;
    if Command::new("pkg-config")
        .args(["--exact-version=4.6.0.0", "uhd"])
        .status()
        .is_ok_and(|s| s.success())
    {
        run(
            "check the pinned UHD build",
            cargo().args([
                "check",
                "--locked",
                "--offline",
                "-p",
                "iqsim-cli",
                "--features",
                "uhd",
            ]),
        )?;
    }
    header("deps")?;
    deps()
}

fn tree(args: &[&str]) -> Result<String, Box<dyn Error>> {
    let mut command = cargo();
    command.args([
        "tree",
        "--offline",
        "--locked",
        "-e",
        "normal",
        "--prefix",
        "none",
    ]);
    command.args(args);
    let output = command.output()?;
    if !output.status.success() {
        return Err(io::Error::other(format!(
            "cargo tree {} failed: {}\n{}",
            args.join(" "),
            output.status,
            String::from_utf8_lossy(&output.stderr)
        ))
        .into());
    }
    Ok(String::from_utf8(output.stdout)?)
}

// With --prefix none, each line starts with the exact package name; paths,
// versions, and Cargo's repeated-dependency markers follow whitespace.
fn package_names(tree: &str) -> impl Iterator<Item = &str> {
    tree.lines()
        .filter_map(|line| line.split_whitespace().next())
}

fn reject_dependencies(owner: &str, tree: &str, forbidden: &[&str]) -> TaskResult {
    for dependency in package_names(tree) {
        if forbidden.contains(&dependency) {
            return Err(io::Error::other(format!(
                "{owner} must not depend on {dependency} (including transitively)"
            ))
            .into());
        }
    }
    Ok(())
}

fn check_hardware_dependents(hardware: &str, tree: &str) -> TaskResult {
    const ALLOWED: &[&str] = &["iqsim-render-cuda", "iqsim-hil", "iqsim-cli", "xtask"];
    for dependent in package_names(tree) {
        if !ALLOWED.contains(&dependent) {
            return Err(io::Error::other(format!(
                "{dependent} must not depend on {hardware} (including transitively)"
            ))
            .into());
        }
    }
    Ok(())
}

fn check_independent_tools(tree: &str) -> TaskResult {
    for dependency in package_names(tree) {
        if dependency.starts_with("iqsim-") && dependency != "iqsim-testtools" {
            return Err(io::Error::other(format!(
                "iqsim-testtools must not depend on {dependency} (it checks the simulator independently)"
            ))
            .into());
        }
    }
    Ok(())
}

fn deps() -> TaskResult {
    for (owner, forbidden) in [
        ("iqsim-control", ["iqsim-runtime", "iqsim-hil"]),
        ("iqsim-runtime", ["iqsim-control", "iqsim-hil"]),
    ] {
        let output = tree(&["-p", owner])?;
        reject_dependencies(owner, &output, &forbidden)?;
    }
    // The independent test tools (decoder, estimator) must not share code with the
    // simulator they check: no iqsim crate at all, dev-dependencies included.
    let output = tree(&["-p", "iqsim-testtools", "-e", "dev"])?;
    check_independent_tools(&output)?;
    for hardware in ["iqsim-render-cuda", "iqsim-hil"] {
        let output = tree(&["--workspace", "--invert", hardware])?;
        check_hardware_dependents(hardware, &output)?;
    }
    // The default `sim` needs no CUDA (prompt 19): the backend is behind the `cuda`
    // feature, which pulls it in.
    let output = tree(&["-p", "iqsim-cli"])?;
    reject_dependencies(
        "iqsim-cli (default features)",
        &output,
        &["iqsim-render-cuda", "uhd-sys"],
    )?;
    let output = tree(&["-p", "iqsim-cli", "--features", "uhd"])?;
    if !package_names(&output).any(|n| n == "uhd-sys") {
        return Err(io::Error::other("the uhd build needs uhd-sys").into());
    }
    let output = tree(&["-p", "iqsim-cli", "--features", "cuda"])?;
    if !package_names(&output).any(|n| n == "iqsim-render-cuda") {
        return Err(
            io::Error::other("iqsim-cli --features cuda must pull in iqsim-render-cuda").into(),
        );
    }
    println!(
        "Dependency boundaries passed (normal dependencies, including transitive edges; iqsim-testtools also dev; no CUDA in the default sim)."
    );
    Ok(())
}

/// The nvcc that `iqsim-render-cuda/build.rs` would use (same search order).
fn find_nvcc() -> Option<std::path::PathBuf> {
    let mut candidates = Vec::new();
    if let Some(p) = env::var_os("NVCC") {
        candidates.push(std::path::PathBuf::from(p));
    }
    for var in ["CUDA_HOME", "CUDA_PATH"] {
        if let Some(home) = env::var_os(var) {
            candidates.push(Path::new(&home).join("bin/nvcc"));
        }
    }
    candidates.push("/usr/local/cuda/bin/nvcc".into());
    candidates.push("nvcc".into());
    candidates.into_iter().find(|c| {
        Command::new(c)
            .arg("--version")
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null())
            .status()
            .is_ok_and(|s| s.success())
    })
}

/// `cargo xtask gpu-test` (contracts §23.5).
fn gpu_test() -> TaskResult {
    let Some(nvcc) = find_nvcc() else {
        println!(
            "gpu-test skipped: nvcc not found (set NVCC or CUDA_HOME, or install the CUDA 13.x toolkit). \
             The CUDA backend needs nvcc to build; running needs only the driver."
        );
        return Ok(());
    };
    println!("nvcc: {}", nvcc.display());
    let features = ["--features", "iqsim-render-cuda/cuda,iqsim-cli/cuda"];
    run(
        "cargo clippy (cuda feature) -- -D warnings",
        cargo()
            .args(["clippy", "--offline", "--locked", "--all-targets"])
            .args(["-p", "iqsim-render-cuda", "-p", "iqsim-cli"])
            .args(features)
            .args(["--", "-D", "warnings"]),
    )?;
    run(
        "cargo doc (cuda feature, RUSTDOCFLAGS=-D warnings)",
        cargo()
            .args(["doc", "--no-deps", "--offline", "--locked"])
            .args(["-p", "iqsim-render-cuda", "-p", "iqsim-cli"])
            .args(features)
            .env("RUSTDOCFLAGS", "-D warnings"),
    )?;
    run(
        "cargo test -p iqsim-render-cuda --features cuda --release (CPU vs every GPU)",
        cargo()
            .args(["test", "--offline", "--locked", "--release"])
            .args(["-p", "iqsim-render-cuda", "--features", "cuda"])
            .args(["--", "--nocapture"]),
    )?;
    run(
        "cargo test -p iqsim-cli --features cuda --release (backends, fallback, replay)",
        cargo()
            .args(["test", "--offline", "--locked", "--release"])
            .args(["-p", "iqsim-cli", "--features", "cuda"]),
    )?;
    run(
        "throughput (CPU vs GPU, recorded in docs/progress.md)",
        cargo()
            .args(["test", "--offline", "--locked", "--release"])
            .args([
                "-p",
                "iqsim-render-cuda",
                "--features",
                "cuda",
                "--test",
                "gpu",
            ])
            .args(["throughput", "--", "--ignored", "--nocapture"]),
    )?;
    println!("\ngpu-test passed.");
    Ok(())
}

fn bless(args: &[std::ffi::OsString]) -> TaskResult {
    run(
        "cargo test --workspace --offline --locked (IQSIM_BLESS=1)",
        cargo()
            .args(["test", "--workspace", "--offline", "--locked"])
            .args(args)
            .env("IQSIM_BLESS", "1"),
    )?;
    run(
        "git status --short tests/golden",
        Command::new("git").current_dir(workspace_root()).args([
            "status",
            "--short",
            "tests/golden",
        ]),
    )
}

/// Generate both schemas. Each owning crate checks its published file in CI.
fn schema() -> TaskResult {
    run(
        "write control schema",
        cargo()
            .args([
                "run",
                "--quiet",
                "--offline",
                "--locked",
                "-p",
                "iqsim-contracts",
                "--example",
                "write_control_schema",
                "--",
            ])
            .arg(workspace_root().join("docs/control.schema.json")),
    )?;
    let output = workspace_root().join("schema/scenario.schema.json");
    run(
        "cargo run -p iqsim-scenario --example write_schema",
        cargo()
            .args([
                "run",
                "--quiet",
                "--offline",
                "--locked",
                "-p",
                "iqsim-scenario",
                "--example",
                "write_schema",
                "--",
            ])
            .arg(&output),
    )?;
    run(
        "git status --short schema docs/control.schema.json",
        Command::new("git").current_dir(workspace_root()).args([
            "status",
            "--short",
            "schema",
            "docs/control.schema.json",
        ]),
    )
}

fn main() -> ExitCode {
    let args: Vec<_> = env::args_os().skip(1).collect();
    let Some(command) = args.first() else {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    };
    let result = match command.to_str() {
        Some("ci") if args.len() == 1 => ci(),
        Some("deps") if args.len() == 1 => deps(),
        Some("bless") => bless(&args[1..]),
        Some("schema") if args.len() == 1 => schema(),
        Some("validate") => gnss::validate(&args[1..]),
        Some("package") => package::package(&args[1..]),
        Some("vendor") => package::vendor(&args[1..]),
        Some("container-test") => package::container_test(&args[1..]),
        Some("gpu-test") if args.len() == 1 => gpu_test(),
        Some("help" | "--help" | "-h") if args.len() == 1 => {
            println!("{USAGE}");
            Ok(())
        }
        _ => {
            eprintln!(
                "Unknown command or arguments: {}\n\n{USAGE}",
                command.to_string_lossy()
            );
            return ExitCode::from(2);
        }
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("xtask: {error}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        check_hardware_dependents, check_independent_tools, package_names, reject_dependencies,
    };

    #[test]
    fn tree_scan_uses_exact_names_and_handles_paths_with_spaces() {
        let tree = "iqsim-control v0.1.0 (/a path/crates/iqsim-control)\n\
                    iqsim-core v0.1.0 (/a path/crates/iqsim-core) (*)\n\
                    iqsim-runtime-extra v0.1.0\n";
        assert_eq!(
            package_names(tree).collect::<Vec<_>>(),
            ["iqsim-control", "iqsim-core", "iqsim-runtime-extra"]
        );
        reject_dependencies("iqsim-control", tree, &["iqsim-runtime"]).unwrap();
        let error = reject_dependencies(
            "iqsim-control",
            &format!("{tree}iqsim-runtime v0.1.0\n"),
            &["iqsim-runtime"],
        )
        .unwrap_err();
        assert!(
            error
                .to_string()
                .contains("iqsim-control must not depend on iqsim-runtime")
        );
    }

    #[test]
    fn independent_tools_reject_every_simulator_crate() {
        let clean = "iqsim-testtools v0.1.0 (/w/tests/tools)\nlibm v0.2.15\nserde_json v1.0.0\n";
        check_independent_tools(clean).unwrap();
        let error = check_independent_tools(&format!("{clean}iqsim-geo v0.1.0\n")).unwrap_err();
        assert!(
            error
                .to_string()
                .contains("iqsim-testtools must not depend on iqsim-geo")
        );
    }

    #[test]
    fn hardware_reverse_tree_rejects_every_unapproved_dependent() {
        let allowed = "iqsim-hil v0.1.0\niqsim-cli v0.1.0\nxtask v0.1.0\n";
        check_hardware_dependents("iqsim-hil", allowed).unwrap();
        for hardware in ["iqsim-hil", "iqsim-render-cuda"] {
            for dependent in ["iqsim-runtime", "iqsim-control", "iqsim-testkit"] {
                let error = check_hardware_dependents(
                    hardware,
                    &format!("{hardware} v0.1.0\n{dependent} v0.1.0\n"),
                )
                .unwrap_err();
                assert!(
                    error
                        .to_string()
                        .contains(&format!("{dependent} must not depend on {hardware}"))
                );
            }
        }
    }
}
