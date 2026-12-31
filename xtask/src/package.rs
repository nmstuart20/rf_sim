//! `cargo xtask package`, `cargo xtask vendor` and `cargo xtask container-test`
//! (prompt 19, docs/install.md).
//!
//! `package` builds `sim` in release mode (`--locked --offline`), stages the install
//! tree, checks it, and writes a deterministic tarball, an RPM (where `rpmbuild` runs)
//! and `SHA256SUMS` under `<target dir>/package/`:
//!
//! ```text
//! iqsim-<version>-<target>/
//!   bin/sim
//!   share/iqsim/{library,examples,schema,gnuradio,quickstart}/
//!   share/doc/iqsim/{README.md,install.md,quickstart.md,transport.md,contracts.md,BUILD-INFO.txt}
//!   share/licenses/iqsim/{THIRD-PARTY.md,<crate>-<version>/…}
//! ```
//!
//! The tree is laid out as an install prefix: `sim` finds the starter library at
//! `<bin>/../share/iqsim/library`, so the tarball works wherever it is unpacked and the
//! RPM installs it under `/usr`.

use std::collections::BTreeMap;
use std::env;
use std::error::Error;
use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use sha2::{Digest, Sha256};

use crate::tar;
use crate::{TaskResult, cargo, header, run, workspace_root};

/// Shared libraries a default `sim` may need on Linux (glibc, the C++ runtime that
/// the vendored libzmq uses). Anything else, CUDA above all, fails the package.
const LINUX_ALLOWED_LIBS: &[&str] = &[
    "libc.so.6",
    "libm.so.6",
    "libgcc_s.so.1",
    "libstdc++.so.6",
    "libpthread.so.0",
    "libdl.so.2",
    "librt.so.1",
    "libutil.so.1",
    "ld-linux-x86-64.so.2",
    "ld-linux-aarch64.so.1",
];

/// Library name fragments that must never be linked by the default build.
const FORBIDDEN_LIB_FRAGMENTS: &[&str] = &["cuda", "nvidia", "nvrtc", "cublas", "uhd"];

/// Documentation shipped in `share/doc/iqsim`.
const DOCS: &[(&str, &str)] = &[
    ("README.md", "README.md"),
    ("docs/hil.md", "hil.md"),
    ("docs/install.md", "install.md"),
    ("docs/quickstart.md", "quickstart.md"),
    ("docs/transport.md", "transport.md"),
    ("docs/contracts.md", "contracts.md"),
];

pub(crate) fn err(message: impl Into<String>) -> Box<dyn Error> {
    io::Error::other(message.into()).into()
}

fn target_dir() -> PathBuf {
    env::var_os("CARGO_TARGET_DIR")
        .map(PathBuf::from)
        .map(|p| {
            if p.is_absolute() {
                p
            } else {
                workspace_root().join(p)
            }
        })
        .unwrap_or_else(|| workspace_root().join("target"))
}

fn output(command: &mut Command) -> Result<String, Box<dyn Error>> {
    let out = command.stderr(Stdio::inherit()).output()?;
    if !out.status.success() {
        return Err(err(format!("{command:?} failed: {}", out.status)));
    }
    Ok(String::from_utf8(out.stdout)?)
}

/// (host triple, `release:` line) of the configured rustc.
fn rustc_info() -> Result<(String, String), Box<dyn Error>> {
    let rustc = env::var_os("RUSTC").unwrap_or_else(|| "rustc".into());
    let text = output(Command::new(rustc).arg("-vV").current_dir(workspace_root()))?;
    let field = |key: &str| {
        text.lines()
            .find_map(|l| l.strip_prefix(key).map(str::to_owned))
            .ok_or_else(|| err(format!("rustc -vV has no {key}")))
    };
    Ok((field("host: ")?, field("release: ")?))
}

fn copy_dir(from: &Path, to: &Path) -> io::Result<()> {
    fs::create_dir_all(to)?;
    let mut children: Vec<_> = fs::read_dir(from)?.collect::<Result<_, _>>()?;
    children.sort_by_key(|e| e.file_name());
    for e in children {
        let target = to.join(e.file_name());
        let kind = e.file_type()?;
        if kind.is_dir() {
            copy_dir(&e.path(), &target)?;
        } else if kind.is_file() {
            fs::copy(e.path(), &target)?;
        } else {
            return Err(io::Error::other(format!(
                "{} is a link or special file; packages hold plain files only",
                e.path().display()
            )));
        }
    }
    Ok(())
}

fn copy_file(from: &Path, to: &Path) -> io::Result<()> {
    if let Some(parent) = to.parent() {
        fs::create_dir_all(parent)?;
    }
    fs::copy(from, to).map(|_| ())
}

fn sha256_file(path: &Path) -> io::Result<String> {
    Ok(hex::encode(Sha256::digest(fs::read(path)?)))
}

/// The package modification time: `SOURCE_DATE_EPOCH`, else the last commit's time,
/// else 0, so the same sources give the same tarball.
fn source_date_epoch() -> u64 {
    if let Some(v) = env::var("SOURCE_DATE_EPOCH")
        .ok()
        .and_then(|v| v.trim().parse().ok())
    {
        return v;
    }
    Command::new("git")
        .args(["log", "-1", "--format=%ct"])
        .current_dir(workspace_root())
        .stderr(Stdio::null())
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .and_then(|s| s.trim().parse().ok())
        .unwrap_or(0)
}

/// A crate that ships in the binary: (name, version, license expression).
type Crate = (String, String, String);

/// Build-time crates whose code is compiled into `sim` anyway: `zeromq-src` bundles
/// the libzmq C++ sources.
const BUNDLING_BUILD_CRATES: &[&str] = &["zeromq-src"];

/// Registry crates linked into `sim` (normal dependencies for `target`; proc-macros and
/// workspace crates excluded), plus [`BUNDLING_BUILD_CRATES`].
fn shipped_crates(
    target: &str,
    packages: &Packages,
    flavor: Flavor,
) -> Result<Vec<Crate>, Box<dyn Error>> {
    let mut tree = cargo();
    tree.args([
        "tree",
        "--offline",
        "--locked",
        "-p",
        "iqsim-cli",
        "-e",
        "normal",
        "--target",
        target,
        "--prefix",
        "none",
        "--format",
        "{p}|{l}",
    ]);
    if flavor.cuda {
        tree.args(["--features", "cuda"]);
    }
    if flavor.uhd {
        tree.args(["--features", "uhd"]);
    }
    let text = output(&mut tree)?;
    let mut found = BTreeMap::new();
    for line in text.lines() {
        let line = line.trim_end_matches(" (*)");
        let Some((p, license)) = line.split_once('|') else {
            continue;
        };
        // Workspace crates print their path, proc-macros " (proc-macro)": neither is
        // third-party code linked into the binary.
        if p.contains(" (") && !p.starts_with("sgp4 v") {
            continue;
        }
        let mut parts = p.split_whitespace();
        let (Some(name), Some(version)) = (parts.next(), parts.next()) else {
            continue;
        };
        found.insert(
            (name.to_owned(), version.trim_start_matches('v').to_owned()),
            license.trim().to_owned(),
        );
    }
    for name in BUNDLING_BUILD_CRATES {
        let matches: Vec<_> = packages.iter().filter(|((n, _), _)| n == name).collect();
        let [((n, v), (_, license))] = matches.as_slice() else {
            return Err(err(format!(
                "expected exactly one {name} in Cargo.lock, found {}",
                matches.len()
            )));
        };
        found.insert((n.clone(), v.clone()), license.clone());
    }
    Ok(found.into_iter().map(|((n, v), l)| (n, v, l)).collect())
}

/// Every package by (name, version): its source directory and license expression.
type Packages = BTreeMap<(String, String), (PathBuf, String)>;

/// Every package of the workspace's lock file, from `cargo metadata` with every
/// feature (so optional dependencies such as cudarc are listed).
fn package_dirs() -> Result<Packages, Box<dyn Error>> {
    let text = output(cargo().args([
        "metadata",
        "--format-version",
        "1",
        "--offline",
        "--locked",
        "--all-features",
    ]))?;
    let json: serde_json::Value = serde_json::from_str(&text)?;
    let mut dirs = BTreeMap::new();
    for p in json["packages"].as_array().into_iter().flatten() {
        let (Some(name), Some(version), Some(manifest)) = (
            p["name"].as_str(),
            p["version"].as_str(),
            p["manifest_path"].as_str(),
        ) else {
            continue;
        };
        if let Some(dir) = Path::new(manifest).parent() {
            let license = p["license"].as_str().unwrap_or("see the crate").to_owned();
            dirs.insert(
                (name.to_owned(), version.to_owned()),
                (dir.to_path_buf(), license),
            );
        }
    }
    Ok(dirs)
}

fn is_license_file(name: &str) -> bool {
    let upper = name.to_ascii_uppercase();
    [
        "LICENSE",
        "LICENCE",
        "COPYING",
        "NOTICE",
        "COPYRIGHT",
        "UNLICENSE",
        "AUTHORS",
    ]
    .iter()
    .any(|p| upper.starts_with(p))
}

/// Copies license files from `dir` (top level only) into `dest`; returns their names.
fn copy_licenses(dir: &Path, dest: &Path) -> io::Result<Vec<String>> {
    let mut names = Vec::new();
    let Ok(entries) = fs::read_dir(dir) else {
        return Ok(names);
    };
    let mut entries: Vec<_> = entries.collect::<Result<_, _>>()?;
    entries.sort_by_key(|e| e.file_name());
    for e in entries {
        let name = e.file_name().to_string_lossy().into_owned();
        if e.file_type()?.is_file() && is_license_file(&name) {
            copy_file(&e.path(), &dest.join(&name))?;
            names.push(name);
        }
    }
    Ok(names)
}

/// Crates that ship no license file of their own, with the crate from the same
/// upstream repository and license whose files apply (zmq-sys and zmq are both
/// erickt/rust-zmq, MIT/Apache-2.0).
const LICENSE_FROM: &[(&str, &str)] = &[("zmq-sys", "zmq")];

/// Notices of sources compiled into `sim` from inside a crate, beyond its top-level
/// license files: (crate, source file, notice file written under the licenses
/// directory). libzmq's bundled SHA-1 carries a BSD notice whose binary
/// redistribution clause requires reproducing it.
const NESTED_NOTICES: &[(&str, &str, &str)] = &[(
    "zeromq-src",
    "vendor/external/sha1/sha1.c",
    "libzmq/sha1-NOTICE.txt",
)];

/// The leading `/* ... */` comment of a C source (its license notice).
fn leading_c_comment(text: &str) -> Option<String> {
    let body = text.trim_start().strip_prefix("/*")?;
    let end = body.find("*/")?;
    let lines: Vec<&str> = body[..end]
        .lines()
        .map(|l| {
            let l = l.trim_start();
            l.strip_prefix("* ")
                .or_else(|| l.strip_prefix('*'))
                .unwrap_or(l)
                .trim_end()
        })
        .collect();
    let text = lines.join("\n").trim().to_owned();
    (!text.is_empty()).then(|| format!("{text}\n"))
}

/// `share/licenses/iqsim`: THIRD-PARTY.md and each shipped crate's license files.
/// Every shipped crate must come with license text, and every nested notice must be
/// found: the package fails otherwise.
fn third_party(stage: &Path, target: &str, flavor: Flavor) -> TaskResult {
    let dirs = package_dirs()?;
    let crates = shipped_crates(target, &dirs, flavor)?;
    let licenses = stage.join("share/licenses/iqsim");
    let mut table = String::new();
    for (name, version, license) in &crates {
        let (dir, _) = dirs
            .get(&(name.clone(), version.clone()))
            .ok_or_else(|| err(format!("no source directory for {name} {version}")))?;
        let dest = licenses.join(format!("{name}-{version}"));
        let mut files = copy_licenses(dir, &dest)?;
        // uhd-sys declares MIT OR Apache-2.0 but omits both texts. Select
        // Apache-2.0 and ship the standard text from the vendored serde crate.
        if name == "uhd-sys" && files.is_empty() && license == "MIT OR Apache-2.0" {
            let (serde_dir, _) = dirs
                .iter()
                .find(|((n, _), _)| n == "serde")
                .map(|(_, d)| d)
                .ok_or_else(|| err("missing Apache-2.0 text"))?;
            copy_file(
                &serde_dir.join("LICENSE-APACHE"),
                &dest.join("LICENSE-APACHE"),
            )?;
            files.push("LICENSE-APACHE".to_owned());
        }
        if files.is_empty()
            && let Some((_, from)) = LICENSE_FROM.iter().find(|(c, _)| c == name)
        {
            let (from_dir, _) = dirs
                .iter()
                .find(|((n, _), _)| n == from)
                .map(|(_, d)| d)
                .ok_or_else(|| err(format!("no source directory for {from}")))?;
            files = copy_licenses(from_dir, &dest)?;
        }
        for (_, source, notice) in NESTED_NOTICES.iter().filter(|(c, _, _)| c == name) {
            let path = dir.join(source);
            let text = fs::read_to_string(&path)?;
            let comment = leading_c_comment(&text).ok_or_else(|| {
                err(format!(
                    "no license notice at the top of {}",
                    path.display()
                ))
            })?;
            let out = licenses.join(notice);
            fs::create_dir_all(out.parent().expect("notice under a directory"))?;
            fs::write(
                &out,
                format!("From {source} of {name} {version} (compiled into sim):\n\n{comment}"),
            )?;
            files.push(format!("../{notice}"));
        }
        if name == "zeromq-src" {
            // The libzmq sources it bundles carry their own license.
            let zmq = licenses.join("libzmq");
            files.extend(
                copy_licenses(&dir.join("vendor"), &zmq)?
                    .into_iter()
                    .map(|f| format!("../libzmq/{f}")),
            );
        }
        let files = if files.is_empty() {
            return Err(err(format!(
                "{name} {version} ships no license file; add it to LICENSE_FROM with the crate whose license files apply"
            )));
        } else {
            files
                .iter()
                .map(|f| match f.strip_prefix("../") {
                    Some(shared) => format!("[{shared}]({shared})"),
                    None => format!("[{f}]({name}-{version}/{f})"),
                })
                .collect::<Vec<_>>()
                .join(", ")
        };
        table.push_str(&format!("| {name} | {version} | {license} | {files} |\n"));
    }
    let text = format!(
        "# Third-party software in iqsim\n\n\
         `sim` is statically linked with the Rust crates below and with libzmq 4.3.4, which\n\
         the `zeromq-src` crate bundles and compiles from source.\n\n\
         **libzmq** is licensed under the GNU LGPL version 3 with the ZeroMQ static linking\n\
         exception (`libzmq/COPYING.LESSER`, `libzmq/COPYING`): the exception permits\n\
         static linking without placing `sim` under the LGPL. libzmq's bundled SHA-1\n\
         implementation carries its own BSD notice (`libzmq/sha1-NOTICE.txt`). zmq-sys\n\
         ships no license file; the files listed for it are those of the zmq crate from\n\
         the same repository and license. The libzmq source code is in\n\
         the vendored `zeromq-src` crate of the iqsim source distribution (`cargo xtask\n\
         vendor`).\n\n\
         The list is generated by `cargo xtask package` from `cargo tree` for target\n\
         `{target}` and the crates' own license files.\n\n\
         | Crate | Version | License | Files |\n| --- | --- | --- | --- |\n{table}"
    );
    fs::create_dir_all(&licenses)?;
    fs::write(licenses.join("THIRD-PARTY.md"), text)?;
    Ok(())
}

/// Dynamic libraries the binary needs (`None` only on a platform with no supported
/// tool). A missing or failing `readelf`/`otool` fails the package: the check must not
/// disappear silently.
fn needed_libs(binary: &Path) -> Result<Option<Vec<String>>, Box<dyn Error>> {
    let (tool, args): (&str, &[&str]) = if cfg!(target_os = "linux") {
        ("readelf", &["-d"])
    } else if cfg!(target_os = "macos") {
        ("otool", &["-L"])
    } else {
        return Ok(None);
    };
    let out = Command::new(tool)
        .args(args)
        .arg(binary)
        .env("LC_ALL", "C")
        .output()
        .map_err(|e| {
            err(format!(
                "{tool} cannot be run ({e}); it is needed to check the binary's dynamic libraries (install binutils)"
            ))
        })?;
    if !out.status.success() {
        return Err(err(format!(
            "{tool} {} failed: {}",
            binary.display(),
            String::from_utf8_lossy(&out.stderr).trim()
        )));
    }
    let text = String::from_utf8_lossy(&out.stdout);
    let libs: Vec<String> = if tool == "readelf" {
        text.lines()
            .filter(|l| l.contains("(NEEDED)"))
            .filter_map(|l| l.split('[').nth(1))
            .map(|l| l.trim_end_matches(']').to_owned())
            .collect()
    } else {
        text.lines()
            .skip(1)
            .filter_map(|l| l.split_whitespace().next())
            .map(str::to_owned)
            .collect()
    };
    if libs.is_empty() {
        return Err(err(format!(
            "{tool} listed no dynamic library for {}; cannot check it",
            binary.display()
        )));
    }
    Ok(Some(libs))
}

/// Checks the dynamic dependencies: no CUDA (or other hardware) library, and on Linux
/// nothing outside [`LINUX_ALLOWED_LIBS`].
fn check_libs(libs: &[String]) -> TaskResult {
    for lib in libs {
        let lower = lib.to_ascii_lowercase();
        if let Some(f) = FORBIDDEN_LIB_FRAGMENTS.iter().find(|f| lower.contains(*f)) {
            return Err(err(format!(
                "the default build links {lib} ({f}); hardware backends must stay behind features"
            )));
        }
        if cfg!(target_os = "linux") && !LINUX_ALLOWED_LIBS.contains(&lib.as_str()) {
            return Err(err(format!(
                "sim links {lib}, which RHEL 9 does not install by default; allowed: {LINUX_ALLOWED_LIBS:?}"
            )));
        }
    }
    Ok(())
}

/// Checks that the staged binary `bin/<name>` prints exactly `expected` for `--version`.
fn check_version(stage: &Path, name: &str, expected: &str) -> TaskResult {
    let line = output(Command::new(stage.join("bin").join(name)).arg("--version"))?;
    if line.trim() != expected {
        return Err(err(format!(
            "staged {name} reports {:?}, expected {expected:?}",
            line.trim()
        )));
    }
    Ok(())
}

/// Check an offline image kit against the EPEL 4.6.0.0 downloader manifest.
fn check_images(dir: &Path) -> TaskResult {
    let inventory: serde_json::Value =
        serde_json::from_slice(&fs::read(dir.join("inventory.json"))?)?;
    for (target, revision, file) in [
        ("b2xx_common_fw_default", "uhd-7f7d016", "usrp_b200_fw.hex"),
        (
            "b2xx_b205mini_fpga_default",
            "uhd-92c09f7",
            "usrp_b205mini_fpga.bin",
        ),
        (
            "x4xx_x410_fpga_default",
            "uhd-e547a6b",
            "usrp_x410_fpga_CG_400.bit",
        ),
        (
            "x4xx_x410_fpga_default",
            "uhd-e547a6b",
            "usrp_x410_fpga_CG_400.dts",
        ),
    ] {
        if inventory[target]["repo_hash"] != revision
            || !dir
                .join(file)
                .metadata()
                .is_ok_and(|m| m.is_file() && m.len() > 0)
        {
            return Err(err(format!(
                "UHD_IMAGES_DIR needs {file} from {target} ({revision})"
            )));
        }
    }
    println!(
        "verified UHD 4.6.0.0 image inventory and required files in {}",
        dir.display()
    );
    Ok(())
}

/// Runs the staged binaries the way installed ones are run, and checks the result.
fn check_stage(stage: &Path, version: &str, flavor: Flavor) -> TaskResult {
    let sim = stage.join("bin/sim");
    // `sim` is always the default build: no CUDA, whatever else the package holds.
    check_version(stage, "sim", &format!("sim {version}"))?;
    if flavor.uhd {
        check_version(stage, SIM_UHD, &format!("sim {version} (features: uhd)"))?;
        let bin = stage.join("bin").join(SIM_UHD);
        let mut libs = needed_libs(&bin)?.ok_or_else(|| err("cannot check sim-uhd libraries"))?;
        let index = libs
            .iter()
            .position(|l| l == "libuhd.so.4.6.0")
            .ok_or_else(|| err(format!("expected libuhd.so.4.6.0 in {libs:?}")))?;
        libs.remove(index);
        check_libs(&libs)?;
        if let Some(dir) = env::var_os("UHD_IMAGES_DIR") {
            check_images(Path::new(&dir))?;
        } else {
            println!(
                "UHD_IMAGES_DIR unset, verify the separate image kit before deployment (install.md)"
            );
        }
        let probe = output(Command::new(bin).args(["hil", "probe", "--json"]))?;
        let report: serde_json::Value = serde_json::from_str(&probe)?;
        if report["uhd_version"] != "4.6.0.0" {
            return Err(err(format!("unexpected UHD runtime: {probe}")));
        }
    }
    if flavor.cuda {
        check_version(stage, SIM_CUDA, &format!("sim {version} (features: cuda)"))?;
        let cuda = stage.join("bin").join(SIM_CUDA);
        check_cuda_stage(stage, &cuda)?;
        match needed_libs(&cuda)? {
            Some(libs) => {
                check_libs(&libs)?;
                println!("{SIM_CUDA} dynamic libraries: {}", libs.join(", "));
            }
            None => println!("{SIM_CUDA} dynamic libraries: not checked"),
        }
    }
    // The starter library is found beside the binary, not through the source tree.
    let library = fs::canonicalize(stage.join("share/iqsim/library"))?;
    let list = output(
        Command::new(&sim)
            .args(["new", "--list"])
            .env_remove("IQSIM_LIBRARY_PATH"),
    )?;
    let expected = library.join("scenarios").display().to_string();
    if !list.lines().any(|l| l.contains(&expected)) {
        return Err(err(format!(
            "staged sim does not find its templates under {expected}:\n{list}"
        )));
    }
    // Every shipped example lints from its installed location.
    let examples = stage.join("share/iqsim/examples");
    let mut files: Vec<_> = fs::read_dir(&examples)?
        .collect::<Result<Vec<_>, _>>()?
        .into_iter()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == "toml"))
        .collect();
    files.sort();
    for file in &files {
        let status = Command::new(&sim)
            .arg("lint")
            .arg(file)
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()?;
        if !status.success() {
            return Err(err(format!(
                "shipped example {} does not lint",
                file.display()
            )));
        }
    }
    match needed_libs(&sim)? {
        Some(libs) => {
            check_libs(&libs)?;
            println!("dynamic libraries: {}", libs.join(", "));
        }
        None => println!("dynamic libraries: not checked (no supported tool on this platform)"),
    }
    println!(
        "staged binary ok: version, templates, {} examples lint",
        files.len()
    );
    Ok(())
}

/// What `sim backend --json` says about the embedded kernels (`cuda_build`).
fn cuda_build_info(sim: &Path) -> Result<serde_json::Value, Box<dyn Error>> {
    let text = output(Command::new(sim).args(["backend", "--json"]))?;
    let report: serde_json::Value = serde_json::from_str(&text)?;
    let build = report["cuda_build"].clone();
    if !build.is_object() {
        return Err(err("the CUDA package's sim reports no CUDA build"));
    }
    Ok(build)
}

/// The fatbin that `cargo build --features cuda` embedded in `sim`: the
/// `iqsim-render-cuda` build output whose SHA-256 is the one `sim` reports.
fn find_fatbin(target_dir: &Path, sha256: &str) -> Result<PathBuf, Box<dyn Error>> {
    let build = target_dir.join("release/build");
    let mut found = Vec::new();
    for e in fs::read_dir(&build)? {
        let e = e?;
        if e.file_name()
            .to_string_lossy()
            .starts_with("iqsim-render-cuda-")
        {
            let f = e.path().join("out/iqsim.fatbin");
            if f.is_file() && sha256_file(&f)? == sha256 {
                found.push(f);
            }
        }
    }
    found.into_iter().next().ok_or_else(|| {
        err(format!(
            "no fatbin with SHA-256 {sha256} under {}",
            build.display()
        ))
    })
}

/// The CUDA package's extra checks: the shipped fatbin is the embedded one, the
/// binary does not link the driver (it loads it at run time), and with no usable
/// device the same binary falls back to the CPU backend, logs it and records it.
fn check_cuda_stage(stage: &Path, sim: &Path) -> TaskResult {
    let build = cuda_build_info(sim)?;
    let want = build["fatbin_sha256"].as_str().unwrap_or_default();
    let shipped = sha256_file(&stage.join(CUDA_FATBIN))?;
    if shipped != want {
        return Err(err(format!(
            "{CUDA_FATBIN} has SHA-256 {shipped}, the binary embeds {want}"
        )));
    }
    let work = env::temp_dir().join(format!("iqsim-cuda-stage-{}", std::process::id()));
    let _ = fs::remove_dir_all(&work);
    // Hide every device: the driver (if any) reports none, so `auto` must fall back.
    let run = Command::new(sim)
        .args(["run", "--offline"])
        .arg(stage.join("share/iqsim/examples/minimal.toml"))
        .arg("--out")
        .arg(&work)
        .env("CUDA_VISIBLE_DEVICES", "")
        .output()?;
    let stderr = String::from_utf8_lossy(&run.stderr);
    let manifest = fs::read_to_string(work.join("run/manifest.json")).unwrap_or_default();
    let _ = fs::remove_dir_all(&work);
    if !run.status.success() || !stderr.contains("using the CPU backend") {
        return Err(err(format!(
            "with no visible GPU the CUDA sim must fall back to the CPU and say so:\n{stderr}"
        )));
    }
    let m: serde_json::Value = serde_json::from_str(&manifest)?;
    if m["backend"]["name"] != "cpu"
        || !m["backend"]["fallback"].is_string()
        || m["build"]["features"] != serde_json::json!(["cuda"])
        || m["build"]["cuda"]["fatbin_sha256"] != want
    {
        return Err(err(format!(
            "the fallback run's manifest does not record the CUDA build and the fallback: {} / {}",
            m["backend"], m["build"]
        )));
    }
    println!("cuda: fatbin {want} shipped; falls back to the CPU with no visible device");
    Ok(())
}

/// Where a package with `sim-cuda` ships a copy of its embedded fatbin (for audit;
/// the binary uses its own embedded copy).
const CUDA_FATBIN: &str = "share/iqsim/cuda/iqsim.fatbin";

/// Name of the CUDA-enabled binary beside `sim` (one package carries both; user
/// decision, prompt 20).
const SIM_UHD: &str = "sim-uhd";
const SIM_CUDA: &str = "sim-cuda";

/// What the package holds besides the default `sim`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Flavor {
    /// Also `bin/sim-cuda`, built with `--features cuda` (the CUDA backend, loaded at
    /// run time).
    cuda: bool,
    uhd: bool,
}

/// Stages the install tree into `stage`: `bin/sim` from `binary` and, when given,
/// `bin/sim-cuda` from `cuda_binary`.
fn stage_tree(
    stage: &Path,
    binary: &Path,
    cuda_binary: Option<&Path>,
    uhd_binary: Option<&Path>,
    target: &str,
    rustc: &str,
    mtime: u64,
) -> TaskResult {
    let flavor = Flavor {
        cuda: cuda_binary.is_some(),
        uhd: uhd_binary.is_some(),
    };
    let root = workspace_root();
    if stage.exists() {
        fs::remove_dir_all(stage)?;
    }
    copy_file(binary, &stage.join("bin/sim"))?;
    if let Some(uhd) = uhd_binary {
        copy_file(uhd, &stage.join("bin").join(SIM_UHD))?;
    }
    if let Some(cuda) = cuda_binary {
        copy_file(cuda, &stage.join("bin").join(SIM_CUDA))?;
    }
    let share = stage.join("share/iqsim");
    copy_dir(&root.join("library"), &share.join("library"))?;
    copy_dir(&root.join("examples"), &share.join("examples"))?;
    copy_file(
        &root.join("schema/scenario.schema.json"),
        &share.join("schema/scenario.schema.json"),
    )?;
    copy_file(
        &root.join("docs/control.schema.json"),
        &share.join("schema/control.schema.json"),
    )?;
    copy_file(
        &root.join("packaging/gnuradio/iqsim_rx.py"),
        &share.join("gnuradio/iqsim_rx.py"),
    )?;
    copy_file(
        &root.join("packaging/quickstart-check.sh"),
        &share.join("quickstart/quickstart-check.sh"),
    )?;
    let doc = stage.join("share/doc/iqsim");
    for (from, to) in DOCS {
        copy_file(&root.join(from), &doc.join(to))?;
    }
    let commit = Command::new("git")
        .args(["rev-parse", "HEAD"])
        .current_dir(root)
        .stderr(Stdio::null())
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map_or_else(
            || "unknown".to_owned(),
            |o| String::from_utf8_lossy(&o.stdout).trim().to_owned(),
        );
    let mut info = format!(
        "package: iqsim {}\ntarget: {target}\nrustc: {rustc}\nprofile: release\n\
         features: sim: (default: none){}\n\
         git commit: {commit}\nCargo.lock sha256: {}\nsim sha256: {}\nsource date epoch: {mtime}\n",
        env!("CARGO_PKG_VERSION"),
        if flavor.cuda { "; sim-cuda: cuda" } else { "" },
        sha256_file(&root.join("Cargo.lock"))?,
        sha256_file(binary)?,
    );
    if let Some(uhd) = uhd_binary {
        info.push_str(&format!("sim-uhd sha256: {}\nfeature: uhd (build with uhd-devel, clang-libs and pkgconf)\nruntime: EPEL UHD 4.6.0.0, libuhd.so.4.6.0, matching images (B205mini firmware 7f7d016 and FPGA 92c09f7, X410 FPGA e547a6b). See install.md.\n",sha256_file(uhd)?));
    }
    if let Some(cuda) = cuda_binary {
        info.push_str(&format!("sim-cuda sha256: {}\n", sha256_file(cuda)?));
        let build = cuda_build_info(cuda)?;
        let sha = build["fatbin_sha256"].as_str().unwrap_or_default();
        let fatbin = find_fatbin(&target_dir(), sha)?;
        copy_file(&fatbin, &stage.join(CUDA_FATBIN))?;
        let arches: Vec<&str> = build["architectures"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|a| a.as_str())
            .collect();
        info.push_str(&format!(
            "cuda toolkit (build time only): {}\ncuda fatbin sha256: {sha} ({CUDA_FATBIN})\n\
             cuda architectures: {}\nnvcc flags: {}\n\
             runtime prerequisite: NVIDIA driver supporting CUDA {} or newer (R580+) and a GPU \
             of compute capability 7.5 or 8.6 and newer within 8.x, or 9.0+ through PTX; \
             no CUDA toolkit. Without a driver or GPU, sim-cuda falls back to the CPU backend.\n",
            build["toolkit"].as_str().unwrap_or_default(),
            arches.join(", "),
            build["nvcc_flags"].as_str().unwrap_or_default(),
            build["min_driver_cuda"].as_str().unwrap_or_default(),
        ));
    }
    fs::write(doc.join("BUILD-INFO.txt"), info)?;
    third_party(stage, target, flavor)?;
    Ok(())
}

/// `<name>.tar.gz` of `stage` (whose directory name is `name`), deterministic.
fn tarball(stage: &Path, name: &str, out: &Path, mtime: u64) -> TaskResult {
    let executable = |rel: &str| rel.starts_with("bin/") || rel.ends_with(".sh");
    let mut entries = tar::collect(stage, name, &executable)?;
    let mut data = Vec::new();
    tar::write(&mut data, &mut entries, mtime)?;
    let file = fs::File::create(out)?;
    let mut gzip = Command::new("gzip")
        .args(["-9", "-n", "-c"])
        .stdin(Stdio::piped())
        .stdout(file)
        .spawn()
        .map_err(|e| err(format!("gzip is needed to compress the tarball: {e}")))?;
    gzip.stdin.take().expect("piped").write_all(&data)?;
    let status = gzip.wait()?;
    if !status.success() {
        return Err(err(format!("gzip failed: {status}")));
    }
    Ok(())
}

/// Builds the binary RPM from the tarball with `packaging/rpm/iqsim.spec`.
fn rpm(
    out: &Path,
    stage_name: &str,
    tarball_name: &str,
    version: &str,
    flavor: Flavor,
) -> Result<PathBuf, Box<dyn Error>> {
    let topdir = out.join("rpmbuild");
    if topdir.exists() {
        fs::remove_dir_all(&topdir)?;
    }
    run(
        "rpmbuild -bb packaging/rpm/iqsim.spec",
        Command::new("rpmbuild")
            .current_dir(workspace_root())
            .arg("-bb")
            .arg("packaging/rpm/iqsim.spec")
            .arg("--define")
            .arg(format!("_topdir {}", topdir.display()))
            .arg("--define")
            .arg(format!("_sourcedir {}", out.display()))
            .arg("--define")
            .arg(format!("iqsim_version {version}"))
            .arg("--define")
            .arg(format!("iqsim_stage {stage_name}"))
            .arg("--define")
            .arg(format!("iqsim_tarball {tarball_name}"))
            .arg("--define")
            .arg(format!("iqsim_cuda {}", u8::from(flavor.cuda)))
            .arg("--define")
            .arg(format!("iqsim_uhd {}", u8::from(flavor.uhd))),
    )?;
    let mut rpms = Vec::new();
    for arch in fs::read_dir(topdir.join("RPMS"))? {
        for f in fs::read_dir(arch?.path())? {
            let p = f?.path();
            if p.extension().is_some_and(|x| x == "rpm") {
                rpms.push(p);
            }
        }
    }
    let [built] = rpms.as_slice() else {
        return Err(err(format!("expected one RPM, found {rpms:?}")));
    };
    let dest = out.join(built.file_name().expect("file name"));
    fs::copy(built, &dest)?;
    Ok(dest)
}

/// Whether to build the RPM.
#[derive(Clone, Copy, PartialEq, Eq)]
enum RpmMode {
    /// Linux: required (fails without rpmbuild). Elsewhere: skipped with a note.
    Auto,
    /// Never.
    Skip,
}

pub fn package(args: &[std::ffi::OsString]) -> TaskResult {
    let mut mode = RpmMode::Auto;
    let mut flavor = Flavor {
        cuda: false,
        uhd: false,
    };
    for a in args {
        match a.to_str() {
            Some("--no-rpm") => mode = RpmMode::Skip,
            Some("--cuda") => flavor.cuda = true,
            Some("--uhd") => flavor.uhd = true,
            _ => {
                return Err(err(format!(
                    "package: unknown argument {}",
                    a.to_string_lossy()
                )));
            }
        }
    }
    let version = env!("CARGO_PKG_VERSION");
    let (target, rustc) = rustc_info()?;
    let target_dir = target_dir();
    let out = target_dir.join("package");
    fs::create_dir_all(&out)?;
    // Both builds write target/release/sim, so each is copied aside before the next.
    let built = out.join("build");
    if built.exists() {
        fs::remove_dir_all(&built)?;
    }
    let build_sim = |features: &[&str], copy_to: &Path| -> TaskResult {
        let mut build = cargo();
        build.args([
            "build",
            "--release",
            "--locked",
            "--offline",
            "-p",
            "iqsim-cli",
        ]);
        build.args(features);
        run(
            &format!(
                "cargo build --release --locked --offline -p iqsim-cli {}",
                features.join(" ")
            ),
            &mut build,
        )?;
        copy_file(&target_dir.join("release/sim"), copy_to)?;
        Ok(())
    };
    let binary = built.join("sim");
    build_sim(&[], &binary)?;
    let cuda_binary = built.join(SIM_CUDA);
    if flavor.cuda {
        // nvcc is needed here (build.rs says so clearly when it is missing); the
        // package itself needs only the driver, at run time.
        build_sim(&["--features", "cuda"], &cuda_binary)?;
    }
    let uhd_binary = built.join(SIM_UHD);
    if flavor.uhd {
        run(
            "UHD development package 4.6.0.0",
            Command::new("pkg-config").args(["--exact-version=4.6.0.0", "uhd"]),
        )?;
        build_sim(&["--features", "uhd"], &uhd_binary)?;
    }
    let stage_name = format!("iqsim-{version}-{target}");
    let stage = out.join(&stage_name);
    let mtime = source_date_epoch();
    header("stage")?;
    stage_tree(
        &stage,
        &binary,
        flavor.cuda.then_some(cuda_binary.as_path()),
        flavor.uhd.then_some(uhd_binary.as_path()),
        &target,
        &rustc,
        mtime,
    )?;
    println!("staged {}", stage.display());
    header("check the staged tree")?;
    check_stage(&stage, version, flavor)?;
    header("tarball")?;
    let tarball_name = format!("{stage_name}.tar.gz");
    let tarball_path = out.join(&tarball_name);
    tarball(&stage, &stage_name, &tarball_path, mtime)?;
    println!("wrote {}", tarball_path.display());
    let mut artifacts = vec![tarball_path];
    let have_rpmbuild = Command::new("rpmbuild")
        .arg("--version")
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|s| s.success());
    match mode {
        RpmMode::Skip => println!("\nRPM skipped (--no-rpm)"),
        RpmMode::Auto if !cfg!(target_os = "linux") => println!(
            "\nRPM skipped: this is not a Linux build. `cargo xtask container-test` builds and installs the RHEL 9 RPM in a container"
        ),
        RpmMode::Auto if !have_rpmbuild => {
            return Err(err(
                "rpmbuild not found: install rpm-build (dnf install rpm-build), or pass --no-rpm for the tarball only",
            ));
        }
        RpmMode::Auto => {
            header("rpm")?;
            let built = rpm(&out, &stage_name, &tarball_name, version, flavor)?;
            println!("wrote {}", built.display());
            artifacts.push(built);
        }
    }
    let mut sums = String::new();
    for a in &artifacts {
        sums.push_str(&format!(
            "{}  {}\n",
            sha256_file(a)?,
            a.file_name().expect("file name").to_string_lossy()
        ));
    }
    fs::write(out.join("SHA256SUMS"), &sums)?;
    header("artifacts")?;
    print!("{sums}");
    println!("(in {}, listed in SHA256SUMS)", out.display());
    Ok(())
}

/// `cargo xtask vendor [DIR]`: `cargo vendor --locked --versioned-dirs DIR` (default
/// `vendor`), on a machine that can reach crates.io or has the crates cached.
pub fn vendor(args: &[std::ffi::OsString]) -> TaskResult {
    let dir = match args {
        [] => "vendor".into(),
        [d] => d.clone(),
        _ => return Err(err("vendor takes at most one directory")),
    };
    let mut command = Command::new(env::var_os("CARGO").unwrap_or_else(|| "cargo".into()));
    command
        .current_dir(workspace_root())
        .args(["vendor", "--locked", "--versioned-dirs"])
        .arg(&dir)
        .stdout(Stdio::null());
    run("cargo vendor --locked --versioned-dirs", &mut command)?;
    println!(
        "\nVendored every crate in Cargo.lock into {}.\n\
         Build from it with networking off:\n  \
         cargo --config .cargo/vendored.toml build --release --locked --offline -p iqsim-cli\n\
         or append .cargo/vendored.toml to .cargo/config.toml. Check the offline build with\n  \
         packaging/verify-offline-build.sh",
        dir.to_string_lossy()
    );
    Ok(())
}

pub(crate) fn podman_ok() -> bool {
    Command::new("podman")
        .args(["info", "--format", "{{.Host.Arch}}"])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|s| s.success())
}

pub(crate) fn podman_has_image(image: &str) -> bool {
    Command::new("podman")
        .args(["image", "exists", image])
        .status()
        .is_ok_and(|s| s.success())
}

/// `cargo xtask container-test [--base IMAGE] [--jobs N]`: builds the RPM inside a
/// RHEL 9-compatible container with networking disabled (vendored crates, the pinned
/// toolchain baked into a builder image), verifies the offline build there, then
/// installs the RPM in a fresh container of the base image, also without networking,
/// and runs the scripted quickstart. Skips with a message when podman is not usable.
/// The RPM and tarball this package run produced: exactly one of each listed in
/// `SHA256SUMS`, each matching its checksum.
fn current_artifacts(package: &Path) -> Result<(String, String), Box<dyn Error>> {
    let sums = fs::read_to_string(package.join("SHA256SUMS"))
        .map_err(|e| err(format!("{}: {e}", package.join("SHA256SUMS").display())))?;
    let (mut rpms, mut tars) = (Vec::new(), Vec::new());
    for line in sums.lines() {
        let (sha, name) = line
            .split_once("  ")
            .ok_or_else(|| err(format!("SHA256SUMS: bad line {line:?}")))?;
        if name.contains('/') || sha256_file(&package.join(name))? != sha {
            return Err(err(format!("{name} does not match SHA256SUMS")));
        }
        if name.ends_with(".rpm") {
            rpms.push(name.to_owned());
        } else if name.ends_with(".tar.gz") {
            tars.push(name.to_owned());
        }
    }
    match (rpms.as_slice(), tars.as_slice()) {
        ([rpm], [tar]) => Ok((rpm.clone(), tar.clone())),
        _ => Err(err(format!(
            "SHA256SUMS must list one RPM and one tarball, not {rpms:?} and {tars:?}"
        ))),
    }
}

pub fn container_test(args: &[std::ffi::OsString]) -> TaskResult {
    let mut base = "registry.access.redhat.com/ubi9/ubi:latest".to_owned();
    let mut jobs: Option<String> = None;
    let mut cuda = false;
    let mut it = args.iter().map(|a| a.to_string_lossy().into_owned());
    while let Some(a) = it.next() {
        match a.as_str() {
            "--base" => base = it.next().ok_or_else(|| err("--base needs an image"))?,
            "--jobs" => jobs = Some(it.next().ok_or_else(|| err("--jobs needs a number"))?),
            "--cuda" => cuda = true,
            _ => return Err(err(format!("container-test: unknown argument {a}"))),
        }
    }
    if !podman_ok() {
        println!(
            "container-test skipped: podman is not installed or cannot reach its machine (try `podman machine start`)"
        );
        return Ok(());
    }
    if cuda {
        return container_test_cuda(&base);
    }
    let root = workspace_root();
    let toolchain = fs::read_to_string(root.join("rust-toolchain.toml"))?;
    let rust = toolchain
        .lines()
        .find_map(|l| l.trim().strip_prefix("channel = "))
        .map(|v| v.trim_matches('"').to_owned())
        .ok_or_else(|| err("rust-toolchain.toml has no channel"))?;
    let lock = fs::read_to_string(root.join("Cargo.lock"))?;
    let missing = missing_vendored(&lock, &root.join("vendor"));
    if !missing.is_empty() {
        header(&format!(
            "cargo xtask vendor (vendor/ lacks {} locked crates, e.g. {})",
            missing.len(),
            missing[0]
        ))?;
        vendor(&[])?;
    }
    // The builder's identity: toolchain, base image and Containerfile. A changed base
    // or Containerfile builds a new image instead of reusing a stale one.
    let containerfile = fs::read(root.join("packaging/container/Containerfile.build"))?;
    let mut identity = Sha256::new();
    identity.update(base.as_bytes());
    identity.update([0]);
    identity.update(&containerfile);
    let identity = hex::encode(identity.finalize());
    let builder = format!("localhost/iqsim-build-rhel9:{rust}-{}", &identity[..12]);
    if !podman_has_image(&builder) {
        // The only networked step: the base image, build tools and the toolchain.
        run(
            "podman build (builder image: base, gcc-c++, rpm-build, Rust toolchain)",
            Command::new("podman")
                .current_dir(root)
                .args(["build", "-t", &builder])
                .arg("--build-arg")
                .arg(format!("BASE={base}"))
                .arg("--build-arg")
                .arg(format!("RUST_VERSION={rust}"))
                .args([
                    "-f",
                    "packaging/container/Containerfile.build",
                    "packaging/container",
                ]),
        )?;
    }
    if !podman_has_image(&base) {
        run(
            "podman pull (install-test base image)",
            Command::new("podman").args(["pull", &base]),
        )?;
    }
    let out = root.join("target/container");
    // Artifacts of an earlier run must not stand in for this one's.
    let package = out.join("package");
    if package.exists() {
        fs::remove_dir_all(&package)?;
    }
    fs::create_dir_all(&out)?;
    let mut build = Command::new("podman");
    build
        .args([
            "run",
            "--rm",
            "--network=none",
            "--security-opt",
            "label=disable",
        ])
        .arg("-v")
        .arg(format!("{}:/src:ro", root.display()))
        .arg("-v")
        .arg(format!("{}:/target", out.display()))
        .args(["-e", "CARGO_TARGET_DIR=/target"])
        .arg("-e")
        .arg(format!("SOURCE_DATE_EPOCH={}", source_date_epoch()));
    if let Some(j) = &jobs {
        build.arg("-e").arg(format!("CARGO_BUILD_JOBS={j}"));
    }
    build.args([
        &builder,
        "bash",
        "/src/packaging/container/build-in-container.sh",
    ]);
    run(
        "podman run --network=none: offline build check and cargo xtask package",
        &mut build,
    )?;
    let (rpm, tar) = current_artifacts(&package)?;
    let stage = tar
        .strip_suffix(".tar.gz")
        .ok_or_else(|| err(format!("{tar} is not a .tar.gz")))?
        .to_owned();
    run(
        "podman run --network=none: install the RPM on a clean base image and run the quickstart",
        Command::new("podman")
            .args(["run", "--rm", "--network=none", "--security-opt", "label=disable"])
            .arg("-v")
            .arg(format!("{}:/pkg:ro", package.display()))
            .args([&base, "bash", "-c"])
            .arg(format!(
                "set -e; rpm -i /pkg/{rpm}; rpm -V iqsim; rpm -qi iqsim; command -v sim; \
                 bash /usr/share/iqsim/quickstart/quickstart-check.sh; \
                 mkdir -p /opt/tarball && tar -xzf /pkg/{tar} -C /opt/tarball && \
                 /opt/tarball/{stage}/bin/sim new --list | grep -q /opt/tarball/{stage}/share/iqsim/library && \
                 echo 'tarball: relocatable, finds its starter library'",
            )),
    )?;
    println!("\ncontainer-test passed: {}", package.join(&rpm).display());
    Ok(())
}

/// The registry crates of `lock` (`Cargo.lock` text) that have no
/// `<name>-<version>` directory in `vendor` (as `cargo vendor --versioned-dirs`
/// writes them), e.g. a crate added after the last vendoring.
fn missing_vendored(lock: &str, vendor: &Path) -> Vec<String> {
    let mut missing = Vec::new();
    for block in lock.split("[[package]]").skip(1) {
        let field = |key: &str| {
            block.lines().find_map(|l| {
                l.strip_prefix(key)
                    .and_then(|v| v.strip_prefix(" = "))
                    .map(|v| v.trim_matches('"').to_owned())
            })
        };
        let (Some(name), Some(version), Some(source)) =
            (field("name"), field("version"), field("source"))
        else {
            continue; // workspace members have no source
        };
        if source.starts_with("registry+") && !vendor.join(format!("{name}-{version}")).is_dir() {
            missing.push(format!("{name}-{version}"));
        }
    }
    missing
}

/// `cargo xtask container-test --cuda`: builds the package with `sim-cuda` on this
/// host (nvcc is a build-time tool, not in the builder image), then installs that
/// RPM, holding the exact binaries checked by `package --cuda`, on a clean base image
/// with no NVIDIA driver and no network. There `sim` is the default build and
/// `sim-cuda` falls back to the CPU backend: it says so, records the fallback and the
/// CUDA build in the manifest, replays (and `sim` refuses that run, a different
/// build), refuses an explicit `--backend cuda`, and passes the quickstart.
fn container_test_cuda(base: &str) -> TaskResult {
    package(&["--cuda".into()])?;
    let package = target_dir().join("package");
    let (rpm, _) = current_artifacts(&package)?;
    if !podman_has_image(base) {
        run(
            "podman pull (install-test base image)",
            Command::new("podman").args(["pull", base]),
        )?;
    }
    let script = "set -e; \
        if ls /usr/lib64/libcuda.so* /usr/lib/libcuda.so* 2>/dev/null; then echo 'base image has a CUDA driver' >&2; exit 1; fi; \
        rpm -i /pkg/RPM; rpm -V iqsim; rpm -qi iqsim | head -3; rpm -ql iqsim | grep -E '^/usr/bin/'; \
        sim --version | grep -qx 'sim [0-9.]*'; \
        sim-cuda --version | grep -qx 'sim [0-9.]* (features: cuda)'; \
        sim backend | grep -q 'built without the cuda feature'; \
        sim-cuda backend | tee /tmp/backend.txt; grep -q 'no CUDA device usable: no NVIDIA CUDA driver' /tmp/backend.txt; \
        cd /tmp; sim-cuda run --offline /usr/share/iqsim/examples/minimal.toml --out /tmp/fb 2>/tmp/err.txt; cat /tmp/err.txt; \
        grep -q 'CUDA unavailable (no NVIDIA CUDA driver' /tmp/err.txt; \
        grep -Eq '\"fallback\": ?\"no NVIDIA CUDA driver' /tmp/fb/run/manifest.json; \
        grep -q '\"features\"' /tmp/fb/run/manifest.json; \
        sim-cuda replay /tmp/fb/run/manifest.json; \
        if sim replay /tmp/fb/run/manifest.json 2>/dev/null; then echo 'sim must refuse a sim-cuda run (different build)' >&2; exit 1; fi; \
        if sim-cuda run --offline /usr/share/iqsim/examples/minimal.toml --out /tmp/x --backend cuda; then echo 'explicit cuda must fail' >&2; exit 1; fi; \
        SIM=sim-cuda bash /usr/share/iqsim/quickstart/quickstart-check.sh >/tmp/qs.txt 2>&1 || { cat /tmp/qs.txt; exit 1; }; tail -2 /tmp/qs.txt; \
        echo 'iqsim with sim-cuda: sim-cuda falls back to the CPU with no driver'";
    run(
        "podman run --network=none: install the RPM with sim-cuda without a driver and check the CPU fallback",
        Command::new("podman")
            .args([
                "run",
                "--rm",
                "--network=none",
                "--security-opt",
                "label=disable",
            ])
            .arg("-v")
            .arg(format!("{}:/pkg:ro", package.display()))
            .args([base, "bash", "-c"])
            .arg(script.replace("RPM", &rpm)),
    )?;
    println!(
        "\ncontainer-test --cuda passed: {}",
        package.join(&rpm).display()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stale_vendor_directories_are_detected() {
        let lock = "version = 4\n\n[[package]]\nname = \"a\"\nversion = \"1.0.0\"\n\
                    source = \"registry+https://github.com/rust-lang/crates.io-index\"\n\n\
                    [[package]]\nname = \"iqsim-core\"\nversion = \"0.1.0\"\n\n\
                    [[package]]\nname = \"cudarc\"\nversion = \"0.19.10\"\n\
                    source = \"registry+https://github.com/rust-lang/crates.io-index\"\n";
        let dir = std::env::temp_dir().join(format!("iqsim-vendor-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("a-1.0.0")).unwrap();
        assert_eq!(missing_vendored(lock, &dir), ["cudarc-0.19.10"]);
        std::fs::create_dir_all(dir.join("cudarc-0.19.10")).unwrap();
        assert!(missing_vendored(lock, &dir).is_empty());
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn cuda_and_unexpected_libraries_fail_the_package() {
        assert!(check_libs(&["libcuda.so.1".into()]).is_err());
        assert!(check_libs(&["/usr/lib/libnvrtc.dylib".into()]).is_err());
        assert!(check_libs(&["libuhd.so.4".into()]).is_err());
        if cfg!(target_os = "linux") {
            check_libs(&["libc.so.6".into(), "libstdc++.so.6".into()]).unwrap();
            assert!(check_libs(&["libzmq.so.5".into()]).is_err());
        }
    }

    #[test]
    fn c_license_comments_are_extracted() {
        let text = "/*\n * Copyright (C) 1995 X.\n * All rights reserved.\n */\n#include <a.h>\n";
        assert_eq!(
            leading_c_comment(text).unwrap(),
            "Copyright (C) 1995 X.\nAll rights reserved.\n"
        );
        assert_eq!(leading_c_comment("#include <a.h>\n"), None);
    }

    /// The known license gaps stay covered: libzmq's SHA-1 notice is extracted from
    /// the vendored source, and zmq-sys borrows zmq's files (review fix).
    #[test]
    fn known_license_gaps_are_covered() {
        assert!(LICENSE_FROM.contains(&("zmq-sys", "zmq")));
        let (_, source, _) = NESTED_NOTICES[0];
        let dirs = package_dirs().unwrap();
        let dir_of = |name: &str| {
            dirs.iter()
                .find(|((n, _), _)| n == name)
                .map(|(_, (d, _))| d.clone())
                .unwrap_or_else(|| panic!("{name} is not in the dependency graph"))
        };
        let text = std::fs::read_to_string(dir_of("zeromq-src").join(source)).unwrap();
        let notice = leading_c_comment(&text).unwrap();
        assert!(notice.contains("WIDE Project"), "{notice}");
        assert!(
            notice.contains("Redistributions in binary form"),
            "{notice}"
        );
        let tmp = std::env::temp_dir().join(format!("iqsim-lic-{}", std::process::id()));
        assert!(!copy_licenses(&dir_of("zmq"), &tmp).unwrap().is_empty());
        let _ = std::fs::remove_dir_all(tmp);
    }

    /// container-test installs exactly what SHA256SUMS lists and what matches it.
    #[test]
    fn artifacts_come_from_sha256sums() {
        let dir = std::env::temp_dir().join(format!("iqsim-sums-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let write = |name: &str, data: &[u8]| std::fs::write(dir.join(name), data).unwrap();
        write("iqsim-0.2.0-1.el9.x86_64.rpm", b"new rpm");
        write("iqsim-0.2.0-x86_64-unknown-linux-gnu.tar.gz", b"new tar");
        write("iqsim-0.1.0-1.el9.x86_64.rpm", b"stale rpm");
        let line = |name: &str| format!("{}  {name}\n", sha256_file(&dir.join(name)).unwrap());
        let sums = line("iqsim-0.2.0-x86_64-unknown-linux-gnu.tar.gz")
            + &line("iqsim-0.2.0-1.el9.x86_64.rpm");
        write("SHA256SUMS", sums.as_bytes());
        assert_eq!(
            current_artifacts(&dir).unwrap(),
            (
                "iqsim-0.2.0-1.el9.x86_64.rpm".to_owned(),
                "iqsim-0.2.0-x86_64-unknown-linux-gnu.tar.gz".to_owned()
            )
        );
        write("iqsim-0.2.0-1.el9.x86_64.rpm", b"tampered");
        assert!(current_artifacts(&dir).is_err());
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn license_file_names() {
        for n in [
            "LICENSE",
            "LICENSE-MIT",
            "license.txt",
            "COPYING.LESSER",
            "NOTICE",
        ] {
            assert!(is_license_file(n), "{n}");
        }
        for n in ["README.md", "Cargo.toml", "src"] {
            assert!(!is_license_file(n), "{n}");
        }
    }
}
