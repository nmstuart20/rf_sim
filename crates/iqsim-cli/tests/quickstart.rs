//! The scripted quickstart (prompt 19): `packaging/quickstart-check.sh`, which
//! `cargo xtask container-test` runs on the installed RPM, runs here against the
//! development binary and the workspace's examples and library, so the documented
//! steps stay true in CI. Step 6 drives GNU Radio through the bridge when GNU Radio is
//! installed (`IQSIM_GNURADIO_PYTHON`, or the Homebrew 3.10 venv); otherwise the
//! reference consumer stands in for the flowgraph.

#![forbid(unsafe_code)]

use std::path::{Path, PathBuf};
use std::process::Command;

fn workspace() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn gnuradio_python() -> Option<PathBuf> {
    let p = std::env::var_os("IQSIM_GNURADIO_PYTHON")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from("/opt/homebrew/Cellar/gnuradio/3.10.12.0_12/libexec/venv/bin/python")
        });
    p.exists().then_some(p)
}

#[test]
fn the_quickstart_script_passes_against_the_development_build() {
    let scratch = std::env::temp_dir().join(format!("iqsim-qs-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&scratch);
    std::fs::create_dir_all(&scratch).unwrap();
    let mut command = Command::new("bash");
    command
        .arg(workspace().join("packaging/quickstart-check.sh"))
        .env("SIM", env!("CARGO_BIN_EXE_sim"))
        .env("IQSIM_SHARE", workspace())
        .env("TMPDIR", &scratch);
    match gnuradio_python() {
        Some(py) => {
            // gnuradio.zeromq imports pyzmq at load, which the C++ blocks do not use.
            let stub = scratch.join("stub/zmq");
            std::fs::create_dir_all(&stub).unwrap();
            std::fs::write(stub.join("__init__.py"), "").unwrap();
            command
                .env("IQSIM_GNURADIO_PYTHON", py)
                .env("PYTHONPATH", scratch.join("stub"));
        }
        None => {
            eprintln!("GNU Radio not found: the quickstart uses the reference consumer");
            command.env("IQSIM_GNURADIO_PYTHON", "");
        }
    }
    // Three free loopback ports, held together while chosen so they differ; another
    // process can still take one before the script binds it, so a bind failure is
    // retried with new ports.
    let mut out = None;
    for _ in 0..3 {
        let listeners: Vec<_> = (0..3)
            .map(|_| std::net::TcpListener::bind("127.0.0.1:0").unwrap())
            .collect();
        let ports: Vec<String> = listeners
            .iter()
            .map(|l| l.local_addr().unwrap().port().to_string())
            .collect();
        drop(listeners);
        let o = command
            .env("IQSIM_QS_PORTS", ports.join(" "))
            .output()
            .unwrap();
        let text =
            String::from_utf8_lossy(&o.stdout).into_owned() + &String::from_utf8_lossy(&o.stderr);
        let retry = !o.status.success() && text.contains("Address already in use");
        out = Some(o);
        if !retry {
            break;
        }
    }
    let out = out.expect("ran");
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(
        out.status.success(),
        "quickstart failed\n--- stdout\n{stdout}\n--- stderr\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(stdout.ends_with("quickstart: ok\n"), "{stdout}");
    assert!(stdout.contains("bundle replay ok"), "{stdout}");
    assert!(stdout.contains("end of stream confirmed"), "{stdout}");
    let _ = std::fs::remove_dir_all(&scratch);
}
