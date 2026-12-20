//! Exercise the same file, capability and resource checks as the operator.
#![forbid(unsafe_code)]

use std::{fs, path::PathBuf, process::Command};

const EXAMPLE: &str = include_str!("../../../examples/hil_b205mini.toml");
const TABLE: &str = include_str!("../../../examples/hil/b205mini_calibration.json");

struct Case(PathBuf);
impl Case {
    fn new(tag: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("iqsim-lint-hil-{tag}-{}", std::process::id()));
        fs::create_dir_all(dir.join("hil")).unwrap();
        fs::write(dir.join("hil/b205mini_calibration.json"), TABLE).unwrap();
        fs::write(
            dir.join("hil/sma_cable.json"),
            include_str!("../../../examples/hil/sma_cable.json"),
        )
        .unwrap();
        Self(dir)
    }
    fn lint(&self, text: &str, ok: bool, needle: &str) {
        fs::write(self.0.join("case.toml"), text).unwrap();
        let out = Command::new(env!("CARGO_BIN_EXE_sim"))
            .current_dir(&self.0)
            .args(["lint", "case.toml"])
            .output()
            .unwrap();
        let log = format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        assert!(
            out.status.success() == ok && log.contains(needle),
            "expected success={ok} and {needle:?}, saw {log}"
        );
    }
}
impl Drop for Case {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn b205_limits_calibration_and_resources() {
    let case = Case::new("limits");
    case.lint(EXAMPLE, true, "");
    for (from, to, needle) in [
        ("channel = 0", "channel = 1", "channel 1 does not exist"),
        ("915 MHz", "65 MHz", "outside"),
        ("4 MS/s", "64 MS/s", "exceeds"),
        ("4 MS/s", "5 MS/s", "whole number"),
        ("915 MHz", "945 MHz", "calibrat"),
        ("-40 dBm", "10 dBm", "full scale"),
        ("400 MB/s", "10 MB/s", "over its"),
        (
            "sinks = []",
            "sinks = [\"file\"]\n[[sinks]]\nname=\"file\"\nkind=\"sigmf\"\nformat=\"cf32_le\"",
            "sc16",
        ),
    ] {
        case.lint(&EXAMPLE.replace(from, to), false, needle);
    }
    case.lint(
        &EXAMPLE
            .replace("4 MS/s", "60 MS/s")
            .replace("32 MHz", "60 MHz")
            .replace("3 MHz", "58 MHz"),
        false,
        "56 MHz",
    );
    case.lint(
        &EXAMPLE.replace("capacity = \"400 MB/s\"", ""),
        true,
        "unverified",
    );
}

#[test]
fn combined_usb_traffic_and_independent_clocks() {
    let case = Case::new("usb");
    let mut s = EXAMPLE.to_owned();
    let copy = &EXAMPLE
        [EXAMPLE.find("[[antenna_ports]]").unwrap()..EXAMPLE.find("[[resources]]").unwrap()];
    s.push_str(
        &copy
            .replace("\"port\"", "\"other\"")
            .replace("\"b205\"", "\"second\"")
            .replace("EXAMPLE0", "SECOND")
            .replace("b205mini_calibration", "second"),
    );
    fs::write(
        case.0.join("hil/second.json"),
        TABLE.replace("EXAMPLE0", "SECOND"),
    )
    .unwrap();
    case.lint(&s, true, "shared 10 MHz and PPS");
    case.lint(&s.replace("400 MB/s", "30 MB/s"), false, "over its");
}

#[test]
fn x410_four_wide_channels_need_both_links() {
    let case = Case::new("x410");
    let mut cal: serde_json::Value = serde_json::from_str(TABLE).unwrap();
    cal["model"] = "x410".into();
    let mut s = EXAMPLE[..EXAMPLE.find("[[antenna_ports]]").unwrap()].to_owned();
    s.push_str("[[hil.devices]]\nname='x'\nmodel='x410'\nserial='EXAMPLE0'\nmaster_clock_rate='491.52 MHz'\nlinks=2\ncalibration='x.json'\n");
    cal["channels"] = (0..4)
        .map(|i| {
            s.push_str(&format!(
                "
[[antenna_ports]]
name='port{i}'
platform='site'
mount='mast'
center_frequency='915 MHz'
sample_rate='491.52 MS/s'
bandwidth='400 MHz'
full_scale='-40 dBm'
sinks=[]
[[hil.tx]]
port='port{i}'
device='x'
channel={i}
"
            ));
            let mut c: serde_json::Value =
                serde_json::from_str::<serde_json::Value>(TABLE).unwrap()["channels"][0].clone();
            c["channel"] = i.into();
            c["antenna"] = "TX/RX0".into();
            c
        })
        .collect();
    fs::write(case.0.join("x.json"), cal.to_string()).unwrap();
    case.lint(&s, true, "unverified");
    case.lint(&s.replace("links=2", "links=1"), false, "1966.08 MS/s");
}
