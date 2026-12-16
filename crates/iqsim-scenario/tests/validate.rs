//! Semantic validation beyond what the schema expresses.

#![forbid(unsafe_code)]

use iqsim_scenario::{Diagnostic, line_col, lint};

const HEAD: &str = "schema_version = 1\nepoch = 2026-01-01T00:00:00Z\nseed = 7\nrun_mode = \"realtime\"\n[metadata]\nname = \"t\"\n";

fn errors(body: &str) -> Vec<(usize, usize, String)> {
    let source = format!("{HEAD}{body}");
    lint(&source)
        .into_iter()
        .map(|d: Diagnostic| {
            let (line, col) = d.location(&source).unwrap();
            (line, col, d.message)
        })
        .collect()
}

#[test]
fn header_only_scenario_is_clean() {
    assert!(errors("").is_empty());
}

#[test]
fn scoped_duplicates_and_empty_channels() {
    let body = r#"
[[platforms]]
name = "p"
position = { lat = 0, lon = 0, alt = "0 m ellipsoid" }
mounts = [{ name = "m", antenna = "isotropic" }, { name = "m", antenna = "isotropic" }]

[[platforms]]
name = "q"
position = { lat = 1, lon = 1, alt = "0 m ellipsoid" }
mounts = [{ name = "m", antenna = "isotropic" }]

[[receivers]]
name = "r"
platform = "p"
channels = []

[[receivers]]
name = "r2"
platform = "q"

[[receivers.channels]]
name = "c"
center_frequency = "1030 MHz"
sample_rate = "20 MS/s"
bandwidth = "18 MHz"

[[receivers.channels]]
name = "c"
center_frequency = "0 Hz"
sample_rate = "20 MS/s"
bandwidth = "-1 MHz"
"#;
    let found = errors(body);
    let messages: Vec<_> = found.iter().map(|(_, _, m)| m.as_str()).collect();
    assert_eq!(
        messages,
        [
            "duplicate name \"m\" among the mounts of platform \"p\"",
            "receiver \"r\" has no channels; add at least one [[receivers.channels]]",
            "duplicate name \"c\" among the channels of receiver \"r2\"",
            "the centre frequency must be positive",
            "the bandwidth must be positive",
        ],
        "{found:#?}"
    );
    // Mount "m" on platform "q" is not a duplicate of p's mount "m"; errors are in
    // source order.
    assert!(
        found
            .windows(2)
            .all(|w| (w[0].0, w[0].1) <= (w[1].0, w[1].1))
    );
}

/// The response needs 0 < bandwidth < stopband ≤ rate, compared exactly: a bandwidth
/// equal to a fractional rate is caught (no transition band below the default
/// stopband), and one a micro-hertz above it exceeds the rate. (Prompt 4 allowed
/// bandwidth = rate; prompt 6 needs a transition band to build H_rx.)
#[test]
fn bandwidth_is_compared_exactly_against_a_fractional_sample_rate() {
    let body = r#"
[[platforms]]
name = "p"
position = { lat = 0, lon = 0, alt = "0 m MSL" }
[[antenna_ports]]
name = "port"
platform = "p"
center_frequency = "1090 MHz"
sample_rate = "2.5 S/s"
bandwidth = "2.5 Hz"
[[antenna_ports]]
name = "port2"
platform = "p"
center_frequency = "1090 MHz"
sample_rate = "2.5 S/s"
bandwidth = "2.500001 Hz"
[[antenna_ports]]
name = "port3"
platform = "p"
center_frequency = "1090 MHz"
sample_rate = "2.5 S/s"
bandwidth = "2.499999 Hz"
[[antenna_ports]]
name = "port4"
platform = "p"
center_frequency = "1090 MHz"
sample_rate = "2.5 S/s"
bandwidth = "2 Hz"
response = { stopband = "2 Hz" }
"#;
    let found = errors(body);
    assert_eq!(found.len(), 3, "{found:#?}");
    assert!(found[0].2.contains(
        "antenna port \"port\": bandwidth 2.5 Hz leaves no transition band below the default stopband"
    ));
    assert!(found[1].2.contains(
        "antenna port \"port2\": bandwidth 2.500001 Hz exceeds the complex sample rate 2.5 S/s"
    ));
    assert!(
        found[2]
            .2
            .contains("stopband 2 Hz must be wider than the bandwidth 2 Hz")
    );
}

#[test]
fn reference_kinds_and_mounts() {
    let body = r#"
[[platforms]]
name = "p"
position = { lat = 0, lon = 0, alt = "0 m MSL" }
[[emitters]]
name = "e"
platform = "e"
mount = "nose"
frequency = "1090 MHz"
power = "1 W"
behavior = "lib/always_on"
waveform = "cw"
[[sinks]]
name = "s"
kind = "vita49"
resources = ["p", "nic9"]
"#;
    let messages: Vec<_> = errors(body).into_iter().map(|(_, _, m)| m).collect();
    assert_eq!(
        messages,
        [
            "emitter \"e\" refers to \"e\", which is an emitter, not a platform",
            "sink \"s\" refers to \"p\", which is a platform, not a resource",
            "sink \"s\" refers to unknown resource \"nic9\"",
        ]
    );
}

#[test]
fn syntax_errors_are_located() {
    let source = "schema_version = 1\nepoch = 2026-01-01T00:00:00Z\nseed = -1\n";
    let found = lint(source);
    assert_eq!(found.len(), 1);
    assert_eq!(found[0].location(source), Some((3, 8)));
    assert_eq!(line_col(source, 0), (1, 1));
}

#[test]
fn iq_file_emitters() {
    let platform =
        "[[platforms]]\nname = \"p\"\nposition = { lat = 0, lon = 0, alt = \"0 m ellipsoid\" }\n";
    let emitter = |name: &str, waveform: &str, iq: &str| {
        format!(
            "[[emitters]]\nname = \"{name}\"\nplatform = \"p\"\nfrequency = \"1 GHz\"\npower = \"0 dBm\"\nbehavior = \"always_on\"\nwaveform = \"{waveform}\"\n{iq}\n"
        )
    };
    let clean = format!(
        "{platform}{}",
        emitter(
            "a",
            "iq_file",
            r#"iq_file = { path = "rec", start = "1 ms", end = "loop", normalization = "rms", sample_rate = "2 MS/s", response = { bandwidth = "1.5 MHz", stopband = "2 MHz", attenuation = "90 dB" } }"#
        )
    );
    assert!(errors(&clean).is_empty(), "{:?}", errors(&clean));
    let body = format!(
        "{platform}{}{}{}{}",
        emitter("missing", "iq_file", ""),
        emitter(
            "stray",
            "cw",
            r#"iq_file = { path = "rec", end = "stop", normalization = "full_scale" }"#
        ),
        emitter(
            "bad",
            "iq_file",
            r#"iq_file = { path = " ", start = "-1 ms", end = "zero_pad", normalization = "rms", sample_rate = "2 MS/s", response = { bandwidth = "3 MHz", stopband = "1 MHz", attenuation = "10 dB" } }"#
        ),
        emitter(
            "ok",
            "iq_file",
            r#"iq_file = { path = "x", end = "loop", normalization = "rms" }"#
        ),
    );
    let messages: Vec<String> = errors(&body).into_iter().map(|(_, _, m)| m).collect();
    for needle in [
        "emitter \"missing\": waveform \"iq_file\" needs an iq_file table",
        "emitter \"stray\": an iq_file table needs waveform = \"iq_file\"",
        "emitter \"bad\": iq_file.path is empty",
        "emitter \"bad\": iq_file.start cannot be negative",
        "emitter \"bad\": iq_file response bandwidth exceeds the native sample rate",
        "emitter \"bad\": iq_file response stopband must be wider than its bandwidth",
        "emitter \"bad\": iq_file response attenuation must be 20 to 200 dB",
    ] {
        assert!(
            messages.iter().any(|m| m.contains(needle)),
            "missing {needle:?} in {messages:?}"
        );
    }
    assert_eq!(messages.len(), 7, "{messages:?}");
    // Unknown end policy or normalization is a parse error.
    let typo = format!(
        "{platform}{}",
        emitter(
            "t",
            "iq_file",
            r#"iq_file = { path = "x", end = "forever", normalization = "rms" }"#
        )
    );
    assert!(iqsim_scenario::parse(&format!("{HEAD}{typo}")).is_err());
}

#[test]
fn behaviors_and_their_tables() {
    let platform =
        "[[platforms]]\nname = \"p\"\nposition = { lat = 0, lon = 0, alt = \"0 m ellipsoid\" }\n";
    let emitter = |name: &str, behavior: &str, waveform: &str, tables: &str| {
        format!(
            "[[emitters]]\nname = \"{name}\"\nplatform = \"p\"\nfrequency = \"1 GHz\"\npower = \"0 dBm\"\nbehavior = \"{behavior}\"\nwaveform = \"{waveform}\"\n{tables}\n"
        )
    };
    let clean = format!(
        "{platform}{}{}[truth]\nstate_interval = \"10 ms\"\n",
        emitter(
            "radar",
            "periodic",
            "pulse",
            "pulse = { width = \"1 us\", rise = \"50 ns\", fall = \"0 s\" }\nperiodic = { interval = \"2.5 ms\", start = \"1 ms\" }"
        ),
        emitter(
            "echo",
            "responder",
            "pulse",
            "pulse = { width = \"450 ns\" }\nresponder = { source = \"radar\", delay = \"3 us\", sensitivity = \"-74 dBm\" }"
        ),
    );
    assert!(errors(&clean).is_empty(), "{:?}", errors(&clean));
    let body = format!(
        "{platform}{}{}{}{}{}{}{}{}{}[truth]\nstate_interval = \"0 s\"\n",
        emitter("cw", "always_on", "cw", ""),
        emitter("unknown", "blink", "cw", ""),
        emitter(
            "wrong",
            "always_on",
            "pulse",
            "pulse = { width = \"1 us\" }"
        ),
        emitter("bare", "periodic", "pulse", ""),
        emitter(
            "bad",
            "periodic",
            "pulse",
            "pulse = { width = \"0 s\", rise = \"1 us\", fall = \"-1 ns\" }\nperiodic = { interval = \"0 s\", start = \"-1 s\" }\nresponder = { source = \"cw\", delay = \"1 us\", sensitivity = \"0 dBm\" }"
        ),
        emitter(
            "self",
            "responder",
            "pulse",
            "pulse = { width = \"1 us\" }\nresponder = { source = \"self\", delay = \"-1 us\", sensitivity = \"0 dBm\" }"
        ),
        emitter(
            "deaf",
            "responder",
            "pulse",
            "pulse = { width = \"1 us\" }\nresponder = { source = \"cw\", delay = \"1 us\", sensitivity = \"0 dBm\" }\n[[emitters]]\nname = \"lost\"\nplatform = \"p\"\nfrequency = \"1 GHz\"\npower = \"0 dBm\"\nbehavior = \"responder\"\nwaveform = \"pulse\"\npulse = { width = \"1 us\" }\nresponder = { source = \"nobody\", delay = \"1 us\", sensitivity = \"0 dBm\" }"
        ),
        emitter(
            "short",
            "periodic",
            "pulse",
            "pulse = { width = \"20 ns\" }\nperiodic = { interval = \"1 ms\" }"
        ),
        emitter(
            "slow",
            "periodic",
            "pulse",
            "pulse = { width = \"5 ms\", rise = \"2 ms\", fall = \"2 ms\" }\nperiodic = { interval = \"10 ms\" }"
        ),
    );
    let messages: Vec<String> = errors(&body).into_iter().map(|(_, _, m)| m).collect();
    for needle in [
        "emitter \"unknown\": unknown behavior \"blink\"",
        "emitter \"wrong\": behavior \"always_on\" takes the waveform \"cw\" or \"iq_file\", not \"pulse\"",
        "emitter \"bare\": waveform \"pulse\" needs a pulse table",
        "emitter \"bare\": behavior \"periodic\" needs a periodic table",
        "emitter \"bad\": a responder table needs behavior = \"responder\"",
        "emitter \"bad\": pulse.width must be positive",
        "emitter \"bad\": pulse.rise must be 0 to pulse.width and at most 1 ms",
        "emitter \"bad\": pulse.fall must be 0 to 1 ms",
        "emitter \"short\": pulse.width is shorter than the default 50 ns rise",
        "emitter \"slow\": pulse.rise must be 0 to pulse.width and at most 1 ms",
        "emitter \"slow\": pulse.fall must be 0 to 1 ms",
        "emitter \"bad\": periodic.interval must be positive",
        "emitter \"bad\": periodic.start cannot be negative",
        "emitter \"bad\": responder.source \"cw\" does not emit pulses",
        "emitter \"self\": responder.delay cannot be negative",
        "emitter \"self\": a responder cannot answer itself",
        "emitter \"deaf\": responder.source \"cw\" does not emit pulses",
        "emitter \"lost\": responder.source \"nobody\" is not an emitter",
        "truth.state_interval must be positive",
    ] {
        assert!(
            messages.iter().any(|m| m.contains(needle)),
            "missing {needle:?} in {messages:?}"
        );
    }
    assert_eq!(messages.len(), 19, "{messages:#?}");
}

#[test]
fn examples_lint_clean() {
    for name in ["minimal.toml", "iq_file.toml", "behavior.toml"] {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples")
            .join(name);
        let source = std::fs::read_to_string(&path).unwrap();
        let found = lint(&source);
        assert!(found.is_empty(), "{name}: {:?}", found);
    }
}

#[test]
fn world_table() {
    assert!(
        errors("[world]\ngeoid = { path = \"egm96-5.pgm\" }\npressure_offset = \"-35.5 hPa\"\n")
            .is_empty()
    );
    assert!(errors("[world]\npressure_offset = \"29.92 inHg\"\n").len() == 1);
    let e = errors("[world]\ngeoid = { path = \" \" }\npressure_offset = \"201 hPa\"\n");
    let m: Vec<&str> = e.iter().map(|(_, _, m)| m.as_str()).collect();
    assert_eq!(
        m,
        [
            "world.geoid.path is empty",
            "world.pressure_offset must be within ±200 hPa"
        ]
    );
    // Line 8 of the full source is `geoid = …`; the span starts at the path string.
    assert_eq!((e[0].0, e[0].1), (8, 18));
    // Units are checked like every other quantity, and unknown fields are rejected.
    assert!(!errors("[world]\npressure_offset = \"5 hpa\"\n").is_empty());
    assert!(!errors("[world]\ngeoid_path = \"x\"\n").is_empty());
}

#[test]
fn trajectory_example_is_clean() {
    let source = include_str!("../../../examples/trajectories.toml");
    let found: Vec<String> = lint(source).into_iter().map(|d| d.message).collect();
    assert!(found.is_empty(), "{found:?}");
}

#[test]
fn trajectory_fields_follow_their_kind() {
    let body = r#"
[[platforms]]
name = "s"
position = { lat = 0, lon = 0, alt = "0 m ellipsoid" }
trajectory = { kind = "static", speed = "100 kt", limits = { accel = "1 m/s²" } }

[[platforms]]
name = "m"
position = { lat = 0, lon = 0, alt = "FL100" }
[platforms.trajectory]
kind = "maneuvers"
speed = "0.5 m/s"
attitude = { heading = "10 deg" }
smoothing = "1 s"
limits = { bank = "85 deg", jerk = "0 m/s³" }
[[platforms.trajectory.maneuvers]]
kind = "turn"
rate = "3 deg/s"
bank = "20 deg"
duration = "10 s"
[[platforms.trajectory.maneuvers]]
kind = "climb"
vertical_rate = "0 ft/min"
altitude = "FL120"
speed = "200 kt"
[[platforms.trajectory.maneuvers]]
kind = "straight"
direction = "left"

[[platforms]]
name = "t"
position = { lat = 0, lon = 0, alt = "0 m ellipsoid" }
[platforms.trajectory]
kind = "track"
points = [
  { time = "1 s", lat = 0, lon = 0, alt = "0 m HAE" },
  { time = "1 s", lat = 0, lon = 0.001, alt = "0 m HAE" },
]

[[platforms]]
name = "g"
position = { lat = 0, lon = 0, alt = "0 m MSL" }
[platforms.trajectory]
kind = "ground"
speed = "10 m/s"
heading = "0 deg"
angle_of_attack = "1 deg"
[[platforms.trajectory.maneuvers]]
kind = "climb"
angle = "1 deg"
duration = "5 s"
"#;
    let found = errors(body);
    let messages: Vec<&str> = found.iter().map(|(_, _, m)| m.as_str()).collect();
    let expect = [
        "platform \"s\": `speed` does not apply to a static trajectory",
        "platform \"s\": a static trajectory has no limits",
        "platform \"m\": a maneuvers trajectory needs `heading`",
        "platform \"m\": `attitude` does not apply to a maneuvers trajectory",
        "platform \"m\": `smoothing` does not apply to a maneuvers trajectory",
        "platform \"m\": the speed must be at least 1 m/s",
        "platform \"m\": limits.bank must be between 0° and 80°",
        "platform \"m\": limits.jerk must be positive",
        "platform \"m\", maneuver 1: a turn maneuver needs exactly one of `rate`, `bank`",
        "platform \"m\", maneuver 1: a turn by duration or by angle needs a `direction`",
        "platform \"m\", maneuver 2: `speed` does not apply to a climb maneuver",
        "platform \"m\", maneuver 2: the vertical rate cannot be zero",
        "platform \"m\", maneuver 3: `direction` only applies to a turn",
        "platform \"m\", maneuver 3: a straight maneuver needs exactly one of `duration`",
        "platform \"t\": a track trajectory starts at its first point; remove `position`",
        "platform \"t\": track point times must increase",
        "platform \"g\": a ground platform's altitude must be AGL (its height above the ground)",
        "platform \"g\": `angle_of_attack` does not apply to a ground trajectory",
        "platform \"g\", maneuver 1: a ground platform cannot climb",
    ];
    for e in expect {
        assert!(messages.contains(&e), "missing {e:?} in {messages:#?}");
    }
    assert_eq!(messages.len(), expect.len(), "{messages:#?}");
}

#[test]
fn antennas_mounts_and_airframes() {
    let clean = r#"
[[antennas]]
name = "blade"
kind = "blade"
ground_radius = "1.5 m"
[[antennas]]
name = "ssr-sum"
kind = "ssr"
beamwidth = "2.4 deg"
channel = "sum"
[[antennas]]
name = "dish"
kind = "dish"
diameter = "3 m"
efficiency = 0.55
polarization = "rhcp"
[[antennas]]
name = "pair"
kind = "array"
element = "isotropic"
elements = [{ y = "-0.07 m" }, { y = "0.07 m", phase = "90 deg", gain = "-1 dB" }]
[[antennas]]
name = "measured"
kind = "grid"
path = "patterns/blade.pattern"
[[platforms]]
name = "ac"
position = { lat = 0, lon = 0, alt = "3000 m MSL" }
mounts = [
  { name = "belly", antenna = "blade", lever_arm = { x = "2 m", z = "2 m" } },
  { name = "top", antenna = "isotropic", orientation = { roll = "180 deg" } },
]
[platforms.airframe]
fuselage = { radius = "2 m", front = { x = "15 m" }, back = { x = "-15 m" } }
plates = [{ corners = [{ x = "2 m", y = "1.8 m" }, { x = "-2 m", y = "1.8 m" }, { x = "-3 m", y = "18 m" }, { x = "0 m", y = "18 m" }] }]
shadow_loss = "25 dB"
[[platforms]]
name = "site"
position = { lat = 0, lon = 0.1, alt = "0 m MSL" }
mounts = [{ name = "mast", antenna = "ssr-sum", orientation = { pitch = "90 deg" } }]
airframe = { path = "airframes/ground.toml" }
"#;
    let found = errors(clean);
    assert!(found.is_empty(), "{found:?}");

    let bad = r#"
[[antennas]]
name = "isotropic"
kind = "isotropic"
[[antennas]]
name = "m"
kind = "monopole"
beamwidth = "3 deg"
[[antennas]]
name = "d"
kind = "dish"
diameter = "0 m"
efficiency = 1.5
[[antennas]]
name = "a"
kind = "array"
element = "a"
elements = [{ x = "1 m" }]
[[antennas]]
name = "s"
kind = "ssr"
beamwidth = "3 deg"
elevation_peak = "-10 deg"
[[platforms]]
name = "p"
position = { lat = 0, lon = 0, alt = "0 m MSL" }
mounts = [{ name = "x", antenna = "nope", lever_arm = { x = "2 km" } }]
airframe = { path = "f.toml", shadow_loss = "3 dB" }
[[platforms]]
name = "q"
position = { lat = 0, lon = 0, alt = "0 m MSL" }
airframe = { plates = [{ corners = [{ x = "1 m" }, { y = "1 m" }] }], shadow_loss = "-1 dB" }
"#;
    let m: Vec<String> = errors(bad).into_iter().map(|(_, _, m)| m).collect();
    let want = [
        "\"isotropic\" is a built-in antenna; choose another name",
        "antenna \"m\": a monopole antenna needs `height`",
        "antenna \"m\": `beamwidth` does not apply to a monopole antenna",
        "antenna \"d\": `diameter` must be in (0, 1000 m]",
        "antenna \"d\": `efficiency` must be in (0, 1]",
        "antenna \"a\": the array element \"a\" is itself an array",
        "antenna \"s\": need −30° ≤ elevation_cutoff < elevation_peak < 60° (got -5° and -10°)",
        "mount \"x\" of platform \"p\" refers to unknown antenna \"nope\" (define it in [[antennas]] or use \"isotropic\")",
        "mount \"x\" of platform \"p\": lever_arm: each coordinate must be within ±1000 m",
        "platform \"p\": an airframe has either `path` or inline fields, not both",
        "platform \"q\": a plate needs at least 3 corners",
        "platform \"q\": `shadow_loss` must be in [0 dB, 200 dB]",
    ];
    for w in want {
        assert!(m.iter().any(|x| x == w), "missing {w:?} in {m:#?}");
    }
    assert_eq!(m.len(), want.len(), "{m:#?}");
}

#[test]
fn airframe_files() {
    let a = iqsim_scenario::parse_airframe(
        "fuselage = { radius = \"2 m\", front = { x = \"15 m\" }, back = { x = \"-15 m\" } }\n",
    )
    .unwrap();
    assert!(iqsim_scenario::validate_airframe_file(&a).is_empty());
    let a = iqsim_scenario::parse_airframe("path = \"x.toml\"\n").unwrap();
    let m: Vec<String> = iqsim_scenario::validate_airframe_file(&a)
        .into_iter()
        .map(|d| d.message)
        .collect();
    assert_eq!(
        m,
        [
            "an airframe file cannot name another file (`path`)",
            "the airframe file: an airframe needs a `fuselage` or `plates`"
        ]
    );
    assert!(iqsim_scenario::parse_airframe("wings = 2\n").is_err());
}
