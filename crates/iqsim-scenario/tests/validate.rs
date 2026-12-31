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
endpoint = "udp://127.0.0.1:5000"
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
        "emitter \"wrong\": behavior \"always_on\" takes the waveform \"cw\" or \"iq_file\" or \"sdr_rx\" or \"multitone\" or \"am\" or \"fm\" or \"psk\" or \"qam\" or \"relay\" or \"dvb_s2\", not \"pulse\"",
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
fn mode_ac_tables() {
    let head = "[[antennas]]\nname = \"ctl\"\nkind = \"ssr\"\nbeamwidth = \"2.4 deg\"\nchannel = \"control\"\n\
                [[platforms]]\nname = \"p\"\nposition = { lat = 0, lon = 0, alt = \"0 m ellipsoid\" }\n\
                mounts = [{ name = \"m\", antenna = \"ctl\" }]\n";
    let ssr = |name: &str, extra: &str, table: &str| {
        format!(
            "[[emitters]]\nname = \"{name}\"\nplatform = \"p\"\n{extra}frequency = \"1030 MHz\"\npower = \"60 dBm\"\nbehavior = \"ssr_interrogator\"\nwaveform = \"mode_ac_interrogation\"\n[emitters.ssr_interrogator]\n{table}\n"
        )
    };
    let xpdr = |name: &str, freq: &str, table: &str| {
        format!(
            "[[emitters]]\nname = \"{name}\"\nplatform = \"p\"\nfrequency = \"{freq}\"\npower = \"54 dBm\"\nbehavior = \"mode_ac_transponder\"\nwaveform = \"mode_ac_reply\"\n[emitters.mode_ac_transponder]\n{table}\n"
        )
    };
    let clean = format!(
        "{head}{}{}",
        ssr(
            "ssr",
            "mount = \"m\"\n",
            "control_antenna = \"ctl\"\nprf = \"250 Hz\"\nstagger = [\"0 us\", \"-50 us\"]\njitter = \"10 us\"\ninterlace = [\"A\", \"A\", \"C\"]"
        ),
        xpdr(
            "x",
            "1090 MHz",
            "squawk = \"7000\"\ninterrogators = [\"ssr\"]\nident = [{ at = \"1 s\" }]"
        ),
    );
    assert!(errors(&clean).is_empty(), "{:?}", errors(&clean));
    let body = format!(
        "{head}{}{}{}{}{}",
        // No mount, an unknown control antenna, a PRI shorter than an interrogation,
        // negative jitter and scan period, edges too long.
        ssr(
            "bad_ssr",
            "",
            "control_antenna = \"nope\"\nprf = \"50 kHz\"\nscan_period = \"-1 s\"\nrise = \"1 us\"\nfall = \"1 us\""
        ),
        ssr(
            "jittery",
            "mount = \"m\"\n",
            "control_antenna = \"ctl\"\nprf = \"1 kHz\"\njitter = \"-1 us\""
        ),
        // A malformed squawk, a non-interrogator, out-of-standard timings, a carrier
        // beyond 1090 ± 3 MHz with the default 1 MHz spread, a short ident.
        xpdr(
            "bad_x",
            "1092.5 MHz",
            "squawk = \"7800\"\ninterrogators = [\"good_x\", \"ghost\"]\nreply_delay = \"4 us\"\nreply_jitter = \"60 ns\"\ndead_time = \"200 us\"\nsuppression = \"20 us\"\nident = [{ at = \"0 s\", duration = \"5 s\" }]\nrise = \"500 ns\"\nfall = \"500 ns\""
        ),
        xpdr(
            "good_x",
            "1090 MHz",
            "squawk = \"1200\"\ncarrier_spread = \"3 MHz\""
        ),
        // A transponder table on the wrong behavior, and a transponder without one.
        "[[emitters]]\nname = \"mixed\"\nplatform = \"p\"\nfrequency = \"1090 MHz\"\npower = \"0 dBm\"\nbehavior = \"mode_ac_transponder\"\nwaveform = \"pulse\"\n",
    );
    let messages: Vec<String> = errors(&body).into_iter().map(|(_, _, m)| m).collect();
    for needle in [
        "emitter \"bad_ssr\": ssr_interrogator needs the emitter's mount",
        "emitter \"bad_ssr\": ssr_interrogator.control_antenna refers to unknown antenna \"nope\"",
        "emitter \"bad_ssr\": ssr_interrogator.scan_period must be positive",
        "emitter \"bad_ssr\": ssr_interrogator: the shortest interval",
        "emitter \"bad_ssr\": ssr_interrogator: rise + fall must be at most 1600 ns",
        "emitter \"jittery\": ssr_interrogator.jitter cannot be negative",
        "emitter \"bad_x\": mode_ac_transponder.squawk must be four octal digits",
        "emitter \"bad_x\": mode_ac_transponder: \"good_x\" is not an ssr_interrogator",
        "emitter \"bad_x\": mode_ac_transponder: \"ghost\" is not an emitter",
        "emitter \"bad_x\": mode_ac_transponder: reply_delay ± reply_jitter (defaults 3 µs, 50 ns) must stay within 2.5 to 3.5 µs",
        "emitter \"bad_x\": mode_ac_transponder.reply_jitter must be 0 to 50 ns",
        "emitter \"bad_x\": mode_ac_transponder.dead_time must be 0 to 125 µs",
        "emitter \"bad_x\": mode_ac_transponder.suppression must be 25 to 45 µs",
        "emitter \"bad_x\": mode_ac_transponder: the frequency ± carrier_spread",
        "emitter \"bad_x\": mode_ac_transponder.ident: at cannot be negative and duration must be 15 to 30 s",
        "emitter \"bad_x\": mode_ac_transponder: rise + fall must be at most 900 ns",
        "emitter \"mixed\": behavior \"mode_ac_transponder\" takes the waveform \"mode_ac_reply\", not \"pulse\"",
        "emitter \"mixed\": behavior \"mode_ac_transponder\" needs a mode_ac_transponder table",
    ] {
        assert!(
            messages.iter().any(|m| m.contains(needle)),
            "missing {needle:?} in {messages:#?}"
        );
    }
    assert_eq!(messages.len(), 19, "{messages:#?}");

    // Review findings: out-of-range values that used to pass lint (or panic in it).
    let body = format!(
        "{head}{}{}{}{}{}",
        ssr(
            "huge",
            "mount = \"m\"\n",
            "control_antenna = \"ctl\"\nprf = \"1 kHz\"\nstagger = [\"9223372036854775807 ps\"]\nrise = \"9223372036854775807 ps\""
        ),
        ssr(
            "slow",
            "mount = \"m\"\n",
            "control_antenna = \"ctl\"\nprf = \"0.01 Hz\""
        ),
        ssr(
            "uhf",
            "mount = \"m\"\n",
            "control_antenna = \"ctl\"\nprf = \"1 kHz\"\njitter = \"2 ms\""
        )
        .replace("1030 MHz", "915 MHz"),
        xpdr(
            "edge_x",
            "1090 MHz",
            "squawk = \"1200\"\nreply_delay = \"2.5 us\"\nmtl = \"0 W\"\nident = [{ at = \"9223372036854775807 ps\" }]"
        ),
        xpdr(
            "fine_x",
            "1090 MHz",
            "squawk = \"1200\"\nreply_delay = \"2.55 us\"\nreply_jitter = \"50 ns\"\ninterrogators = []"
        ),
    );
    let messages: Vec<String> = errors(&body).into_iter().map(|(_, _, m)| m).collect();
    for needle in [
        "emitter \"huge\": ssr_interrogator.stagger entries must be within ±1/prf",
        "emitter \"huge\": ssr_interrogator: rise must be 0 to 1 µs",
        "emitter \"huge\": ssr_interrogator: rise + fall must be at most 1600 ns",
        "emitter \"slow\": ssr_interrogator.prf must be at least 0.1 Hz",
        "emitter \"uhf\": ssr_interrogator: the frequency must be 1030 ± 0.2 MHz",
        "emitter \"uhf\": ssr_interrogator.jitter must be at most 1/prf",
        "emitter \"uhf\": ssr_interrogator: the shortest interval",
        "emitter \"edge_x\": mode_ac_transponder: reply_delay ± reply_jitter",
        "emitter \"edge_x\": mode_ac_transponder.mtl must be a positive power",
        "emitter \"edge_x\": mode_ac_transponder.ident: at cannot be negative",
    ] {
        assert!(
            messages.iter().any(|m| m.contains(needle)),
            "missing {needle:?} in {messages:#?}"
        );
    }
    assert_eq!(messages.len(), 10, "{messages:#?}");
}

/// Every example lints clean through the full load path (library expansion included;
/// the reference scenario uses the starter library since prompt 17).
#[test]
fn examples_lint_clean() {
    lint_clean("examples", 9);
}

/// So do the scenarios of `cargo xtask validate gnss` (docs/validation.md).
#[test]
fn gnss_validation_cases_lint_clean() {
    lint_clean("tests/gnss-sdr/cases", 7);
}

fn lint_clean(dir: &str, at_least: usize) {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(dir);
    let mut names: Vec<_> = std::fs::read_dir(&dir)
        .unwrap()
        .map(|e| e.unwrap().path())
        .filter(|p| p.extension().is_some_and(|x| x == "toml"))
        .collect();
    names.sort();
    assert!(names.len() >= at_least);
    for path in names {
        let source = std::fs::read_to_string(&path).unwrap();
        let load = iqsim_scenario::load(
            &source,
            &path.display().to_string(),
            &dir,
            &iqsim_scenario::LibrarySearch::Scenario,
        );
        if let Err(found) = &load.result {
            let text: String = found.iter().map(|d| load.sources.render(d)).collect();
            panic!("{text}");
        }
    }
}

#[test]
fn consumer_knowledge_survey_error() {
    assert!(errors("[consumer_knowledge]\nsurvey_error = \"5 m\"\n").is_empty());
    assert!(errors("[consumer_knowledge]\n").is_empty());
    for bad in ["\"-1 m\"", "\"11 km\""] {
        let found = errors(&format!("[consumer_knowledge]\nsurvey_error = {bad}\n"));
        assert_eq!(found.len(), 1, "{bad}: {found:?}");
        assert_eq!(found[0].0, 8);
        assert!(
            found[0]
                .2
                .contains("consumer_knowledge.survey_error must be from 0 m to 10 km")
        );
    }
    // Unknown keys are refused by the schema.
    assert!(!errors("[consumer_knowledge]\nsurvey = \"5 m\"\n").is_empty());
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

/// Receiver clock, timestamp and LO tables (prompt 15).
#[test]
fn receiver_clock_tables_are_checked() {
    let receiver = |lines: &str| {
        format!(
            "[[platforms]]\nname = \"p\"\nposition = {{ lat = 0, lon = 0, alt = \"0 m MSL\" }}\n[[receivers]]\nname = \"r\"\nplatform = \"p\"\n{lines}\n[[receivers.channels]]\nname = \"c\"\ncenter_frequency = \"1090 MHz\"\nsample_rate = \"10 MS/s\"\nbandwidth = \"8 MHz\"\n"
        )
    };
    let messages = |lines: &str| -> Vec<String> {
        errors(&receiver(lines))
            .into_iter()
            .map(|(_, _, m)| m)
            .collect()
    };
    assert!(messages(
        "clock = { offset = \"40 ns\", frequency_error_ppm = 2.0, aging_ppb_per_day = 10.0, random_walk_per_sqrt_s = 1e-9, update_interval = \"10 ms\", gpsdo = { time_constant = \"1 s\", pps_noise = \"20 ns\" } }\ntimestamp = { model = \"independent\", offset = \"1 us\", frequency_error_ppm = 0.5 }\nlo = { coupling = \"independent\", frequency_error_ppm = -1.0 }"
    )
    .is_empty());
    assert!(
        messages("timestamp = { model = \"sample_counter\" }\nlo = { coupling = \"oscillator\" }")
            .is_empty()
    );
    let user = "receiver \"r\"";
    for (lines, want) in [
        (
            "clock = { offset = \"-1 ns\" }",
            "the clock offset must not be negative",
        ),
        (
            "clock = { frequency_error_ppm = 2000.0 }",
            "frequency_error_ppm must be finite and below 1953 in magnitude",
        ),
        (
            "clock = { aging_ppb_per_day = 2e6 }",
            "aging_ppb_per_day must be finite and at most 10^6 in magnitude",
        ),
        (
            "clock = { random_walk_per_sqrt_s = 0.01 }",
            "random_walk_per_sqrt_s must be between 0 and 1e-3",
        ),
        (
            "clock = { update_interval = \"100 ns\" }",
            "the clock update interval must be between 1 us and 1 s",
        ),
        (
            "clock = { update_interval = \"2 s\" }",
            "the clock update interval must be between 1 us and 1 s",
        ),
        (
            "clock = { update_interval = \"100 ms\", gpsdo = { time_constant = \"1 s\" } }",
            "the GPSDO time constant must be at least 20 clock update intervals",
        ),
        (
            "clock = { gpsdo = { pps_noise = \"-1 ns\" } }",
            "the PPS noise must not be negative",
        ),
        (
            "timestamp = { model = \"sample_counter\", frequency_error_ppm = 1.0 }",
            "only an independent timestamp clock has its own frequency_error_ppm",
        ),
        (
            "lo = { frequency_error_ppm = 1.0 }",
            "an LO coupled to the oscillator has no frequency_error_ppm of its own; use coupling = \"independent\"",
        ),
    ] {
        assert_eq!(messages(lines), [format!("{user}: {want}")], "{lines}");
    }
}

/// Network sink fields (prompt 15).
#[test]
fn network_sink_fields_are_checked() {
    let sink = |table: &str| {
        format!(
            "[[resources]]\nname = \"n\"\nkind = \"nic\"\n[[sinks]]\nname = \"s\"\nresources = [\"n\"]\n{table}\n"
        )
    };
    let messages = |table: &str| -> Vec<String> {
        errors(&sink(table))
            .into_iter()
            .map(|(_, _, m)| m)
            .collect()
    };
    for ok in [
        "kind = \"zmq_framed\"\nendpoint = \"tcp://0.0.0.0:5555\"\nconsumers = [\"geo\", \"log\"]\nwindow_blocks = 16\nwindow_bytes = 1048576\nstartup_timeout = \"5 s\"\noperation_timeout = \"2 s\"",
        "kind = \"zmq_framed\"\nendpoint = \"ipc:///tmp/iq.sock\"\nconsumers = [\"geo\"]",
        "kind = \"vita49\"\nendpoint = \"udp://192.168.1.20:4991\"\nmtu = 9000\nbind = \"0.0.0.0:0\"\ncontext_interval = \"500 ms\"",
        "kind = \"zmq_preview\"\nendpoint = \"tcp://*:5600\"\nqueue_blocks = 4",
    ] {
        // `tcp://*:5600` binds every interface (host `*`).
        assert!(messages(ok).is_empty(), "{ok}: {:?}", messages(ok));
    }
    let user = "sink \"s\"";
    for (table, want) in [
        (
            "kind = \"sigmf\"\nendpoint = \"tcp://h:1\"",
            "a sigmf sink has no endpoint",
        ),
        ("kind = \"vita49\"", "this sink needs an endpoint"),
        (
            "kind = \"vita49\"\nendpoint = \"tcp://h:1\"",
            "endpoint must be udp://<IPv4 address>:<port>",
        ),
        (
            "kind = \"vita49\"\nendpoint = \"udp://[::1]:4991\"",
            "endpoint must be udp://<IPv4 address>:<port>",
        ),
        (
            "kind = \"zmq_preview\"\nendpoint = \"udp://1.2.3.4:5\"",
            "endpoint must be tcp://<host>:<port> or ipc://<path>",
        ),
        (
            "kind = \"zmq_framed\"\nendpoint = \"tcp://h:1\"",
            "a zmq_framed sink needs `consumers`",
        ),
        (
            "kind = \"zmq_framed\"\nendpoint = \"tcp://h:1\"\nconsumers = []",
            "`consumers` must name at least one consumer",
        ),
        (
            "kind = \"zmq_framed\"\nendpoint = \"tcp://h:1\"\nconsumers = [\"a\", \"a\"]",
            "consumer \"a\" is listed twice",
        ),
        (
            "kind = \"zmq_framed\"\nendpoint = \"tcp://h:1\"\nconsumers = [\"a\"]\nwindow_blocks = 0",
            "window_blocks must be between 1 and 4096",
        ),
        (
            "kind = \"zmq_framed\"\nendpoint = \"tcp://h:1\"\nconsumers = [\"a\"]\nwindow_bytes = 100",
            "window_bytes must be at least 4096",
        ),
        (
            "kind = \"zmq_framed\"\nendpoint = \"tcp://h:1\"\nconsumers = [\"a\"]\nstartup_timeout = \"0 s\"",
            "timeouts must be positive",
        ),
        (
            "kind = \"vita49\"\nendpoint = \"udp://1.2.3.4:5\"\nmtu = 100",
            "mtu must be between 576 and 9000",
        ),
        (
            "kind = \"vita49\"\nendpoint = \"udp://1.2.3.4:5\"\nbind = \"nowhere\"",
            "bind must be <IPv4 address>:<port>",
        ),
        (
            "kind = \"vita49\"\nendpoint = \"udp://1.2.3.4:5\"\ncontext_interval = \"0 s\"",
            "context_interval must be positive",
        ),
        (
            "kind = \"zmq_preview\"\nendpoint = \"tcp://h:1\"\nqueue_blocks = 0",
            "queue_blocks must be between 1 and 4096",
        ),
        (
            "kind = \"vita49\"\nendpoint = \"udp://1.2.3.4:5\"\nconsumers = [\"a\"]",
            "`consumers` applies only to zmq_framed sinks",
        ),
        (
            "kind = \"zmq_framed\"\nendpoint = \"tcp://h:1\"\nconsumers = [\"a\"]\nmtu = 1500",
            "`mtu` applies only to vita49 sinks",
        ),
    ] {
        assert_eq!(messages(table), [format!("{user}: {want}")], "{table}");
    }
}

/// Prompt 22 (review): `[terrain]` checks: a blank path, inverted bounds and a cache
/// limit outside 1 MiB … 1 TiB are errors at the offending value; a valid table is
/// clean.
#[test]
fn terrain_table_checks() {
    assert!(errors("[terrain]\npath = \"dted\"\nbounds = { south = 30, north = 31, west = 10, east = 12 }\nvertical_datum = \"msl\"\ncache_mib = 512\n").is_empty());
    let found = errors(
        "[terrain]\npath = \"  \"\nbounds = { south = 31, north = 30, west = 12, east = 12 }\ncache_mib = 0\n",
    );
    let messages: Vec<&str> = found.iter().map(|(_, _, m)| m.as_str()).collect();
    assert_eq!(found.len(), 4, "{messages:?}");
    assert!(messages.iter().any(|m| m.contains("path")), "{messages:?}");
    assert!(messages.iter().any(|m| m.contains("south")), "{messages:?}");
    assert!(messages.iter().any(|m| m.contains("west")), "{messages:?}");
    assert!(
        messages.iter().any(|m| m.contains("cache_mib")),
        "{messages:?}"
    );
    // Each points at its own line.
    let lines: Vec<usize> = found.iter().map(|(l, _, _)| *l).collect();
    assert!(lines.iter().all(|&l| l >= 8), "{lines:?}");
    let found = errors("[terrain]\npath = \"d\"\ncache_mib = 1048577\n");
    assert_eq!(found.len(), 1, "{found:?}");
    let found = errors("[terrain]\npath = \"d\"\nvertical_datum = \"navd88\"\n");
    assert_eq!(found.len(), 1, "{found:?}");
}

#[test]
fn propagation_checks_units_combinations_and_spans() {
    for settings in [
        "",
        "k_factor = 1",
        "reflection = {}",
        "reflection = { preset = 'pure_water', roughness = '0.1 ft' }",
        "reflection = { table = { path = 'soil.json' } }",
    ] {
        assert!(
            errors(&format!("[propagation]\n{settings}")).is_empty(),
            "{settings}"
        );
    }
    for settings in [
        "k_factor = 0",
        "k_factor = -1",
        "k_factor = nan",
        "k_factor = inf",
        "k_factor = '4/3'",
        "reflection = false",
        "roughness = '1 m'",
        "reflection = { roughness = -1 }",
        "reflection = { roughness = '-0.2 m' }",
        "reflection = { roughness = '2 ms' }",
        "reflection = { preset = 'water' }",
        "reflection = { table = { path = '  ' } }",
        "reflection = { preset = 'sea_water', table = { path = 'other.json' } }",
        "reflection = { table = { path = 'soil.json', extra = 1 } }",
    ] {
        let found = errors(&format!("[propagation]\n{settings}"));
        assert_eq!(found.len(), 1, "{settings} {found:?}");
        assert_eq!(found[0].0, 8, "{settings} {found:?}");
    }
}

#[test]
fn multitone_requires_distinct_native_bins_and_bounded_period() {
    let good = include_str!("../../../examples/multitone.toml");
    assert!(iqsim_scenario::lint(good).is_empty());
    for (a, b) in [
        ("[-7, 7]", "[]"),
        ("[-7, 7]", "[1, 1]"),
        ("[-7, 7]", "[-10]"),
        ("[-7, 7]", "[10]"),
        ("[-7, 7]", "[-2147483648]"),
        ("period_samples = 20", "period_samples = 0"),
        ("period_samples = 20", "period_samples = 1048577"),
        ("0.5 ms", "-1 ms"),
        ("waveform = \"multitone\"", "waveform = \"cw\""),
    ] {
        assert!(!iqsim_scenario::lint(&good.replace(a, b)).is_empty(), "{b}");
    }
    let many = (0..65).map(|i| i.to_string()).collect::<Vec<_>>().join(",");
    assert!(
        !iqsim_scenario::lint(
            &good
                .replace("period_samples = 20", "period_samples = 200")
                .replace("-7, 7", &many)
        )
        .is_empty()
    );
    let both = good.replace(
        "multitone = {",
        r#"iq_file = { path = "rec", end = "loop", normalization = "full_scale" }
multitone = {"#,
    );
    assert!(!iqsim_scenario::lint(&both).is_empty());
    let missing = good
        .lines()
        .filter(|l| !l.starts_with("multitone ="))
        .collect::<Vec<_>>()
        .join("\n");
    assert!(!iqsim_scenario::lint(&missing).is_empty());
}

#[test]
fn expanded_waveform_settings() {
    let cases = &[
        (
            include_str!("../../../examples/mode_s.toml"),
            "ABC123",
            "000000",
        ),
        (
            include_str!("../../../examples/mode_s.toml"),
            "500 us",
            "100 us",
        ),
        (
            include_str!("../../../examples/dme.toml"),
            "delay = \"50 us",
            "delay = \"56 us",
        ),
        (
            include_str!("../../../examples/dme.toml"),
            "dme = \"X\"",
            "dme = \"Y\"",
        ),
        (
            include_str!("../../../examples/radar.toml"),
            "1,1,1",
            "1,0,1",
        ),
        (
            include_str!("../../../examples/radar.toml"),
            "-100 us",
            "-399 us",
        ),
        (
            include_str!("../../../examples/radar.toml"),
            "24 ms",
            "0 ms",
        ),
        (
            include_str!("../../../examples/modulation.toml"),
            "0.6",
            "1.2",
        ),
        (
            include_str!("../../../examples/modulation.toml"),
            "index = 2.0",
            "index = 50.0",
        ),
        (
            include_str!("../../../examples/modulation.toml"),
            "order = 16",
            "order = 17",
        ),
        (
            include_str!("../../../examples/modulation.toml"),
            "0,1,3",
            "0,1,4",
        ),
        (
            include_str!("../../../examples/modulation.toml"),
            "0.25",
            "1.25",
        ),
    ];
    for &(source, a, b) in cases {
        assert!(
            iqsim_scenario::lint(source).is_empty(),
            "{:?}",
            iqsim_scenario::lint(source)
        );
        assert!(
            !iqsim_scenario::lint(&source.replacen(a, b, 1)).is_empty(),
            "{a} -> {b}"
        );
    }
}
