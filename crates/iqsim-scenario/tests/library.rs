//! Library items (prompt 17, contracts §20): resolution order, conflict rules, the
//! merge rule, nested references, diagnostics in library files, file-format checks,
//! scenario templates and the starter library.

#![forbid(unsafe_code)]

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

use iqsim_scenario::{LibraryKind, LibrarySearch, Load, Loaded, instantiate_template, load};

fn scratch(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let n = N.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!("iqsim-library-{}-{n}-{tag}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir.canonicalize().unwrap()
}

/// Writes `files` (path relative to `root`, text) and returns `root`.
fn write(root: &Path, files: &[(&str, &str)]) -> PathBuf {
    for (path, text) in files {
        let p = root.join(path);
        fs::create_dir_all(p.parent().unwrap()).unwrap();
        fs::write(p, text).unwrap();
    }
    root.to_path_buf()
}

/// A small library covering every kind.
const LIBRARY: &[(&str, &str)] = &[
    (
        "antennas/blade.toml",
        "schema_version = 1\ndescription = \"a blade\"\n\n[antenna]\nkind = \"blade\"\nground_radius = \"1 m\"\n",
    ),
    (
        "antennas/lva.toml",
        "schema_version = 1\n[antenna]\nkind = \"ssr\"\nbeamwidth = \"2.4 deg\"\nchannel = \"sum\"\n",
    ),
    (
        "antennas/lvc.toml",
        "schema_version = 1\n[antenna]\nkind = \"ssr\"\nbeamwidth = \"2.4 deg\"\nchannel = \"control\"\n",
    ),
    (
        "emitters/xpdr.toml",
        "schema_version = 1\n[emitter]\nfrequency = \"1090 MHz\"\npower = \"54 dBm\"\nbehavior = \"mode_ac_transponder\"\nwaveform = \"mode_ac_reply\"\n\n[emitter.mode_ac_transponder]\nsquawk = \"1200\"\n",
    ),
    (
        "emitters/ssr.toml",
        "schema_version = 1\n[emitter]\nmount = \"lva\"\nfrequency = \"1030 MHz\"\npower = \"60 dBm\"\nbehavior = \"ssr_interrogator\"\nwaveform = \"mode_ac_interrogation\"\n\n[emitter.ssr_interrogator]\ncontrol_antenna = \"lvc\"\nprf = \"400 Hz\"\nstagger = [\"0 us\", \"40 us\"]\njitter = \"2 us\"\n",
    ),
    (
        "platforms/jet.toml",
        "schema_version = 1\n[platform.airframe]\nfuselage = { radius = \"1 m\", front = { x = \"8 m\" }, back = { x = \"-8 m\" } }\n\n[[platform.mounts]]\nname = \"top\"\nantenna = \"blade\"\nlever_arm = { z = \"-1.1 m\" }\norientation = { roll = \"180 deg\" }\n\n[[platform.mounts]]\nname = \"bottom\"\nantenna = \"blade\"\nlever_arm = { z = \"1.1 m\" }\n\n[[platform.emitters]]\nname = \"xpdr\"\npreset = \"xpdr\"\nmount = \"bottom\"\n",
    ),
    (
        "platforms/site.toml",
        "schema_version = 1\n[platform]\nmounts = [{ name = \"lva\", antenna = \"lva\", lever_arm = { z = \"-12 m\" }, orientation = { pitch = \"90 deg\" } }]\n",
    ),
    (
        "platforms/bare.toml",
        "schema_version = 1\n[platform]\nmounts = [{ name = \"m1\", antenna = \"isotropic\" }, { name = \"m2\", antenna = \"isotropic\" }]\n",
    ),
    (
        "receivers/dual.toml",
        "schema_version = 1\n[receiver]\n\n[[receiver.channels]]\nname = \"a\"\ncenter_frequency = \"1030 MHz\"\nsample_rate = \"10 MS/s\"\nbandwidth = \"8 MHz\"\nthermal_noise = true\n\n[[receiver.channels]]\nname = \"b\"\ncenter_frequency = \"1090 MHz\"\nsample_rate = \"10 MS/s\"\nbandwidth = \"8 MHz\"\nthermal_noise = true\n",
    ),
    (
        "waveforms/p1.toml",
        "schema_version = 1\n[waveform]\nkind = \"pulse\"\npulse = { width = \"1 us\", rise = \"60 ns\", fall = \"70 ns\" }\n",
    ),
];

/// A scenario header searching `roots`, then `body`.
fn scenario(roots: &[&Path], body: &str) -> String {
    let paths: Vec<String> = roots.iter().map(|r| format!("'{}'", r.display())).collect();
    format!(
        "schema_version = 1\nepoch = 2026-01-01T00:00:00Z\nseed = 1\nrun_mode = \"offline\"\n\n[metadata]\nname = \"t\"\n\n[library]\npaths = [{}]\n\n{body}",
        paths.join(", ")
    )
}

fn run(dir: &Path, text: &str) -> Load {
    load(text, "scenario.toml", dir, &LibrarySearch::Scenario)
}

fn ok(load: Load) -> Loaded {
    match load.result {
        Ok(l) => l,
        Err(diags) => panic!(
            "{}",
            diags
                .iter()
                .map(|d| load.sources.render(d))
                .collect::<String>()
        ),
    }
}

/// Every diagnostic, rendered.
fn errors(load: Load) -> String {
    match load.result {
        Ok(_) => panic!("expected diagnostics"),
        Err(diags) => diags.iter().map(|d| load.sources.render(d)).collect(),
    }
}

const SITE_AND_AIRCRAFT: &str = r#"
[[platforms]]
name = "ac"
template = "jet"
position = { lat = 52.1, lon = 0.1, alt = "FL100" }

[[platforms.emitters]]
name = "xpdr"
mode_ac_transponder = { squawk = "4521" }

[[platforms]]
name = "radar"
template = "site"
position = { lat = 52.0, lon = 0.0, alt = "10 m MSL" }

[[emitters]]
name = "ssr1"
platform = "radar"
preset = "ssr"

[emitters.ssr_interrogator]
start_azimuth = "10 deg"
stagger = ["0 us"]

[[receivers]]
name = "rx"
platform = "radar"
profile = "dual"

[[receivers.channels]]
name = "b"
sinks = ["rec"]

[[receivers.channels]]
name = "c"
center_frequency = "1060 MHz"
sample_rate = "10 MS/s"
bandwidth = "8 MHz"

[[sinks]]
name = "rec"
kind = "sigmf"
"#;

/// Templates, presets, profiles and library antennas expand by the merge rule, and
/// every item used is reported once, sorted.
#[test]
fn templates_presets_and_profiles_expand() {
    let dir = scratch("expand");
    let lib = write(&dir.join("lib"), LIBRARY);
    let loaded = ok(run(&dir, &scenario(&[&lib], SITE_AND_AIRCRAFT)));
    let s = &loaded.scenario;

    // Explicit emitters first, then each platform's, named <platform>_<name>.
    let names: Vec<&str> = s.emitters.iter().map(|e| e.name.as_str()).collect();
    assert_eq!(names, ["ssr1", "ac_xpdr"]);
    let xpdr = &s.emitters[1];
    assert_eq!(xpdr.platform.as_str(), "ac");
    assert_eq!(xpdr.mount.as_ref().unwrap().as_str(), "bottom");
    assert_eq!(xpdr.frequency.get_ref().as_hz_f64(), 1.09e9);
    let t = xpdr.mode_ac_transponder.as_ref().unwrap();
    assert_eq!(t.squawk.get_ref(), "4521");

    // A table merges key by key; an array of scalars is replaced.
    let ssr = &s.emitters[0];
    assert_eq!(ssr.mount.as_ref().unwrap().as_str(), "lva");
    let i = ssr.ssr_interrogator.as_ref().unwrap();
    assert_eq!(i.prf.get_ref().as_hz_f64(), 400.0);
    assert_eq!(i.stagger.len(), 1);
    assert!(i.jitter.is_some());
    assert_eq!(i.start_azimuth.unwrap().degrees(), 10.0);
    assert_eq!(i.control_antenna.as_str(), "lvc");

    // Library antennas are added in order of first reference: mounts, then control
    // antennas.
    let antennas: Vec<&str> = s.antennas.iter().map(|a| a.name.as_str()).collect();
    assert_eq!(antennas, ["blade", "lva", "lvc"]);

    // Channels merge by name: the profile's order, then the scenario's new ones.
    let r = &s.receivers[0];
    let channels: Vec<&str> = r.channels.iter().map(|c| c.name.as_str()).collect();
    assert_eq!(channels, ["a", "b", "c"]);
    assert!(r.channels[0].sinks.is_empty());
    assert_eq!(r.channels[1].sinks[0].as_str(), "rec");
    assert_eq!(r.channels[1].thermal_noise, Some(true));

    let used: Vec<String> = loaded.library.iter().map(|f| f.logical_name()).collect();
    assert_eq!(
        used,
        [
            "antennas/blade",
            "antennas/lva",
            "antennas/lvc",
            "emitters/ssr",
            "emitters/xpdr",
            "platforms/jet",
            "platforms/site",
            "receivers/dual",
        ]
    );
    assert_eq!(
        loaded.library[0].bytes,
        fs::read(lib.join("antennas/blade.toml")).unwrap()
    );
    let expanded = loaded.expanded.unwrap();
    assert_eq!(expanded["emitters"][1]["name"], "ac_xpdr");
    assert_eq!(expanded["platforms"][0]["mounts"][1]["name"], "bottom");
    assert!(expanded["platforms"][0].get("template").is_none());
    assert!(expanded["platforms"][0].get("emitters").is_none());
}

/// The first search root with the item wins; a name the scenario declares, and the
/// built-in isotropic antenna, are never looked up.
#[test]
fn first_root_wins_and_declared_names_are_never_looked_up() {
    let dir = scratch("order");
    let blade = |r: &str| {
        format!("schema_version = 1\n[antenna]\nkind = \"blade\"\nground_radius = \"{r}\"\n")
    };
    let a = write(
        &dir.join("a"),
        &[
            ("antennas/blade.toml", &blade("1 m")),
            ("antennas/isotropic.toml", &blade("5 m")),
        ],
    );
    let b = write(&dir.join("b"), &[("antennas/blade.toml", &blade("2 m"))]);
    let body = "[[platforms]]\nname = \"p\"\nposition = { lat = 1, lon = 1, alt = \"0 m MSL\" }\nmounts = [{ name = \"m\", antenna = \"blade\" }, { name = \"i\", antenna = \"isotropic\" }]\n";
    let first = ok(run(&dir, &scenario(&[&a, &b], body)));
    assert_eq!(first.library.len(), 1);
    assert_eq!(first.library[0].path, a.join("antennas/blade.toml"));
    let radius = |l: &Loaded| {
        l.scenario.antennas[0]
            .ground_radius
            .as_ref()
            .unwrap()
            .get_ref()
            .meters()
    };
    assert_eq!(radius(&first), 1.0);
    let swapped = ok(run(&dir, &scenario(&[&b, &a], body)));
    assert_eq!(swapped.library[0].path, b.join("antennas/blade.toml"));
    assert_eq!(radius(&swapped), 2.0);

    // Shadowing is a warning at the winning file, naming the shadowed one.
    let load_ab = run(&dir, &scenario(&[&a, &b], body));
    let sources = load_ab.sources.clone();
    let loaded = ok(load_ab);
    assert_eq!(loaded.warnings.len(), 1, "{:?}", loaded.warnings);
    let w = &loaded.warnings[0];
    assert!(!w.is_error());
    assert!(w.message.contains("shadows"), "{}", w.message);
    assert!(
        w.message
            .contains(&b.join("antennas/blade.toml").display().to_string())
    );
    assert!(w.help.is_some());
    let rendered = sources.render(w);
    assert!(
        rendered.starts_with(&format!(
            "{}:1:1: warning: ",
            a.join("antennas/blade.toml").display()
        )),
        "{rendered}"
    );
    // Only one root holds the item: no warning.
    assert!(ok(run(&dir, &scenario(&[&a], body))).warnings.is_empty());
    // The same root twice (here once as `<a>/.`) shadows nothing.
    let again = a.join(".");
    assert!(
        ok(run(&dir, &scenario(&[&a, &again], body)))
            .warnings
            .is_empty()
    );

    // Declared in the scenario: the library is not consulted.
    let declared = format!("{body}\n[[antennas]]\nname = \"blade\"\nkind = \"half_wave_dipole\"\n");
    let own = ok(run(&dir, &scenario(&[&a, &b], &declared)));
    assert!(own.library.is_empty());
    assert!(own.expanded.is_none());
    assert_eq!(own.scenario.antennas.len(), 1);

    // An explicit search list (a replay bundle) ignores the scenario's paths.
    let only = load(
        &scenario(&[&a], body),
        "scenario.toml",
        &dir,
        &LibrarySearch::Only(vec![b.clone()]),
    );
    assert_eq!(ok(only).library[0].path, b.join("antennas/blade.toml"));
}

/// Named arrays merge by name, other arrays and scalars are replaced, `[]` clears,
/// and an antenna preset is overridden field by field.
#[test]
fn overrides_follow_the_merge_rule() {
    let dir = scratch("merge");
    let lib = write(&dir.join("lib"), LIBRARY);
    let body = r#"
[[platforms]]
name = "keep"
template = "bare"
position = { lat = 1, lon = 1, alt = "0 m MSL" }
mounts = [{ name = "m2", lever_arm = { x = "3 m" } }, { name = "m3", antenna = "isotropic" }]

[[platforms]]
name = "clear"
template = "bare"
position = { lat = 1, lon = 1, alt = "0 m MSL" }
mounts = []

[[antennas]]
name = "big_blade"
preset = "blade"
ground_radius = "3 m"
"#;
    let loaded = ok(run(&dir, &scenario(&[&lib], body)));
    let mounts = |i: usize| -> Vec<&str> {
        loaded.scenario.platforms[i]
            .mounts
            .iter()
            .map(|m| m.name.as_str())
            .collect()
    };
    assert_eq!(mounts(0), ["m1", "m2", "m3"]);
    let m2 = &loaded.scenario.platforms[0].mounts[1];
    assert_eq!(m2.antenna.as_str(), "isotropic");
    assert_eq!(m2.lever_arm.as_ref().unwrap().get_ref().meters()[0], 3.0);
    assert!(mounts(1).is_empty());
    let big = &loaded.scenario.antennas[0];
    assert_eq!(big.name.as_str(), "big_blade");
    assert_eq!(big.ground_radius.as_ref().unwrap().get_ref().meters(), 3.0);
    let used: Vec<String> = loaded.library.iter().map(|f| f.logical_name()).collect();
    assert_eq!(used, ["antennas/blade", "platforms/bare"]);
}

/// A waveform preset sets the built-in waveform and its pulse; the emitter's own
/// pulse fields win.
#[test]
fn waveform_presets_apply_under_the_emitter() {
    let dir = scratch("waveform");
    let lib = write(&dir.join("lib"), LIBRARY);
    let body = r#"
[[platforms]]
name = "p"
position = { lat = 1, lon = 1, alt = "0 m MSL" }

[[emitters]]
name = "e"
platform = "p"
frequency = "1 GHz"
power = "1 W"
behavior = "periodic"
waveform = "p1"
pulse = { width = "2 us" }
periodic = { interval = "1 ms" }
"#;
    let loaded = ok(run(&dir, &scenario(&[&lib], body)));
    let e = &loaded.scenario.emitters[0];
    assert_eq!(e.waveform.as_str(), "pulse");
    let p = e.pulse.as_ref().unwrap();
    assert_eq!(p.width.get_ref().get().as_ps(), 2_000_000);
    assert_eq!(p.rise.as_ref().unwrap().get_ref().get().as_ps(), 60_000);
    assert_eq!(p.fall.as_ref().unwrap().get_ref().get().as_ps(), 70_000);
    assert_eq!(loaded.library[0].logical_name(), "waveforms/p1");
}

/// Library items may name items of other kinds: an array element and a library
/// array's element come from the library too.
#[test]
fn nested_references_resolve() {
    let dir = scratch("nested");
    let mut files = LIBRARY.to_vec();
    files.push((
        "antennas/pair.toml",
        "schema_version = 1\n[antenna]\nkind = \"array\"\nelement = \"blade\"\nelements = [{ x = \"0 m\" }, { x = \"0.15 m\" }]\n",
    ));
    let lib = write(&dir.join("lib"), &files);
    let body = "[[platforms]]\nname = \"p\"\nposition = { lat = 1, lon = 1, alt = \"0 m MSL\" }\nmounts = [{ name = \"m\", antenna = \"pair\" }]\n";
    let loaded = ok(run(&dir, &scenario(&[&lib], body)));
    let antennas: Vec<&str> = loaded
        .scenario
        .antennas
        .iter()
        .map(|a| a.name.as_str())
        .collect();
    assert_eq!(antennas, ["pair", "blade"]);
}

/// A template emitter whose name collides with an explicit emitter is a duplicate,
/// reported at the template reference with a note at the explicit one.
#[test]
fn a_template_emitter_name_collision_is_a_duplicate() {
    let dir = scratch("dup");
    let lib = write(&dir.join("lib"), LIBRARY);
    let body = r#"
[[emitters]]
name = "ac_xpdr"
platform = "ac"
frequency = "1090 MHz"
power = "1 W"
behavior = "always_on"
waveform = "cw"

[[platforms]]
name = "ac"
template = "jet"
position = { lat = 1, lon = 1, alt = "FL100" }
"#;
    let text = scenario(&[&lib], body);
    let line = text
        .lines()
        .position(|l| l.starts_with("template = \"jet\""))
        .unwrap()
        + 1;
    let out = errors(run(&dir, &text));
    assert!(
        out.contains(&format!(
            "scenario.toml:{line}:12: error: duplicate name \"ac_xpdr\""
        )),
        "{out}"
    );
    assert!(
        out.contains("note: \"ac_xpdr\" is first defined here"),
        "{out}"
    );
}

/// A value from a library file is reported in that file, at its line and column.
#[test]
fn diagnostics_point_into_the_library_file() {
    let dir = scratch("where");
    let lib = write(
        &dir.join("lib"),
        &[
            (
                "antennas/bad.toml",
                "schema_version = 1\n[antenna]\nkind = \"blade\"\nground_radius = 1\n",
            ),
            (
                "emitters/odd.toml",
                "schema_version = 1\n[emitter]\nfrequency = \"1 GHz\"\npower = \"1 W\"\nbehavior = \"always_on\"\nwaveform = \"cw\"\ncolour = \"red\"\n",
            ),
            (
                "receivers/neg.toml",
                "schema_version = 1\n[[receiver.channels]]\nname = \"c\"\ncenter_frequency = \"-5 MHz\"\nsample_rate = \"10 MS/s\"\nbandwidth = \"8 MHz\"\n",
            ),
        ],
    );
    let p = "[[platforms]]\nname = \"p\"\nposition = { lat = 1, lon = 1, alt = \"0 m MSL\" }\n";
    let unit = errors(run(
        &dir,
        &scenario(
            &[&lib],
            &format!("{p}mounts = [{{ name = \"m\", antenna = \"bad\" }}]\n"),
        ),
    ));
    let bad = lib.join("antennas/bad.toml");
    assert!(
        unit.starts_with(&format!("{}:4:17: error:", bad.display())),
        "{unit}"
    );
    assert!(unit.contains("unit"), "{unit}");

    let unknown = errors(run(
        &dir,
        &scenario(
            &[&lib],
            &format!("{p}\n[[emitters]]\nname = \"e\"\nplatform = \"p\"\npreset = \"odd\"\n"),
        ),
    ));
    let odd = lib.join("emitters/odd.toml");
    assert!(
        unknown.starts_with(&format!(
            "{}:7:1: error: unknown field `colour`",
            odd.display()
        )),
        "{unknown}"
    );

    // A semantic check (validate) also lands in the library file.
    let neg = errors(run(
        &dir,
        &scenario(
            &[&lib],
            &format!(
                "{p}mounts = [{{ name = \"m\", antenna = \"isotropic\" }}]\n\n[[receivers]]\nname = \"r\"\nplatform = \"p\"\nprofile = \"neg\"\n"
            ),
        ),
    ));
    let f = lib.join("receivers/neg.toml");
    assert!(
        neg.contains(&format!("{}:4:20: error:", f.display())),
        "{neg}"
    );
}

/// The library file format: version, one table of the directory's kind, no foreign
/// keys, and nothing an item may not set.
#[test]
fn library_file_format_is_checked() {
    let dir = scratch("format");
    let lib = write(
        &dir.join("lib"),
        &[
            ("antennas/nover.toml", "[antenna]\nkind = \"blade\"\n"),
            (
                "antennas/v2.toml",
                "schema_version = 2\n[antenna]\nkind = \"blade\"\n",
            ),
            (
                "antennas/kind.toml",
                "schema_version = 1\n[platform]\nmounts = []\n",
            ),
            (
                "antennas/extra.toml",
                "schema_version = 1\nauthor = \"me\"\n[antenna]\nkind = \"blade\"\n",
            ),
            (
                "antennas/named.toml",
                "schema_version = 1\n[antenna]\nname = \"x\"\nkind = \"blade\"\n",
            ),
            (
                "antennas/grid.toml",
                "schema_version = 1\n[antenna]\nkind = \"grid\"\npath = \"g.txt\"\n",
            ),
            (
                "platforms/named.toml",
                "schema_version = 1\n[platform]\nname = \"x\"\n",
            ),
            (
                "platforms/file.toml",
                "schema_version = 1\n[platform]\nairframe = { path = \"a.toml\" }\n",
            ),
            (
                "emitters/placed.toml",
                "schema_version = 1\n[emitter]\nplatform = \"x\"\n",
            ),
            (
                "waveforms/iq.toml",
                "schema_version = 1\n[waveform]\nkind = \"iq_file\"\n",
            ),
            (
                "waveforms/what.toml",
                "schema_version = 1\n[waveform]\nkind = \"chirp\"\n",
            ),
        ],
    );
    let platform = |extra: &str| {
        format!(
            "[[platforms]]\nname = \"p\"\nposition = {{ lat = 1, lon = 1, alt = \"0 m MSL\" }}\n{extra}"
        )
    };
    let mount = |antenna: &str| {
        platform(&format!(
            "mounts = [{{ name = \"m\", antenna = \"{antenna}\" }}]\n"
        ))
    };
    let cases: Vec<(String, &str, &str)> = vec![
        (
            mount("nover"),
            "antennas/nover.toml:1:1",
            "needs schema_version = 1",
        ),
        (
            mount("v2"),
            "antennas/v2.toml:1:18",
            "library schema_version = 1",
        ),
        (
            mount("kind"),
            "antennas/kind.toml:2:2",
            "defines a platform template but is in antennas/",
        ),
        (
            mount("extra"),
            "antennas/extra.toml:2:1",
            "unknown key `author`",
        ),
        (
            mount("named"),
            "antennas/named.toml:3:1",
            "cannot set `name`",
        ),
        (
            mount("grid"),
            "antennas/grid.toml:4:1",
            "cannot reference files",
        ),
        (
            platform("template = \"named\"\n"),
            "platforms/named.toml:3:1",
            "cannot set `name`",
        ),
        (
            platform("template = \"file\"\n"),
            "platforms/file.toml:3:14",
            "cannot reference files",
        ),
        (
            format!(
                "{}\n[[emitters]]\nname = \"e\"\nplatform = \"p\"\npreset = \"placed\"\n",
                platform("")
            ),
            "emitters/placed.toml:3:1",
            "cannot set `platform`",
        ),
        (
            format!(
                "{}\n[[emitters]]\nname = \"e\"\nplatform = \"p\"\nfrequency = \"1 GHz\"\npower = \"1 W\"\nbehavior = \"always_on\"\nwaveform = \"iq\"\n",
                platform("")
            ),
            "waveforms/iq.toml:3:8",
            "cannot reference files",
        ),
        (
            format!(
                "{}\n[[emitters]]\nname = \"e\"\nplatform = \"p\"\nfrequency = \"1 GHz\"\npower = \"1 W\"\nbehavior = \"always_on\"\nwaveform = \"what\"\n",
                platform("")
            ),
            "waveforms/what.toml:3:8",
            "is a built-in waveform",
        ),
    ];
    for (body, at, message) in cases {
        let out = errors(run(&dir, &scenario(&[&lib], &body)));
        let at = format!("{}/{at}: error:", lib.display());
        assert!(
            out.contains(&at) && out.contains(message),
            "{at} {message}:\n{out}"
        );
    }
}

/// Unknown items, references without library paths and bad paths are reported where
/// the scenario names them; an unknown antenna without a library keeps its old
/// message.
#[test]
fn missing_items_and_paths_are_reported_at_the_reference() {
    let dir = scratch("missing");
    let lib = write(&dir.join("lib"), LIBRARY);
    let body = "[[platforms]]\nname = \"p\"\ntemplate = \"nope\"\nposition = { lat = 1, lon = 1, alt = \"0 m MSL\" }\n";
    let text = scenario(&[&lib], body);
    let line = text
        .lines()
        .position(|l| l.starts_with("template"))
        .unwrap()
        + 1;
    let out = errors(run(&dir, &text));
    assert!(
        out.contains(&format!(
            "scenario.toml:{line}:12: error: unknown platform template \"nope\": no platforms/nope.toml on the library path (searched {})",
            lib.display()
        )),
        "{out}"
    );

    let none = errors(run(&dir, &scenario(&[], body)));
    assert!(
        none.contains("the scenario has no [library] paths"),
        "{none}"
    );

    let antenna = "[[platforms]]\nname = \"p\"\nposition = { lat = 1, lon = 1, alt = \"0 m MSL\" }\nmounts = [{ name = \"m\", antenna = \"ghost\" }]\n";
    let old = errors(run(&dir, &scenario(&[], antenna)));
    assert!(old.contains("refers to unknown antenna \"ghost\""), "{old}");
    let new = errors(run(&dir, &scenario(&[&lib], antenna)));
    assert!(new.contains("unknown library antenna \"ghost\""), "{new}");

    let missing = dir.join("no-such-dir");
    let bad = errors(run(&dir, &scenario(&[&missing], antenna)));
    assert!(
        bad.contains("library path") && bad.contains("is not a directory"),
        "{bad}"
    );

    let path_like = errors(run(
        &dir,
        &scenario(&[&lib], &body.replace("\"nope\"", "\"sub/nope\"")),
    ));
    assert!(
        path_like.contains("names are plain identifiers"),
        "{path_like}"
    );
}

/// `sim new`'s template copy: relative library paths become absolute, the name is
/// replaced, everything else is kept byte for byte.
#[test]
fn templates_are_instantiated_with_absolute_library_paths() {
    let dir = scratch("template");
    let lib = write(&dir.join("lib'x"), LIBRARY);
    let templates = lib.join("scenarios");
    fs::create_dir_all(&templates).unwrap();
    let text = "# keep me\nschema_version = 1\nepoch = 2026-01-01T00:00:00Z\nseed = 1\nrun_mode = \"offline\"\n\n[metadata]\nname = \"tpl\" # and me\n\n[library]\npaths = [\"..\"]\n";
    let out = instantiate_template(text, &templates, "fresh").unwrap();
    let quoted = format!("{:?}", lib.display().to_string()); // basic string: the path has a '
    assert_eq!(
        out,
        text.replace("\"tpl\"", "'fresh'")
            .replace("[\"..\"]", &format!("[{quoted}]"))
    );
    let loaded = ok(load(&out, "new.toml", &dir, &LibrarySearch::Scenario));
    assert!(loaded.library.is_empty());
    let err = instantiate_template(&text.replace("\"..\"", "\"missing\""), &templates, "x");
    assert!(err.unwrap_err().message.contains("is not a directory"));
}

/// Every starter library item loads and validates in one scenario, and the scenario
/// template lints clean once instantiated.
#[test]
fn starter_library_items_load() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../library")
        .canonicalize()
        .unwrap();
    let body = r#"
[[platforms]]
name = "site"
template = "ssr_site"
position = { lat = 52.0, lon = 0.0, alt = "30 m MSL" }

[[platforms]]
name = "a1"
template = "generic_transport"
position = { lat = 52.2, lon = 0.1, alt = "FL150" }

[[platforms]]
name = "b1"
template = "generic_business_jet"
position = { lat = 52.1, lon = 0.2, alt = "FL250" }

[[platforms.emitters]]
name = "beacon"
frequency = "1000 MHz"
power = "1 W"
behavior = "periodic"
waveform = "pulse_1us"
periodic = { interval = "1 ms" }

[[emitters]]
name = "e1"
platform = "site"
preset = "ssr_enroute"

[[emitters]]
name = "t1"
platform = "site"
preset = "ssr_terminal"
mount = "lva"

[[receivers]]
name = "rx1"
platform = "site"
profile = "dual_1030_1090"

[[receivers]]
name = "rx2"
platform = "site"
profile = "wideband"

[[receivers]]
name = "rx3"
platform = "site"
profile = "gnss_l1"
"#;
    let dir = scratch("starter");
    let loaded = ok(run(&dir, &scenario(&[&root], body)));
    let used: Vec<String> = loaded.library.iter().map(|f| f.logical_name()).collect();
    let mut shipped = Vec::new();
    for kind in LibraryKind::ALL {
        for e in fs::read_dir(root.join(kind.dir())).unwrap() {
            let p = e.unwrap().path();
            shipped.push(format!(
                "{}/{}",
                kind.dir(),
                p.file_stem().unwrap().to_str().unwrap()
            ));
        }
    }
    shipped.sort();
    assert_eq!(used, shipped);
    let names: Vec<&str> = loaded
        .scenario
        .emitters
        .iter()
        .map(|e| e.name.as_str())
        .collect();
    assert_eq!(names, ["e1", "t1", "a1_xpdr", "b1_xpdr", "b1_beacon"]);

    let templates = root.join("scenarios");
    for e in fs::read_dir(&templates).unwrap() {
        let path = e.unwrap().path();
        let text = fs::read_to_string(&path).unwrap();
        let out = instantiate_template(&text, &templates, "copy").unwrap();
        ok(load(&out, "copy.toml", &dir, &LibrarySearch::Scenario));
    }
}

/// Review regressions: a template's emitters cannot reference files; with library
/// paths every non-built-in waveform is a preset name; integers above `i64::MAX`
/// stay numbers in the expanded scenario.
#[test]
fn template_emitters_waveform_names_and_large_integers() {
    let dir = scratch("review");
    let mut files = LIBRARY.to_vec();
    files.push((
        "platforms/rec.toml",
        "schema_version = 1\n[platform]\n\n[[platform.emitters]]\nname = \"play\"\nfrequency = \"1 GHz\"\nbehavior = \"always_on\"\nwaveform = \"iq_file\"\niq_file = { path = \"x\" }\n",
    ));
    let lib = write(&dir.join("lib"), &files);
    let p = "[[platforms]]\nname = \"p\"\nposition = { lat = 1, lon = 1, alt = \"0 m MSL\" }\n";
    let out = errors(run(
        &dir,
        &scenario(&[&lib], &format!("{p}template = \"rec\"\n")),
    ));
    let rec = lib.join("platforms/rec.toml");
    assert!(
        out.contains(&format!(
            "{}:9:1: error: a platform template cannot set `iq_file`",
            rec.display()
        )),
        "{out}"
    );

    let emitter = |waveform: &str| {
        format!(
            "{p}\n[[emitters]]\nname = \"e\"\nplatform = \"p\"\nfrequency = \"1 GHz\"\npower = \"1 W\"\nbehavior = \"always_on\"\nwaveform = \"{waveform}\"\n"
        )
    };
    let path_like = errors(run(&dir, &scenario(&[&lib], &emitter("sub/custom"))));
    assert!(
        path_like.contains("waveform preset names are plain identifiers"),
        "{path_like}"
    );

    let big = scenario(
        &[&lib],
        &format!("{p}mounts = [{{ name = \"m\", antenna = \"blade\" }}]\n"),
    )
    .replace("seed = 1", "seed = 18446744073709551615");
    let loaded = ok(run(&dir, &big));
    assert_eq!(loaded.scenario.seed, u64::MAX);
    assert_eq!(
        loaded.expanded.unwrap()["seed"],
        serde_json::json!(u64::MAX)
    );
}

/// `sim new` makes every relative file path of a template absolute, not only the
/// library paths.
#[test]
fn template_file_paths_become_absolute() {
    let dir = scratch("template-files");
    let templates = dir.join("lib/scenarios");
    fs::create_dir_all(&templates).unwrap();
    let text = "schema_version = 1\n[world]\ngeoid = { path = \"grids/g.pgm\" }\n[[antennas]]\nname = \"a\"\nkind = \"grid\"\npath = \"/abs/p.txt\"\n[[platforms]]\nname = \"p\"\nairframe = { path = \"../af.toml\" }\nemitters = [{ name = \"x\", iq_file = { path = \"iq/rec\" } }]\n[[emitters]]\nname = \"e\"\niq_file = { path = \"iq/two\" }\n";
    fs::write(dir.join("lib/af.toml"), "").unwrap();
    let out = instantiate_template(text, &templates, "n").unwrap();
    let t = templates.display();
    let lib = dir.join("lib").display().to_string();
    assert_eq!(
        out,
        text.replace("\"grids/g.pgm\"", &format!("'{t}/grids/g.pgm'"))
            .replace("\"../af.toml\"", &format!("'{lib}/af.toml'"))
            .replace("\"iq/rec\"", &format!("'{t}/iq/rec'"))
            .replace("\"iq/two\"", &format!("'{t}/iq/two'"))
    );
}

/// The authored-file schema: reference keys, partial tables that keep the merge
/// key, pulse fields a waveform preset can supply, and complete emitters on a
/// platform without a template.
#[test]
fn schema_describes_authored_files() {
    let schema = serde_json::to_value(iqsim_scenario::scenario_schema()).unwrap();
    let defs = &schema["$defs"];
    assert_eq!(
        schema["properties"]["platforms"]["items"]["$ref"],
        "#/$defs/AuthoredPlatform"
    );
    assert_eq!(
        schema["properties"]["emitters"]["items"]["$ref"],
        "#/$defs/AuthoredEmitter"
    );
    assert_eq!(
        schema["properties"]["receivers"]["items"]["$ref"],
        "#/$defs/AuthoredReceiver"
    );
    assert_eq!(
        schema["properties"]["antennas"]["items"]["$ref"],
        "#/$defs/AuthoredAntenna"
    );
    let emitter = &defs["AuthoredEmitter"];
    assert_eq!(emitter["required"], serde_json::json!(["name", "platform"]));
    let then = &emitter["allOf"][0]["then"];
    assert!(
        then["required"]
            .as_array()
            .unwrap()
            .contains(&serde_json::json!("frequency"))
    );
    assert_eq!(then["properties"]["pulse"], emitter["properties"]["pulse"]);
    let partial_mount = defs["AuthoredPlatform"]["properties"]["mounts"]["items"]["$ref"]
        .as_str()
        .unwrap()
        .trim_start_matches("#/$defs/");
    assert!(partial_mount.starts_with("Partial"), "{partial_mount}");
    assert_eq!(defs[partial_mount]["required"], serde_json::json!(["name"]));
    let standalone = &defs["AuthoredPlatform"]["allOf"][0]["then"]["properties"]["emitters"];
    assert_eq!(
        standalone["items"]["$ref"],
        "#/$defs/StandalonePlatformEmitter"
    );
    let required = &defs["StandalonePlatformEmitter"]["allOf"][1]["then"]["required"];
    assert!(
        !required
            .as_array()
            .unwrap()
            .contains(&serde_json::json!("platform"))
    );
    assert_eq!(
        defs["LibraryName"]["pattern"],
        "^[A-Za-z0-9][A-Za-z0-9_-]*$"
    );
}

/// Prompt 22 (review): a template's relative `[terrain] path` is taken from the
/// template's directory, like other file paths; an absolute one is kept.
#[test]
fn template_terrain_paths_become_absolute() {
    let dir = scratch("template-terrain");
    let templates = dir.join("lib/scenarios");
    fs::create_dir_all(&templates).unwrap();
    let text = "schema_version = 1\n[terrain]\npath = \"dem\"\ncache_mib = 64\n";
    let out = instantiate_template(text, &templates, "n").unwrap();
    let t = templates.display();
    assert_eq!(out, text.replace("\"dem\"", &format!("'{t}/dem'")));
    let text = "schema_version = 1\n[terrain]\npath = \"/data/dted\"\n";
    assert_eq!(instantiate_template(text, &templates, "n").unwrap(), text);
}

#[test]
fn template_ground_table_path_is_relative_to_the_template() {
    let dir = scratch("template-ground");
    let text =
        "schema_version = 1\n[propagation.reflection]\ntable = { path = 'data/soil.json' }\n";
    let out = instantiate_template(text, &dir, "n").unwrap();
    assert_eq!(
        out,
        text.replace(
            "data/soil.json",
            &format!("{}/data/soil.json", dir.display())
        )
    );
}

#[test]
fn multitone_preset_keeps_emitter_bin_override() {
    let dir = scratch("multitone");
    let lib = write(
        &dir.join("lib"),
        &[(
            "waveforms/comb.toml",
            r#"
schema_version = 1
[waveform]
kind = "multitone"
multitone = { sample_rate = "2 MS/s", period_samples = 20, bins = [1] }
"#,
        )],
    );
    let body = r#"
[[platforms]]
name = "p"
position = { lat = 1, lon = 1, alt = "0 m MSL" }
[[emitters]]
name = "e"
platform = "p"
frequency = "1 GHz"
power = "1 W"
behavior = "always_on"
waveform = "comb"
multitone = { bins = [-7, 7] }
"#;
    let loaded = ok(run(&dir, &scenario(&[&lib], body)));
    let m = loaded.scenario.emitters[0].multitone.as_ref().unwrap();
    assert_eq!(m.period_samples, 20);
    assert_eq!(m.bins, [-7, 7]);
}
