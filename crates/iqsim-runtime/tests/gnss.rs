//! The GPS constellation end to end (contracts §33), heard by the independent receiver of
//! `iqsim-testtools`, which shares no code with the simulator: acquisition of every
//! satellite in view, the navigation message bit for bit, horizon and mask, and replay.

#![forbid(unsafe_code)]

use std::fs;
use std::path::{Path, PathBuf};

use iqsim_runtime::{
    GNSS_TRUTH_SCHEMA_VERSION, RunOptions, replay, replay_bundle, run_offline, write_bundle,
};
use iqsim_testtools::gnss::{
    AcqOptions, Ephemeris, Iq, Subframe, TrackOptions, acquire, decode, track,
};
use iqsim_testtools::sigmf::read_recording;
use serde_json::Value;

const EXAMPLE: &str = include_str!("../../../examples/gnss_static.toml");
const REFERENCE: &str = include_str!("../../../tests/reference/gnss/orbit.json");
const NAVIGATION: &str = "examples/gnss/brdc1800_24n_subset.24n";
const L1_HZ: f64 = 1_575.42e6;
const CHIP_HZ: f64 = 1.023e6;
/// A turning aircraft in place of the example's site.
const AIRCRAFT: &str = "position = { lat = 40.0, lon = -105.25, alt = \"FL100\" }\n\
    trajectory = { kind = \"maneuvers\", heading = \"80 deg\", speed = \"250 kt\", maneuvers = [\
    { kind = \"straight\", duration = \"5 ms\" }, \
    { kind = \"turn\", bank = \"25 deg\", direction = \"right\", by = \"30 deg\" }] }";
/// Frequency error of the profile's TCXO.
const TCXO: f64 = 0.5e-6;

/// A copy of the example's files, laid out as in the repository.
struct Dir(PathBuf);

impl Dir {
    fn new(tag: &str) -> Self {
        let d = std::env::temp_dir().join(format!("iqsim-gnss-{tag}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        for f in [NAVIGATION, "library/receivers/gnss_l1.toml"] {
            fs::create_dir_all(d.join(f).parent().unwrap()).unwrap();
            fs::copy(root.join(f), d.join(f)).unwrap();
        }
        Self(d)
    }

    /// Runs `text` with `threads`: the run's directory, its recording and its truth.
    fn run(&self, text: &str, name: &str, threads: usize) -> (PathBuf, PathBuf, Value) {
        let file = self.0.join(format!("examples/{name}.toml"));
        fs::write(&file, text).unwrap();
        let out = self.0.join("runs").join(name);
        let _ = fs::remove_dir_all(&out);
        let m = run_offline(&file, &out, RunOptions::with_threads(threads)).unwrap();
        let data = out.join(&m.outputs[0].path);
        let truth = fs::read(out.join("run/truth.json")).unwrap();
        (out, data, serde_json::from_slice(&truth).unwrap())
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

/// The example with one of its lines replaced.
fn edit(text: &str, from: &str, to: &str) -> String {
    assert_eq!(text.matches(from).count(), 1, "{from}");
    text.replace(from, to)
}

/// The example for a few satellites.
fn only(satellites: &str) -> String {
    edit(
        EXAMPLE,
        "[gnss]\n",
        &format!("[gnss]\nsatellites = [{satellites}]\n"),
    )
}

fn num(v: &Value, key: &str) -> f64 {
    v[key].as_f64().unwrap_or_else(|| panic!("{key} in {v}"))
}

/// Validation table, "GPS acquisition": the receiver finds the satellites in view and no
/// others, each at the code phase and Doppler of the truth record.
#[test]
fn an_independent_receiver_acquires_every_visible_satellite() {
    let dir = Dir::new("acquire");
    let (_, data, truth) = dir.run(EXAMPLE, "run", 2);
    assert_eq!(truth["truth_schema_version"], GNSS_TRUTH_SCHEMA_VERSION);
    let recording = read_recording(&data).unwrap();
    let iq: Vec<Iq> = recording.samples.iter().map(|&v| v.into()).collect();
    let links = truth["links"].as_array().unwrap();
    let (mut seen, mut worst) = (0, [0.0_f64; 2]);
    for prn in 1..=32_u8 {
        let link = links
            .iter()
            .find(|l| l["emitter"] == format!("gps-g{prn:02}"));
        let visible = link.is_some_and(|l| l["satellite"]["visible"] == true);
        let found = acquire(&iq, recording.sample_rate_hz, prn, &AcqOptions::default());
        assert_eq!(found.detected, visible, "PRN {prn}: {found:?}");
        let Some(link) = link.filter(|_| visible) else {
            continue;
        };
        seen += 1;
        // The recording starts on a GPS second, when a perfect satellite clock starts a
        // code period: the signal left the satellite `delay` earlier by its own clock.
        let sent = num(&link["satellite"], "clock_offset_s") - num(link, "delay_s");
        let mut code = (found.code_phase_chips - sent * CHIP_HZ).rem_euclid(1023.0);
        if code > 511.5 {
            code -= 1023.0;
        }
        // The receiver's LO is fast.
        let doppler = found.doppler_hz - (num(link, "doppler_hz") - L1_HZ * TCXO);
        worst = [worst[0].max(code.abs()), worst[1].max(doppler.abs())];
        assert!(code.abs() < 0.05, "PRN {prn}: {code} chips");
        assert!(doppler.abs() < 5.0, "PRN {prn}: {doppler} Hz");
    }
    println!("{seen} satellites, worst errors {worst:?} (chips, Hz)");
    assert_eq!(seen, 13);
}

/// Validation table, "GPS message": 20 s of one satellite, tracked and decoded by the
/// independent receiver, give the broadcast ephemeris bit for bit, at the right time.
#[test]
fn the_message_decodes_to_the_broadcast_ephemeris() {
    let dir = Dir::new("message");
    // From one second before a frame to one second after its third subframe.
    let text = edit(&only("\"G17\""), "12:25:37Z", "12:25:41Z");
    let text = edit(&text, "\"100 ms\"", "\"20 s\"");
    let (_, data, truth) = dir.run(&text, "run", 2);
    let bytes = fs::read(&data).unwrap();
    let samples = |first: u64, out: &mut [Iq]| -> usize {
        let from = &bytes[bytes.len().min(first as usize * 4)..];
        let mut n = 0;
        for (o, b) in out.iter_mut().zip(from.as_chunks::<4>().0) {
            let v = |i: usize| f64::from(i16::from_le_bytes([b[i], b[i + 1]]));
            *o = Iq::new(v(0), v(2));
            n += 1;
        }
        n
    };
    let fs_hz = 4e6;
    let mut head = vec![Iq::default(); 400_000];
    assert_eq!(samples(0, &mut head), head.len());
    let found = acquire(&head, fs_hz, 17, &AcqOptions::default());
    assert!(found.detected, "{found:?}");
    let t = track(samples, fs_hz, &found, &TrackOptions::default());
    assert!(!t.lock_lost);

    // Minimum received power, through the antenna's gain, over the profile's noise.
    let link = &truth["links"][0];
    let gain = num(&link["antennas"], "rx_gain_dbi");
    let noise = 10.0 * libm::log10(1.380_649e-23 * 290.0) + 2.0;
    let cn0 = -158.5 + gain - noise;
    println!("C/N0 {} dB-Hz, link budget {cn0}", t.cn0_db_hz);
    assert!((t.cn0_db_hz - cn0).abs() < 0.7);

    let subframes: Vec<Subframe> = decode(&t);
    let get = |id: u8| {
        subframes
            .iter()
            .find(|s| s.id == id && s.all_parity_ok())
            .unwrap_or_else(|| panic!("subframe {id} in {subframes:?}"))
    };
    let sets = [get(1), get(2), get(3)];
    let start_sow = 5 * 86_400 + 12 * 3600 + 25 * 60 + 41 + 18;
    for (i, s) in sets.iter().enumerate() {
        // The HOW names the start of the next subframe.
        let begins = i64::from(s.tow_count) * 6 - 6;
        assert_eq!(begins, start_sow + 1 + 6 * i as i64);
        // That bit left the satellite then, by its clock, and arrived a delay later.
        let delay = num(link, "delay_s") - num(&link["satellite"], "clock_offset_s");
        let arrival = (begins - start_sow) as f64 + delay;
        // The receiver's samples are 0.5 ppm early, and the range rate moves the rest.
        let drift = (num(link, "doppler_hz") / L1_HZ - TCXO) * arrival;
        let error = s.start_sample / fs_hz - (arrival - drift);
        assert!(error.abs() < 1e-6, "subframe {}: {error} s", s.id);
    }
    let e = Ephemeris::from_triple(sets[0], sets[1], sets[2]).unwrap();

    let reference: Value = serde_json::from_str(REFERENCE).unwrap();
    let raw = reference["rinex2_records"]
        .as_array()
        .unwrap()
        .iter()
        .map(|r| &r["raw"])
        .find(|r| r["prn"] == 17 && r["iodc_raw"] == e.iodc)
        .expect("the decoded set is in the file");
    for (name, value) in [
        ("codes_on_l2_raw", i64::from(e.codes_on_l2)),
        ("ura_index_raw", e.ura_index.into()),
        ("sv_health_raw", e.sv_health.into()),
        ("l2p_data_flag_raw", e.l2_p_data_flag.into()),
        ("tgd_raw", e.t_gd.into()),
        ("toc_raw", e.t_oc.into()),
        ("af2_raw", e.a_f2.into()),
        ("af1_raw", e.a_f1.into()),
        ("af0_raw", e.a_f0.into()),
        ("iode_raw", e.iode_sf2.into()),
        ("iode_raw", e.iode_sf3.into()),
        ("crs_raw", e.c_rs.into()),
        ("delta_n_raw", e.delta_n.into()),
        ("m0_raw", e.m_0.into()),
        ("cuc_raw", e.c_uc.into()),
        ("e_raw", e.e.into()),
        ("cus_raw", e.c_us.into()),
        ("sqrt_a_raw", e.sqrt_a.into()),
        ("toe_raw", e.t_oe.into()),
        ("fit_interval_flag_raw", e.fit_interval_flag.into()),
        ("cic_raw", e.c_ic.into()),
        ("omega0_raw", e.omega_0.into()),
        ("cis_raw", e.c_is.into()),
        ("i0_raw", e.i_0.into()),
        ("crc_raw", e.c_rc.into()),
        ("omega_raw", e.omega.into()),
        ("omega_dot_raw", e.omega_dot.into()),
        ("idot_raw", e.idot.into()),
    ] {
        assert_eq!(raw[name], value, "{name}");
    }
    assert_eq!(i64::from(e.wn), raw["toe_week"].as_i64().unwrap() % 1024);
}

/// Validation table, "GPS replay": threads and block length change no bit, consumers
/// learn nothing of the constellation, and a changed navigation file is refused.
#[test]
fn runs_are_reproducible_and_replay_checks_the_navigation_file() {
    let dir = Dir::new("replay");
    let text = edit(
        &only("\"G02\", \"G06\", \"G19\""),
        "\"100 ms\"",
        "\"20 ms\"",
    );
    let (out, data, truth) = dir.run(&text, "one", 1);
    let one = fs::read(data).unwrap();
    let (_, data, again) = dir.run(&text, "many", 7);
    assert_eq!(one, fs::read(data).unwrap());
    assert_eq!(truth, again);
    for block in ["250 us", "3 ms", "20 ms"] {
        let text = edit(&text, "block = \"1 ms\"", &format!("block = \"{block}\""));
        let (_, data, _) = dir.run(&text, "blocks", 3);
        assert!(one == fs::read(data).unwrap(), "blocks of {block}");
    }

    let mut consumer = vec![out.join("consumer")];
    let mut seen = 0;
    while let Some(path) = consumer.pop() {
        if path.is_dir() {
            consumer.extend(fs::read_dir(path).unwrap().map(|e| e.unwrap().path()));
        } else if path.extension().is_some_and(|x| x != "sigmf-data") {
            let text = String::from_utf8_lossy(&fs::read(&path).unwrap()).to_lowercase();
            for word in ["gps-g", "gnss.isoflux", "24n", "ephemer"] {
                assert!(!text.contains(word), "{word} in {}", path.display());
            }
            seen += 1;
        }
    }
    assert!(seen > 0);

    let manifest = out.join("run/manifest.json");
    replay(&manifest, RunOptions::with_threads(3)).unwrap();
    let bundle = dir.0.join("bundle");
    write_bundle(&manifest, &bundle).unwrap();

    // One digit of one satellite clock.
    let file = dir.0.join(NAVIGATION);
    let text = fs::read_to_string(&file).unwrap();
    let at = text.find("END OF HEADER").unwrap();
    let digit = at + text[at..].find("D-04").unwrap() - 1;
    let mut bytes = text.into_bytes();
    bytes[digit] = if bytes[digit] == b'1' { b'2' } else { b'1' };
    fs::write(&file, bytes).unwrap();
    let e = replay(&manifest, RunOptions::with_threads(3)).unwrap_err();
    assert!(e.to_string().contains("gnss.navigation"), "{e}");

    // The bundle holds its own copy.
    fs::remove_dir_all(dir.0.join("examples")).unwrap();
    fs::remove_dir_all(dir.0.join("library")).unwrap();
    replay_bundle(&bundle, RunOptions::with_threads(2)).unwrap();
    iqsim_testkit::assert_golden("runtime/gnss_three_satellites", &one);
}

/// A satellite that crosses the elevation mask is heard on one side of it only, from the
/// same sample for every block length (contracts §33.5).
#[test]
fn a_satellite_starts_and_stops_at_the_elevation_mask() {
    let dir = Dir::new("mask");
    let quiet = edit(
        &only("\"G03\""),
        "channels = [{ name = \"l1\",",
        "channels = [{ name = \"l1\", thermal_noise = false,",
    );
    let elevation = |epoch: &str| {
        let text = edit(&quiet, "\"100 ms\"", "\"1 ms\"");
        let (_, _, truth) = dir.run(&edit(&text, "12:25:37Z", epoch), "probe", 2);
        num(&truth["links"][0]["satellite"], "elevation_deg")
    };
    let (e0, e3) = (elevation("12:25:37Z"), elevation("12:25:40Z"));
    assert!((e3 - e0).abs() > 1e-3);
    let text = edit(&quiet, "\"100 ms\"", "\"3 s\"");
    let text = edit(
        &text,
        "[gnss]\n",
        &format!("[gnss]\nelevation_mask = \"{} deg\"\n", 0.5 * (e0 + e3)),
    );
    let mut first: Option<Vec<u8>> = None;
    for block in ["1 ms", "7 ms"] {
        let text = edit(&text, "block = \"1 ms\"", &format!("block = \"{block}\""));
        let (_, data, truth) = dir.run(&text, "run", 2);
        let visible = truth["gnss"]["streams"][0]["satellites"][0]["visible_s"].clone();
        // The mask is crossed 1.5 s into the run, within a whole-second cell.
        let expected = if e3 > e0 { [[2, 3]] } else { [[0, 2]] };
        assert_eq!(visible, serde_json::json!(expected));
        let bytes = fs::read(data).unwrap();
        for (ms, b) in bytes.chunks(16_000).enumerate() {
            let on = b.iter().any(|&x| x != 0);
            let t = ms as i64 / 1000;
            // The receiver's clock is 1 µs early after 2 s: skip the edges.
            if ms % 1000 != 0 && ms % 1000 != 999 {
                assert_eq!(on, (expected[0][0]..expected[0][1]).contains(&t), "{ms} ms");
            }
        }
        assert!(first.get_or_insert_with(|| bytes.clone()) == &bytes);
    }
}

/// An aircraft receiver under an atmosphere while every satellite's next ephemeris goes
/// on the air: still the same bits for every block length (contracts §33.2, §33.7).
#[test]
fn a_moving_receiver_crosses_an_ephemeris_change() {
    let dir = Dir::new("change");
    let site = EXAMPLE
        .lines()
        .find(|l| l.starts_with("position = "))
        .unwrap();
    let text = edit(EXAMPLE, site, AIRCRAFT);
    // The sets for 16:00:00 GPS time start two hours earlier, at 13:59:42 UTC, and take
    // 68 to 85 ms to arrive.
    let text = edit(&text, "12:25:37Z", "13:59:42.062Z");
    let text = edit(&text, "\"100 ms\"", "\"20 ms\"");
    let text = edit(
        &text,
        "[gnss]\n",
        "[atmosphere.troposphere]\nmodel = \"saastamoinen\"\n\n[atmosphere.ionosphere]\n\
         klobuchar = { alpha = [1.77e-8, 2.235e-8, -1.192e-7, -1.192e-7], \
         beta = [1.249e5, 1.638e5, -1.966e5, -3.277e5] }\n\n[gnss]\n",
    );
    let (_, data, truth) = dir.run(&text, "one", 2);
    assert_eq!(truth["truth_schema_version"], GNSS_TRUTH_SCHEMA_VERSION);
    let links = truth["links"].as_array().unwrap();
    let knots = |l: &Value| l["geometry_fit"].to_string().contains("tx_knot");
    let seen: Vec<_> = links
        .iter()
        .filter(|l| l["satellite"]["visible"] == true)
        .map(|l| (l["emitter"].as_str().unwrap(), knots(l)))
        .collect();
    println!("{seen:?}");
    assert!(seen.iter().any(|s| s.1), "{seen:?}");
    let one = fs::read(data).unwrap();
    for block in ["300 us", "7 ms", "20 ms"] {
        let text = edit(&text, "block = \"1 ms\"", &format!("block = \"{block}\""));
        let (_, data, _) = dir.run(&text, "blocks", 3);
        assert!(one == fs::read(data).unwrap(), "blocks of {block}");
    }
}

/// The receiver's track and the satellites' levels over time (contracts §33.8): the
/// antenna rather than the platform, blockage, the clock, and nothing while hidden.
#[test]
fn truth_follows_the_antenna_and_the_levels() {
    let dir = Dir::new("track");
    let text = edit(&only("\"G19\", \"G01\""), "\"100 ms\"", "\"20 ms\"");
    let text = edit(
        &text,
        "schema_version = 1\nepoch",
        "schema_version = 1\ntruth = { state_interval = \"5 ms\" }\nepoch",
    );
    // 10 m up, under a plate that covers the whole sky.
    let text = edit(
        &text,
        "antenna = \"hemispherical\", ",
        "antenna = \"hemispherical\", lever_arm = { z = \"-10 m\" }, ",
    );
    let shaded = edit(
        &text,
        "[[receivers]]",
        "[platforms.airframe]\nshadow_loss = \"8 dB\"\nplates = [{ corners = [\
         { x = \"900 m\", y = \"900 m\", z = \"-11 m\" }, { x = \"-900 m\", y = \"900 m\", z = \"-11 m\" }, \
         { x = \"-900 m\", y = \"-900 m\", z = \"-11 m\" }, { x = \"900 m\", y = \"-900 m\", z = \"-11 m\" }] }]\n\n\
         [[receivers]]",
    );
    let (_, _, open) = dir.run(&text, "open", 1);
    let (_, _, shaded) = dir.run(&shaded, "shaded", 1);
    assert_eq!(open["truth_schema_version"], GNSS_TRUTH_SCHEMA_VERSION);
    let at = |v: &Value, r: usize, c: usize| v[r][c].as_f64().unwrap();
    let stream = |t: &Value| t["gnss"]["streams"][0].clone();
    let (open, shaded) = (stream(&open), stream(&shaded));
    let track = &open["receiver_track"];
    let times: Vec<i64> = track
        .as_array()
        .unwrap()
        .iter()
        .map(|r| r[0].as_i64().unwrap())
        .collect();
    assert_eq!(times, [0, 5_000_000_000, 10_000_000_000, 15_000_000_000]);
    // The site is 1650 m up; the antenna is 10 m above it.
    let p: Vec<f64> = (1..4).map(|c| at(track, 3, c)).collect();
    let site = iqsim_geo::Geodetic::from_degrees(40.0, -105.25, 1660.0).to_ecef();
    for (a, b) in p.iter().zip([site.x, site.y, site.z]) {
        assert!((a - b).abs() < 1e-6, "{p:?}");
    }
    assert!((4..7).all(|c| at(track, 3, c) == 0.0));
    // 0.5 ppm fast.
    assert!((at(track, 3, 7) - 0.015 * TCXO).abs() < 1e-11, "{track}");

    let link = |s: &Value, name: &str| {
        s["satellites"]
            .as_array()
            .unwrap()
            .iter()
            .find(|l| l["emitter"] == name)
            .unwrap()["link_track"]
            .clone()
    };
    assert_eq!(link(&open, "gps-g01"), serde_json::json!([]));
    let (a, b) = (link(&open, "gps-g19"), link(&shaded, "gps-g19"));
    assert_eq!(a.as_array().unwrap().len(), 4);
    // Isoflux: -158.5 dBW at 0 dBic, through the receive antenna's gain.
    assert!((at(&a, 0, 1) - at(&a, 0, 2) + 158.5).abs() < 0.1, "{a}");
    assert!((at(&a, 0, 3) - 77.0).abs() < 1.0, "{a}");
    assert_eq!((&a[0][4], &b[0][4]), (&false.into(), &true.into()));
    assert!((at(&a, 0, 1) - at(&b, 0, 1) - 8.0).abs() < 1e-9);
}

/// Review finding: a grid cell of one to three samples has fewer than four fit nodes.
#[test]
fn cells_of_a_few_samples_render() {
    let dir = Dir::new("short");
    let text = only("\"G17\"");
    for samples in 4097..=4099 {
        let text = edit(&text, "\"100 ms\"", &format!("\"{} ns\"", samples * 250));
        let (_, data, _) = dir.run(&text, "run", 1);
        assert_eq!(fs::read(data).unwrap().len(), 4 * samples);
    }
}

/// Review finding: elevation is that above the receiver's own horizontal plane, even for a
/// receiver above the constellation, which looks down on every satellite in front.
#[test]
fn a_receiver_above_the_constellation_looks_down() {
    let dir = Dir::new("geo");
    let text = edit(EXAMPLE, "1650 m HAE", "35786 km HAE");
    let text = edit(&text, "\"100 ms\"", "\"1 ms\"");
    let seen = |text: &str| -> Vec<f64> {
        let (_, _, truth) = dir.run(text, "run", 2);
        let links = truth["links"].as_array().unwrap().iter();
        links
            .map(|l| &l["satellite"])
            .filter(|s| s["visible"] == true)
            .map(|s| num(s, "elevation_deg"))
            .collect()
    };
    let open = seen(&text);
    assert!(
        open.len() > 20 && open.iter().any(|&e| e < -60.0),
        "{open:?}"
    );
    let masked = seen(&edit(
        &text,
        "[gnss]\n",
        "[gnss]\nelevation_mask = \"5 deg\"\n",
    ));
    assert!(masked.iter().all(|&e| e >= 5.0), "{masked:?}");
}

/// Review finding: terrain propagation leaves out satellites behind the Earth, for which it
/// has no profile, and a reflected ray's Doppler has the satellite's clock rate too.
#[test]
fn the_constellation_works_with_terrain_propagation() {
    let dir = Dir::new("terrain");
    let text = edit(EXAMPLE, "\"100 ms\"", "\"3 ms\"");
    let text = edit(
        &text,
        "[gnss]\n",
        "[truth]\nstate_interval = \"1 ms\"\n\n[propagation]\nreflection = {}\n\n\
         [atmosphere.troposphere]\nmodel = \"saastamoinen\"\n\n[gnss]\n\
         clock_errors = [{ satellite = \"G17\", drift_ppb = 1000.0 }]\n",
    );
    let (_, data, truth) = dir.run(&text, "one", 2);
    let links = truth["links"].as_array().unwrap();
    assert_eq!(links.len(), 32);
    for l in links {
        let visible = l["satellite"]["visible"] == true;
        assert_eq!(l.get("reflected").is_some(), visible, "{l}");
    }
    let l = links.iter().find(|l| l["emitter"] == "gps-g17").unwrap();
    let difference = num(l, "doppler_hz") - num(&l["reflected"], "doppler_hz");
    assert!(difference.abs() < 5.0, "{difference} Hz");
    let one = fs::read(data).unwrap();
    let text = edit(&text, "block = \"1 ms\"", "block = \"3 ms\"");
    let (_, data, _) = dir.run(&text, "blocks", 2);
    assert!(one == fs::read(data).unwrap());
}
