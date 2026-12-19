//! The reference scenario end to end (prompt 13): `examples/reference_modeac.toml`
//! rendered offline, decoded by the independent Mode A/C decoder and geolocated by the
//! independent bistatic estimator (`iqsim-testtools`, which shares no code with the
//! simulator). Truth (the Parquet exports) is read only after estimation, to score.
//!
//! Runs: the example itself (noisy, 50 ns reply jitter, exact survey), a noiseless
//! variant (no thermal noise, no reply jitter) and a second seeded variant (seed 14,
//! interrogator survey error σ = 5 m per axis). Each is rendered once and shared.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use iqsim_io::table::{ColumnData, Table, read_parquet};
use iqsim_runtime::{RunOptions, replay, run_offline};
use iqsim_testkit::assert_golden;
use iqsim_testtools::bistatic::{Assumptions, Report, estimate};
use iqsim_testtools::geodesy::{V3, enu_axes, to_ecef, to_enu, to_geo};
use iqsim_testtools::gillham;
use iqsim_testtools::knowledge::Knowledge;
use iqsim_testtools::modeac::InterrogationMode;
use iqsim_testtools::sigmf::read_recording;
use serde_json::Value;

fn workspace_file(relative: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(relative)
}

fn scratch(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("iqsim-reference-{}-{tag}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

/// Squawk → (platform, transponder), from the example.
const AIRCRAFT: [(&str, &str, &str); 3] = [
    ("4521", "ac1", "ac1_xpdr"),
    ("1200", "ac2", "ac2_xpdr"),
    ("6543", "ac3", "ac3_xpdr"),
];

/// A rendered run with its consumer view decoded and geolocated.
struct Run {
    dir: PathBuf,
    manifest: iqsim_contracts::RunManifest,
    knowledge: Knowledge,
    report: Report,
}

/// Renders the example with `patches` (exact text replacements) applied.
fn render(tag: &str, patches: &[(&str, &str)]) -> Run {
    let dir = scratch(tag);
    let mut text = fs::read_to_string(workspace_file("examples/reference_modeac.toml")).unwrap();
    for (from, to) in patches {
        assert!(text.contains(from), "{from}");
        text = text.replace(from, to);
    }
    // The copy lives elsewhere: point its library path at the starter library.
    let library = workspace_file("library").canonicalize().unwrap();
    let from = "paths = [\"../library\"]";
    assert!(text.contains(from));
    text = text.replace(from, &format!("paths = ['{}']", library.display()));
    let scenario = dir.join("scenario.toml");
    fs::write(&scenario, text).unwrap();
    let out = dir.join("out");
    let manifest = run_offline(&scenario, &out, RunOptions::with_threads(4)).unwrap();
    // From here on, consumer-visible files only.
    let consumer = out.join("consumer");
    let knowledge = Knowledge::read(&consumer.join("knowledge.json")).unwrap();
    let rec = |name: &str| {
        let c = knowledge.receivers[0]
            .channels
            .iter()
            .find(|c| c.name == name)
            .unwrap();
        read_recording(&consumer.join(&c.recordings[0])).unwrap()
    };
    let (uplink, downlink) = (rec("uplink"), rec("downlink"));
    let report = estimate(&uplink, &downlink, &knowledge, &Assumptions::default()).unwrap();
    Run {
        dir: out,
        manifest,
        knowledge,
        report,
    }
}

fn base() -> &'static Run {
    static RUN: OnceLock<Run> = OnceLock::new();
    RUN.get_or_init(|| render("base", &[]))
}

fn noiseless() -> &'static Run {
    static RUN: OnceLock<Run> = OnceLock::new();
    RUN.get_or_init(|| {
        render(
            "noiseless",
            &[
                ("thermal_noise = true", "thermal_noise = false"),
                ("reply_jitter = \"50 ns\"", "reply_jitter = \"0 ns\""),
            ],
        )
    })
}

/// Held out: scored only after the estimator's assumptions were frozen (review fix).
fn heldout() -> &'static Run {
    static RUN: OnceLock<Run> = OnceLock::new();
    RUN.get_or_init(|| render("heldout", &[("seed = 13", "seed = 21")]))
}

/// The noiseless run with an impaired receiver clock (prompt 15): a disciplined
/// oscillator (0.4 ppm free-running, aging, random walk, locked GPSDO) starting 40 ns
/// late, the LO coupled to it, and sample-counter timestamps labelled 3 µs ahead.
fn impaired() -> &'static Run {
    static RUN: OnceLock<Run> = OnceLock::new();
    RUN.get_or_init(|| {
        render(
            "impaired",
            &[
                ("thermal_noise = true", "thermal_noise = false"),
                ("reply_jitter = \"50 ns\"", "reply_jitter = \"0 ns\""),
                (
                    "platform = \"rx_site\"\nmount = \"mast\"\n",
                    "platform = \"rx_site\"\nmount = \"mast\"\n\
                     clock = { offset = \"40 ns\", frequency_error_ppm = 0.4, aging_ppb_per_day = 5.0, \
                     random_walk_per_sqrt_s = 1e-10, gpsdo = { time_constant = \"100 s\", pps_noise = \"20 ns\" } }\n\
                     timestamp = { model = \"sample_counter\", offset = \"3 us\" }\n",
                ),
            ],
        )
    })
}

fn seeded() -> &'static Run {
    static RUN: OnceLock<Run> = OnceLock::new();
    RUN.get_or_init(|| {
        render(
            "seeded",
            &[
                ("seed = 13", "seed = 14"),
                ("survey_error = \"0 m\"", "survey_error = \"5 m\""),
            ],
        )
    })
}

// ---- truth access (scoring only) ----

fn table(run: &Run, name: &str) -> Table {
    read_parquet(&fs::read(run.dir.join(format!("run/truth/{name}.parquet"))).unwrap()).unwrap()
}

fn i64s(t: &Table, c: &str) -> Vec<i64> {
    match t.column(c) {
        Some(ColumnData::Int64(v)) => v.clone(),
        other => panic!("{c}: {other:?}"),
    }
}

fn u64s(t: &Table, c: &str) -> Vec<u64> {
    match t.column(c) {
        Some(ColumnData::UInt64(v)) => v.clone(),
        other => panic!("{c}: {other:?}"),
    }
}

fn f64s(t: &Table, c: &str) -> Vec<f64> {
    match t.column(c) {
        Some(ColumnData::Float64(v)) => v.clone(),
        other => panic!("{c}: {other:?}"),
    }
}

fn strs(t: &Table, c: &str) -> Vec<String> {
    match t.column(c) {
        Some(ColumnData::Utf8(v)) => v.clone(),
        other => panic!("{c}: {other:?}"),
    }
}

fn opt_u64s(t: &Table, c: &str) -> Vec<Option<u64>> {
    match t.column(c) {
        Some(ColumnData::OptUInt64(v)) => v.clone(),
        other => panic!("{c}: {other:?}"),
    }
}

fn opt_f64s(t: &Table, c: &str) -> Vec<Option<f64>> {
    match t.column(c) {
        Some(ColumnData::OptFloat64(v)) => v.clone(),
        other => panic!("{c}: {other:?}"),
    }
}

/// One truth emission.
#[derive(Clone, Debug)]
struct Emission {
    emitter: String,
    trigger: Option<u64>,
    pressure_altitude_ft: Option<f64>,
    /// P1 → P3 (interrogations) or F1 → last pulse spacing, from the pulse table, s.
    first_to_last_s: f64,
    pulse_count: u64,
    time_s: f64,
}

struct Truth {
    emissions: BTreeMap<u64, Emission>,
    /// (emission, stream) → (first-pulse arrival s, delay s).
    arrivals: BTreeMap<(u64, String), (f64, f64)>,
    /// (emission, listener) → delay s.
    receptions: BTreeMap<(u64, String), f64>,
    /// platform → (time s, ECEF).
    tracks: BTreeMap<String, Vec<(f64, V3)>>,
}

fn truth(run: &Run) -> Truth {
    let e = table(run, "emissions");
    let p = table(run, "pulses");
    let mut starts: BTreeMap<u64, Vec<i64>> = BTreeMap::new();
    for (id, s) in u64s(&p, "emission_id")
        .into_iter()
        .zip(i64s(&p, "start_ps"))
    {
        starts.entry(id).or_default().push(s);
    }
    let mut emissions = BTreeMap::new();
    let (ids, em, trig, pa, n) = (
        u64s(&e, "emission_id"),
        strs(&e, "emitter"),
        opt_u64s(&e, "trigger_emission"),
        opt_f64s(&e, "platform_pressure_altitude_ft"),
        u64s(&e, "pulse_count"),
    );
    let times = i64s(&e, "time_ps");
    for i in 0..ids.len() {
        let s = &starts[&ids[i]];
        emissions.insert(
            ids[i],
            Emission {
                emitter: em[i].clone(),
                trigger: trig[i],
                pressure_altitude_ft: pa[i],
                first_to_last_s: (s.iter().max().unwrap() - s.iter().min().unwrap()) as f64 * 1e-12,
                pulse_count: n[i],
                time_s: times[i] as f64 * 1e-12,
            },
        );
    }
    let a = table(run, "arrivals");
    let mut arrivals = BTreeMap::new();
    for (((id, st), at), d) in u64s(&a, "emission_id")
        .into_iter()
        .zip(strs(&a, "stream"))
        .zip(i64s(&a, "first_pulse_arrival_ps"))
        .zip(f64s(&a, "delay_s"))
    {
        arrivals.insert((id, st), (at as f64 * 1e-12, d));
    }
    let r = table(run, "receptions");
    let mut receptions = BTreeMap::new();
    for ((id, l), d) in u64s(&r, "emission_id")
        .into_iter()
        .zip(strs(&r, "listener"))
        .zip(f64s(&r, "delay_s"))
    {
        receptions.insert((id, l), d);
    }
    let s = table(run, "platform_states");
    let mut tracks: BTreeMap<String, Vec<(f64, V3)>> = BTreeMap::new();
    let (t, pf, x, y, z) = (
        i64s(&s, "time_ps"),
        strs(&s, "platform"),
        f64s(&s, "x_m"),
        f64s(&s, "y_m"),
        f64s(&s, "z_m"),
    );
    for i in 0..t.len() {
        tracks
            .entry(pf[i].clone())
            .or_default()
            .push((t[i] as f64 * 1e-12, V3([x[i], y[i], z[i]])));
    }
    Truth {
        emissions,
        arrivals,
        receptions,
        tracks,
    }
}

impl Truth {
    /// Linear interpolation of a platform's truth track (100 ms samples; the turns
    /// make this good to centimetres).
    fn position(&self, platform: &str, t: f64) -> V3 {
        let tr = &self.tracks[platform];
        let k = tr
            .partition_point(|(ti, _)| *ti <= t)
            .clamp(1, tr.len() - 1);
        let ((t0, p0), (t1, p1)) = (tr[k - 1], tr[k]);
        let w = (t - t0) / (t1 - t0);
        p0.plus(p1.minus(p0).scale(w))
    }

    fn mode(&self, interrogation: u64) -> InterrogationMode {
        let s = self.emissions[&interrogation].first_to_last_s;
        if (s - 8e-6).abs() < 0.1e-6 {
            InterrogationMode::A
        } else if (s - 21e-6).abs() < 0.1e-6 {
            InterrogationMode::C
        } else {
            panic!("interrogation {interrogation}: P1→P3 {s}")
        }
    }
}

/// Truth emissions of one stream with first-pulse arrival times, sorted by time.
fn arrivals_on(truth: &Truth, stream: &str, emitter: impl Fn(&str) -> bool) -> Vec<(f64, u64)> {
    let mut v: Vec<(f64, u64)> = truth
        .arrivals
        .iter()
        .filter(|((id, s), _)| s == stream && emitter(&truth.emissions[id].emitter))
        .map(|((id, _), (t, _))| (*t, *id))
        .collect();
    v.sort_by(|a, b| a.0.total_cmp(&b.0));
    v
}

/// Matches decoded times to truth arrival times: the constant offset (pulse rise and
/// receiver group delay) is the median nearest difference, then each decoded time is
/// matched to the truth arrival within `tolerance` of it. Returns the offset and, for
/// each decoded time, its truth emission.
fn match_times(decoded: &[f64], truth: &[(f64, u64)], tolerance: f64) -> (f64, Vec<Option<u64>>) {
    let nearest = |t: f64| {
        let k = truth.partition_point(|(a, _)| *a < t);
        [k.checked_sub(1), Some(k)]
            .into_iter()
            .flatten()
            .filter(|&i| i < truth.len())
            .min_by(|&a, &b| (truth[a].0 - t).abs().total_cmp(&(truth[b].0 - t).abs()))
    };
    let mut diffs: Vec<f64> = decoded
        .iter()
        .filter_map(|&t| nearest(t).map(|i| t - truth[i].0))
        .filter(|d| d.abs() < 2e-6)
        .collect();
    diffs.sort_by(f64::total_cmp);
    let offset = diffs[diffs.len() / 2];
    // One to one: a truth arrival claimed by several decoded times keeps the closest.
    let candidate: Vec<Option<(usize, f64)>> = decoded
        .iter()
        .map(|&t| {
            nearest(t - offset)
                .map(|i| (i, (truth[i].0 + offset - t).abs()))
                .filter(|&(_, e)| e <= tolerance)
        })
        .collect();
    let mut best: BTreeMap<usize, (f64, usize)> = BTreeMap::new();
    for (k, c) in candidate.iter().enumerate() {
        if let Some((i, e)) = *c {
            let slot = best.entry(i).or_insert((e, k));
            if e < slot.0 {
                *slot = (e, k);
            }
        }
    }
    let matched = candidate
        .iter()
        .enumerate()
        .map(|(k, c)| c.and_then(|(i, _)| (best[&i].1 == k).then_some(truth[i].1)))
        .collect();
    (offset, matched)
}

/// Interrogations (P1 and P3 on the sum channel; the control channel's P2 is a
/// separate one-pulse emission) arriving on `stream`.
fn interrogations_on(truth: &Truth, stream: &str) -> Vec<(f64, u64)> {
    let mut v = arrivals_on(truth, stream, |e| e.starts_with("ssr_"));
    v.retain(|(_, id)| truth.emissions[id].pulse_count == 2);
    v
}

fn stream(run: &Run, name: &str) -> String {
    format!("{}.{name}", run.knowledge.receivers[0].name)
}

/// Decoded replies and interrogations matched to truth emissions.
struct Matched {
    /// Per decoded reply: its truth reply emission.
    replies: Vec<Option<u64>>,
    /// Truth interrogation → decoded interrogation index.
    interrogations: BTreeMap<u64, usize>,
    reply_offset_s: f64,
    interrogation_offset_s: f64,
    /// Decoded interrogations matching no truth interrogation (one to one).
    unmatched_interrogations: usize,
}

fn matched(run: &Run, truth: &Truth) -> Matched {
    let d = &run.report.decoded;
    let replies_truth = arrivals_on(truth, &stream(run, "downlink"), |e| e.ends_with("_xpdr"));
    let ints_truth = interrogations_on(truth, &stream(run, "uplink"));
    let f1: Vec<f64> = d.replies.iter().map(|r| r.f1_s).collect();
    let p1: Vec<f64> = d.interrogations.iter().map(|i| i.p1_s).collect();
    let (reply_offset_s, replies) = match_times(&f1, &replies_truth, 0.15e-6);
    let (interrogation_offset_s, ints) = match_times(&p1, &ints_truth, 0.15e-6);
    let unmatched_interrogations = ints.iter().filter(|m| m.is_none()).count();
    let interrogations = ints
        .iter()
        .enumerate()
        .filter_map(|(k, m)| m.map(|id| (id, k)))
        .collect();
    Matched {
        replies,
        interrogations,
        reply_offset_s,
        interrogation_offset_s,
        unmatched_interrogations,
    }
}

// ---- tests ----

/// Decoded squawks, SPI and Mode C altitudes match truth, reply by reply.
fn check_decoding(run: &Run, label: &str, min_fraction: f64, min_precision: f64) {
    let truth = truth(run);
    let m = matched(run, &truth);
    let d = &run.report.decoded;
    let truth_replies = arrivals_on(&truth, &stream(run, "downlink"), |e| e.ends_with("_xpdr"));
    let truth_ints = interrogations_on(&truth, &stream(run, "uplink"));
    // Group delay plus half the rise: the same receiver chain on both channels.
    assert!(m.reply_offset_s.abs() < 1e-6 && m.interrogation_offset_s.abs() < 1e-6);
    let (mut clean, mut wrong, mut decoded_ok) = (0, 0, BTreeMap::<u64, bool>::new());
    for (r, id) in d.replies.iter().zip(&m.replies) {
        let Some(id) = id else { continue };
        if r.decoded.garbled || r.decoded.x_pulse {
            continue;
        }
        clean += 1;
        let e = &truth.emissions[id];
        let (squawk, _, _) = AIRCRAFT.iter().find(|a| a.2 == e.emitter).unwrap();
        let trigger = e.trigger.unwrap();
        let ok = match truth.mode(trigger) {
            InterrogationMode::A => {
                r.decoded.code.squawk() == *squawk && r.decoded.spi == (e.emitter == "ac1_xpdr")
            }
            InterrogationMode::C => {
                let pa = e.pressure_altitude_ft.unwrap();
                let expected = (pa / 100.0).round() as i32 * 100;
                gillham::altitude_ft(r.decoded.code) == Some(expected)
            }
            other => panic!("{other:?}"),
        };
        if !ok {
            wrong += 1;
            eprintln!(
                "{label}: reply {id} from {} decoded as {:?}",
                e.emitter, r.decoded
            );
        }
        decoded_ok.insert(*id, ok);
    }
    // Interrogation modes.
    let mut mode_wrong = 0;
    for (id, k) in &m.interrogations {
        if truth.mode(*id) != d.interrogations[*k].mode {
            mode_wrong += 1;
        }
    }
    let fraction = decoded_ok.len() as f64 / truth_replies.len() as f64;
    let int_fraction = m.interrogations.len() as f64 / truth_ints.len() as f64;
    let int_precision = m.interrogations.len() as f64 / d.interrogations.len() as f64;
    let clean_decoded = d
        .replies
        .iter()
        .filter(|r| !r.decoded.garbled && !r.decoded.x_pulse)
        .count();
    eprintln!(
        "{label}: {} truth replies, {} decoded ({} clean, {wrong} wrong, {:.1} % of truth decoded clean); \
         {} truth interrogations, {} decoded ({:.1} % of truth, {} unmatched: precision {:.1} %, {mode_wrong} wrong mode); \
         {clean_decoded} clean replies decoded, {} matching no truth reply; offsets {:.1} / {:.1} ns",
        truth_replies.len(),
        d.replies.len(),
        clean,
        100.0 * fraction,
        truth_ints.len(),
        d.interrogations.len(),
        100.0 * int_fraction,
        m.unmatched_interrogations,
        100.0 * int_precision,
        clean_decoded - clean,
        m.reply_offset_s * 1e9,
        m.interrogation_offset_s * 1e9
    );
    assert_eq!(wrong, 0, "{label}: wrongly decoded replies");
    assert_eq!(
        mode_wrong, 0,
        "{label}: wrongly decoded interrogation modes"
    );
    assert!(fraction >= min_fraction, "{label}: {fraction}");
    // Four interrogators share the uplink: about 5 % of interrogations overlap another's
    // pulses at the receiver (1360 per second, ~30 µs each) and are lost.
    assert!(int_fraction >= 0.9, "{label}: {int_fraction}");
    // Precision: decoded interrogations that are real. Without noise the detector sees
    // the SSRs' weak back-lobe pulses, and two of them 8 or 21 µs apart from different
    // SSRs pass for an interrogation, so the noiseless floor is lower.
    assert!(
        int_precision >= min_precision,
        "{label}: precision {int_precision}"
    );
    // Every clean decoded reply is a real one.
    assert_eq!(
        clean_decoded, clean,
        "{label}: clean replies matching no truth reply"
    );
    // Every aircraft's identity and altitude appear.
    for (squawk, _, _) in AIRCRAFT {
        assert!(
            d.replies
                .iter()
                .any(|r| !r.decoded.garbled && r.decoded.code.squawk() == squawk),
            "{label}: {squawk}"
        );
    }
}

#[test]
fn decoded_squawks_spi_and_altitudes_match_truth() {
    check_decoding(base(), "base", 0.95, 0.95);
    check_decoding(noiseless(), "noiseless", 0.97, 0.75);
    check_decoding(seeded(), "seeded", 0.95, 0.95);
}

/// The transponder delay measured from the IQ, P3 → F1 at the receiver minus the truth
/// bistatic excess delay: `d = Δ − (τ_SA + τ_AR − τ_SR)`.
fn reply_delays(run: &Run) -> Vec<f64> {
    let truth = truth(run);
    let m = matched(run, &truth);
    let d = &run.report.decoded;
    let (up, down) = (stream(run, "uplink"), stream(run, "downlink"));
    let mut out = Vec::new();
    for (r, id) in d.replies.iter().zip(&m.replies) {
        let Some(id) = id else { continue };
        if r.decoded.garbled || r.decoded.x_pulse {
            continue;
        }
        let e = &truth.emissions[id];
        let trig = e.trigger.unwrap();
        let Some(&k) = m.interrogations.get(&trig) else {
            continue;
        };
        let delta = r.f1_s - d.interrogations[k].p3_s;
        let tau_sa = truth.receptions[&(trig, e.emitter.clone())];
        let tau_ar = truth.arrivals[&(*id, down.clone())].1;
        let tau_sr = truth.arrivals[&(trig, up.clone())].1;
        out.push(delta - (tau_sa + tau_ar - tau_sr));
    }
    out
}

fn mean_std(v: &[f64]) -> (f64, f64) {
    let n = v.len() as f64;
    let mean = v.iter().sum::<f64>() / n;
    let var = v.iter().map(|x| (x - mean) * (x - mean)).sum::<f64>() / (n - 1.0);
    (mean, var.sqrt())
}

#[test]
fn reply_delay_statistics_match_the_transponder_model() {
    // Model (contracts §17): F1 at P3's half-amplitude arrival + 3.0 µs + U(±jitter).
    // Noiseless, no jitter: every delay within the decoder's edge error (two edges of
    // ≤ 5 ns each at 10 MS/s, measured in tests/tools/tests/detection.rs).
    let d = reply_delays(noiseless());
    let (mean, std) = mean_std(&d);
    let worst = d.iter().map(|x| (x - 3e-6).abs()).fold(0.0, f64::max);
    eprintln!(
        "noiseless: {} delays, mean {:.2} ns − 3 µs, std {:.2} ns, worst {:.2} ns",
        d.len(),
        (mean - 3e-6) * 1e9,
        std * 1e9,
        worst * 1e9
    );
    assert!(d.len() > 100);
    assert!(worst <= 10e-9, "{worst}");

    // 50 ns jitter: σ = 50/√3 = 28.9 ns, plus the decoder's TOA noise at ≥ 30 dB SNR
    // (a few ns: σ_toa ≈ ½ sample / SNR ≈ 1.6 ns per edge), so σ in [25, 35] ns; the
    // mean within 3σ/√N plus the 4 ns edge bias of 3 µs; every value within the jitter
    // bound plus 20 ns.
    let d = reply_delays(base());
    let (mean, std) = mean_std(&d);
    let worst = d.iter().map(|x| (x - 3e-6).abs()).fold(0.0, f64::max);
    let n = d.len() as f64;
    eprintln!(
        "base: {} delays, mean {:.2} ns − 3 µs, std {:.2} ns, worst {:.2} ns",
        d.len(),
        (mean - 3e-6) * 1e9,
        std * 1e9,
        worst * 1e9
    );
    assert!(d.len() > 100);
    assert!(
        (mean - 3e-6).abs() <= 3.0 * 30e-9 / n.sqrt() + 4e-9,
        "{mean}"
    );
    assert!((25e-9..=35e-9).contains(&std), "{std}");
    assert!(worst <= 70e-9, "{worst}");
    // Uniform, not Gaussian: no value beyond the bound plus noise, and the spread fills
    // it (both tails within 10 ns of ±50 ns).
    let lo = d.iter().copied().fold(f64::INFINITY, f64::min) - 3e-6;
    let hi = d.iter().copied().fold(f64::NEG_INFINITY, f64::max) - 3e-6;
    assert!(lo < -40e-9 && hi > 40e-9, "{lo} {hi}");
}

/// A truth burst: the replies of one transponder to one interrogator in one beam dwell.
#[derive(Debug)]
struct Burst {
    interrogator: String,
    squawk: &'static str,
    platform: &'static str,
    first_s: f64,
    last_s: f64,
    replies: usize,
    /// The Mode C level the burst's replies report: the median of the truth platform
    /// pressure altitude at each reply, rounded to 100 ft.
    pressure_altitude_ft: i32,
}

fn truth_bursts(run: &Run, truth: &Truth) -> Vec<Burst> {
    let down = stream(run, "downlink");
    let mut by: BTreeMap<(String, String), Vec<(f64, i32)>> = BTreeMap::new();
    for ((id, s), (t, _)) in &truth.arrivals {
        let e = &truth.emissions[id];
        if *s != down || !e.emitter.ends_with("_xpdr") {
            continue;
        }
        let ssr = truth.emissions[&e.trigger.unwrap()].emitter.clone();
        let level = (e.pressure_altitude_ft.unwrap() / 100.0).round() as i32 * 100;
        by.entry((ssr, e.emitter.clone()))
            .or_default()
            .push((*t, level));
    }
    let mut out = Vec::new();
    for ((ssr, xpdr), mut ts) in by {
        ts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (squawk, platform, _) = AIRCRAFT.iter().find(|a| a.2 == xpdr).copied().unwrap();
        let mut start = 0;
        for k in 1..=ts.len() {
            if k == ts.len() || ts[k].0 - ts[k - 1].0 > 0.5 {
                let mut levels: Vec<i32> = ts[start..k].iter().map(|x| x.1).collect();
                levels.sort_unstable();
                out.push(Burst {
                    interrogator: ssr.clone(),
                    squawk,
                    platform,
                    first_s: ts[start].0,
                    last_s: ts[k - 1].0,
                    replies: k - start,
                    pressure_altitude_ft: levels[levels.len() / 2],
                });
                start = k;
            }
        }
    }
    out
}

/// Scores a run's fixes against truth: each fix is matched to the truth burst of the
/// same interrogator and identity whose replies it spans; its error is compared with
/// its own declared budget.
fn score(run: &Run, label: &str) -> Vec<(f64, f64, f64, f64)> {
    let truth = truth(run);
    let bursts = truth_bursts(run, &truth);
    let r = &run.report;
    let expected: Vec<&Burst> = bursts
        .iter()
        .filter(|b| b.replies >= Assumptions::default().min_replies)
        .collect();
    let mut used = vec![false; expected.len()];
    let mut errors = Vec::new();
    let mut spurious = 0;
    for f in &r.fixes {
        let hit = expected.iter().position(|b| {
            b.interrogator == f.interrogator
                && Some(b.squawk) == f.squawk.as_deref()
                && f.reply_times_s[0] >= b.first_s - 1e-3
                && f.reply_times_s[f.replies - 1] <= b.last_s + 1e-3
        });
        let Some(k) = hit else {
            spurious += 1;
            eprintln!("{label}: spurious fix {f:?}");
            continue;
        };
        assert!(!used[k], "{label}: two fixes for {:?}", expected[k]);
        used[k] = true;
        let b = expected[k];
        // The decoded Mode C level is exactly the one the burst reported: a one-level
        // (100 ft ≈ 30 m) error would hide inside the vertical gate.
        assert_eq!(
            f.pressure_altitude_ft, b.pressure_altitude_ft,
            "{label}: altitude of {f:?}"
        );
        let t = truth.position(b.platform, f.time_s);
        let axes = enu_axes(f.position);
        let d = f.ecef.minus(t);
        let (e, n, u) = (d.dot(axes[0]), d.dot(axes[1]), d.dot(axes[2]));
        let horizontal = (e * e + n * n).sqrt();
        // Along and across the beam from the interrogator (horizontal).
        let ssr = run
            .knowledge
            .interrogators
            .iter()
            .find(|i| i.name == f.interrogator)
            .unwrap();
        let s = to_ecef(ssr.position);
        let beam = t.minus(s);
        let (be, bn) = (beam.dot(axes[0]), beam.dot(axes[1]));
        let range = (be * be + bn * bn).sqrt();
        let along = (e * be + n * bn) / range;
        let across = (n * be - e * bn) / range;
        {
            // Diagnostic: scan azimuth minus the aircraft's bearing at the first and last
            // answered interrogations of the truth burst.
            let down = stream(run, "downlink");
            let mut trig: Vec<f64> = truth
                .arrivals
                .keys()
                .filter(|(_, st)| *st == down)
                .map(|(id, _)| &truth.emissions[id])
                .filter(|e| {
                    AIRCRAFT.iter().any(|a| a.0 == b.squawk && a.2 == e.emitter)
                        && truth.emissions[&e.trigger.unwrap()].emitter == b.interrogator
                })
                .map(|e| truth.emissions[&e.trigger.unwrap()].time_s)
                .filter(|t| *t > b.first_s - 0.1 && *t < b.last_s + 0.1)
                .collect();
            trig.sort_by(f64::total_cmp);
            let off = |t: f64| {
                let p = truth.position(b.platform, t);
                let g = to_geo(s);
                let en = to_enu(g, p.minus(s));
                let brg = libm::atan2(en[0], en[1]).to_degrees();
                let mut d = ssr.azimuth_deg_at(t) - brg;
                while d > 180.0 {
                    d -= 360.0;
                }
                while d < -180.0 {
                    d += 360.0;
                }
                d
            };
            eprintln!(
                "{label}: scan − bearing at first {:7.3}° last {:7.3}° (mid {:7.3}°), est θ − bearing(mid) {:7.3}°",
                off(trig[0]),
                off(trig[trig.len() - 1]),
                0.5 * (off(trig[0]) + off(trig[trig.len() - 1])),
                {
                    let tm = 0.5 * (trig[0] + trig[trig.len() - 1]);
                    let mut d = f.azimuth_deg - (ssr.azimuth_deg_at(tm) - off(tm));
                    while d > 180.0 {
                        d -= 360.0;
                    }
                    while d < -180.0 {
                        d += 360.0;
                    }
                    d
                }
            );
        }
        eprintln!(
            "{label}: along {along:7.1} m  across {across:7.1} m = {:6.3}° at {:5.1} km",
            (across / range).to_degrees(),
            range / 1e3
        );
        eprintln!(
            "{label}: {:6} {} n {:2}/{:2}  error E {:7.1} N {:7.1} U {:6.1} m  |h| {:6.1} m  σh {:6.1} σv {:5.1} bias {:4.1}/{:4.1} m",
            f.interrogator,
            b.squawk,
            f.replies,
            b.replies,
            e,
            n,
            u,
            horizontal,
            f.sigma_horizontal_m,
            f.sigma_vertical_m,
            f.bias_horizontal_m,
            f.bias_vertical_m
        );
        errors.push((
            horizontal,
            u.abs(),
            f.sigma_horizontal_m,
            f.sigma_vertical_m,
        ));
        // Per-fix acceptance: 4σ (a 1-in-3000 event for a Gaussian 2-D error) plus the
        // bias bound.
        assert!(
            horizontal <= 4.0 * f.sigma_horizontal_m + f.bias_horizontal_m,
            "{label}: horizontal error {horizontal} for {f:?}"
        );
        assert!(
            u.abs() <= 4.0 * f.sigma_vertical_m + f.bias_vertical_m,
            "{label}: vertical error {u} for {f:?}"
        );
    }
    let missed: Vec<&&Burst> = expected
        .iter()
        .zip(&used)
        .filter(|(_, u)| !**u)
        .map(|(b, _)| b)
        .collect();
    eprintln!(
        "{label}: {} truth bursts (≥ {} replies), {} fixes, {} missed {:?}, {spurious} spurious; \
         {} rejected {:?}, {} fragments, {} ambiguous replies, {} unassociated",
        expected.len(),
        Assumptions::default().min_replies,
        r.fixes.len(),
        missed.len(),
        missed,
        r.rejected.len(),
        r.rejected,
        r.fragments,
        r.ambiguous_replies,
        r.unassociated_replies
    );
    assert_eq!(spurious, 0, "{label}");
    assert!(missed.is_empty(), "{label}: missed {missed:?}");
    // Aggregate: the RMS of the normalized horizontal error is about 1 if the budget is
    // honest (≤ 1.5 allows for the conservative jitter and edge terms), and the budget
    // is not vacuous (≥ 0.1).
    let nrms = (errors
        .iter()
        .map(|e| (e.0 / e.2) * (e.0 / e.2))
        .sum::<f64>()
        / errors.len() as f64)
        .sqrt();
    eprintln!("{label}: normalized horizontal RMS {nrms:.3}");
    assert!((0.1..=1.5).contains(&nrms), "{label}: {nrms}");
    errors
}

#[test]
fn noiseless_geolocation_meets_the_error_budget() {
    let e = score(noiseless(), "noiseless");
    assert_eq!(e.len(), 12);
}

#[test]
fn seeded_geolocation_meets_the_error_budget() {
    // Thermal noise, 50 ns reply jitter; then another seed with a 5 m survey error.
    assert_eq!(score(base(), "base").len(), 12);
    let run = seeded();
    // The knowledge file states the survey σ (the offsets: the next test).
    for i in &run.knowledge.interrogators {
        assert_eq!(i.survey_sigma_m, 5.0);
    }
    assert_eq!(score(run, "seeded").len(), 12);
}

/// Impaired-clock geolocation (prompt 13's cases, run in prompt 15). Both channels
/// share the oscillator, so the reply delays the estimator measures move by at most
/// y·delay (sub-ps) and every fix still meets its budget. The LO coupling puts the
/// uplink and downlink about 0.4 kHz off centre, which the decoder tolerates. The
/// labels follow the oscillator: every decoded reply time is later than in the ideal
/// noiseless run by the timestamp offset minus the sampling offset, 3 µs − 40 ns, to
/// within the GPSDO's residual time error.
#[test]
fn impaired_receiver_clock_geolocation_meets_the_budget_with_shifted_labels() {
    let run = impaired();
    assert_eq!(score(run, "impaired").len(), 12);
    let ideal = noiseless();
    let mut shifts = Vec::new();
    for f in &run.report.fixes {
        let g = ideal
            .report
            .fixes
            .iter()
            .find(|g| g.interrogator == f.interrogator && g.squawk == f.squawk)
            .expect("the same fix in the ideal run");
        for (a, b) in f.reply_times_s.iter().zip(&g.reply_times_s) {
            shifts.push(a - b);
        }
    }
    let worst = shifts
        .iter()
        .map(|d| (d - 2.96e-6).abs())
        .fold(0.0, f64::max);
    eprintln!(
        "impaired: {} reply times, worst label error {worst:.2e} s",
        shifts.len()
    );
    assert!(!shifts.is_empty());
    assert!(worst < 30e-9, "{worst}");
}

#[test]
fn held_out_seed_meets_the_frozen_error_budget() {
    // Seed 21: different SLS draws, jitters, stagger jitter and noise from the runs the
    // budget was looked at with; same thresholds.
    assert_eq!(score(heldout(), "heldout").len(), 12);
}

#[test]
fn reference_run_is_deterministic_replays_and_keeps_truth_out_of_consumer_files() {
    let run = base();
    // Goldens shared with the CLI test (crates/iqsim-cli/tests/cli.rs), which runs the
    // same example through `sim run --offline`: two runs, identical sample and truth
    // hashes.
    assert_golden(
        "runtime/reference_truth",
        &fs::read(run.dir.join("run/truth.json")).unwrap(),
    );
    for o in &run.manifest.outputs {
        assert_golden(
            &format!("runtime/reference_{}", o.stream_id.replace('.', "_")),
            &fs::read(run.dir.join(&o.path)).unwrap(),
        );
    }
    // Exports are in the manifest; the knowledge file is consumer-visible, truth tables
    // are not.
    let names: Vec<&str> = run
        .manifest
        .exports
        .iter()
        .map(|e| e.name.as_str())
        .collect();
    for t in [
        "admissions",
        "arrivals",
        "causal_links",
        "emissions",
        "entity_states",
        "platform_states",
        "pulses",
        "receptions",
    ] {
        let e = run
            .manifest
            .exports
            .iter()
            .find(|e| e.name == format!("truth.{t}"))
            .unwrap_or_else(|| panic!("{t} not in {names:?}"));
        assert!(!e.consumer_visible && e.format == "parquet", "{e:?}");
        assert!(e.path.starts_with("run/"), "{e:?}");
    }
    let k = run
        .manifest
        .exports
        .iter()
        .find(|e| e.format == "json")
        .unwrap();
    assert!(
        k.consumer_visible && k.path.starts_with("consumer/"),
        "{k:?}"
    );
    // No truth in the consumer view: the SigMF metadata and the knowledge file name no
    // aircraft, transponder, squawk or causal field.
    let mut consumer_text = String::new();
    for entry in fs::read_dir(run.dir.join("consumer/recording")).unwrap() {
        let p = entry.unwrap().path();
        if p.extension().is_some_and(|x| x == "sigmf-meta") {
            consumer_text += &fs::read_to_string(p).unwrap();
        }
    }
    consumer_text += &fs::read_to_string(run.dir.join("consumer/knowledge.json")).unwrap();
    for word in [
        "ac1", "ac2", "ac3", "xpdr", "4521", "6543", "squawk", "emission", "truth", "caus",
        "trigger",
    ] {
        assert!(
            !consumer_text.contains(word),
            "consumer files mention {word:?}"
        );
    }
    let meta: Value = serde_json::from_str(
        &fs::read_to_string(run.dir.join("consumer/recording/rx.downlink.sigmf-meta")).unwrap(),
    )
    .unwrap();
    // The scenario's name (author text) is in no consumer file.
    assert_eq!(meta["global"]["core:description"], "rx.downlink");
    assert!(!consumer_text.contains("reference_modeac"));
    assert!(meta["annotations"].as_array().is_none_or(|a| a.is_empty()));
    // Replay re-renders and compares every output and export.
    replay(
        &run.dir.join("run/manifest.json"),
        RunOptions::with_threads(2),
    )
    .unwrap();
}

#[test]
fn survey_error_moves_the_published_positions_by_about_sigma() {
    let truth_pos = |run: &Run| -> BTreeMap<String, V3> {
        let e = table(run, "emissions");
        let mut out = BTreeMap::new();
        let (em, x, y, z) = (
            strs(&e, "emitter"),
            opt_f64s(&e, "tx_x_m"),
            opt_f64s(&e, "tx_y_m"),
            opt_f64s(&e, "tx_z_m"),
        );
        for i in 0..em.len() {
            if em[i].starts_with("ssr_") {
                out.entry(em[i].clone()).or_insert(V3([
                    x[i].unwrap(),
                    y[i].unwrap(),
                    z[i].unwrap(),
                ]));
            }
        }
        out
    };
    // Exact survey: knowledge positions are the phase centres (to the JSON rounding).
    let run = base();
    let tp = truth_pos(run);
    for i in &run.knowledge.interrogators {
        let d = to_ecef(i.position).minus(tp[&i.name]).norm();
        assert!(d < 0.01, "{} {d}", i.name);
        assert_eq!(i.survey_sigma_m, 0.0);
    }
    // σ = 5 m: every offset nonzero, none beyond 5σ·√3.
    let run = seeded();
    let tp = truth_pos(run);
    let mut sum2 = 0.0;
    for i in &run.knowledge.interrogators {
        let d = to_ecef(i.position).minus(tp[&i.name]).norm();
        eprintln!("survey offset {}: {d:.2} m", i.name);
        assert!(d > 0.01 && d < 5.0 * 5.0 * 3f64.sqrt(), "{} {d}", i.name);
        sum2 += d * d;
    }
    // E|d|² = 3σ² per interrogator; four of them: a loose check of the scale.
    let rms = (sum2 / 4.0).sqrt();
    assert!((1.0..=20.0).contains(&rms), "{rms}");
}
