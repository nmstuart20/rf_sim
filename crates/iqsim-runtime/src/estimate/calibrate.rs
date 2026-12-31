//! Measures a machine profile (`sim bench --profile`, contracts §34): short built-in
//! scenarios run through the real pipeline, and each stage's time is divided by the work the
//! survey counts in the same scenario. The processor's rates are measured with every thread
//! busy, since that is when they matter.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use iqsim_render::device::{DeviceKind, RenderDevice};
use serde_json::Value;

use super::StreamFacts;
use super::profile::{GpuRates, HostRates, PROFILE_SCHEMA, Profile, ProfileGpu};
use crate::offline::{RunBackend, RunOptions, prepare_run};
use crate::partition::{FinalizePolicy, PartitionPolicy};

/// The broadcast ephemerides of the calibration's satellites, those of
/// `examples/gnss_static.toml`.
const NAVIGATION: &[u8] = include_bytes!("../../../../examples/gnss/brdc1800_24n_subset.24n");

const PLATFORMS: &str = r#"
[[platforms]]
name = "site"
position = { lat = 40.0, lon = -105.25, alt = "1650 m HAE" }
[[platforms]]
name = "far"
position = { lat = 40.05, lon = -105.2, alt = "1700 m HAE" }
[platforms.trajectory]
kind = "maneuvers"
heading = "70 deg"
speed = "200 kt"
[[platforms.trajectory.maneuvers]]
kind = "straight"
duration = "5 s"
"#;

const CW: &str = r#"
[[emitters]]
name = "a"
platform = "far"
frequency = "1090.25 MHz"
power = "30 dBm"
behavior = "always_on"
waveform = "cw"
[[emitters]]
name = "b"
platform = "far"
frequency = "1089.5 MHz"
power = "20 dBm"
behavior = "always_on"
waveform = "cw"
"#;

const TONES: &str = r#"
[[emitters]]
name = "tones"
platform = "far"
frequency = "1090.5 MHz"
power = "30 dBm"
behavior = "always_on"
waveform = "multitone"
multitone = { sample_rate = "2 MS/s", period_samples = 20, bins = [-7, 7] }
"#;

/// A receiver channel at `rate` MS/s with extra receiver and channel lines.
fn channel(center: &str, rate: u32, receiver: &str, extra: &str) -> String {
    let bandwidth = f64::from(rate) * 0.75;
    format!(
        r#"
[[receivers]]
name = "rx"
platform = "site"
{receiver}
[[receivers.channels]]
name = "ch"
center_frequency = "{center}"
sample_rate = "{rate} MS/s"
bandwidth = "{bandwidth} MHz"
adc = {{ full_scale = "-10 dBm", bits = 16 }}
sinks = ["rec"]
{extra}
"#
    )
}

/// Interrogators and transponders in one place, so that pulses fill the blocks.
fn pulses() -> String {
    use std::fmt::Write as _;
    let mut out = String::from(
        r#"
[[antennas]]
name = "sum"
kind = "ssr"
beamwidth = "2.4 deg"
control_fill = "-20 dB"
channel = "sum"
[[antennas]]
name = "control"
kind = "ssr"
beamwidth = "2.4 deg"
control_fill = "-20 dB"
channel = "control"
[[platforms]]
name = "radar"
position = { lat = 40.05, lon = -105.2, alt = "1700 m HAE" }
mounts = [{ name = "lva", antenna = "sum", orientation = { pitch = "90 deg" } }]
"#,
    );
    for i in 0..4 {
        let _ = write!(
            out,
            r#"
[[emitters]]
name = "ssr{i}"
platform = "radar"
mount = "lva"
frequency = "1030 MHz"
power = "60 dBm"
behavior = "ssr_interrogator"
waveform = "mode_ac_interrogation"
[emitters.ssr_interrogator]
control_antenna = "control"
interlace = ["A", "C"]
scan_period = "4.8 s"
prf = "{} Hz"
jitter = "5 us"
[[emitters]]
name = "xpdr{i}"
platform = "far{i}"
frequency = "1090 MHz"
power = "54 dBm"
behavior = "mode_ac_transponder"
waveform = "mode_ac_reply"
[emitters.mode_ac_transponder]
squawk = "432{i}"
[[platforms]]
name = "far{i}"
position = {{ lat = 40.1, lon = -105.{i}, alt = "{} m HAE" }}
[platforms.trajectory]
kind = "maneuvers"
heading = "70 deg"
speed = "250 kt"
[[platforms.trajectory.maneuvers]]
kind = "straight"
duration = "5 s"
"#,
            400 + 37 * i,
            5000 + 100 * i
        );
    }
    out
}

fn scenario(blocks: u32, body: &[&str]) -> String {
    format!(
        r#"schema_version = 1
epoch = 2024-06-28T12:25:37Z
seed = 34
run_mode = "offline"
[metadata]
name = "calibration"
[render]
duration = "{blocks} ms"
block = "1 ms"
[[sinks]]
name = "rec"
kind = "sigmf"
{}"#,
        body.concat()
    )
}

/// What one short run took, per block, in nanoseconds, and what it did.
struct Trial {
    facts: StreamFacts,
    /// Work per block of satellites and of every other link.
    satellites: Work,
    others: Work,
    /// The reflected rays of those.
    reflected: Work,
    samples: f64,
    fits: f64,
    stage1: f64,
    arena: f64,
    lists: f64,
    render: f64,
    receiver: f64,
    ordered: f64,
    behavior: f64,
    delivery: f64,
}

#[derive(Default)]
struct Work {
    solves: f64,
    posts: f64,
    searched: f64,
    smooth: f64,
    taps: f64,
    points: f64,
    chip_sums: f64,
    paths: f64,
    cw: f64,
    sampled: f64,
    chip_groups: f64,
    pulses: f64,
    pulse_samples: f64,
}

/// Runs `text` on `options` and measures it without its start.
fn trial(dir: &Path, text: &str, options: RunOptions) -> Result<Trial, String> {
    let file = dir.join("scenario.toml");
    let out = dir.join("out");
    std::fs::write(&file, text).map_err(|e| e.to_string())?;
    let fail = |e: crate::offline::RunError| format!("calibration: {e}");
    let run = prepare_run(&file, options, false).map_err(fail)?;
    let survey = run.survey(Duration::from_secs(5)).map_err(fail)?;
    run.record(&out, None).map_err(fail)?;
    let telemetry = std::fs::read(out.join("run/telemetry.json")).map_err(|e| e.to_string())?;
    let _ = std::fs::remove_dir_all(&out);
    let telemetry: Value = serde_json::from_slice(&telemetry).map_err(|e| e.to_string())?;
    let blocks = telemetry["blocks"].as_array().ok_or("no telemetry")?;
    let blocks = &blocks[blocks.len() / 4..];
    let mean = |f: &dyn Fn(&Value) -> &Value| {
        blocks.iter().filter_map(|b| f(b).as_f64()).sum::<f64>() / blocks.len() as f64
    };
    let (mut satellites, mut others) = (Work::default(), Work::default());
    let mut reflected = Work::default();
    // The same blocks as the times: the first ones survey the ground more often.
    let work = &survey.work[survey.work.len() / 4..];
    for (l, link) in work.iter().flatten().flat_map(|s| s.iter().enumerate()) {
        for (ray, w) in link.iter().enumerate() {
            let to = match (survey.satellites[l], ray) {
                (true, _) => &mut satellites,
                (false, 0) => &mut others,
                (false, _) => &mut reflected,
            };
            let n = |x: u64| x as f64 / work.len() as f64;
            to.solves += n(w.solves);
            to.posts += n(w.posts);
            to.searched += n(w.searched);
            to.smooth += n(w.smooth);
            to.taps += n(w.taps);
            to.points += n(w.points + w.chip_points);
            to.chip_sums += n(w.chip_sums);
            to.paths += n(w.paths);
            to.cw += n(w.cw);
            to.sampled += n(w.sampled + w.chips);
            to.chip_groups += n(w.chip_groups);
            to.pulses += n(w.pulses);
            to.pulse_samples += n(w.pulse_samples);
        }
    }
    let facts = survey.streams.into_iter().next().ok_or("no stream")?;
    let stage = |name: &'static str| mean(&|b| &b["geometry_stages"][name]);
    Ok(Trial {
        satellites,
        others,
        reflected,
        samples: facts.rate_sps * survey.block_s,
        fits: stage("fits_ns"),
        stage1: stage("stage1_ns"),
        arena: stage("arena_ns"),
        lists: stage("other_ns"),
        render: mean(&|b| &b["render_ns"]),
        receiver: mean(&|b| &b["receiver_ns"]),
        ordered: mean(&|b| &b["ordered_ns"]),
        behavior: mean(&|b| &b["behavior_ns"]),
        delivery: mean(&|b| &b["delivery_ns"]),
        facts,
    })
}

/// `time / units`, at least 0.
fn per(time: f64, units: f64) -> f64 {
    if units > 0.0 {
        (time / units).max(0.0)
    } else {
        0.0
    }
}

/// A call's fixed cost and its cost per sample, from a short and a long block.
fn line(short: (f64, f64), long: (f64, f64)) -> (f64, f64) {
    let slope = per(long.1 - short.1, long.0 - short.0);
    ((short.1 - slope * short.0).max(0.0), slope)
}

/// The scenarios, by what they exercise.
struct Texts {
    plain: String,
    small: String,
    noise: String,
    lo: String,
    decimated: String,
    tones: String,
    pulses: String,
    chips: String,
    /// The same over a smooth Earth that can hide a satellite.
    smooth: String,
    /// Terrain without reflection over a short and a long path, with a search that finds no
    /// reflection, and with a reflection found.
    terrain: [String; 4],
}

impl Texts {
    fn new() -> Self {
        let quiet = "thermal_noise = false";
        let l = "1090 MHz";
        let cw = |rate, receiver: &str, extra: &str| {
            scenario(400, &[PLATFORMS, CW, &channel(l, rate, receiver, extra)])
        };
        let satellites = |blocks, propagation: &str| {
            let ch = channel("1575.42 MHz", 4, "", quiet).replace("-10 dBm", "-100 dBm");
            let gnss = "[gnss]\nnavigation = { path = \"navigation.24n\" }\n";
            scenario(blocks, &[propagation, gnss, PLATFORMS, &ch])
        };
        let clock = "clock = { offset = \"50 ns\", frequency_error_ppm = 0.2, random_walk_per_sqrt_s = 1e-10 }\nlo = { coupling = \"oscillator\" }";
        Self {
            plain: cw(20, "", quiet),
            small: cw(2, "", quiet),
            noise: cw(20, "", ""),
            lo: cw(20, clock, quiet),
            decimated: cw(20, "", "thermal_noise = false\ndecimation = { factor = 4 }"),
            tones: scenario(200, &[PLATFORMS, TONES, &channel(l, 10, "", quiet)]),
            pulses: scenario(
                400,
                &[
                    PLATFORMS,
                    &pulses(),
                    &channel(l, 20, "", quiet),
                    // Interrogations are pulses too.
                    &channel("1030 MHz", 20, "", quiet).replace("\"rx\"", "\"rx2\""),
                ],
            ),
            chips: satellites(200, ""),
            smooth: satellites(50, "[propagation]\n"),
            terrain: [
                (0.1, ""),
                (0.4, ""),
                (0.4, "reflection = {}\n"),
                (0.05, "reflection = {}\n"),
            ]
            .map(|(north, reflection)| {
                let terrain = "[terrain]\npath = \"terrain\"\n[propagation]\n";
                let far = PLATFORMS.replace("40.05", &format!("{}", 40.0 + north));
                let ch = channel(l, 2, "", quiet);
                scenario(200, &[terrain, reflection, &far, CW, &ch])
            }),
        }
    }
}

fn host_rates(dir: &Path, t: &Texts, threads: usize) -> Result<HostRates, String> {
    let run = |text: &str| trial(dir, text, RunOptions::with_threads(threads));
    let plain = run(&t.plain)?;
    let noise = run(&t.noise)?;
    let lo = run(&t.lo)?;
    let decimated = run(&t.decimated)?;
    let tones = run(&t.tones)?;
    let pulses = run(&t.pulses)?;
    let chips = run(&t.chips)?;
    let [near, far, searched, found] = &t.terrain;
    let (near, far) = (run(near)?, run(far)?);
    let (searched, found) = (run(searched)?, run(found)?);
    let mut r = HostRates {
        solve: per(
            pulses.fits + plain.fits,
            pulses.others.solves + plain.others.solves,
        ),
        satellite_solve: per(chips.fits, chips.satellites.solves),
        chip_sum: per(chips.stage1, chips.satellites.chip_sums),
        tap: per(tones.stage1, tones.others.taps),
        point: per(chips.arena, chips.satellites.points),
        path: per(chips.lists, chips.satellites.paths),
        cw_sample: per(plain.render, plain.others.cw),
        sampled_sample: per(chips.render, chips.satellites.sampled),
        pulse_sample: per(pulses.render, pulses.others.pulse_samples),
        receiver_sample: per(plain.receiver, plain.samples),
        ordered_sample: per(plain.ordered, plain.samples),
        behavior_pulse: per(pulses.behavior, pulses.others.pulses),
        sink_byte: per(plain.delivery, plain.samples * plain.facts.sink_bytes),
        ..HostRates::default()
    };
    r.noise_tap = per(
        noise.receiver - plain.receiver,
        noise.samples * noise.facts.noise_taps as f64,
    );
    r.lo_sample = per(lo.receiver - plain.receiver, lo.samples);
    if let Some((m, taps)) = decimated.facts.decimation {
        r.decimation_tap = per(
            decimated.ordered - plain.ordered,
            decimated.samples / m as f64 * taps as f64,
        );
    }
    r.pulse = per(
        pulses.lists - pulses.others.paths * r.path,
        pulses.others.pulses,
    );
    let smooth = run(&t.smooth)?;
    r.smooth_post = per(
        smooth.fits - smooth.satellites.solves * r.satellite_solve,
        smooth.satellites.smooth,
    );
    // Two distances, so that the fixed cost of a survey does not count as posts.
    r.ground_post = line((near.others.posts, near.fits), (far.others.posts, far.fits)).1;
    // The search comes on top of the same path without one.
    let bounces = |t: &Trial| t.reflected.solves * r.solve + t.reflected.posts * r.ground_post;
    let searched_post = per(
        searched.fits - far.fits - bounces(&searched),
        searched.reflected.searched,
    );
    let ray = &found.reflected;
    let direct = found.others.solves * r.solve + found.others.posts * r.ground_post;
    r.reflected_solve = per(
        found.fits - direct - bounces(&found) - ray.searched * searched_post,
        ray.solves,
    );
    r.searched_post = searched_post;
    Ok(r)
}

fn gpu_rates(
    dir: &Path,
    t: &Texts,
    device: &Arc<dyn RenderDevice>,
    (upload_byte, download_byte): (f64, f64),
) -> Result<GpuRates, String> {
    // One worker, so that no call waits for another.
    let run = |text: &str| {
        let mut options = RunOptions::with_threads(1);
        options.backend = Some(RunBackend {
            devices: vec![Arc::clone(device)],
            name: device.desc().kind.name().into(),
            device: None,
            fallback: None,
            partition: PartitionPolicy::Auto,
            finalize: FinalizePolicy::Owner,
        });
        trial(dir, text, options)
    };
    let small = run(&t.small)?;
    let noise = run(&t.noise)?;
    let tones = run(&t.tones)?;
    let pulses = run(&t.pulses)?;
    let chips = run(&t.chips)?;
    let (render_call, cw_sample) = line(
        (small.others.cw, small.render),
        (noise.others.cw, noise.render),
    );
    let (receiver_call, receiver_sample) = line(
        (small.samples, small.receiver),
        (noise.samples, noise.receiver),
    );
    let (ordered_call, ordered_sample) = line(
        (small.samples, small.ordered),
        (noise.samples, noise.ordered),
    );
    Ok(GpuRates {
        render_call,
        cw_sample,
        sampled_sample: per(tones.render - render_call, tones.others.sampled),
        pulse_sample: per(pulses.render - render_call, pulses.others.pulse_samples),
        chip_group: per(chips.render - render_call, chips.satellites.chip_groups),
        receiver_call,
        receiver_sample,
        ordered_call,
        ordered_sample,
        upload_byte,
        download_byte,
    })
}

struct Scratch(PathBuf);

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Measures this machine with `threads` workers and `devices`, one device after the other.
/// `copies` gives each device's host-to-device and device-to-host rates, bytes per second.
pub fn measure(
    devices: &[Arc<dyn RenderDevice>],
    copies: &dyn Fn(&str) -> Option<(f64, f64)>,
    threads: usize,
) -> Result<Profile, String> {
    let name = format!("iqsim-calibration-{}", std::process::id());
    let dir = Scratch(std::env::temp_dir().join(name));
    let io = |e: std::io::Error| format!("calibration: {}: {e}", dir.0.display());
    std::fs::create_dir(&dir.0).map_err(io)?;
    std::fs::write(dir.0.join("navigation.24n"), NAVIGATION).map_err(io)?;
    std::fs::create_dir(dir.0.join("terrain")).map_err(io)?;
    // About 100 m between posts over hills.
    let spec = iqsim_terrain::synth::GeoTiffSpec::geographic(
        301,
        601,
        -105.4,
        40.5,
        0.001,
        0.001,
        iqsim_terrain::synth::RasterType::Point,
    );
    let hills =
        |lat: f64, lon: f64| 1500.0 + 60.0 * libm::sin(200.0 * lat) * libm::cos(150.0 * lon);
    std::fs::write(
        dir.0.join("terrain/map.tif"),
        iqsim_terrain::synth::geotiff_bytes(&spec, hills),
    )
    .map_err(io)?;
    let texts = Texts::new();
    let ns = host_rates(&dir.0, &texts, threads)?;
    let mut gpus = Vec::new();
    for device in devices.iter().filter(|d| d.desc().kind == DeviceKind::Gpu) {
        let desc = device.desc();
        let byte = copies(&desc.id).map_or((0.15, 0.15), |(up, down)| (1e9 / up, 1e9 / down));
        gpus.push(ProfileGpu {
            id: desc.id.clone(),
            name: desc.name.clone(),
            memory_bytes: desc.memory_bytes.unwrap_or(0),
            ns: gpu_rates(&dir.0, &texts, device, byte)?,
        });
    }
    Ok(Profile {
        schema: PROFILE_SCHEMA.into(),
        cores: std::thread::available_parallelism().map_or(1, std::num::NonZero::get),
        threads,
        ns,
        gpus,
    })
}
