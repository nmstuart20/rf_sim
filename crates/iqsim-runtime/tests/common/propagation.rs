//! Generated propagation scenes shared by the CPU and CUDA integration tests.
use iqsim_terrain::synth::{GeoTiffSpec, RasterType, geotiff_bytes};
use std::{
    fs,
    path::PathBuf,
    sync::atomic::{AtomicUsize, Ordering},
};

static NEXT_CASE: AtomicUsize = AtomicUsize::new(0);

pub(crate) struct Case(pub(crate) PathBuf);
impl Drop for Case {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}
impl Case {
    pub(crate) fn new(
        name: &str,
        cols: usize,
        rows: usize,
        dx: f64,
        dy: f64,
        height: impl Fn(f64, f64) -> f64,
    ) -> Self {
        let seq = NEXT_CASE.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "iqsim-propagation-{name}-{}-{seq}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir(&dir).unwrap();
        fs::create_dir(dir.join("terrain")).unwrap();
        let spec = GeoTiffSpec::geographic(
            cols,
            rows,
            -0.5 * (cols - 1) as f64 * dx,
            (rows - 1) as f64 * dy / 2.,
            dx,
            dy,
            RasterType::Point,
        );
        fs::write(dir.join("terrain/map.tif"), geotiff_bytes(&spec, height)).unwrap();
        // A lossless, high-index dielectric gives deep, finite nulls at grazing incidence.
        let table = r#"{"format":"iqsim-ground/1","rows":[{"frequency":"1090 MHz","epsilon_r":10000,"sigma_s_m":0}]}"#;
        fs::write(dir.join("ground.json"), table).unwrap();
        Self(dir)
    }

    pub(crate) fn scenario(
        &self,
        tx: &str,
        rx: &str,
        duration: &str,
        reflection: bool,
        adc: bool,
    ) -> PathBuf {
        let file = self.0.join("scene.toml");
        let bounce = if reflection {
            r#"[propagation.reflection]
table = { path = "ground.json" }"#
        } else {
            ""
        };
        fs::write(
            &file,
            format!(
                r#"schema_version = 1
epoch = 2026-01-01T00:00:00Z
seed = 23
run_mode = "offline"
[metadata]
name = "propagation"
[render]
duration = "{duration}"
block = "20 ms"
[terrain]
path = "terrain"
[propagation]
{bounce}
[[platforms]]
name = "tx"
{tx}
[[platforms]]
name = "site"
{rx}
[[emitters]]
name = "tone"
platform = "tx"
frequency = "1090 MHz"
power = "30 dBm"
behavior = "always_on"
waveform = "cw"
[[receivers]]
name = "rx"
platform = "site"
[[receivers.channels]]
name = "ch"
center_frequency = "1090 MHz"
sample_rate = "100 kS/s"
bandwidth = "80 kHz"
thermal_noise = false
adc = {{ enabled = {adc}, full_scale = "-20 dBm" }}
sinks = ["rec"]
[[antenna_ports]]
name = "port"
platform = "site"
center_frequency = "1090 MHz"
sample_rate = "100 kS/s"
bandwidth = "80 kHz"
full_scale = "-20 dBm"
sinks = ["port_rec"]
[[sinks]]
name = "rec"
kind = "sigmf"
format = "cf32_le"
[[sinks]]
name = "port_rec"
kind = "sigmf"
format = "cf32_le"
"#
            ),
        )
        .unwrap();
        file
    }
}

pub(crate) fn site(lat: f64, lon: f64, h: f64) -> String {
    format!(r#"position = {{ lat = {lat}, lon = {lon}, alt = "{h:.10} m HAE" }}"#)
}
pub(crate) fn flight(position: String, heading: u32) -> String {
    format!(
        r#"{position}
[platforms.trajectory]
kind = "maneuvers"
heading = "{heading} deg"
speed = "100 m/s"
maneuvers = [{{kind = "straight", duration = "1 s"}}]"#
    )
}

// The narrow strip bounds the bounce in latitude. In the valley the
// eastbound receiver changes which wall supplies the shortest bounce.
pub(crate) fn transition(valley: bool) -> (Case, PathBuf) {
    let (case, tx, rx) = if valley {
        (
            Case::new("valley", 3, 2, 0.001, 0.002, |_, lon| {
                if lon.abs() < 0.0001 { 0. } else { 30. }
            }),
            site(-0.000225, 0., 100.),
            flight(site(0.000225, -0.000027, 100.), 90),
        )
    } else {
        (
            Case::new("strip", 2, 2, 0.002, 0.00002, |_, _| 0.),
            flight(site(-0.000027, -0.00054, 30.), 0),
            site(0., 0.00054, 60.),
        )
    };
    let file = case.scenario(&tx, &rx, "75 ms", true, true);
    (case, file)
}
