//! Lists the pulses detected in a recording: `--example pulses -- <data> <from s> <to s>`.
use iqsim_testtools::pulses::{DetectorConfig, detect, estimate_noise};
use iqsim_testtools::sigmf::read_recording;

fn main() -> Result<(), String> {
    let a: Vec<String> = std::env::args().collect();
    let r = read_recording(std::path::Path::new(&a[1]))?;
    let (from, to): (f64, f64) = (a[2].parse().unwrap(), a[3].parse().unwrap());
    println!("noise σ {:e}", estimate_noise(&r.samples).sigma);
    for p in detect(&r.samples, r.sample_rate_hz, &DetectorConfig::default()) {
        if p.lead_s >= from && p.lead_s < to {
            println!(
                "{:12.3} µs  w {:6.1} ns  a {:9.2e}  snr {:5.1} {}",
                p.lead_s * 1e6,
                p.width_s() * 1e9,
                p.amplitude,
                p.snr_db,
                if p.overlapped { "ovl" } else { "" }
            );
        }
    }
    Ok(())
}
