//! Decode a single conducted 1090 MHz SigMF capture with the independent decoder.
#![forbid(unsafe_code)]

use iqsim_testtools::{modeac, pulses, sigmf};

fn main() -> Result<(), String> {
    let path = std::env::args_os()
        .nth(1)
        .ok_or("expected a .sigmf-data file")?;
    let recording = sigmf::read_recording(std::path::Path::new(&path))?;
    let pulses = pulses::detect(
        &recording.samples,
        recording.sample_rate_hz,
        &Default::default(),
    );
    let replies = modeac::find_replies(&pulses, &Default::default());
    if replies.is_empty() {
        return Err("no Mode A/C replies found".into());
    }
    for r in replies {
        println!(
            "{:.9} {} {}",
            r.f1_lead_s,
            r.code.squawk(),
            if r.garbled { "garbled" } else { "clean" }
        );
    }
    Ok(())
}
