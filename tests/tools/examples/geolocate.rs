//! Decodes a run's receiver recordings and geolocates the replies, using only the
//! consumer-visible files: `cargo run -p iqsim-testtools --example geolocate -- <run dir>`.
use std::path::Path;

use iqsim_testtools::bistatic::{Assumptions, estimate};
use iqsim_testtools::knowledge::Knowledge;
use iqsim_testtools::sigmf::read_recording;

fn main() -> Result<(), String> {
    let dir = std::env::args()
        .nth(1)
        .ok_or("usage: geolocate <run dir>")?;
    let consumer = Path::new(&dir).join("consumer");
    let k = Knowledge::read(&consumer.join("knowledge.json"))?;
    let rx = k.receivers.first().ok_or("no receiver")?;
    let find = |mhz: f64| {
        rx.channels
            .iter()
            .find(|c| (c.center_frequency_hz - mhz * 1e6).abs() < 1.0)
            .and_then(|c| c.recordings.first())
            .map(|r| consumer.join(r))
            .ok_or(format!("no {mhz} MHz channel"))
    };
    let up = read_recording(&find(1030.0)?)?;
    let dn = read_recording(&find(1090.0)?)?;
    let report = estimate(&up, &dn, &k, &Assumptions::default())?;
    println!(
        "{} interrogations, {} replies ({} pulses up, {} down); {} fixes, {} rejected, {} fragments, {} ambiguous, {} unassociated",
        report.decoded.interrogations.len(),
        report.decoded.replies.len(),
        report.decoded.uplink_pulses,
        report.decoded.downlink_pulses,
        report.fixes.len(),
        report.rejected.len(),
        report.fragments,
        report.ambiguous_replies,
        report.unassociated_replies
    );
    for f in &report.fixes {
        println!(
            "t {:8.4} s  {:6} squawk {:>4} spi {:5} FL{:03}  lat {:9.5} lon {:9.5} h {:7.1} m  az {:7.2}  L {:9.1} m  n {:2}  σh {:6.1} m σv {:5.1} m",
            f.time_s,
            f.interrogator,
            f.squawk.as_deref().unwrap_or("----"),
            f.spi,
            f.pressure_altitude_ft / 100,
            f.position.lat_deg,
            f.position.lon_deg,
            f.position.h_m,
            f.azimuth_deg,
            f.range_sum_m,
            f.replies,
            f.sigma_horizontal_m,
            f.sigma_vertical_m
        );
    }
    for r in &report.rejected {
        println!(
            "rejected {:?}: {} replies from {:.4} s",
            r.reason, r.replies, r.first_reply_s
        );
    }
    Ok(())
}
