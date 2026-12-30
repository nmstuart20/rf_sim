//! Lint advisories (contracts §21): checks on a valid scenario that find what is
//! probably not meant, rather than what cannot run. All are warnings except a
//! real-time resource overload, which is an error (contracts §8).
//!
//! - **Unattached antennas:** an `[[antennas]]` entry that no mount, interrogator
//!   control antenna or array element names; a mount the scenario declares that no
//!   emitter, receiver or antenna port uses (template mounts are exempt: a template
//!   may offer more mounts than a scenario needs).
//! - **No mount:** an emitter, receiver or antenna port without `mount` radiates or
//!   receives isotropically at its platform's reference point.
//! - **Overlapping channels:** two channels of one receiver whose passbands
//!   (centre ± bandwidth/2) overlap render and record the overlap twice.
//! - **Plausibility:** values outside the ranges of [`PLAUSIBILITY`].
//! - **Budget:** [`crate::budget::diagnostics`].

use std::collections::BTreeSet;
use std::ops::Range;

use crate::budget;
use crate::diagnostic::Diagnostic;
use crate::model::{RunMode, Scenario};

/// One plausibility range: what is checked, the range and where it comes from.
pub struct Plausibility {
    /// What is checked.
    pub what: &'static str,
    /// Lowest plausible value.
    pub min: f64,
    /// Highest plausible value.
    pub max: f64,
    /// Unit of `min` and `max`.
    pub unit: &'static str,
    /// Where the range comes from.
    pub basis: &'static str,
}

/// The plausibility table (contracts §21). Values outside a range are warnings.
pub const PLAUSIBILITY: [Plausibility; 7] = [
    Plausibility {
        what: "Mode A/C transponder power",
        min: 48.5,
        max: 57.0,
        unit: "dBm",
        basis: "ICAO Annex 10 Vol IV: 18.5 to 27 dBW (70 to 500 W) peak at the antenna end",
    },
    Plausibility {
        what: "Mode A/C transponder MTL",
        min: -77.0,
        max: -71.0,
        unit: "dBm",
        basis: "ICAO Annex 10 Vol IV: −74 ± 3 dBm",
    },
    Plausibility {
        what: "SSR interrogator power",
        min: 50.0,
        max: 67.0,
        unit: "dBm",
        basis: "SSR transmitters deliver about 0.1 to 5 kW peak",
    },
    Plausibility {
        what: "SSR interrogator PRF",
        min: 50.0,
        max: 500.0,
        unit: "Hz",
        basis: "SSR interrogation rates are typically 100 to 450 Hz",
    },
    Plausibility {
        what: "emitter power",
        min: -150.0,
        max: 90.0,
        unit: "dBm",
        basis: "above 1 MW peak, or so weak it is far below any receiver's thermal noise",
    },
    Plausibility {
        what: "front-end noise figure",
        min: 0.3,
        max: 30.0,
        unit: "dB",
        basis: "receiver front ends lie between about 0.3 dB (cooled or best LNAs) and 30 dB",
    },
    Plausibility {
        what: "front-end gain",
        min: -30.0,
        max: 100.0,
        unit: "dB",
        basis: "a single front end rarely exceeds 100 dB of gain",
    },
];

fn plausible(
    out: &mut Vec<Diagnostic>,
    index: usize,
    span: Range<usize>,
    owner: &str,
    value: f64,
    fix: &str,
) {
    let p = &PLAUSIBILITY[index];
    // NaN never passes lint; −∞ dBm is a power of 0 W, implausible like any other.
    if !value.is_nan() && (value < p.min || value > p.max) {
        let shown = if value.is_infinite() {
            format!("{}∞", if value < 0.0 { "−" } else { "" })
        } else {
            format!("{value:.1}")
        };
        out.push(
            Diagnostic::warning(
                span,
                format!(
                    "{owner}: {} of {shown} {} is implausible ({}: {} to {} {})",
                    p.what, p.unit, p.basis, p.min, p.max, p.unit
                ),
            )
            .with_help(format!(
                "{fix}; if the value is deliberate (a test case, an unusual system), keep it and ignore this warning"
            )),
        );
    }
}

/// Every advisory diagnostic of a valid scenario, in source order. `scenario_len`
/// is the length of the scenario file: spans below it are the scenario's own (the
/// rest come from library files). `realtime` selects the budget's pacing.
pub fn advise(scenario: &Scenario, scenario_len: usize, realtime: bool) -> Vec<Diagnostic> {
    advise_with_budget(scenario, scenario_len, &budget::budget(scenario, realtime))
}

/// Advisories using an aggregate budget that includes planned device traffic.
pub fn advise_with_budget(
    scenario: &Scenario,
    scenario_len: usize,
    aggregate: &budget::Budget,
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    attachments(scenario, scenario_len, &mut out);
    overlaps(scenario, &mut out);
    plausibility(scenario, &mut out);
    if let Some(k) = scenario
        .atmosphere
        .as_ref()
        .and_then(|a| a.get_ref().broadcast.as_ref())
        .map(|b| &b.klobuchar)
        && k.alpha
            .get_ref()
            .iter()
            .chain(k.beta.get_ref())
            .all(|x| *x == 0.)
    {
        out.push(
            Diagnostic::warning(
                k.alpha.span(),
                "GNSS-SDR substitutes its own defaults for all-zero broadcast Klobuchar coefficients",
            )
            .with_help("supply nonzero broadcast coefficients to test a specific receiver correction"),
        );
    }
    out.extend(budget::diagnostics(aggregate, scenario));
    out.sort_by_key(|d| {
        d.span
            .as_ref()
            .map_or((usize::MAX, 0), |s| (s.start, s.end))
    });
    out
}

/// Whether `scenario`'s own `run_mode` is real time.
pub fn is_realtime(scenario: &Scenario) -> bool {
    scenario.run_mode == RunMode::Realtime
}

fn attachments(s: &Scenario, scenario_len: usize, out: &mut Vec<Diagnostic>) {
    // Antennas named anywhere.
    let mut named: BTreeSet<&str> = BTreeSet::new();
    for p in &s.platforms {
        for m in &p.mounts {
            named.insert(m.antenna.as_str());
        }
    }
    for e in &s.emitters {
        if let Some(i) = &e.ssr_interrogator {
            named.insert(i.control_antenna.as_str());
        }
    }
    for a in &s.antennas {
        if let Some(el) = &a.element {
            named.insert(el.as_str());
        }
    }
    for a in &s.antennas {
        if !named.contains(a.name.as_str()) {
            out.push(
                Diagnostic::warning(
                    a.name.span(),
                    format!(
                        "antenna \"{}\" is not attached: no mount, control antenna or array element names it",
                        a.name.as_str()
                    ),
                )
                .with_help(format!(
                    "mount it on a platform (mounts = [{{ name = \"<mount>\", antenna = \"{}\" }}]) and point an emitter, receiver or antenna port at that mount, or remove it",
                    a.name.as_str()
                )),
            );
        }
    }
    // Mounts used by emitters, receivers and antenna ports, per platform.
    let mut used: BTreeSet<(&str, &str)> = BTreeSet::new();
    let attached = s
        .emitters
        .iter()
        .map(|e| (&e.platform, &e.mount))
        .chain(s.receivers.iter().map(|r| (&r.platform, &r.mount)))
        .chain(s.antenna_ports.iter().map(|a| (&a.platform, &a.mount)));
    for (platform, mount) in attached {
        if let Some(m) = mount {
            used.insert((platform.as_str(), m.as_str()));
        }
    }
    for p in &s.platforms {
        for m in &p.mounts {
            if m.name.span().start < scenario_len
                && !used.contains(&(p.name.as_str(), m.name.as_str()))
            {
                out.push(
                    Diagnostic::warning(
                        m.name.span(),
                        format!(
                            "mount \"{}\" of platform \"{}\" is not used: no emitter, receiver or antenna port sets mount = \"{}\" on this platform",
                            m.name.as_str(),
                            p.name.as_str(),
                            m.name.as_str()
                        ),
                    )
                    .with_help("set `mount` on the emitter, receiver or antenna port that should use it, or remove the mount"),
                );
            }
        }
    }
    // Emitters, receivers and antenna ports without a mount.
    let mounts_of = |platform: &str| -> Option<Vec<&str>> {
        s.platforms
            .iter()
            .find(|p| p.name.as_str() == platform)
            .map(|p| p.mounts.iter().map(|m| m.name.as_str()).collect())
    };
    let mut unmounted = |what: &str, verb: &str, name: &crate::Ident, platform: &crate::Ident| {
        let Some(mounts) = mounts_of(platform.as_str()) else {
            return; // validation reports the unknown platform
        };
        let (message, help) = if mounts.is_empty() {
            (
                format!(
                    "{what} \"{}\" is on platform \"{}\", which has no mounts: it {verb} isotropically at the platform's reference point",
                    name.as_str(),
                    platform.as_str()
                ),
                format!(
                    "give platform \"{}\" a mount, mounts = [{{ name = \"<mount>\", antenna = \"<antenna>\", lever_arm = {{ … }} }}], and set mount = \"<mount>\" here, for an antenna pattern and a phase centre\nif isotropic at the reference point is intended, say so: a mount with antenna = \"isotropic\" and no lever_arm renders the same and silences this warning",
                    platform.as_str()
                ),
            )
        } else {
            (
                format!(
                    "{what} \"{}\" sets no `mount`, so it {verb} isotropically at the reference point of platform \"{}\", not through one of its mounts",
                    name.as_str(),
                    platform.as_str()
                ),
                format!(
                    "set mount = one of {} (the platform's mounts)",
                    mounts
                        .iter()
                        .map(|m| format!("\"{m}\""))
                        .collect::<Vec<_>>()
                        .join(", ")
                ),
            )
        };
        out.push(Diagnostic::warning(name.span(), message).with_help(help));
    };
    for e in &s.emitters {
        // An interrogator without a mount is already an error.
        if e.mount.is_none() && e.ssr_interrogator.is_none() {
            unmounted("emitter", "radiates", &e.name, &e.platform);
        }
    }
    for r in &s.receivers {
        if r.mount.is_none() {
            unmounted("receiver", "receives", &r.name, &r.platform);
        }
    }
    for a in &s.antenna_ports {
        if a.mount.is_none() {
            unmounted("antenna port", "receives", &a.name, &a.platform);
        }
    }
}

/// The passband of a channel as doubled µHz: (2·fc − bw, 2·fc + bw).
fn band2(fc: i64, bw: i64) -> (i128, i128) {
    let (fc, bw) = (i128::from(fc), i128::from(bw));
    (2 * fc - bw, 2 * fc + bw)
}

/// Doubled µHz as MHz (a frequency or a width).
fn mhz(doubled_uhz: i128) -> String {
    format!("{:.3} MHz", doubled_uhz as f64 / 2e12)
}

fn overlaps(s: &Scenario, out: &mut Vec<Diagnostic>) {
    for r in &s.receivers {
        for (j, b) in r.channels.iter().enumerate() {
            for a in &r.channels[..j] {
                let (alo, ahi) = band2(
                    a.center_frequency.get_ref().as_micro_hz(),
                    a.bandwidth.get_ref().as_micro_hz(),
                );
                let (blo, bhi) = band2(
                    b.center_frequency.get_ref().as_micro_hz(),
                    b.bandwidth.get_ref().as_micro_hz(),
                );
                let overlap = ahi.min(bhi) - alo.max(blo);
                if overlap > 0 {
                    out.push(
                        Diagnostic::warning(
                            b.name.span(),
                            format!(
                                "channel \"{}\" ({} to {}) of receiver \"{}\" overlaps channel \"{}\" ({} to {}) by {}: an emitter in the overlap is rendered and recorded twice",
                                b.name.as_str(),
                                mhz(blo),
                                mhz(bhi),
                                r.name.as_str(),
                                a.name.as_str(),
                                mhz(alo),
                                mhz(ahi),
                                mhz(overlap),
                            ),
                        )
                        .with_note(a.name.span(), format!("channel \"{}\" is defined here", a.name.as_str()))
                        .with_help(format!(
                            "if each channel should see its own band, move a center_frequency by at least {} or narrow a bandwidth; a wideband channel beside narrow ones is fine, and then this warning can be ignored",
                            mhz(overlap)
                        )),
                    );
                }
            }
        }
    }
}

fn plausibility(s: &Scenario, out: &mut Vec<Diagnostic>) {
    for e in &s.emitters {
        let owner = format!("emitter \"{}\"", e.name.as_str());
        let dbm = e.power.get_ref().dbm();
        let behavior = e.behavior.as_str();
        if behavior == "mode_ac_transponder" {
            plausible(
                out,
                0,
                e.power.span(),
                &owner,
                dbm,
                "set `power` to the transponder's peak output, for example \"54 dBm\" (250 W)",
            );
            if let Some(m) = e.mode_ac_transponder.as_ref().and_then(|x| x.mtl.as_ref()) {
                plausible(
                    out,
                    1,
                    m.span(),
                    &owner,
                    m.get_ref().dbm(),
                    "set `mtl` near \"-74 dBm\"",
                );
            }
        } else if behavior == "ssr_interrogator" {
            plausible(
                out,
                2,
                e.power.span(),
                &owner,
                dbm,
                "set `power` to the interrogator's peak output, for example \"60 dBm\" (1 kW)",
            );
            if let Some(i) = &e.ssr_interrogator {
                plausible(
                    out,
                    3,
                    i.prf.span(),
                    &owner,
                    i.prf.get_ref().as_hz_f64(),
                    "set `prf` to the site's interrogation rate",
                );
            }
        } else {
            plausible(
                out,
                4,
                e.power.span(),
                &owner,
                dbm,
                "check the power and its unit (W, mW, dBm, dBW)",
            );
        }
    }
    for r in &s.receivers {
        for c in &r.channels {
            let Some(f) = &c.front_end else { continue };
            let owner = format!(
                "channel \"{}\" of receiver \"{}\"",
                c.name.as_str(),
                r.name.as_str()
            );
            if let Some(nf) = &f.noise_figure {
                plausible(
                    out,
                    5,
                    nf.span(),
                    &owner,
                    nf.get_ref().db(),
                    "set front_end.noise_figure to the receiver's measured noise figure",
                );
            }
            plausible(
                out,
                6,
                f.gain.span(),
                &owner,
                f.gain.get_ref().db(),
                "set front_end.gain to the receiver's gain ahead of the ADC",
            );
        }
    }
}
