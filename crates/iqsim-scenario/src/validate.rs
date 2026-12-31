//! Semantic checks that the schema alone cannot express.
//!
//! - The format version matches this build.
//! - Entity names (platforms, emitters, receivers, antenna ports, sinks,
//!   resources) are unique across the scenario; mount names within a platform and
//!   channel names within a receiver.
//! - Every reference names an entity of the right type, and a mount reference
//!   names a mount on the referenced platform.
//! - Frequencies that must be positive are. Each channel or antenna-port response has
//!   0 < bandwidth < stopband ≤ complex sample rate (the stopband defaults to the
//!   rate), attenuation 20 to 200 dB and group delay 0 to 1 ms.
//! - Clock and LO `fixed_offset` models have an `offset`, and `ideal` ones do not.
//! - Render duration and block length are positive.
//! - A `world.geoid` path is not empty, and `world.pressure_offset` is within
//!   ±200 hPa.
//! - A `terrain.path` is not empty, `terrain.bounds` has south < north and
//!   west < east, and `terrain.cache_mib` is 1 to 1048576 (contracts §25).
//! - A receiver has at least one channel.
//! - An emitter has an `iq_file` table exactly when `waveform = "iq_file"`; its start
//!   is not negative, its path is not empty, and its source response has
//!   0 < bandwidth < stopband (≤ the stated sample rate) and 20 to 200 dB. Checks that
//!   need the recording itself happen when the scenario is resolved.
//!
//! - Behaviors (contracts §16.4 and §29) constrain the waveform and settings. A `pulse` table is present exactly when
//!   `waveform = "pulse"` (width positive, rise 0 to width, fall not negative), a
//!   `periodic` table exactly when `behavior = "periodic"` (interval positive, start
//!   not negative) and a `responder` table exactly when `behavior = "responder"` (its
//!   source names another pulsed emitter, delay not negative). `consumer_knowledge.survey_error`
//!   from 0 m to 10 km. `truth.state_interval`
//!   is positive. A behavior or waveform that is a library path (containing `/` or
//!   `.`) is not checked here; resolution rejects it until library items exist.
//! - Mode A/C (contracts §17): `ssr_interrogator` takes `mode_ac_interrogation` and
//!   needs its table and a mount; its `control_antenna` exists, `prf` is positive and
//!   the shortest interval (1/prf + most negative stagger − jitter) is at least
//!   23.8 µs; scan period positive, start and jitter not negative.
//!   `mode_ac_transponder` takes `mode_ac_reply` and needs its table: a four-digit
//!   octal squawk, interrogators that are `ssr_interrogator` emitters, reply delay
//!   2.5–3.5 µs, reply jitter 0–50 ns, dead time 0–125 µs, suppression 25–45 µs,
//!   frequency ± carrier spread within 1090 ± 3 MHz, ident durations 15–30 s. Edges
//!   are 0 to 1 µs with rise + fall at most twice the half-amplitude pulse duration
//!   (1.6 µs for interrogations, 0.9 µs for replies). A responder may answer any
//!   pulsed emitter.
//!
//! - A platform trajectory has the fields its kind needs and no others, each maneuver
//!   has one rate and one end condition, limits are positive, and track points are in
//!   strictly increasing time order (contracts §11.4, §13). Plans that need geometry
//!   (a waypoint inside the turn circle, an unreachable altitude) are checked when the
//!   scenario is resolved.
//!
//! Library references beyond the built-in antennas, waveforms and behaviors are not
//! resolved yet.

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;

use iqsim_units::{Frequency, SampleRate};
use toml::Spanned;

use crate::diagnostic::Diagnostic;

/// Largest |world.pressure_offset|, Pa (`iqsim_geo::atmosphere::MAX_PRESSURE_OFFSET_PA`).
const MAX_PRESSURE_OFFSET_PA: f64 = 20_000.0;
use crate::ident::Ident;
use crate::model::{
    AirframeSpec, AntennaKind, AntennaSpec, BodyVector, ClockModel, ClockModelSpec,
    DEFAULT_PULSE_EDGE_PS, LoModel, LoModelSpec, MAX_PULSE_EDGE_PS, ManeuverKind, ManeuverSpec,
    ModeAcTransponderSpec, Platform, ResponseDetail, SCENARIO_SCHEMA_VERSION, Scenario,
    SsrInterrogatorSpec, Trajectory, TrajectoryKind,
};

/// Behaviors that emit scheduled pulses.
const PULSED_BEHAVIORS: [&str; 4] = [
    "periodic",
    "responder",
    "ssr_interrogator",
    "mode_ac_transponder",
];

/// Longest Mode A/C pulse edge, ps (1 µs; `iqsim_waveform::mode_ac::Edges::check`).
const MODE_AC_MAX_EDGE_PS: i64 = 1_000_000;

/// The lowest interrogator PRF lint accepts, µHz (0.1 Hz: a 10 s PRI).
pub const MODE_AC_MIN_PRF_UHZ: i64 = 100_000;

/// Shortest SSR interval, ps: one Mode C interrogation with the longest edges
/// (`iqsim_waveform::mode_ac::MAX_INTERROGATION_SPAN_PS`, 23.8 µs).
pub const MODE_AC_MIN_PRI_PS: i64 = 23_800_000;

/// The built-in antenna name: isotropic and polarization-agnostic.
pub const BUILTIN_ISOTROPIC: &str = "isotropic";

/// Largest lever-arm or airframe coordinate magnitude, metres.
const MAX_BODY_EXTENT_M: f64 = 1000.0;

/// Diagnostics of an airframe file (contracts §15.5).
pub(crate) fn airframe_file(a: &AirframeSpec) -> Vec<Diagnostic> {
    let mut v = Validator::default();
    if let Some(p) = &a.path {
        v.error(
            p.span(),
            "an airframe file cannot name another file (`path`)".to_owned(),
        );
    }
    v.airframe_body(a, 0..0, "the airframe file");
    v.diagnostics
}

/// Every problem found, in source order.
pub fn validate(scenario: &Scenario) -> Vec<Diagnostic> {
    let mut v = Validator::default();
    v.run(scenario);
    v.diagnostics.sort_by_key(|d| {
        d.span
            .as_ref()
            .map_or((usize::MAX, 0), |s| (s.start, s.end))
    });
    v.diagnostics
}

#[derive(Default)]
struct Validator {
    diagnostics: Vec<Diagnostic>,
}

/// Names declared in one namespace, with their kind and where they were defined.
#[derive(Default)]
struct Names<'a> {
    defined: BTreeMap<&'a str, (&'static str, Range<usize>)>,
}

impl<'a> Names<'a> {
    fn declare(&mut self, v: &mut Validator, name: &'a Ident, kind: &'static str, scope: &str) {
        if let Some((first_kind, first)) = self.defined.get(name.as_str()) {
            v.diagnostics.push(
                Diagnostic::new(
                    name.span(),
                    format!("duplicate name \"{}\"{scope}", name.as_str()),
                )
                .with_note(
                    first.clone(),
                    format!(
                        "\"{}\" is first defined here, as {}",
                        name.as_str(),
                        with_article(first_kind)
                    ),
                )
                .with_help(if scope.is_empty() {
                    "rename one of them: platforms, emitters, receivers, antenna ports, sinks, resources and radios share one namespace".to_owned()
                } else {
                    "rename one of them".to_owned()
                }),
            );
        } else {
            self.defined.insert(name.as_str(), (kind, name.span()));
        }
    }

    fn kind_of(&self, name: &str) -> Option<&'static str> {
        self.defined.get(name).map(|(kind, _)| *kind)
    }

    /// `help` text for a reference that should name a `kind`: the declared names
    /// of that kind, or how to declare one.
    fn candidates(&self, kind: &str) -> String {
        let names: Vec<String> = self
            .defined
            .iter()
            .filter(|(_, (k, _))| *k == kind)
            .map(|(n, _)| format!("\"{n}\""))
            .collect();
        if names.is_empty() {
            format!("the scenario declares no {kind}; declare one or remove the reference")
        } else {
            format!("name one of the declared {kind}s: {}", names.join(", "))
        }
    }
}

/// "a platform", "an emitter".
fn with_article(kind: &str) -> String {
    let article = if kind.starts_with(['a', 'e', 'i', 'o', 'u']) {
        "an"
    } else {
        "a"
    };
    format!("{article} {kind}")
}

impl Validator {
    fn error(&mut self, span: Range<usize>, message: String) {
        self.diagnostics.push(Diagnostic::new(span, message));
    }

    /// Checks that `reference` names an entity of `kind`.
    fn reference(&mut self, names: &Names<'_>, reference: &Ident, kind: &'static str, user: &str) {
        let message = match names.kind_of(reference.as_str()) {
            Some(found) if found == kind => return,
            Some(found) => format!(
                "{user} refers to \"{}\", which is {}, not {}",
                reference.as_str(),
                with_article(found),
                with_article(kind)
            ),
            None => format!("{user} refers to unknown {kind} \"{}\"", reference.as_str()),
        };
        self.diagnostics
            .push(Diagnostic::new(reference.span(), message).with_help(names.candidates(kind)));
    }

    /// [`Self::reference`], returning whether the reference is valid.
    fn reference_ok(
        &mut self,
        names: &Names<'_>,
        reference: &Ident,
        kind: &'static str,
        user: &str,
    ) -> bool {
        self.reference(names, reference, kind, user);
        names.kind_of(reference.as_str()) == Some(kind)
    }

    fn positive(&mut self, value: &Spanned<Frequency>, what: &str) {
        if !value.get_ref().is_positive() {
            self.error(value.span(), format!("{what} must be positive"));
        }
    }

    /// 0 < bandwidth < stopband ≤ complex sample rate, compared exactly
    /// (`width_µHz · den` against `10⁶ · num`), plus the attenuation and delay ranges.
    fn response(
        &mut self,
        bandwidth: &Spanned<Frequency>,
        rate: &Spanned<SampleRate>,
        detail: &ResponseDetail,
        owner: &str,
    ) {
        self.positive(bandwidth, "the bandwidth");
        let rate = rate.get_ref().get();
        let scaled = |f: Frequency| i128::from(f.as_micro_hz()) * i128::from(rate.den());
        let rate_uhz = 1_000_000 * i128::from(rate.num());
        let shown = iqsim_units::SampleRate::new(rate);
        if scaled(*bandwidth.get_ref()) > rate_uhz {
            self.error(
                bandwidth.span(),
                format!(
                    "{owner}: bandwidth {} exceeds the complex sample rate {shown}",
                    bandwidth.get_ref()
                ),
            );
            return;
        }
        match &detail.stopband {
            Some(stop) => {
                if scaled(*stop.get_ref()) > rate_uhz {
                    self.error(
                        stop.span(),
                        format!(
                            "{owner}: stopband {} exceeds the complex sample rate {shown}",
                            stop.get_ref()
                        ),
                    );
                } else if stop.get_ref() <= bandwidth.get_ref() {
                    self.error(
                        stop.span(),
                        format!(
                            "{owner}: stopband {} must be wider than the bandwidth {}",
                            stop.get_ref(),
                            bandwidth.get_ref()
                        ),
                    );
                }
            }
            None => {
                if scaled(*bandwidth.get_ref()) == rate_uhz {
                    self.error(
                        bandwidth.span(),
                        format!(
                            "{owner}: bandwidth {} leaves no transition band below the \
                             default stopband (the sample rate {shown}); narrow it or set \
                             response.stopband",
                            bandwidth.get_ref()
                        ),
                    );
                }
            }
        }
        if let Some(a) = &detail.attenuation
            && !(20.0..=200.0).contains(&a.get_ref().db())
        {
            self.error(
                a.span(),
                format!("{owner}: stopband attenuation must be 20 to 200 dB"),
            );
        }
        if let Some(d) = &detail.group_delay {
            let ps = d.get_ref().get().as_ps();
            if !(0..=1_000_000_000).contains(&ps) {
                self.error(d.span(), format!("{owner}: group delay must be 0 to 1 ms"));
            }
        }
    }

    fn iq_file(&mut self, e: &crate::model::Emitter, user: &str) {
        let wants = e.waveform.as_str() == "iq_file";
        let Some(q) = &e.iq_file else {
            if wants {
                self.error(
                    e.waveform.span(),
                    format!("{user}: waveform \"iq_file\" needs an iq_file table"),
                );
            }
            return;
        };
        if !wants {
            self.error(
                q.path.span(),
                format!(
                    "{user}: an iq_file table needs waveform = \"iq_file\" (it is \"{}\")",
                    e.waveform.as_str()
                ),
            );
        }
        if q.path.get_ref().trim().is_empty() {
            self.error(q.path.span(), format!("{user}: iq_file.path is empty"));
        }
        if let Some(st) = &q.start
            && st.get_ref().get().as_ps() < 0
        {
            self.error(
                st.span(),
                format!("{user}: iq_file.start cannot be negative"),
            );
        }
        let r = &q.response;
        let width_ok = |v: &mut Self, f: &Spanned<Frequency>, what: &str| {
            v.positive(f, what);
            if let Some(rate) = &q.sample_rate {
                let rate = rate.get_ref().get();
                let scaled = i128::from(f.get_ref().as_micro_hz()) * i128::from(rate.den());
                if scaled > 1_000_000 * i128::from(rate.num()) {
                    v.error(
                        f.span(),
                        format!("{user}: iq_file {what} exceeds the native sample rate"),
                    );
                }
            }
        };
        if let Some(b) = &r.bandwidth {
            width_ok(self, b, "response bandwidth");
        }
        if let Some(st) = &r.stopband {
            width_ok(self, st, "response stopband");
        }
        if let (Some(b), Some(st)) = (&r.bandwidth, &r.stopband)
            && st.get_ref() <= b.get_ref()
        {
            self.error(
                st.span(),
                format!("{user}: iq_file response stopband must be wider than its bandwidth"),
            );
        }
        if let Some(a) = &r.attenuation
            && !(20.0..=200.0).contains(&a.get_ref().db())
        {
            self.error(
                a.span(),
                format!("{user}: iq_file response attenuation must be 20 to 200 dB"),
            );
        }
    }

    /// Behavior, waveform and their tables (module docs). `pulsed` maps each emitter
    /// name to whether its behavior emits pulses.
    fn behavior(
        &mut self,
        e: &crate::model::Emitter,
        behaviors: &BTreeMap<&str, &str>,
        antennas: &BTreeMap<&str, AntennaKind>,
        user: &str,
    ) {
        let behavior = e.behavior.as_str();
        let waveform = e.waveform.as_str();
        let allowed = e.allowed_waveforms();
        if allowed.is_empty() && !behavior.contains(['/', '.']) {
            self.error(e.behavior.span(),format!(
                "{user}: unknown behavior \"{behavior}\" (built in: \"always_on\", \"periodic\", \"responder\", \"ssr_interrogator\", \"mode_ac_transponder\")"
            ));
        }
        if !allowed.is_empty() && !allowed.contains(&waveform) && !waveform.contains(['/', '.']) {
            self.error(
                e.waveform.span(),
                format!(
                    "{user}: behavior \"{behavior}\" takes the waveform {}, not \"{waveform}\"",
                    allowed
                        .iter()
                        .map(|w| format!("\"{w}\""))
                        .collect::<Vec<_>>()
                        .join(" or ")
                ),
            );
        }
        let span = e.name.span();
        let table =
            |v: &mut Self, present: bool, wanted: bool, table: &str, key: &str, value: &str| {
                if present && !wanted {
                    v.error(
                        span.clone(),
                        format!("{user}: a {table} table needs {key} = \"{value}\""),
                    );
                } else if wanted && !present {
                    v.error(
                        span.clone(),
                        format!("{user}: {key} \"{value}\" needs a {table} table"),
                    );
                }
            };
        table(
            self,
            e.pulse.is_some(),
            waveform == "pulse",
            "pulse",
            "waveform",
            "pulse",
        );
        table(
            self,
            e.periodic.is_some(),
            behavior == "periodic",
            "periodic",
            "behavior",
            "periodic",
        );
        table(
            self,
            e.responder.is_some(),
            behavior == "responder",
            "responder",
            "behavior",
            "responder",
        );
        table(
            self,
            e.ssr_interrogator.is_some(),
            behavior == "ssr_interrogator",
            "ssr_interrogator",
            "behavior",
            "ssr_interrogator",
        );
        table(
            self,
            e.mode_ac_transponder.is_some(),
            behavior == "mode_ac_transponder",
            "mode_ac_transponder",
            "behavior",
            "mode_ac_transponder",
        );
        if matches!(waveform, "adsb" | "mode_s_reply") != e.mode_s.is_some() {
            self.error(
                span.clone(),
                format!("{user}: supply mode_s exactly for adsb or mode_s_reply"),
            );
        } else if let Some(m) = &e.mode_s {
            if let Err(msg) = m.address() {
                self.error(span.clone(), format!("{user}: {msg}"));
            }
            if let Some(p) = &e.periodic
                && p.interval.get_ref().get().as_ps() < 120_000_000
            {
                self.error(
                    span.clone(),
                    format!("{user}: space ADS-B emissions by at least 120 us"),
                );
            }
        }
        if let Some(i) = &e.ssr_interrogator {
            self.ssr_interrogator(e, i, antennas, user);
        }
        if let Some(x) = &e.mode_ac_transponder {
            self.mode_ac_transponder(e, x, behaviors, user);
        }
        if let Some(p) = &e.pulse {
            let width = p.width.get_ref().get().as_ps();
            if width <= 0 {
                self.error(
                    p.width.span(),
                    format!("{user}: pulse.width must be positive"),
                );
            }
            // The effective edges, defaults included (review fix: a 20 ns width
            // with the default 50 ns rise passed lint and failed resolution).
            match &p.rise {
                Some(r) => {
                    let rise = r.get_ref().get().as_ps();
                    if rise < 0 || rise > width.max(0) || rise > MAX_PULSE_EDGE_PS {
                        self.error(
                            r.span(),
                            format!("{user}: pulse.rise must be 0 to pulse.width and at most 1 ms"),
                        );
                    }
                }
                None if width > 0 && width < DEFAULT_PULSE_EDGE_PS => self.error(
                    p.width.span(),
                    format!(
                        "{user}: pulse.width is shorter than the default 50 ns rise; give pulse.rise"
                    ),
                ),
                None => {}
            }
            if let Some(f) = &p.fall {
                let fall = f.get_ref().get().as_ps();
                if !(0..=MAX_PULSE_EDGE_PS).contains(&fall) {
                    self.error(f.span(), format!("{user}: pulse.fall must be 0 to 1 ms"));
                }
            }
        }
        if let Some(p) = &e.periodic {
            if p.interval.get_ref().get().as_ps() <= 0 {
                self.error(
                    p.interval.span(),
                    format!("{user}: periodic.interval must be positive"),
                );
            }
            if let Some(st) = &p.start
                && st.get_ref().get().as_ps() < 0
            {
                self.error(
                    st.span(),
                    format!("{user}: periodic.start cannot be negative"),
                );
            }
        }
        if let Some(r) = &e.responder {
            if r.delay.get_ref().get().as_ps() < 0 {
                self.error(
                    r.delay.span(),
                    format!("{user}: responder.delay cannot be negative"),
                );
            }
            let source = r.source.as_str();
            if source == e.name.as_str() {
                self.error(
                    r.source.span(),
                    format!("{user}: a responder cannot answer itself"),
                );
            } else {
                match behaviors.get(source) {
                    None => self.error(
                        r.source.span(),
                        format!("{user}: responder.source \"{source}\" is not an emitter"),
                    ),
                    Some(b) if !PULSED_BEHAVIORS.contains(b) => self.error(
                        r.source.span(),
                        format!(
                            "{user}: responder.source \"{source}\" does not emit pulses (behavior \"periodic\", \"responder\", \"ssr_interrogator\" or \"mode_ac_transponder\")"
                        ),
                    ),
                    Some(_) => {}
                }
            }
        }
    }

    /// Pulse edges of a Mode A/C table: each 0 to 1 µs, and rise + fall at most twice
    /// the half-amplitude pulse duration.
    fn mode_ac_edges(
        &mut self,
        rise: Option<&Spanned<iqsim_units::Duration>>,
        fall: Option<&Spanned<iqsim_units::Duration>>,
        defaults: (i64, i64),
        duration_ps: i64,
        at: Range<usize>,
        user: &str,
    ) {
        let edge =
            |v: &mut Self, d: Option<&Spanned<iqsim_units::Duration>>, def: i64, name: &str| {
                let ps = d.map_or(def, |d| d.get_ref().get().as_ps());
                if !(0..=MODE_AC_MAX_EDGE_PS).contains(&ps) {
                    v.error(
                        d.map_or(at.clone(), Spanned::span),
                        format!("{user}: {name} must be 0 to 1 µs"),
                    );
                }
                ps
            };
        let r = edge(self, rise, defaults.0, "rise");
        let f = edge(self, fall, defaults.1, "fall");
        // i128: an out-of-range edge was reported above but must not overflow here.
        if i128::from(r) + i128::from(f) > 2 * i128::from(duration_ps) {
            self.error(
                at,
                format!(
                    "{user}: rise + fall must be at most {} ns (twice the half-amplitude pulse duration)",
                    2 * duration_ps / 1000
                ),
            );
        }
    }

    /// An `ssr_interrogator` table (contracts §17.3).
    fn ssr_interrogator(
        &mut self,
        e: &crate::model::Emitter,
        i: &SsrInterrogatorSpec,
        antennas: &BTreeMap<&str, AntennaKind>,
        user: &str,
    ) {
        let user = format!("{user}: ssr_interrogator");
        if e.mount.is_none() {
            self.error(
                e.name.span(),
                format!(
                    "{user} needs the emitter's mount (the sum antenna, which turns with the scan)"
                ),
            );
        }
        self.mount_antenna(
            &i.control_antenna,
            antennas,
            &format!("{user}.control_antenna"),
        );
        if let Some(p) = &i.scan_period
            && p.get_ref().get().as_ps() <= 0
        {
            self.error(p.span(), format!("{user}.scan_period must be positive"));
        }
        if let Some(st) = &i.start
            && st.get_ref().get().as_ps() < 0
        {
            self.error(st.span(), format!("{user}.start cannot be negative"));
        }
        let jitter = i.jitter.as_ref().map_or(0, |j| j.get_ref().get().as_ps());
        if jitter < 0 {
            let span = i.jitter.as_ref().map_or(e.name.span(), Spanned::span);
            self.error(span, format!("{user}.jitter cannot be negative"));
        }
        let f = e.frequency.get_ref().as_micro_hz();
        if !(1_029_800_000_000_000..=1_030_200_000_000_000).contains(&f) {
            self.error(
                e.frequency.span(),
                format!("{user}: the frequency must be 1030 ± 0.2 MHz"),
            );
        }
        let prf = i.prf.get_ref().as_micro_hz();
        if prf < MODE_AC_MIN_PRF_UHZ {
            self.error(i.prf.span(), format!("{user}.prf must be at least 0.1 Hz"));
        } else {
            // PRI = 1/PRF rounded to 1 ps; the shortest interval must hold one Mode C
            // interrogation with the longest edges.
            let pri = ((1_000_000_000_000_000_000_u128 + prf as u128 / 2) / prf as u128) as i64;
            let low = i
                .stagger
                .iter()
                .map(|s| s.get_ref().get().as_ps())
                .min()
                .unwrap_or(0)
                .min(0);
            // Bounded offsets keep every interval within 3/prf (no overflow).
            for s in &i.stagger {
                if s.get_ref().get().as_ps().unsigned_abs() > pri.unsigned_abs() {
                    self.error(
                        s.span(),
                        format!("{user}.stagger entries must be within ±1/prf"),
                    );
                }
            }
            if jitter > pri {
                let span = i.jitter.as_ref().map_or(e.name.span(), Spanned::span);
                self.error(span, format!("{user}.jitter must be at most 1/prf"));
            }
            if pri.saturating_add(low).saturating_sub(jitter.max(0)) < MODE_AC_MIN_PRI_PS {
                self.error(
                    i.prf.span(),
                    format!(
                        "{user}: the shortest interval (1/prf + most negative stagger − jitter) must be at least 23.8 µs"
                    ),
                );
            }
        }
        self.mode_ac_edges(
            i.rise.as_ref(),
            i.fall.as_ref(),
            (75_000, 100_000),
            800_000,
            e.name.span(),
            &user,
        );
    }

    /// A `mode_ac_transponder` table (contracts §17.4).
    fn mode_ac_transponder(
        &mut self,
        e: &crate::model::Emitter,
        x: &ModeAcTransponderSpec,
        behaviors: &BTreeMap<&str, &str>,
        user: &str,
    ) {
        let user = format!("{user}: mode_ac_transponder");
        let sq = x.squawk.get_ref();
        if sq.len() != 4 || !sq.bytes().all(|b| (b'0'..=b'7').contains(&b)) {
            self.error(
                x.squawk.span(),
                format!("{user}.squawk must be four octal digits, e.g. \"7000\""),
            );
        }
        for i in x.interrogators.iter().flatten() {
            match behaviors.get(i.as_str()) {
                Some(&"ssr_interrogator") => {}
                Some(_) => self.error(
                    i.span(),
                    format!("{user}: \"{}\" is not an ssr_interrogator", i.as_str()),
                ),
                None => self.error(
                    i.span(),
                    format!("{user}: \"{}\" is not an emitter", i.as_str()),
                ),
            }
        }
        let range = |v: &mut Self,
                     d: &Option<Spanned<iqsim_units::Duration>>,
                     lo: i64,
                     hi: i64,
                     what: &str| {
            if let Some(d) = d
                && !(lo..=hi).contains(&d.get_ref().get().as_ps())
            {
                v.error(d.span(), format!("{user}.{what}"));
            }
        };
        range(
            self,
            &x.reply_jitter,
            0,
            50_000,
            "reply_jitter must be 0 to 50 ns (total jitter ≤ 0.1 µs)",
        );
        // The whole delay ± jitter interval, with the defaults, stays within 3 ± 0.5 µs.
        let delay = x
            .reply_delay
            .as_ref()
            .map_or(3_000_000, |d| d.get_ref().get().as_ps());
        let jitter = x
            .reply_jitter
            .as_ref()
            .map_or(50_000, |d| d.get_ref().get().as_ps())
            .clamp(0, 50_000);
        if delay.saturating_sub(jitter) < 2_500_000 || delay.saturating_add(jitter) > 3_500_000 {
            let span = x
                .reply_delay
                .as_ref()
                .or(x.reply_jitter.as_ref())
                .map_or(e.name.span(), Spanned::span);
            self.error(
                span,
                format!(
                    "{user}: reply_delay ± reply_jitter (defaults 3 µs, 50 ns) must stay within 2.5 to 3.5 µs"
                ),
            );
        }
        if let Some(m) = &x.mtl
            && !(m.get_ref().watts().is_finite() && m.get_ref().watts() > 0.0)
        {
            self.error(m.span(), format!("{user}.mtl must be a positive power"));
        }
        range(
            self,
            &x.dead_time,
            0,
            125_000_000,
            "dead_time must be 0 to 125 µs",
        );
        range(
            self,
            &x.suppression,
            25_000_000,
            45_000_000,
            "suppression must be 25 to 45 µs (35 ± 10 µs)",
        );
        let spread = x
            .carrier_spread
            .as_ref()
            .map_or(1_000_000_000_000, |f| f.get_ref().as_micro_hz());
        let f = e.frequency.get_ref().as_micro_hz();
        if spread < 0
            || f.saturating_sub(spread) < 1_087_000_000_000_000
            || f.saturating_add(spread) > 1_093_000_000_000_000
        {
            let span = x
                .carrier_spread
                .as_ref()
                .map_or(e.frequency.span(), Spanned::span);
            self.error(
                span,
                format!(
                    "{user}: the frequency ± carrier_spread (default 1 MHz) must stay within 1090 ± 3 MHz"
                ),
            );
        }
        for w in &x.ident {
            let id = w.get_ref();
            let ok = id.at.get().as_ps() >= 0
                && id.duration.is_none_or(|d| {
                    (15_000_000_000_000..=30_000_000_000_000).contains(&d.get().as_ps())
                })
                && id
                    .at
                    .get()
                    .as_ps()
                    .checked_add(id.duration.map_or(18_000_000_000_000, |d| d.get().as_ps()))
                    .is_some();
            if !ok {
                self.error(
                    w.span(),
                    format!("{user}.ident: at cannot be negative and duration must be 15 to 30 s"),
                );
            }
        }
        self.mode_ac_edges(
            x.rise.as_ref(),
            x.fall.as_ref(),
            (75_000, 100_000),
            450_000,
            e.name.span(),
            &user,
        );
    }

    fn clock_and_lo(
        &mut self,
        clock: &ClockModelSpec,
        lo: &LoModelSpec,
        at: Range<usize>,
        owner: &str,
    ) {
        match (clock.model, &clock.offset) {
            (ClockModel::Ideal, Some(o)) => self.error(
                o.span(),
                format!("{owner}: an ideal clock has no offset; use model = \"fixed_offset\""),
            ),
            (ClockModel::FixedOffset, None) => self.error(
                at.clone(),
                format!("{owner}: clock model \"fixed_offset\" needs an offset"),
            ),
            _ => {}
        }
        match (lo.model, &lo.offset) {
            (LoModel::Ideal, Some(o)) => self.error(
                o.span(),
                format!("{owner}: an ideal LO has no offset; use model = \"fixed_offset\""),
            ),
            (LoModel::FixedOffset, None) => self.error(
                at,
                format!("{owner}: LO model \"fixed_offset\" needs an offset"),
            ),
            _ => {}
        }
    }

    fn body_vector(&mut self, b: &BodyVector, span: Range<usize>, what: &str) {
        let m = b.meters();
        if m.iter().any(|c| c.abs() > MAX_BODY_EXTENT_M) {
            self.error(
                span,
                format!("{what}: each coordinate must be within ±{MAX_BODY_EXTENT_M} m"),
            );
        }
    }

    /// Declares every antenna and checks its fields; returns name → kind.
    fn antennas<'s>(&mut self, s: &'s Scenario) -> BTreeMap<&'s str, AntennaKind> {
        let mut names = Names::default();
        let mut kinds = BTreeMap::new();
        for a in &s.antennas {
            if a.name.as_str() == BUILTIN_ISOTROPIC {
                self.error(
                    a.name.span(),
                    format!("\"{BUILTIN_ISOTROPIC}\" is a built-in antenna; choose another name"),
                );
                continue;
            }
            names.declare(self, &a.name, "antenna", " among the antennas");
            kinds.entry(a.name.as_str()).or_insert(a.kind);
        }
        for a in &s.antennas {
            self.antenna(a, &kinds);
        }
        kinds
    }

    fn antenna(&mut self, a: &AntennaSpec, kinds: &BTreeMap<&str, AntennaKind>) {
        use AntennaKind as K;
        let user = format!("antenna \"{}\"", a.name.as_str());
        let kind_name = match a.kind {
            K::Isotropic => "isotropic",
            K::ShortDipole => "short_dipole",
            K::HalfWaveDipole => "half_wave_dipole",
            K::Monopole => "monopole",
            K::Blade => "blade",
            K::Ssr => "ssr",
            K::Dish => "dish",
            K::Patch => "patch",
            K::Array => "array",
            K::Grid => "grid",
        };
        let k = a.kind;
        let name_span = a.name.span();
        let field =
            |v: &mut Self, span: Option<Range<usize>>, name: &str, ok: bool, need: bool| match (
                span, ok,
            ) {
                (Some(span), false) => v.error(
                    span,
                    format!("{user}: `{name}` does not apply to a {kind_name} antenna"),
                ),
                (None, true) if need => v.error(
                    name_span.clone(),
                    format!("{user}: a {kind_name} antenna needs `{name}`"),
                ),
                _ => {}
            };
        let sp = |o: Option<Range<usize>>| o;
        field(
            self,
            sp(a.height.as_ref().map(Spanned::span)),
            "height",
            k == K::Monopole,
            true,
        );
        field(
            self,
            sp(a.ground_radius.as_ref().map(Spanned::span)),
            "ground_radius",
            matches!(k, K::Monopole | K::Blade),
            false,
        );
        let ssr = k == K::Ssr;
        field(
            self,
            sp(a.beamwidth.as_ref().map(Spanned::span)),
            "beamwidth",
            ssr,
            true,
        );
        field(
            self,
            sp(a.elevation_peak.as_ref().map(Spanned::span)),
            "elevation_peak",
            ssr,
            false,
        );
        field(
            self,
            sp(a.elevation_cutoff.as_ref().map(Spanned::span)),
            "elevation_cutoff",
            ssr,
            false,
        );
        field(
            self,
            sp(a.control_fill.as_ref().map(Spanned::span)),
            "control_fill",
            ssr,
            false,
        );
        if a.channel.is_some() && !ssr {
            self.error(
                name_span.clone(),
                format!("{user}: `channel` does not apply to a {kind_name} antenna"),
            );
        }
        field(
            self,
            sp(a.diameter.as_ref().map(Spanned::span)),
            "diameter",
            k == K::Dish,
            true,
        );
        field(
            self,
            sp(a.efficiency.as_ref().map(Spanned::span)),
            "efficiency",
            k == K::Dish,
            false,
        );
        field(
            self,
            sp(a.exponent.as_ref().map(Spanned::span)),
            "exponent",
            k == K::Patch,
            false,
        );
        if a.polarization.is_some() && !matches!(k, K::Dish | K::Patch) {
            self.error(
                name_span.clone(),
                format!("{user}: `polarization` does not apply to a {kind_name} antenna"),
            );
        }
        field(
            self,
            sp(a.path.as_ref().map(Spanned::span)),
            "path",
            k == K::Grid,
            true,
        );
        match (&a.element, k == K::Array) {
            (Some(e), false) => self.error(
                e.span(),
                format!("{user}: `element` does not apply to a {kind_name} antenna"),
            ),
            (None, true) => self.error(
                name_span.clone(),
                format!("{user}: an array antenna needs `element`"),
            ),
            (Some(e), true) => match kinds.get(e.as_str()) {
                _ if e.as_str() == BUILTIN_ISOTROPIC => {}
                Some(K::Array) => self.error(
                    e.span(),
                    format!(
                        "{user}: the array element \"{}\" is itself an array",
                        e.as_str()
                    ),
                ),
                Some(_) => {}
                None => self.error(
                    e.span(),
                    format!("{user} refers to unknown antenna \"{}\"", e.as_str()),
                ),
            },
            (None, false) => {}
        }
        if k == K::Array && a.elements.is_empty() {
            self.error(
                name_span.clone(),
                format!("{user}: an array antenna needs at least one of `elements`"),
            );
        } else if k != K::Array
            && let Some(e) = a.elements.first()
        {
            self.error(
                e.span(),
                format!("{user}: `elements` does not apply to a {kind_name} antenna"),
            );
        }

        // Ranges.
        let positive = |v: &mut Self, value: Option<(f64, Range<usize>)>, what: &str| {
            if let Some((x, span)) = value
                && !(x > 0.0 && x <= MAX_BODY_EXTENT_M)
            {
                v.error(
                    span,
                    format!("{user}: `{what}` must be in (0, {MAX_BODY_EXTENT_M} m]"),
                );
            }
        };
        let dist = |d: &Option<Spanned<iqsim_units::Distance>>| {
            d.as_ref().map(|d| (d.get_ref().meters(), d.span()))
        };
        positive(self, dist(&a.height), "height");
        positive(self, dist(&a.ground_radius), "ground_radius");
        positive(self, dist(&a.diameter), "diameter");
        if let Some(b) = &a.beamwidth {
            let deg = b.get_ref().degrees();
            if !(deg > 0.0 && deg < 90.0) {
                self.error(
                    b.span(),
                    format!("{user}: `beamwidth` must be in (0°, 90°)"),
                );
            }
        }
        let peak = a
            .elevation_peak
            .as_ref()
            .map_or(3.0, |e| e.get_ref().degrees());
        let cutoff = a
            .elevation_cutoff
            .as_ref()
            .map_or(-5.0, |e| e.get_ref().degrees());
        if ssr && !(-30.0 <= cutoff && cutoff < peak && peak < 60.0) {
            let span = a
                .elevation_peak
                .as_ref()
                .or(a.elevation_cutoff.as_ref())
                .map_or(name_span.clone(), Spanned::span);
            self.error(
                span,
                format!(
                    "{user}: need −30° ≤ elevation_cutoff < elevation_peak < 60° (got {cutoff}° and {peak}°)"
                ),
            );
        }
        if let Some(f) = &a.control_fill {
            let db = f.get_ref().db();
            if !(-60.0..=0.0).contains(&db) {
                self.error(
                    f.span(),
                    format!("{user}: `control_fill` must be in [−60 dB, 0 dB]"),
                );
            }
        }
        if let Some(e) = &a.efficiency {
            let x = *e.get_ref();
            if !(x > 0.0 && x <= 1.0) {
                self.error(e.span(), format!("{user}: `efficiency` must be in (0, 1]"));
            }
        }
        if let Some(e) = &a.exponent {
            let x = *e.get_ref();
            if !(x > 0.0 && x <= 100.0) {
                self.error(e.span(), format!("{user}: `exponent` must be in (0, 100]"));
            }
        }
        if let Some(p) = &a.path
            && p.get_ref().trim().is_empty()
        {
            self.error(p.span(), format!("{user}: `path` is empty"));
        }
        for e in &a.elements {
            let r = e.get_ref();
            let pos = BodyVector {
                x: r.x,
                y: r.y,
                z: r.z,
            };
            self.body_vector(&pos, e.span(), &format!("{user}: an array element"));
            if let Some(g) = r.gain
                && !(-200.0..=60.0).contains(&g.db())
            {
                self.error(
                    e.span(),
                    format!("{user}: an array element's `gain` must be in [−200 dB, 60 dB]"),
                );
            }
        }
    }

    fn mount_antenna(
        &mut self,
        antenna: &crate::ident::LibraryRef,
        kinds: &BTreeMap<&str, AntennaKind>,
        user: &str,
    ) {
        if antenna.as_str() != BUILTIN_ISOTROPIC && !kinds.contains_key(antenna.as_str()) {
            self.error(
                antenna.span(),
                format!(
                    "{user} refers to unknown antenna \"{}\" (define it in [[antennas]] or use \"{BUILTIN_ISOTROPIC}\")",
                    antenna.as_str()
                ),
            );
        }
    }

    fn airframe(&mut self, a: &Spanned<AirframeSpec>, user: &str) {
        let spec = a.get_ref();
        let inline =
            spec.fuselage.is_some() || !spec.plates.is_empty() || spec.shadow_loss.is_some();
        match (&spec.path, inline) {
            (Some(p), true) => self.error(
                p.span(),
                format!("{user}: an airframe has either `path` or inline fields, not both"),
            ),
            (Some(p), false) => {
                if p.get_ref().trim().is_empty() {
                    self.error(p.span(), format!("{user}: the airframe `path` is empty"));
                }
            }
            (None, false) => self.error(
                a.span(),
                format!("{user}: an airframe needs `path`, a `fuselage` or `plates`"),
            ),
            (None, true) => self.airframe_body(spec, a.span(), user),
        }
    }

    /// The inline airframe fields (also the content of an airframe file).
    fn airframe_body(&mut self, spec: &AirframeSpec, span: Range<usize>, user: &str) {
        if spec.fuselage.is_none() && spec.plates.is_empty() {
            self.error(
                span,
                format!("{user}: an airframe needs a `fuselage` or `plates`"),
            );
        }
        if let Some(f) = &spec.fuselage {
            let r = f.get_ref();
            let radius = r.radius.meters();
            if !(radius > 0.0 && radius <= MAX_BODY_EXTENT_M) {
                self.error(
                    f.span(),
                    format!("{user}: the fuselage radius must be in (0, {MAX_BODY_EXTENT_M} m]"),
                );
            }
            self.body_vector(&r.front, f.span(), &format!("{user}: the fuselage front"));
            self.body_vector(&r.back, f.span(), &format!("{user}: the fuselage back"));
            if r.front.meters() == r.back.meters() {
                self.error(
                    f.span(),
                    format!("{user}: the fuselage front and back are the same point"),
                );
            }
        }
        for plate in &spec.plates {
            let corners = &plate.get_ref().corners;
            if corners.len() < 3 {
                self.error(
                    plate.span(),
                    format!("{user}: a plate needs at least 3 corners"),
                );
            }
            for c in corners {
                self.body_vector(c, plate.span(), &format!("{user}: a plate corner"));
            }
        }
        if let Some(l) = &spec.shadow_loss {
            let db = l.get_ref().db();
            if !(0.0..=200.0).contains(&db) {
                self.error(
                    l.span(),
                    format!("{user}: `shadow_loss` must be in [0 dB, 200 dB]"),
                );
            }
        }
    }

    fn trajectory(&mut self, p: &Platform) {
        let user = format!("platform \"{}\"", p.name.as_str());
        let t: &Trajectory = &p.trajectory;
        let kind = t.kind;
        let kind_name = match kind {
            TrajectoryKind::Static => "static",
            TrajectoryKind::Maneuvers => "maneuvers",
            TrajectoryKind::Route => "route",
            TrajectoryKind::Track => "track",
            TrajectoryKind::Sgp4 => "sgp4",
            TrajectoryKind::Ground => "ground",
        };
        let name_span = p.name.span();
        let track = kind == TrajectoryKind::Track;
        let orbit = kind == TrajectoryKind::Sgp4;
        if (orbit
            && (t.tle.is_some() == t.omm.is_some()
                || t.tle
                    .as_ref()
                    .or(t.omm.as_ref())
                    .is_some_and(|s| s.get_ref().is_empty())))
            || (!orbit && (t.tle.is_some() || t.omm.is_some()))
        {
            self.error(
                name_span.clone(),
                format!("{user}: supply exactly one tle or omm file for sgp4 only"),
            );
        }
        match (&p.position, track || orbit) {
            (Some(_), true) if orbit => self.error(
                name_span.clone(),
                format!("{user}: remove position for sgp4"),
            ),
            (None, false) => self.error(name_span.clone(), format!("{user} needs a position")),
            (Some(_), true) => self.error(
                name_span.clone(),
                format!("{user}: a track trajectory starts at its first point; remove `position`"),
            ),
            _ => {}
        }
        let airborne = matches!(
            kind,
            TrajectoryKind::Maneuvers | TrajectoryKind::Route | TrajectoryKind::Track
        );
        let moving = kind != TrajectoryKind::Static;
        let flies = matches!(
            kind,
            TrajectoryKind::Maneuvers | TrajectoryKind::Route | TrajectoryKind::Ground
        );
        let not_for = |v: &mut Self, span: Option<Range<usize>>, field: &str, ok: bool| {
            if let Some(span) = span
                && !ok
            {
                v.error(
                    span,
                    format!("{user}: `{field}` does not apply to a {kind_name} trajectory"),
                );
            }
        };
        not_for(self, t.start.as_ref().map(Spanned::span), "start", flies);
        not_for(
            self,
            t.heading.as_ref().map(Spanned::span),
            "heading",
            flies,
        );
        not_for(self, t.speed.as_ref().map(Spanned::span), "speed", flies);
        not_for(
            self,
            t.attitude.as_ref().map(Spanned::span),
            "attitude",
            !moving,
        );
        not_for(
            self,
            t.angle_of_attack.as_ref().map(Spanned::span),
            "angle_of_attack",
            airborne,
        );
        not_for(self, t.wind.as_ref().map(Spanned::span), "wind", airborne);
        not_for(
            self,
            t.smoothing.as_ref().map(Spanned::span),
            "smoothing",
            track,
        );
        not_for(
            self,
            t.maneuvers.first().map(Spanned::span),
            "maneuvers",
            matches!(kind, TrajectoryKind::Maneuvers | TrajectoryKind::Ground),
        );
        not_for(
            self,
            t.waypoints.first().map(Spanned::span),
            "waypoints",
            matches!(kind, TrajectoryKind::Route | TrajectoryKind::Ground),
        );
        not_for(self, t.points.first().map(Spanned::span), "points", track);
        let limits = &t.limits;
        let limit_spans = [
            limits.bank.as_ref().map(Spanned::span),
            limits.roll_rate.as_ref().map(Spanned::span),
            limits.accel.as_ref().map(Spanned::span),
            limits.jerk.as_ref().map(Spanned::span),
            limits.vertical_accel.as_ref().map(Spanned::span),
            limits.vertical_jerk.as_ref().map(Spanned::span),
            limits.climb_rate.as_ref().map(Spanned::span),
        ];
        if !moving || orbit {
            for span in limit_spans.iter().flatten() {
                self.error(
                    span.clone(),
                    format!("{user}: a {kind_name} trajectory has no limits"),
                );
            }
        }

        let need = |v: &mut Self, present: bool, field: &str| {
            if !present {
                v.error(
                    name_span.clone(),
                    format!("{user}: a {kind_name} trajectory needs `{field}`"),
                );
            }
        };
        match kind {
            TrajectoryKind::Static | TrajectoryKind::Track | TrajectoryKind::Sgp4 => {}
            TrajectoryKind::Maneuvers => {
                need(self, t.heading.is_some(), "heading");
                need(self, t.speed.is_some(), "speed");
                need(self, !t.maneuvers.is_empty(), "maneuvers");
            }
            TrajectoryKind::Route => {
                need(self, t.speed.is_some(), "speed");
                need(self, !t.waypoints.is_empty(), "waypoints");
            }
            TrajectoryKind::Ground => {
                need(
                    self,
                    t.heading.is_some() || !t.waypoints.is_empty(),
                    "heading",
                );
                need(self, t.speed.is_some(), "speed");
                if t.maneuvers.is_empty() == t.waypoints.is_empty() {
                    self.error(
                        name_span.clone(),
                        format!(
                            "{user}: a ground trajectory needs either `maneuvers` or `waypoints`"
                        ),
                    );
                }
                if let Some(pos) = &p.position
                    && pos.altitude().reference() != iqsim_units::AltitudeRef::Agl
                {
                    self.error(
                        name_span.clone(),
                        format!("{user}: a ground platform's altitude must be AGL (its height above the ground)"),
                    );
                }
                for w in &t.waypoints {
                    if w.get_ref().alt.get_ref().reference() != iqsim_units::AltitudeRef::Agl {
                        self.error(
                            w.get_ref().alt.span(),
                            format!("{user}: ground waypoint altitudes must be AGL"),
                        );
                    }
                }
            }
        }
        if let Some(s) = &t.speed
            && s.get_ref().meters_per_second() < 1.0
        {
            self.error(
                s.span(),
                format!("{user}: the speed must be at least 1 m/s"),
            );
        }
        if let Some(a) = &t.angle_of_attack
            && a.get_ref().degrees().abs() >= 45.0
        {
            self.error(
                a.span(),
                format!("{user}: the angle of attack must be within ±45°"),
            );
        }
        if let Some(w) = &t.wind
            && w.get_ref().speed.meters_per_second() < 0.0
        {
            self.error(
                w.span(),
                format!("{user}: the wind speed cannot be negative"),
            );
        }
        if let Some(s) = &t.smoothing
            && s.get_ref().get().as_ps() < 0
        {
            self.error(
                s.span(),
                format!("{user}: the smoothing time constant cannot be negative"),
            );
        }
        let positive = |v: &mut Self, x: Option<(f64, Range<usize>)>, what: &str| {
            if let Some((x, span)) = x
                && (x.is_nan() || x <= 0.0)
            {
                v.error(span, format!("{user}: {what} must be positive"));
            }
        };
        if let Some(b) = &limits.bank {
            let d = b.get_ref().degrees();
            if !(d > 0.0 && d < 80.0) {
                self.error(
                    b.span(),
                    format!("{user}: limits.bank must be between 0° and 80°"),
                );
            }
        }
        positive(
            self,
            limits
                .roll_rate
                .as_ref()
                .map(|x| (x.get_ref().degrees_per_second(), x.span())),
            "limits.roll_rate",
        );
        positive(
            self,
            limits
                .accel
                .as_ref()
                .map(|x| (x.get_ref().meters_per_second_squared(), x.span())),
            "limits.accel",
        );
        positive(
            self,
            limits
                .jerk
                .as_ref()
                .map(|x| (x.get_ref().meters_per_second_cubed(), x.span())),
            "limits.jerk",
        );
        positive(
            self,
            limits
                .vertical_accel
                .as_ref()
                .map(|x| (x.get_ref().meters_per_second_squared(), x.span())),
            "limits.vertical_accel",
        );
        positive(
            self,
            limits
                .vertical_jerk
                .as_ref()
                .map(|x| (x.get_ref().meters_per_second_cubed(), x.span())),
            "limits.vertical_jerk",
        );
        positive(
            self,
            limits
                .climb_rate
                .as_ref()
                .map(|x| (x.get_ref().meters_per_second(), x.span())),
            "limits.climb_rate",
        );

        for (i, m) in t.maneuvers.iter().enumerate() {
            let owner = format!("{user}, maneuver {}", i + 1);
            self.maneuver(m, &owner, kind == TrajectoryKind::Ground);
        }
        for w in &t.waypoints {
            if let Some(s) = &w.get_ref().speed
                && s.get_ref().meters_per_second() < 1.0
            {
                self.error(
                    s.span(),
                    format!("{user}: a waypoint speed must be at least 1 m/s"),
                );
            }
        }
        if track && t.points.len() < 2 {
            self.error(
                name_span,
                format!("{user}: a track needs at least two points"),
            );
        }
        for w in t.points.windows(2) {
            let (a, b) = (&w[0].get_ref().time, &w[1].get_ref().time);
            if b.get_ref().get() <= a.get_ref().get() {
                self.error(b.span(), format!("{user}: track point times must increase"));
            }
        }
    }

    fn maneuver(&mut self, m: &Spanned<ManeuverSpec>, owner: &str, ground: bool) {
        let span = m.span();
        let m = m.get_ref();
        let fields: [(&str, Option<Range<usize>>); 9] = [
            ("duration", m.duration.as_ref().map(Spanned::span)),
            ("rate", m.rate.as_ref().map(Spanned::span)),
            ("bank", m.bank.as_ref().map(Spanned::span)),
            ("heading", m.heading.as_ref().map(Spanned::span)),
            ("by", m.by.as_ref().map(Spanned::span)),
            ("vertical_rate", m.vertical_rate.as_ref().map(Spanned::span)),
            ("angle", m.angle.as_ref().map(Spanned::span)),
            ("altitude", m.altitude.as_ref().map(Spanned::span)),
            ("speed", m.speed.as_ref().map(Spanned::span)),
        ];
        let (name, allowed): (&str, &[&str]) = match m.kind {
            ManeuverKind::Straight => ("straight", &["duration"]),
            ManeuverKind::Turn => ("turn", &["duration", "rate", "bank", "heading", "by"]),
            ManeuverKind::Climb => ("climb", &["duration", "vertical_rate", "angle", "altitude"]),
            ManeuverKind::Speed => ("speed", &["speed"]),
        };
        for (field, s) in &fields {
            if let Some(s) = s
                && !allowed.contains(field)
            {
                self.error(
                    s.clone(),
                    format!("{owner}: `{field}` does not apply to a {name} maneuver"),
                );
            }
        }
        if m.direction.is_some() && m.kind != ManeuverKind::Turn {
            self.error(
                span.clone(),
                format!("{owner}: `direction` only applies to a turn"),
            );
        }
        let count = |names: &[&str]| {
            fields
                .iter()
                .filter(|(f, s)| s.is_some() && names.contains(f))
                .count()
        };
        let exactly_one = |v: &mut Self, names: &[&str]| {
            if count(names) != 1 {
                v.error(
                    span.clone(),
                    format!(
                        "{owner}: a {name} maneuver needs exactly one of {}",
                        names
                            .iter()
                            .map(|n| format!("`{n}`"))
                            .collect::<Vec<_>>()
                            .join(", ")
                    ),
                );
            }
        };
        let positive_duration = |v: &mut Self| {
            if let Some(d) = &m.duration
                && d.get_ref().get().as_ps() <= 0
            {
                v.error(d.span(), format!("{owner}: the duration must be positive"));
            }
        };
        match m.kind {
            ManeuverKind::Straight => {
                exactly_one(self, &["duration"]);
                positive_duration(self);
            }
            ManeuverKind::Turn => {
                exactly_one(self, &["rate", "bank"]);
                exactly_one(self, &["duration", "heading", "by"]);
                positive_duration(self);
                if (m.duration.is_some() || m.by.is_some()) && m.direction.is_none() {
                    self.error(
                        span.clone(),
                        format!("{owner}: a turn by duration or by angle needs a `direction`"),
                    );
                }
                if let Some(r) = &m.rate
                    && r.get_ref().degrees_per_second() <= 0.0
                {
                    self.error(r.span(), format!("{owner}: the turn rate must be positive"));
                }
                if let Some(b) = &m.bank {
                    let d = b.get_ref().degrees();
                    if !(d > 0.0 && d < 80.0) {
                        self.error(
                            b.span(),
                            format!("{owner}: the bank must be between 0° and 80°"),
                        );
                    }
                }
                if let Some(b) = &m.by
                    && b.get_ref().degrees() <= 0.0
                {
                    self.error(
                        b.span(),
                        format!("{owner}: `by` must be positive (use `direction`)"),
                    );
                }
            }
            ManeuverKind::Climb => {
                if ground {
                    self.error(
                        span.clone(),
                        format!("{owner}: a ground platform cannot climb"),
                    );
                }
                exactly_one(self, &["vertical_rate", "angle"]);
                exactly_one(self, &["altitude", "duration"]);
                positive_duration(self);
                if let Some(r) = &m.vertical_rate
                    && r.get_ref().meters_per_second() == 0.0
                {
                    self.error(
                        r.span(),
                        format!("{owner}: the vertical rate cannot be zero"),
                    );
                }
                if let Some(a) = &m.angle {
                    let d = a.get_ref().degrees().abs();
                    if !(d > 0.0 && d < 90.0) {
                        self.error(
                            a.span(),
                            format!("{owner}: the climb angle must be within ±90° and not zero"),
                        );
                    }
                }
            }
            ManeuverKind::Speed => {
                exactly_one(self, &["speed"]);
                if let Some(s) = &m.speed
                    && s.get_ref().meters_per_second() < 1.0
                {
                    self.error(
                        s.span(),
                        format!("{owner}: the speed must be at least 1 m/s"),
                    );
                }
            }
        }
    }

    fn run(&mut self, s: &Scenario) {
        self.diagnostics.extend(s.validate_atmosphere());
        self.diagnostics.extend(s.validate_gnss());
        if let Some(p) = &s.propagation {
            self.diagnostics.extend(p.get_ref().validate());
        }
        if *s.schema_version.get_ref() != SCENARIO_SCHEMA_VERSION {
            self.error(
                s.schema_version.span(),
                format!(
                    "schema_version {} is not supported; this build reads version {SCENARIO_SCHEMA_VERSION}",
                    s.schema_version.get_ref()
                ),
            );
        }
        if s.metadata.name.get_ref().trim().is_empty() {
            self.error(
                s.metadata.name.span(),
                "metadata.name cannot be empty".to_owned(),
            );
        }

        if let Some(g) = &s.world.geoid
            && g.path.get_ref().trim().is_empty()
        {
            self.error(g.path.span(), "world.geoid.path is empty".to_owned());
        }
        if let Some(p) = &s.world.pressure_offset
            && p.get_ref().pascals().abs() > MAX_PRESSURE_OFFSET_PA
        {
            self.error(
                p.span(),
                "world.pressure_offset must be within ±200 hPa".to_owned(),
            );
        }

        if let Some(t) = &s.terrain {
            if t.path.get_ref().trim().is_empty() {
                self.diagnostics.push(
                    Diagnostic::new(t.path.span(), "terrain.path is empty".to_owned())
                        .with_help("set path to the directory holding the DTED or GeoTIFF tiles, relative to this file".to_owned()),
                );
            }
            if let Some(b) = &t.bounds {
                if b.south.get_ref().degrees() >= b.north.get_ref().degrees() {
                    self.diagnostics.push(
                        Diagnostic::new(
                            b.south.span().start..b.north.span().end,
                            "terrain.bounds: south must be below north".to_owned(),
                        )
                        .with_help("swap south and north, or widen the box".to_owned()),
                    );
                }
                if b.west.get_ref().degrees() >= b.east.get_ref().degrees() {
                    self.diagnostics.push(
                        Diagnostic::new(
                            b.west.span().start..b.east.span().end,
                            "terrain.bounds: west must be west of east".to_owned(),
                        )
                        .with_help("boxes do not wrap across ±180°: give west < east, splitting the area if it crosses the antimeridian".to_owned()),
                    );
                }
            }
            if let Some(c) = &t.cache_mib
                && !(1..=1 << 20).contains(c.get_ref())
            {
                self.diagnostics.push(
                    Diagnostic::new(
                        c.span(),
                        format!("terrain.cache_mib {} is outside 1 to 1048576", c.get_ref()),
                    )
                    .with_help(
                        "give the tile-cache limit in MiB, e.g. cache_mib = 1024".to_owned(),
                    ),
                );
            }
        }

        if let Some(render) = &s.render {
            if render.duration.get_ref().get().as_ps() <= 0 {
                self.error(
                    render.duration.span(),
                    "render.duration must be positive".to_owned(),
                );
            }
            if let Some(block) = &render.block
                && block.get_ref().get().as_ps() <= 0
            {
                self.error(block.span(), "render.block must be positive".to_owned());
            }
            for (name, value) in [
                ("latency_budget", &render.latency_budget),
                ("delivery_timeout", &render.delivery_timeout),
            ] {
                if let Some(d) = value
                    && d.get_ref().get().as_ps() <= 0
                {
                    self.error(d.span(), format!("render.{name} must be positive"));
                }
            }
        }

        let mut names = Names::default();
        for p in &s.platforms {
            names.declare(self, &p.name, "platform", "");
        }
        for e in &s.emitters {
            names.declare(self, &e.name, "emitter", "");
        }
        for r in &s.receivers {
            names.declare(self, &r.name, "receiver", "");
        }
        for a in &s.antenna_ports {
            names.declare(self, &a.name, "antenna port", "");
        }
        for k in &s.sinks {
            names.declare(self, &k.name, "sink", "");
        }
        for d in s.hil.iter().flat_map(|h| &h.devices) {
            names.declare(self, &d.name, "radio", "");
        }
        for r in &s.resources {
            names.declare(self, &r.name, "resource", "");
            if let Some(h) = &r.headroom
                && !(0.0..=0.9).contains(h.get_ref())
            {
                self.diagnostics.push(
                    Diagnostic::new(
                        h.span(),
                        format!(
                            "resource \"{}\": headroom must be a fraction from 0 to 0.9 (0.1 keeps 10 % of the capacity free)",
                            r.name.as_str()
                        ),
                    )
                    .with_help(
                        "write it as a fraction, for example headroom = 0.2 for 20 %; at most 0.9, so some capacity stays usable",
                    ),
                );
            }
        }

        for p in &s.platforms {
            self.trajectory(p);
        }

        let antennas = self.antennas(s);
        let mut mounts: BTreeMap<&str, Names<'_>> = BTreeMap::new();
        for p in &s.platforms {
            let user = format!("platform \"{}\"", p.name.as_str());
            let scope = format!(" among the mounts of platform \"{}\"", p.name.as_str());
            let mut local = Names::default();
            for m in &p.mounts {
                local.declare(self, &m.name, "mount", &scope);
                let mount_user = format!("mount \"{}\" of {user}", m.name.as_str());
                self.mount_antenna(&m.antenna, &antennas, &mount_user);
                if let Some(l) = &m.lever_arm {
                    self.body_vector(l.get_ref(), l.span(), &format!("{mount_user}: lever_arm"));
                }
            }
            if let Some(a) = &p.airframe {
                self.airframe(a, &user);
            }
            // A duplicate platform keeps the first platform's mounts.
            mounts.entry(p.name.as_str()).or_insert(local);
        }

        let attachment = |v: &mut Self, platform: &Ident, mount: Option<&Ident>, user: &str| {
            v.reference(&names, platform, "platform", user);
            if let (Some(mount), Some(platform_mounts)) = (mount, mounts.get(platform.as_str()))
                && platform_mounts.kind_of(mount.as_str()).is_none()
            {
                v.diagnostics.push(
                    Diagnostic::new(
                        mount.span(),
                        format!(
                            "{user} refers to mount \"{}\", which platform \"{}\" does not have",
                            mount.as_str(),
                            platform.as_str()
                        ),
                    )
                    .with_help(platform_mounts.candidates("mount")),
                );
            }
        };

        if let Some(i) = &s.truth.state_interval
            && i.get_ref().get().as_ps() <= 0
        {
            self.error(i.span(), "truth.state_interval must be positive".to_owned());
        }
        if let Some(e) = &s.consumer_knowledge.survey_error {
            let m = e.get_ref().meters();
            if !(m.is_finite() && (0.0..=10_000.0).contains(&m)) {
                self.error(
                    e.span(),
                    "consumer_knowledge.survey_error must be from 0 m to 10 km".to_owned(),
                );
            }
        }
        if let Err((index, msg)) = s.relay_order() {
            self.error(s.emitters[index].waveform.span(), msg);
        }
        let mut behaviors: BTreeMap<&str, &str> = BTreeMap::new();
        for e in &s.emitters {
            behaviors
                .entry(e.name.as_str())
                .or_insert(e.behavior.as_str());
        }
        for e in &s.emitters {
            let user = format!("emitter \"{}\"", e.name.as_str());
            attachment(self, &e.platform, e.mount.as_ref(), &user);
            self.positive(&e.frequency, "the emitter frequency");
            self.iq_file(e, &user);
            if (e.waveform.as_str() == "multitone") != e.multitone.is_some() {
                self.error(
                    e.waveform.span(),
                    format!("{user}: supply multitone exactly for waveform multitone"),
                );
            } else if let Some(m) = &e.multitone
                && let Err(msg) = m.check()
            {
                self.error(e.waveform.span(), format!("{user}: {msg}"));
            }
            if let Some(rx) = &e.sdr_rx {
                for resource in rx.resources.iter().chain(rx.recording_resource.iter()) {
                    self.reference(&names, resource, "resource", &user);
                }
            }
            if (e.waveform.as_str() == "sdr_rx") != e.sdr_rx.is_some() {
                self.error(
                    e.waveform.span(),
                    format!("{user}: supply sdr_rx exactly for waveform sdr_rx"),
                );
            }
            if let Err(msg) = e.check_modulation() {
                self.error(e.waveform.span(), format!("{user}: {msg}"));
            }
            if let Err(msg) = e.radar_intervals() {
                self.error(e.waveform.span(), format!("{user}: {msg}"));
            }
            if let Err(msg) = e.check_dme(&s.emitters) {
                self.error(e.waveform.span(), format!("{user}: {msg}"));
            }
            self.behavior(e, &behaviors, &antennas, &user);
        }
        for r in &s.receivers {
            let user = format!("receiver \"{}\"", r.name.as_str());
            attachment(self, &r.platform, r.mount.as_ref(), &user);
            if r.channels.is_empty() {
                self.error(
                    r.name.span(),
                    format!("{user} has no channels; add at least one [[receivers.channels]]"),
                );
            }
            self.receiver_clock(r, &user);
            let scope = format!(" among the channels of receiver \"{}\"", r.name.as_str());
            let mut channels = Names::default();
            for c in &r.channels {
                channels.declare(self, &c.name, "channel", &scope);
                let owner = format!("channel \"{}\" of {user}", c.name.as_str());
                self.positive(&c.center_frequency, "the centre frequency");
                self.response(&c.bandwidth, &c.sample_rate, &c.response, &owner);
                self.clock_and_lo(&c.clock, &c.lo, c.name.span(), &owner);
                for sink in &c.sinks {
                    self.reference(&names, sink, "sink", &owner);
                }
            }
        }
        for a in &s.antenna_ports {
            let user = format!("antenna port \"{}\"", a.name.as_str());
            attachment(self, &a.platform, a.mount.as_ref(), &user);
            self.positive(&a.center_frequency, "the centre frequency");
            self.response(&a.bandwidth, &a.sample_rate, &a.response, &user);
            for sink in &a.sinks {
                self.reference(&names, sink, "sink", &user);
            }
        }
        self.devices(s, &names);
        self.hil(s, &names);
        for k in &s.sinks {
            let user = format!("sink \"{}\"", k.name.as_str());
            for resource in &k.resources {
                self.reference(&names, resource, "resource", &user);
            }
            let attached = s
                .receivers
                .iter()
                .flat_map(|r| &r.channels)
                .map(|c| &c.sinks)
                .chain(s.antenna_ports.iter().map(|a| &a.sinks))
                .filter(|sinks| sinks.iter().any(|x| x.as_str() == k.name.as_str()))
                .count();
            self.sink(k, attached, &user);
        }
    }

    /// Render devices and the resource topology (contracts §24): device names, the
    /// PCIe links they cross, throughput, and `via` chains without cycles.
    fn devices(&mut self, s: &Scenario, names: &Names<'_>) {
        use crate::model::ResourceKind;
        let mut seen: BTreeMap<&str, Range<usize>> = BTreeMap::new();
        for d in &s.devices {
            let name = d.name.get_ref().as_str();
            let user = format!("device \"{name}\"");
            let valid = name == "cpu"
                || name.strip_prefix("cuda:").is_some_and(|n| {
                    n.parse::<usize>()
                        .is_ok_and(|ordinal| ordinal.to_string() == n)
                });
            if !valid {
                self.diagnostics.push(
                    Diagnostic::new(
                        d.name.span(),
                        format!("{user}: a device is `cpu` or `cuda:N` (decimal ordinal without leading zeros)"),
                    )
                    .with_help("write name = \"cuda:0\" for the first GPU (as `sim backend` lists them), or name = \"cpu\""),
                );
            }
            if let Some(first) = seen.get(name) {
                self.diagnostics.push(
                    Diagnostic::new(d.name.span(), format!("{user} is declared twice"))
                        .with_note(first.clone(), "first declared here")
                        .with_help("keep one [[devices]] entry per device"),
                );
            } else {
                seen.insert(name, d.name.span());
            }
            if name == "cpu" && !d.resources.is_empty() {
                self.diagnostics.push(
                    Diagnostic::new(
                        d.resources[0].span(),
                        format!("{user}: the CPU backend transfers nothing over PCIe, so it names no resources"),
                    )
                    .with_help("remove `resources` from the cpu device"),
                );
            }
            for r in &d.resources {
                if self.reference_ok(names, r, "resource", &user)
                    && let Some(res) = s.resources.iter().find(|x| x.name.as_str() == r.as_str())
                    && res.kind != ResourceKind::Pcie
                {
                    self.diagnostics.push(
                        Diagnostic::new(
                            r.span(),
                            format!(
                                "{user}: resource \"{}\" is not a PCIe link, but device transfers cross PCIe",
                                r.as_str()
                            ),
                        )
                        .with_help("name the device's PCIe link (a [[resources]] entry with kind = \"pcie\"); put a shared root behind it with `via`"),
                    );
                }
            }
            if let Some(rate) = &d.path_rate
                && !(rate.get_ref().is_finite() && *rate.get_ref() > 0.0)
            {
                self.diagnostics.push(
                    Diagnostic::new(
                        rate.span(),
                        format!("{user}: path_rate must be a positive number of path-samples per second"),
                    )
                    .with_help("run `sim bench` on this host and copy the device's dense path_rate, for example path_rate = 2.5e9"),
                );
            }
        }
        for r in &s.resources {
            let Some(via) = &r.via else { continue };
            let user = format!("resource \"{}\"", r.name.as_str());
            if !self.reference_ok(names, via, "resource", &user) {
                continue;
            }
            // Follow the chain; returning to this resource is a cycle.
            let mut at = via.as_str();
            for _ in 0..=s.resources.len() {
                if at == r.name.as_str() {
                    self.diagnostics.push(
                        Diagnostic::new(
                            via.span(),
                            format!("{user}: its `via` chain leads back to itself"),
                        )
                        .with_help("`via` points from a link to the shared resource behind it (for example a GPU link to its root port); remove the entry that closes the loop"),
                    );
                    break;
                }
                match s
                    .resources
                    .iter()
                    .find(|x| x.name.as_str() == at)
                    .and_then(|x| x.via.as_ref())
                {
                    Some(next) => at = next.as_str(),
                    None => break,
                }
            }
        }
    }

    /// Hardware in the loop (contracts §27): radios, their limits from the built-in
    /// capability table, and the antenna ports they transmit. Calibration coverage
    /// needs the files and is checked by the runtime's lint pass.
    fn hil(&mut self, s: &Scenario, names: &Names<'_>) {
        use crate::model::{Injection, LossSide, ReferenceSource, ResourceKind, SampleFormatSpec};
        use iqsim_contracts::hil::RadioModel;
        let Some(h) = &s.hil else { return };
        let mut serials = std::collections::BTreeSet::new();
        let mut models: BTreeMap<&str, RadioModel> = BTreeMap::new();
        for d in &h.devices {
            let user = format!("radio \"{}\"", d.name.as_str());
            let Some(model) = RadioModel::parse(d.model.get_ref()) else {
                let known: Vec<&str> = RadioModel::ALL.iter().map(|m| m.name()).collect();
                self.diagnostics.push(
                    Diagnostic::new(
                        d.model.span(),
                        format!("{user}: unknown radio model \"{}\"", d.model.get_ref()),
                    )
                    .with_help(format!(
                        "use one of the supported models: {}",
                        known.join(", ")
                    )),
                );
                continue;
            };
            models.insert(d.name.as_str(), model);
            let caps = model.caps();
            if !serials.insert(d.serial.get_ref()) || d.serial.get_ref().contains([',', '=']) {
                self.diagnostics.push(
                    Diagnostic::new(
                        d.serial.span(),
                        format!("{user}: expected a unique device serial without UHD arguments"),
                    )
                    .with_help(
                        "declare each serial once and map multiple channels to the same radio",
                    ),
                );
            }
            if d.serial.get_ref().trim().is_empty() {
                self.diagnostics.push(
                    Diagnostic::new(d.serial.span(), format!("{user}: serial is empty")).with_help(
                        "copy the motherboard serial from `uhd_find_devices` or `sim hil probe`",
                    ),
                );
            }
            if let Some(args) = &d.args {
                for key in ["serial", "master_clock_rate", "type"] {
                    if args
                        .get_ref()
                        .split(',')
                        .any(|kv| kv.split('=').next().map(str::trim) == Some(key))
                    {
                        self.diagnostics.push(
                            Diagnostic::new(
                                args.span(),
                                format!("{user}: args must not set `{key}`"),
                            )
                            .with_help("use the radio's `serial`, `master_clock_rate` and `model` fields instead"),
                        );
                    }
                }
            }
            for (source, what) in [
                (d.clock_source, "clock_source"),
                (d.time_source, "time_source"),
            ] {
                if source == ReferenceSource::Gpsdo && !caps.gpsdo {
                    self.diagnostics.push(
                        Diagnostic::new(
                            d.name.span(),
                            format!(
                                "{user}: the {} has no GPSDO, so {what} cannot be `gpsdo`",
                                model.name()
                            ),
                        )
                        .with_help("use `external` with a shared 10 MHz and PPS, or `internal`"),
                    );
                }
            }
            if let Some(mcr) = &d.master_clock_rate
                && !caps.master_clock.allows(mcr.get_ref().as_hz_f64())
            {
                self.diagnostics.push(
                    Diagnostic::new(
                        mcr.span(),
                        format!(
                            "{user}: master_clock_rate {} MHz is not available on the {}",
                            mcr.get_ref().as_hz_f64() / 1e6,
                            model.name()
                        ),
                    )
                    .with_help(format!("choose {}", caps.master_clock.describe())),
                );
            }
            if let Some(links) = &d.links
                && !(1..=caps.link.max_links).contains(links.get_ref())
            {
                self.diagnostics.push(
                    Diagnostic::new(
                        links.span(),
                        format!(
                            "{user}: links must be 1 to {} (the {} has {} {} link{})",
                            caps.link.max_links,
                            model.name(),
                            caps.link.max_links,
                            caps.link.kind,
                            if caps.link.max_links == 1 { "" } else { "s" }
                        ),
                    )
                    .with_help("give the number of host links actually connected"),
                );
            }
            if let Some(delay) = &d.start_delay {
                let ps = delay.get_ref().get().as_ps();
                if !(1..=60_000_000_000_000).contains(&ps) {
                    self.diagnostics.push(
                        Diagnostic::new(delay.span(), format!("{user}: start_delay must be above 0 and at most 60 s"))
                            .with_help("the default 500 ms leaves the pipeline time to queue its first blocks before the timed start"),
                    );
                }
            }
            if let Some(tol) = &d.level_tolerance
                && !(tol.get_ref().db() > 0.0 && tol.get_ref().db() <= 3.0)
            {
                self.diagnostics.push(
                    Diagnostic::new(
                        tol.span(),
                        format!("{user}: level_tolerance must be above 0 dB and at most 3 dB"),
                    )
                    .with_help("the default 0.25 dB covers the B205mini's 0.25 dB gain step"),
                );
            }
            if d.calibration.get_ref().trim().is_empty() {
                self.diagnostics.push(
                    Diagnostic::new(d.calibration.span(), format!("{user}: calibration is empty"))
                        .with_help("name the file `sim calibrate` wrote for this serial, relative to this scenario"),
                );
            }
            let link_kind = match model {
                RadioModel::B205mini => ResourceKind::Usb,
                RadioModel::X410 => ResourceKind::Nic,
            };
            for r in &d.resources {
                if self.reference_ok(names, r, "resource", &user)
                    && let Some(res) = s.resources.iter().find(|x| x.name.as_str() == r.as_str())
                    && res.kind != link_kind
                    && res.kind != ResourceKind::Pcie
                {
                    self.diagnostics.push(
                        Diagnostic::new(
                            r.span(),
                            format!(
                                "{user}: resource \"{}\" is a {:?} resource, but the {} streams over {}",
                                r.as_str(),
                                res.kind,
                                model.name(),
                                caps.link.kind
                            ),
                        )
                        .with_help(format!(
                            "name the host {} the radio is plugged into (or a PCIe root it sits behind)",
                            if link_kind == ResourceKind::Usb { "USB controller (kind = \"usb\")" } else { "NIC (kind = \"nic\")" }
                        )),
                    );
                }
            }
        }

        let mut used: BTreeMap<(&str, u32), Range<usize>> = BTreeMap::new();
        let mut ports: BTreeMap<&str, Range<usize>> = BTreeMap::new();
        let mut device_rates: BTreeMap<&str, (u64, u64, Range<usize>)> = BTreeMap::new();
        for t in &h.tx {
            let user = format!("hil.tx entry for port \"{}\"", t.port.as_str());
            let port_ok = self.reference_ok(names, &t.port, "antenna port", &user);
            if let Some(first) = ports.get(t.port.as_str()) {
                self.diagnostics.push(
                    Diagnostic::new(t.port.span(), format!("{user}: the port is already transmitted"))
                        .with_note(first.clone(), "first mapped here")
                        .with_help("map each antenna port once; to feed two radios, declare a second antenna port with the same settings"),
                );
            } else {
                ports.insert(t.port.as_str(), t.port.span());
            }
            let radio_ok = self.reference_ok(names, &t.device, "radio", &user);
            for l in &t.losses {
                if l.loss.is_some() == l.table.is_some() {
                    self.diagnostics.push(
                        Diagnostic::new(l.name.span(), format!("{user}: loss \"{}\" needs exactly one of `loss` and `table`", l.name.as_str()))
                            .with_help("write loss = \"6 dB\" for a fixed element or table = \"cal/cable.json\" for a measured one"),
                    );
                }
                if let Some(path) = &l.table
                    && path.get_ref().trim().is_empty()
                {
                    self.error(
                        path.span(),
                        format!(
                            "{user}: loss \"{}\" has an empty table path",
                            l.name.as_str()
                        ),
                    );
                }
                if l.at == LossSide::Device && t.converter.is_none() {
                    self.diagnostics.push(
                        Diagnostic::new(l.name.span(), format!("{user}: loss \"{}\" is at the device side, but there is no converter", l.name.as_str()))
                            .with_help("remove `at = \"device\"`: without a converter both sides are the same frequency"),
                    );
                }
            }
            let (Some(model), true, true) =
                (models.get(t.device.as_str()).copied(), port_ok, radio_ok)
            else {
                continue;
            };
            let caps = model.caps();
            let Some(port) = s
                .antenna_ports
                .iter()
                .find(|a| a.name.as_str() == t.port.as_str())
            else {
                continue;
            };
            let channel = *t.channel.get_ref();
            if channel >= caps.tx_channels {
                self.diagnostics.push(
                    Diagnostic::new(
                        t.channel.span(),
                        format!("{user}: the {} has {} TX channel{}, so channel {channel} does not exist", model.name(), caps.tx_channels, if caps.tx_channels == 1 { "" } else { "s" }),
                    )
                    .with_help(format!("use a channel from 0 to {}", caps.tx_channels - 1)),
                );
            }
            if let Some(first) = used.get(&(t.device.as_str(), channel)) {
                self.diagnostics.push(
                    Diagnostic::new(t.channel.span(), format!("{user}: channel {channel} of radio \"{}\" is already mapped", t.device.as_str()))
                        .with_note(first.clone(), "first mapped here")
                        .with_help("each device channel transmits one antenna port; use another channel or radio"),
                );
            } else {
                used.insert((t.device.as_str(), channel), t.channel.span());
            }
            if let Some(a) = &t.antenna
                && !caps.tx_antennas.contains(&a.get_ref().as_str())
            {
                self.diagnostics.push(
                    Diagnostic::new(
                        a.span(),
                        format!(
                            "{user}: the {} has no TX antenna \"{}\"",
                            model.name(),
                            a.get_ref()
                        ),
                    )
                    .with_help(format!("use one of: {}", caps.tx_antennas.join(", "))),
                );
            }
            for sink in &port.sinks {
                if let Some(k) = s.sinks.iter().find(|k| k.name.as_str() == sink.as_str())
                    && k.format != SampleFormatSpec::Ci16Le
                {
                    self.diagnostics.push(
                        Diagnostic::new(sink.span(), format!("{user}: the port is transmitted as sc16, but its sink \"{}\" asks for cf32_le", sink.as_str()))
                            .with_help("set format = \"ci16_le\" on that sink (a port has one sample format for every output)"),
                    );
                }
            }
            // Device (IF) frequency after an optional converter.
            let port_uhz = port.center_frequency.get_ref().as_micro_hz();
            let device_uhz = match &t.converter {
                None => port_uhz,
                Some(c) => {
                    let lo = c.lo.get_ref().as_micro_hz();
                    match c.injection {
                        Injection::Low => port_uhz - lo,
                        Injection::High => lo - port_uhz,
                    }
                }
            };
            let device_hz = device_uhz as f64 / 1e6;
            if let Some(c) = &t.converter
                && device_uhz <= 0
            {
                self.diagnostics.push(
                    Diagnostic::new(c.lo.span(), format!("{user}: with this LO and injection the radio frequency would be {} MHz", device_hz / 1e6))
                        .with_help("low injection needs LO below the port frequency (RF = LO + IF); high injection needs LO above it (RF = LO − IF)"),
                );
            } else if device_hz < caps.tune_min_hz || device_hz > caps.tune_max_hz {
                let span = t
                    .converter
                    .as_ref()
                    .map_or(port.center_frequency.span(), |c| c.lo.span());
                self.diagnostics.push(
                    Diagnostic::new(span, format!(
                        "{user}: the radio would tune to {} MHz, outside the {}'s {} MHz to {} MHz",
                        device_hz / 1e6, model.name(), caps.tune_min_hz / 1e6, caps.tune_max_hz / 1e6
                    ))
                    .with_help("use a radio that covers the frequency, or add a [hil.tx.converter] to translate it"),
                );
            }
            let rate = port.sample_rate.get_ref().get();
            let rate_hz = rate.num() as f64 / rate.den() as f64;
            if rate_hz > caps.max_sample_rate {
                self.diagnostics.push(
                    Diagnostic::new(port.sample_rate.span(), format!(
                        "{user}: sample rate {} MS/s exceeds the {}'s {} MS/s",
                        rate_hz / 1e6, model.name(), caps.max_sample_rate / 1e6
                    ))
                    .with_help("lower the antenna port's sample_rate (and bandwidth), or map it to a faster radio"),
                );
            }
            let bw = port.bandwidth.get_ref().as_hz_f64();
            if bw > caps.max_bandwidth_hz {
                self.diagnostics.push(
                    Diagnostic::new(
                        port.bandwidth.span(),
                        format!(
                            "{user}: bandwidth {} MHz exceeds the {}'s {} MHz per channel",
                            bw / 1e6,
                            model.name(),
                            caps.max_bandwidth_hz / 1e6
                        ),
                    )
                    .with_help("narrow the antenna port's bandwidth, or map it to a wider radio"),
                );
            }
            let device = h
                .devices
                .iter()
                .find(|d| d.name.as_str() == t.device.as_str());
            let mcr = device
                .and_then(|d| d.master_clock_rate.as_ref())
                .map(|m| m.get_ref().as_micro_hz());
            let divides = |mcr_uhz: i64| {
                // MCR / rate = mcr_µHz · den / (10⁶ · num) must be a whole number ≥ 1.
                let n = u128::try_from(mcr_uhz).unwrap_or(0) * u128::from(rate.den());
                let d = 1_000_000u128 * u128::from(rate.num());
                d != 0 && n >= d && n % d == 0
            };
            let candidates: Vec<i64> = match (mcr, caps.master_clock) {
                (Some(m), _) => vec![m],
                (None, iqsim_contracts::hil::MasterClock::Discrete(list)) => {
                    list.iter().map(|r| (*r * 1e6) as i64).collect()
                }
                (None, _) => Vec::new(),
            };
            if !candidates.is_empty() && !candidates.iter().any(|&m| divides(m)) {
                let span = device
                    .and_then(|d| d.master_clock_rate.as_ref())
                    .map_or(port.sample_rate.span(), Spanned::span);
                self.diagnostics.push(
                    Diagnostic::new(span, format!(
                        "{user}: {} MS/s is not a master clock rate divided by a whole number ({})",
                        rate_hz / 1e6,
                        candidates.iter().map(|m| format!("{} MHz", *m as f64 / 1e12)).collect::<Vec<_>>().join(", ")
                    ))
                    .with_help("choose a sample rate that divides the master clock exactly (the radio would otherwise coerce it), or set master_clock_rate"),
                );
            }
            match device_rates.get(t.device.as_str()) {
                Some((num, den, first)) if (*num, *den) != (rate.num(), rate.den()) => {
                    self.diagnostics.push(
                        Diagnostic::new(port.sample_rate.span(), format!("{user}: every channel of radio \"{}\" streams at one sample rate", t.device.as_str()))
                            .with_note(first.clone(), "the first port mapped to this radio sets it here")
                            .with_help("give the ports mapped to one radio the same sample_rate, or use another radio"),
                    );
                }
                Some(_) => {}
                None => {
                    device_rates.insert(
                        t.device.as_str(),
                        (rate.num(), rate.den(), port.sample_rate.span()),
                    );
                }
            }
        }
    }

    /// A receiver's oscillator, timestamp and LO profile (contracts §3).
    fn receiver_clock(&mut self, r: &crate::model::Receiver, user: &str) {
        use crate::model::{LoCoupling, TimestampModel};
        let ppm = |v: &f64| v.is_finite() && v.abs() < 1953.0;
        if let Some(c) = &r.clock {
            if let Some(o) = &c.offset
                && o.get_ref().get().as_ps() < 0
            {
                self.error(
                    o.span(),
                    format!("{user}: the clock offset must not be negative"),
                );
            }
            if let Some(f) = &c.frequency_error_ppm
                && !ppm(f.get_ref())
            {
                self.error(
                    f.span(),
                    format!(
                        "{user}: frequency_error_ppm must be finite and below 1953 in magnitude"
                    ),
                );
            }
            if let Some(a) = &c.aging_ppb_per_day
                && !(a.get_ref().is_finite() && a.get_ref().abs() <= 1e6)
            {
                self.error(
                    a.span(),
                    format!(
                        "{user}: aging_ppb_per_day must be finite and at most 10^6 in magnitude"
                    ),
                );
            }
            if let Some(w) = &c.random_walk_per_sqrt_s
                && !(w.get_ref().is_finite() && *w.get_ref() >= 0.0 && *w.get_ref() <= 1e-3)
            {
                self.error(
                    w.span(),
                    format!("{user}: random_walk_per_sqrt_s must be between 0 and 1e-3"),
                );
            }
            let h = c
                .update_interval
                .as_ref()
                .map_or(100_000_000_000, |u| u.get_ref().get().as_ps());
            if let Some(u) = &c.update_interval
                && !(1_000_000..=1_000_000_000_000).contains(&h)
            {
                self.error(
                    u.span(),
                    format!("{user}: the clock update interval must be between 1 us and 1 s"),
                );
            }
            if let Some(g) = &c.gpsdo {
                let tau = g
                    .time_constant
                    .as_ref()
                    .map_or(100_000_000_000_000, |t| t.get_ref().get().as_ps());
                if tau / 20 < h {
                    let span = g
                        .time_constant
                        .as_ref()
                        .map_or_else(|| r.name.span(), |t| t.span());
                    self.error(
                        span,
                        format!("{user}: the GPSDO time constant must be at least 20 clock update intervals"),
                    );
                }
                if let Some(n) = &g.pps_noise
                    && n.get_ref().get().as_ps() < 0
                {
                    self.error(
                        n.span(),
                        format!("{user}: the PPS noise must not be negative"),
                    );
                }
            }
        }
        if let Some(t) = &r.timestamp {
            match (t.model, &t.frequency_error_ppm) {
                (TimestampModel::Independent, Some(f)) if !ppm(f.get_ref()) => self.error(
                    f.span(),
                    format!("{user}: the timestamp frequency_error_ppm must be finite and below 1953 in magnitude"),
                ),
                (TimestampModel::Ideal | TimestampModel::SampleCounter, Some(f)) => self.error(
                    f.span(),
                    format!("{user}: only an independent timestamp clock has its own frequency_error_ppm"),
                ),
                _ => {}
            }
        }
        if let Some(l) = &r.lo {
            match (l.coupling, &l.frequency_error_ppm) {
                (LoCoupling::Independent, Some(f)) if !ppm(f.get_ref()) => self.error(
                    f.span(),
                    format!("{user}: the LO frequency_error_ppm must be finite and below 1953 in magnitude"),
                ),
                (LoCoupling::Oscillator, Some(f)) => self.error(
                    f.span(),
                    format!("{user}: an LO coupled to the oscillator has no frequency_error_ppm of its own; use coupling = \"independent\""),
                ),
                _ => {}
            }
        }
    }

    /// Endpoint and kind-specific settings of a sink.
    fn sink(&mut self, k: &crate::model::Sink, attached: usize, user: &str) {
        use crate::model::SinkKind;
        let at = k.name.span();
        let only = |this: &mut Self, present: bool, field: &str, kinds: &str| {
            if present {
                this.error(
                    at.clone(),
                    format!("{user}: `{field}` applies only to {kinds} sinks"),
                );
            }
        };
        let framed = k.kind == SinkKind::ZmqFramed;
        let vita = k.kind == SinkKind::Vita49;
        let preview = k.kind == SinkKind::ZmqPreview;
        only(
            self,
            !framed && k.consumers.is_some(),
            "consumers",
            "zmq_framed",
        );
        only(
            self,
            !framed && k.window_blocks.is_some(),
            "window_blocks",
            "zmq_framed",
        );
        only(
            self,
            !framed && k.window_bytes.is_some(),
            "window_bytes",
            "zmq_framed",
        );
        only(
            self,
            !framed && k.startup_timeout.is_some(),
            "startup_timeout",
            "zmq_framed",
        );
        only(
            self,
            !framed && k.operation_timeout.is_some(),
            "operation_timeout",
            "zmq_framed",
        );
        only(self, !vita && k.mtu.is_some(), "mtu", "vita49");
        only(self, !vita && k.bind.is_some(), "bind", "vita49");
        only(
            self,
            !vita && k.context_interval.is_some(),
            "context_interval",
            "vita49",
        );
        only(
            self,
            !preview && k.queue_blocks.is_some(),
            "queue_blocks",
            "zmq_preview",
        );
        match (&k.endpoint, k.kind) {
            (Some(e), SinkKind::Sigmf) => {
                self.error(e.span(), format!("{user}: a sigmf sink has no endpoint"));
            }
            (None, SinkKind::Sigmf) => {}
            (None, _) => self.error(at.clone(), format!("{user}: this sink needs an endpoint")),
            (Some(e), kind) => {
                let text = e.get_ref().as_str();
                let ok = match kind {
                    // The VITA-49 sender is IPv4 only (its packet size assumes
                    // a 20-byte IP header, contracts §7).
                    SinkKind::Vita49 => text.strip_prefix("udp://").is_some_and(|a| {
                        a.parse::<std::net::SocketAddr>().is_ok_and(|a| a.is_ipv4())
                    }),
                    _ => {
                        text.strip_prefix("tcp://").is_some_and(|a| {
                            a.rsplit_once(':')
                                .is_some_and(|(h, p)| !h.is_empty() && p.parse::<u16>().is_ok())
                        }) || text.strip_prefix("ipc://").is_some_and(|p| !p.is_empty())
                    }
                };
                if !ok {
                    let want = if kind == SinkKind::Vita49 {
                        "udp://<IPv4 address>:<port>"
                    } else {
                        "tcp://<host>:<port> or ipc://<path>"
                    };
                    self.error(e.span(), format!("{user}: endpoint must be {want}"));
                }
            }
        }
        if framed {
            match &k.consumers {
                None => self.error(
                    at.clone(),
                    format!("{user}: a zmq_framed sink needs `consumers`"),
                ),
                Some(c) if c.is_empty() => {
                    self.error(
                        at.clone(),
                        format!("{user}: `consumers` must name at least one consumer"),
                    );
                }
                Some(c) => {
                    let mut seen = std::collections::BTreeSet::new();
                    for name in c {
                        if !seen.insert(name.as_str()) {
                            self.error(
                                name.span(),
                                format!("{user}: consumer \"{}\" is listed twice", name.as_str()),
                            );
                        }
                    }
                }
            }
            if let Some(w) = &k.window_blocks
                && !(1..=4096).contains(w.get_ref())
            {
                self.error(
                    w.span(),
                    format!("{user}: window_blocks must be between 1 and 4096"),
                );
            }
            if let Some(w) = &k.window_bytes
                && *w.get_ref() < 4096
            {
                self.error(
                    w.span(),
                    format!("{user}: window_bytes must be at least 4096"),
                );
            }
            for t in [&k.startup_timeout, &k.operation_timeout]
                .into_iter()
                .flatten()
            {
                if t.get_ref().get().as_ps() <= 0 {
                    self.error(t.span(), format!("{user}: timeouts must be positive"));
                }
            }
        }
        if let Some(m) = &k.mtu
            && !(576..=9000).contains(m.get_ref())
        {
            self.error(
                m.span(),
                format!("{user}: mtu must be between 576 and 9000"),
            );
        }
        if let Some(b) = &k.bind
            && !b
                .get_ref()
                .parse::<std::net::SocketAddr>()
                .is_ok_and(|a| a.is_ipv4())
        {
            self.error(
                b.span(),
                format!("{user}: bind must be <IPv4 address>:<port>"),
            );
        }
        if let Some(c) = &k.context_interval
            && c.get_ref().get().as_ps() <= 0
        {
            self.error(
                c.span(),
                format!("{user}: context_interval must be positive"),
            );
        }
        if let Some(q) = &k.queue_blocks
            && !(1..=4096).contains(q.get_ref())
        {
            self.error(
                q.span(),
                format!("{user}: queue_blocks must be between 1 and 4096"),
            );
        }
        // GNU Radio's ZMQ SUB Source reads one stream per socket.
        if preview && attached > 1 {
            self.error(
                at,
                format!("{user}: a zmq_preview sink carries one channel (one PUB socket per channel); it is attached to {attached}"),
            );
        }
    }
}

impl crate::PropagationSpec {
    /// Check settings without opening files. Resolution checks the material
    /// data against actual carriers, including per-transponder offsets.
    pub fn validate(&self) -> Vec<Diagnostic> {
        let mut errors = Vec::new();
        if let Some(k) = &self.k_factor
            && (!k.get_ref().is_finite() || *k.get_ref() <= 0.0)
        {
            errors.push(
                Diagnostic::new(k.span(), "propagation.k_factor must be finite and positive")
                    .with_help("give a positive number or omit k_factor for 4/3"),
            );
        }
        if let Some(r) = &self.reflection {
            if let Some(table) = &r.table {
                if let Some(preset) = &r.preset {
                    errors.push(
                        Diagnostic::new(
                            table.path.span(),
                            "reflection specifies both preset and table",
                        )
                        .with_note(preset.span(), "preset selected here")
                        .with_help(
                            "remove preset to use the table, or remove table to use the preset",
                        ),
                    );
                }
                if table.path.get_ref().trim().is_empty() {
                    errors.push(
                        Diagnostic::new(table.path.span(), "reflection.table.path is empty")
                            .with_help("give the JSON ground table path relative to the scenario"),
                    );
                }
            }
            if let Some(h) = &r.roughness
                && (!h.get_ref().meters().is_finite() || h.get_ref().meters() < 0.0)
            {
                errors.push(
                    Diagnostic::new(
                        h.span(),
                        "reflection.roughness must be a finite nonnegative distance",
                    )
                    .with_help("give the RMS height with units, e.g. \"0.01 m\""),
                );
            }
        }
        errors
    }
}

impl Scenario {
    /// Validate GNSS settings without opening the navigation file.
    pub fn validate_gnss(&self) -> Vec<Diagnostic> {
        let Some(settings) = &self.gnss else {
            return Vec::new();
        };
        let g = settings.get_ref();
        let mut out = Vec::new();
        let mut error = |span, message: String, help: &str| {
            out.push(Diagnostic::new(span, message).with_help(help))
        };
        const NAME: &str = "name GPS satellites G01 to G32";
        let offset_given = g.gps_utc_offset.is_some()
            || self
                .atmosphere
                .as_ref()
                .is_some_and(|a| a.get_ref().gps_utc_offset.is_some());
        if self.epoch.unix_seconds() < 315_964_800 {
            error(
                g.navigation.path.span(),
                "the scenario epoch is before the start of GPS time".into(),
                "use an epoch on or after 1980-01-06 or omit [gnss]",
            );
        } else if self.epoch.unix_seconds() < 1_483_228_800 && !offset_given {
            error(
                g.navigation.path.span(),
                "a GPS constellation before 2017-01-01 needs an explicit gps_utc_offset".into(),
                "set gnss.gps_utc_offset to GPST minus UTC in seconds at the scenario epoch",
            );
        }
        if g.navigation.path.get_ref().trim().is_empty() {
            error(
                g.navigation.path.span(),
                "gnss.navigation.path is empty".into(),
                "give the path of a RINEX navigation file, relative to this file",
            );
        }
        if let Some(list) = &g.satellites {
            if list.get_ref().is_empty() {
                error(
                    list.span(),
                    "gnss.satellites is empty".into(),
                    "list at least one satellite, or omit satellites to use all of them",
                );
            }
            let mut seen = BTreeSet::new();
            for s in list.get_ref() {
                match crate::gps_prn(s.get_ref()) {
                    None => error(
                        s.span(),
                        format!("\"{}\" is not a GPS satellite", s.get_ref()),
                        NAME,
                    ),
                    Some(prn) if !seen.insert(prn) => error(
                        s.span(),
                        format!("satellite G{prn:02} is listed twice"),
                        "remove the repeated satellite",
                    ),
                    Some(_) => {}
                }
            }
        }
        if let Some(m) = &g.elevation_mask
            && !(0.0..=90.0).contains(&m.get_ref().degrees())
        {
            error(
                m.span(),
                "gnss.elevation_mask is out of range".into(),
                "use 0 to 90 deg, or omit it to receive every satellite the Earth does not hide",
            );
        }
        if let Some(p) = &g.received_power
            && !(-190.0..=-100.0).contains(&p.get_ref().dbw())
        {
            error(
                p.span(),
                "gnss.received_power is out of range".into(),
                "use -190 to -100 dBW; the specified minimum is -158.5 dBW",
            );
        }
        if let Some(offset) = &g.gps_utc_offset {
            if !(0..=60).contains(offset.get_ref()) {
                error(
                    offset.span(),
                    "gnss.gps_utc_offset is out of range".into(),
                    "set GPST minus UTC to an integer from 0 to 60 seconds",
                );
            }
            if self
                .atmosphere
                .as_ref()
                .and_then(|a| a.get_ref().gps_utc_offset.as_ref())
                .is_some_and(|a| a.get_ref() != offset.get_ref())
            {
                error(
                    offset.span(),
                    "gnss.gps_utc_offset differs from atmosphere.gps_utc_offset".into(),
                    "give the offset once, or the same value in both sections",
                );
            }
        }
        const MILLISECOND_PS: u64 = 1_000_000_000;
        if let Some(d) = &g.random_clock_error {
            let ps = d.get_ref().get().as_ps();
            if ps < 0 || ps.unsigned_abs() > MILLISECOND_PS {
                error(
                    d.span(),
                    "gnss.random_clock_error is out of range".into(),
                    "use a standard deviation from 0 to 1 ms",
                );
            }
        }
        let mut seen = BTreeSet::new();
        for c in &g.clock_errors {
            match crate::gps_prn(c.satellite.get_ref()) {
                None => error(
                    c.satellite.span(),
                    format!("\"{}\" is not a GPS satellite", c.satellite.get_ref()),
                    NAME,
                ),
                Some(prn) if !seen.insert(prn) => error(
                    c.satellite.span(),
                    format!("satellite G{prn:02} has two clock errors"),
                    "combine them into one entry",
                ),
                Some(_) => {}
            }
            if let Some(d) = &c.offset
                && d.get_ref().get().as_ps().unsigned_abs() > MILLISECOND_PS
            {
                error(
                    d.span(),
                    "the clock offset is out of range".into(),
                    "use an offset from -1 to 1 ms",
                );
            }
            if let Some(d) = &c.drift_ppb
                && !(-1000.0..=1000.0).contains(d.get_ref())
            {
                error(
                    d.span(),
                    "the clock drift is out of range".into(),
                    "use a drift from -1000 to 1000 ppb",
                );
            }
        }
        // The satellites' names must be free.
        let taken = self
            .platforms
            .iter()
            .map(|p| &p.name)
            .chain(self.emitters.iter().map(|e| &e.name))
            .chain(self.antennas.iter().map(|a| &a.name));
        for name in taken {
            if (1..=32).any(|prn| crate::gps_name(prn) == name.as_str()) {
                error(
                    name.span(),
                    format!(
                        "the name \"{}\" belongs to a satellite of [gnss]",
                        name.as_str()
                    ),
                    "choose another name",
                );
            }
        }
        out
    }

    /// Validate atmosphere settings without opening any input files.
    pub fn validate_atmosphere(&self) -> Vec<Diagnostic> {
        let Some(settings) = &self.atmosphere else {
            return Vec::new();
        };
        let a = settings.get_ref();
        let mut out = Vec::new();
        let mut error = |span, message: &str, help: &str| {
            out.push(Diagnostic::new(span, message).with_help(help))
        };
        if a.troposphere.is_none() && a.ionosphere.is_none() && a.broadcast.is_none() {
            error(
                settings.span(),
                "atmosphere enables no model or broadcast",
                "add [atmosphere.troposphere], [atmosphere.ionosphere] or [atmosphere.broadcast], or omit [atmosphere]",
            );
        }
        if let Some(offset) = &a.gps_utc_offset
            && !(0..=60).contains(offset.get_ref())
        {
            error(
                offset.span(),
                "gps_utc_offset is out of range",
                "set GPST minus UTC to an integer from 0 to 60 seconds",
            );
        }
        if let Some(t) = &a.troposphere {
            if let Some(m) = &t.mapping
                && t.model != crate::TroposphereModel::Saastamoinen
            {
                error(
                    m.span(),
                    "mapping applies only to Saastamoinen",
                    "set model = 'saastamoinen' or remove mapping",
                );
            }
            if let Some(w) = &t.surface {
                // Keep these ranges aligned with iqsim_geo::Troposphere::surface.
                if !(30_000.0..=110_000.0).contains(&w.pressure.get_ref().pascals()) {
                    error(
                        w.pressure.span(),
                        "surface pressure is out of range",
                        "use station pressure from 300 to 1100 hPa",
                    );
                }
                if !(180.0..=340.0).contains(&w.temperature.get_ref().kelvin()) {
                    error(
                        w.temperature.span(),
                        "surface temperature is out of range",
                        "use 180 to 340 K or the equivalent in degC",
                    );
                }
                if !(0.0..=1.0).contains(w.relative_humidity.get_ref()) {
                    error(
                        w.relative_humidity.span(),
                        "relative_humidity is out of range",
                        "use a fraction from 0 to 1, e.g. 0.6 for 60%",
                    );
                }
                if let Some(h) = &w.height
                    && !(-500.0..=9_000.0).contains(&h.get_ref().meters())
                {
                    error(
                        h.span(),
                        "station height is out of range",
                        "use a height above MSL from -500 to 9000 m",
                    );
                }
            }
        }
        let iono = a.ionosphere.as_ref().map(|v| v.get_ref());
        if let Some(section) = &a.ionosphere {
            let i = section.get_ref();
            if i.ionex.is_some() == i.klobuchar.is_some() {
                error(
                    section.span(),
                    "ionosphere needs exactly one physical model",
                    "set either klobuchar or ionex and remove the other key",
                );
            }
            if let Some(file) = &i.ionex
                && file.path.get_ref().trim().is_empty()
            {
                error(
                    file.path.span(),
                    "empty IONEX path",
                    "supply a path to a single-shell IONEX file",
                );
            }
            if let Some(h) = &i.shell_height {
                if i.ionex.is_none() {
                    error(
                        h.span(),
                        "shell_height applies only to IONEX",
                        "remove shell_height or supply ionex instead of klobuchar",
                    );
                } else if !(200_000.0..=1_000_000.0).contains(&h.get_ref().meters()) {
                    error(
                        h.span(),
                        "IONEX shell_height is out of range",
                        "use a shell height from 200 to 1000 km",
                    );
                }
            }
        }
        let truth = iono.and_then(|i| i.klobuchar.as_ref());
        let broadcast = a.broadcast.as_ref().map(|b| &b.klobuchar);
        for k in truth.into_iter().chain(broadcast) {
            for coeff in [&k.alpha, &k.beta] {
                if !coeff.get_ref().iter().all(|v| v.is_finite()) {
                    error(
                        coeff.span(),
                        "Klobuchar coefficients must be finite",
                        "supply four finite coefficients in ascending polynomial order",
                    );
                }
            }
        }
        if let Some(k) = truth.or(broadcast) {
            if self.epoch.unix_seconds() < 315_964_800 {
                error(
                    k.alpha.span(),
                    "the scenario epoch is before the start of GPS time",
                    "use an epoch on or after 1980-01-06 or omit Klobuchar",
                );
            } else if self.epoch.unix_seconds() < 1_483_228_800 && a.gps_utc_offset.is_none() {
                error(
                    k.alpha.span(),
                    "Klobuchar before 2017-01-01 needs an explicit gps_utc_offset",
                    "set atmosphere.gps_utc_offset to GPST minus UTC in seconds at the scenario epoch",
                );
            }
        }
        out
    }
}
