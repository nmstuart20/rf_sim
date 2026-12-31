//! The GPS L1 C/A constellation of a `[gnss]` section (contracts §33).
//!
//! `resolve_gnss` reads the RINEX navigation file and turns each satellite into an
//! ordinary platform, mount and emitter of the resolved scenario:
//!
//! - the platform follows the broadcast orbit ([`BroadcastOrbit`]);
//! - the emitter plays the satellite's chips ([`iqsim_waveform::gps_l1ca::L1ca`]), which
//!   carry the same quantised ephemerides;
//! - [`Satellite`] adds what other emitters do not have: a transmit clock that differs
//!   from true time, and a visibility rule ([`crate::geometry`]).
//!
//! Satellite time is true GPS time plus the clock terms of the message, Δt_SV − T_GD,
//! plus the scenario's extra clock error, which no message states.

use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Arc;

use iqsim_antenna::Isoflux;
use iqsim_core::{AcqInstant, ClockMap, NoiseStream, SampleIndex, StreamId, StreamKind, TruthTime};
use iqsim_geo::SPEED_OF_LIGHT_M_S;
use iqsim_geo::atmosphere::delay::GPS_UTC_OFFSET_S;
use iqsim_geo::gnss::rinex::quantize_klobuchar;
use iqsim_geo::gnss::{
    BroadcastOrbit, Ephemeris, FRAME_S, GPS_EPOCH_UNIX_S, NavFile, Rinex, SatelliteClock, WEEK_S,
};
use iqsim_scenario::{Diagnostic, Scenario, gps_name, gps_prn};
use iqsim_waveform::gps_l1ca::{CHIP_RATE_HZ, ClockEphemeris, IonoUtc, L1_UHZ, Lnav};
use serde::Serialize;

use crate::antenna::{ResolvedAntenna, ResolvedAntennaModel, ResolvedMount};
use crate::geometry::VISIBILITY_STEP_PS;
use crate::plan::{
    Generator, ResolvedEmitter, ResolvedIqSource, ResolvedResponse, check_input, entity_id,
};
use crate::scene::SceneError;

/// Name of the satellites' antenna. The dot keeps it apart from scenario names.
const ANTENNA: &str = "gnss.isoflux";
/// The satellites' only mount.
const MOUNT: &str = "l1";
/// Peak gain of the satellite antenna, dBi. Only the product with the transmit power
/// matters inside the Earth's disc.
const PEAK_GAIN_DBI: f64 = 13.0;
/// Default received power, dBW: the minimum of IS-GPS-200N Table 3-Va for the L1 C/A
/// signal, at a 0 dBic antenna and 5° elevation (3.3.1.6).
const RECEIVED_POWER_DBW: f64 = -158.5;
/// The satellite's band limit φ is flat over the 20.46 MHz L1 bandwidth of 3.3.1.1 and
/// 80 dB down at ±15.345 MHz.
const RESPONSE: ResolvedResponse = ResolvedResponse {
    passband_edge_uhz: 10_230_000_000_000,
    stopband_edge_uhz: 15_345_000_000_000,
    stopband_atten_mdb: 80_000,
    group_delay_ps: 0,
};
/// Rate at which φ is sampled, Hz.
pub(crate) const RESPONSE_RATE_HZ: u64 = 40_920_000;
/// A run may receive what was sent up to this long before the epoch, ps: more than the
/// longest light time and a receiver clock that starts early.
const LEAD_PS: i64 = 1_000_000_000_000;
/// Part of [`LEAD_PS`] kept for light time and filter support, ps.
const LIGHT_TIME_PS: i64 = 300_000_000_000;
const PS_PER_S: i128 = 1_000_000_000_000;

/// A satellite's clock against true time.
#[derive(Clone, Debug, PartialEq)]
pub struct TransmitClock {
    /// The broadcast clock terms, by ephemeris set.
    pub orbit: Arc<BroadcastOrbit>,
    /// Extra error at the epoch, s.
    pub offset_s: f64,
    /// Extra error's rate, s/s.
    pub rate: f64,
}

impl TransmitClock {
    /// Satellite time minus true time at the true instant `t`, and the index of the
    /// ephemeris set in use.
    pub fn at(&self, t: AcqInstant) -> (SatelliteClock, usize) {
        let broadcast = self.orbit.l1_clock(t);
        let seconds = t.ps().as_ps() as f64 * 1e-12;
        (
            SatelliteClock {
                offset_s: broadcast.offset_s + (self.offset_s + self.rate * seconds),
                rate: broadcast.rate + self.rate,
            },
            self.orbit.set_at(t),
        )
    }
}

/// What a navigation satellite's path has beyond an ordinary emitter's.
#[derive(Clone, Debug, PartialEq)]
pub struct Satellite {
    /// The transmit clock.
    pub clock: TransmitClock,
    /// Lowest elevation at which a receiver receives it, radians. `None`: whenever the
    /// Earth does not hide it.
    pub elevation_mask_rad: Option<f64>,
}

/// One data set of a satellite in the resolved scenario. The file's hash covers the
/// parameters themselves.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct ResolvedEphemeris {
    /// Issue of data, clock.
    pub iodc: i64,
    /// Reference time, GPS seconds since 1980.
    pub toe_gps_s: i64,
    /// First second on the air, GPS seconds since 1980.
    pub from_gps_s: i64,
}

/// One transmitted satellite.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedSatellite {
    /// PRN.
    pub prn: u8,
    /// Its platform and emitter.
    pub name: String,
    /// The data sets used in the run.
    pub ephemerides: Vec<ResolvedEphemeris>,
    /// Extra clock error at the epoch, s (given plus drawn).
    pub clock_error_s: f64,
    /// Extra clock drift, s/s.
    pub clock_drift: f64,
    /// Orbit and clock.
    #[serde(skip)]
    pub orbit: Arc<BroadcastOrbit>,
}

/// The resolved `[gnss]` section.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedGnss {
    /// Absolute path of the navigation file.
    pub path: String,
    /// Its length, bytes.
    pub byte_len: u64,
    /// SHA-256 of its bytes.
    pub sha256: String,
    /// `rinex-nav/` and the version.
    pub format: String,
    /// GPST minus UTC, s.
    pub gps_utc_offset_s: i64,
    /// Elevation mask, degrees.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub elevation_mask_deg: Option<f64>,
    /// Power at a 0 dBic antenna, dBW.
    pub received_power_dbw: f64,
    /// Page 18 message integers: Klobuchar α.
    pub alpha: [i64; 4],
    /// Klobuchar β.
    pub beta: [i64; 4],
    /// A₀, A₁, t_ot, WN_t, Δt_LS, WN_LSF, DN and Δt_LSF.
    pub utc: [i64; 8],
    /// Truth time of the first chip, ps.
    pub start_ps: i64,
    /// The satellites, by PRN.
    pub satellites: Vec<ResolvedSatellite>,
    /// Satellites of the file whose ephemerides do not cover the run.
    pub omitted: Vec<String>,
}

/// The parts of the resolved scenario that a constellation adds.
pub(crate) struct Constellation {
    pub(crate) gnss: ResolvedGnss,
    pub(crate) antenna: ResolvedAntenna,
    pub(crate) mount: ResolvedMount,
    pub(crate) emitters: Vec<ResolvedEmitter>,
}

impl ResolvedGnss {
    /// The [`Satellite`] of emitter `name`, if it is one.
    pub(crate) fn satellite(&self, name: &str) -> Option<Satellite> {
        let s = self.satellites.iter().find(|s| s.name == name)?;
        Some(Satellite {
            clock: TransmitClock {
                orbit: Arc::clone(&s.orbit),
                offset_s: s.clock_error_s,
                rate: s.clock_drift,
            },
            elevation_mask_rad: self.elevation_mask_deg.map(f64::to_radians),
        })
    }

    /// Checks that a stream whose first acquisition is at `first_ps` hears only
    /// transmitted chips.
    pub(crate) fn check_start(&self, first_ps: i64) -> Result<(), String> {
        if first_ps < LIGHT_TIME_PS - LEAD_PS {
            return Err(format!(
                "the first acquisition, {first_ps} ps from the epoch, is before the GNSS \
                 signals start; reduce the receiver clock's negative offset to 0.7 s"
            ));
        }
        Ok(())
    }
}

/// The message form of an ephemeris.
fn clock_ephemeris(from_gps_s: i64, e: &Ephemeris) -> ClockEphemeris {
    ClockEphemeris {
        from_gps_s,
        codes_on_l2: e.codes_on_l2,
        ura_index: e.ura_index,
        health: e.health,
        iodc: e.iodc,
        l2p_flag: e.l2p_flag,
        tgd: e.tgd,
        toc: e.toc,
        af2: e.af2,
        af1: e.af1,
        af0: e.af0,
        iode: e.iode,
        crs: e.crs,
        delta_n: e.delta_n,
        m0: e.m0,
        cuc: e.cuc,
        e: e.e,
        cus: e.cus,
        sqrt_a: e.sqrt_a,
        toe: e.toe,
        fit_flag: e.fit_flag,
        cic: e.cic,
        omega0: e.omega0,
        cis: e.cis,
        i0: e.i0,
        crc: e.crc,
        omega: e.omega,
        omega_dot: e.omega_dot,
        idot: e.idot,
    }
}

/// Almanac health of PRN 1 to 32: that of the satellite's first data set in the file, or
/// all ones for a satellite without one (20.3.3.5.1.3).
fn health(file: &NavFile) -> [u8; 32] {
    let mut out = [0b11_1111; 32];
    let mut first = [i64::MAX; 32];
    for e in &file.ephemerides {
        let i = usize::from(e.prn - 1);
        if e.toe_gps_s() < first[i] {
            first[i] = e.toe_gps_s();
            out[i] = e.health as u8;
        }
    }
    out
}

/// Page 18 of a run that starts in GPS week `week`.
fn iono_utc(file: &NavFile, klobuchar: ([i64; 4], [i64; 4]), week: i64, gps_utc_s: i64) -> IonoUtc {
    let [a0, a1, tot, wnt] = file.utc.unwrap_or([0, 0, 0, week]);
    // A change of leap seconds counts only if it is still to come. Without one, the
    // future count equals the present one.
    let future = file
        .leap
        .filter(|l| l.current == gps_utc_s)
        .and_then(|l| l.change)
        .filter(|&[_, at, day]| (week..=week + 127).contains(&at) && (1..=7).contains(&day));
    let [dt_lsf, wn_lsf, dn] = future.unwrap_or([gps_utc_s, wnt, 1]);
    IonoUtc {
        alpha: klobuchar.0,
        beta: klobuchar.1,
        a0,
        a1,
        tot,
        wnt,
        dt_ls: gps_utc_s,
        wn_lsf,
        dn,
        dt_lsf,
    }
}

/// One draw from the satellite's own stream, zero mean and standard deviation 1.
fn draw(seed: u64, entity: u32) -> f64 {
    let stream = NoiseStream::new(
        seed,
        entity,
        StreamId::new(StreamKind::SatelliteClockError, 0),
    );
    // Each component of a noise sample has variance ½.
    f64::from(stream.sample(SampleIndex::new(0)).0) * core::f64::consts::SQRT_2
}

/// Reads the navigation file and builds the constellation of a run whose trajectories
/// are evaluated until `until`.
pub(crate) fn resolve_gnss(
    s: &Scenario,
    base: &Path,
    until: TruthTime,
) -> Result<Option<Constellation>, Diagnostic> {
    let Some(settings) = &s.gnss else {
        return Ok(None);
    };
    if let Some(d) = s.validate_gnss().into_iter().next() {
        return Err(d);
    }
    let g = settings.get_ref();
    let input = base.join(g.navigation.path.get_ref());
    let error = |why: String| {
        Diagnostic::new(
            g.navigation.path.span(),
            format!("navigation file {}: {why}", input.display()),
        )
        .with_help("supply a readable RINEX 2.10, 2.11 or 3.02 to 3.05 file with GPS records")
    };
    let path = std::path::absolute(&input).map_err(|e| error(e.to_string()))?;
    check_input(&path, "GNSS navigation").map_err(|e| error(e.0))?;
    let bytes = std::fs::read(&path).map_err(|e| error(e.to_string()))?;
    let path = path
        .to_str()
        .ok_or_else(|| error("expected a UTF-8 path".into()))?
        .to_owned();
    let file = Rinex::parse(&String::from_utf8_lossy(&bytes)).map_err(|e| error(e.to_string()))?;

    let atmosphere = s.atmosphere.as_ref().map(|a| a.get_ref());
    let gps_utc_offset_s = g
        .gps_utc_offset
        .as_ref()
        .or(atmosphere.and_then(|a| a.gps_utc_offset.as_ref()))
        .map_or(GPS_UTC_OFFSET_S, |v| *v.get_ref());
    let klobuchar = match atmosphere.and_then(|a| a.broadcast.as_ref()) {
        Some(b) => {
            let (alpha, beta) = (&b.klobuchar.alpha, &b.klobuchar.beta);
            quantize_klobuchar(*alpha.get_ref(), *beta.get_ref()).map_err(|why| {
                Diagnostic::new(alpha.span(), format!("broadcast Klobuchar: {why}"))
                    .with_help("use coefficients that fit the eight-bit fields of the message")
            })?
        }
        None => file.klobuchar.unwrap_or_default(),
    };

    let mut by_prn: BTreeMap<u8, Vec<Ephemeris>> = BTreeMap::new();
    for e in &file.ephemerides {
        by_prn.entry(e.prn).or_default().push(*e);
    }
    let (unix_s, nanos) = (s.epoch.unix_seconds(), s.epoch.nanosecond());
    let from = TruthTime::from_ps(-LEAD_PS);
    let orbit = |prn: u8| -> Result<Result<Arc<BroadcastOrbit>, i64>, Diagnostic> {
        let orbit = BroadcastOrbit::new(&by_prn[&prn], unix_s, nanos, gps_utc_offset_s)
            .map_err(|e| error(e.to_string()))?;
        Ok(orbit.check_coverage(from, until).map(|()| Arc::new(orbit)))
    };
    let mut orbits: Vec<(u8, Arc<BroadcastOrbit>)> = Vec::new();
    let mut omitted = Vec::new();
    if let Some(list) = &g.satellites {
        for item in list.get_ref() {
            let prn = gps_prn(item.get_ref()).expect("validated");
            let fail = |why: String| {
                Diagnostic::new(item.span(), format!("satellite G{prn:02}: {why}"))
                    .with_help("remove the satellite, or supply a file with its ephemerides from 1 s before the epoch to past the end of the run")
            };
            if !by_prn.contains_key(&prn) {
                return Err(fail("the navigation file has no record of it".into()));
            }
            let orbit = orbit(prn)?.map_err(|t| {
                let utc = t - gps_utc_offset_s + GPS_EPOCH_UNIX_S;
                fail(format!(
                    "no ephemeris is valid at {utc} UTC Unix seconds ({} s from the epoch)",
                    utc - unix_s
                ))
            })?;
            orbits.push((prn, orbit));
        }
    } else {
        for &prn in by_prn.keys() {
            match orbit(prn)? {
                Ok(orbit) => orbits.push((prn, orbit)),
                Err(_) => omitted.push(format!("G{prn:02}")),
            }
        }
    }
    orbits.sort_by_key(|o| o.0);
    let Some((_, first)) = orbits.first() else {
        let toe = |f: fn(i64, i64) -> i64| {
            let times = file.ephemerides.iter().map(Ephemeris::toe_gps_s);
            times.reduce(f).unwrap_or(0) - gps_utc_offset_s + GPS_EPOCH_UNIX_S
        };
        return Err(error(format!(
            "no satellite has ephemerides for the whole run; the file's reference times are \
             {} to {} UTC Unix seconds and the epoch is {unix_s}",
            toe(i64::min),
            toe(i64::max)
        ))
        .with_help("move the epoch into the file's time span, or supply the file of that day"));
    };

    // Whole message frames from before the first chip received to after the last.
    let epoch = first.epoch_gps_ps();
    let gps_s = |t: TruthTime| (epoch + i128::from(t.as_ps())).div_euclid(PS_PER_S) as i64;
    let start_gps_s = gps_s(from).div_euclid(FRAME_S) * FRAME_S;
    let end_gps_s = (gps_s(until) + 1).div_euclid(FRAME_S) * FRAME_S + FRAME_S;
    let start_ps = i64::try_from(i128::from(start_gps_s) * PS_PER_S - epoch)
        .map_err(|_| error("the run is too long".into()))?;
    let iono_utc = iono_utc(
        &file,
        klobuchar,
        gps_s(TruthTime::EPOCH).div_euclid(WEEK_S),
        gps_utc_offset_s,
    );
    let health = health(&file);

    let received_power_dbw = g
        .received_power
        .as_ref()
        .map_or(RECEIVED_POWER_DBW, |p| p.get_ref().dbw());
    // Free-space loss over the range that the pattern is normalised to.
    let wavelengths = Isoflux::edge_range_m() * (L1_UHZ as f64 * 1e-6) / SPEED_OF_LIGHT_M_S;
    let loss_db = 20.0 * libm::log10(4.0 * core::f64::consts::PI * wavelengths);
    let power_w = libm::exp10((received_power_dbw + loss_db - PEAK_GAIN_DBI) / 10.0);
    let sigma_s = g
        .random_clock_error
        .as_ref()
        .map_or(0.0, |d| d.get_ref().get().as_ps() as f64 * 1e-12);

    let mut satellites = Vec::new();
    let mut emitters = Vec::new();
    for (prn, orbit) in orbits {
        let name = gps_name(prn);
        let entity = entity_id(&name);
        let given = g
            .clock_errors
            .iter()
            .find(|c| gps_prn(c.satellite.get_ref()) == Some(prn));
        let offset = given
            .and_then(|c| c.offset.as_ref())
            .map_or(0.0, |d| d.get_ref().get().as_ps() as f64 * 1e-12);
        let drift = given
            .and_then(|c| c.drift_ppb.as_ref())
            .map_or(0.0, |d| *d.get_ref() * 1e-9);
        let random = if sigma_s > 0.0 {
            sigma_s * draw(s.seed, entity)
        } else {
            0.0
        };
        let used = orbit.sets_between(from, until);
        let message = Arc::new(Lnav {
            sets: used
                .iter()
                .map(|s| clock_ephemeris(s.from_gps_s, &s.ephemeris))
                .collect(),
            iono_utc,
            health,
        });
        let position = iqsim_geo::Trajectory::state_at(&*orbit, TruthTime::EPOCH)
            .map_err(|e| error(e.to_string()))?
            .position;
        emitters.push(ResolvedEmitter {
            name: name.clone(),
            platform: name.clone(),
            position_ecef_m: [position.x, position.y, position.z],
            carrier_uhz: L1_UHZ,
            power_w,
            mount: Some(MOUNT.to_owned()),
            waveform: "gps_l1ca".to_owned(),
            source: Some(ResolvedIqSource {
                generator: Some(Generator::GpsL1Ca {
                    prn,
                    start_gps_s,
                    end_gps_s,
                    message,
                }),
                rx: None,
                meta_path: String::new(),
                data_path: String::new(),
                datatype: "generated".to_owned(),
                rate_num: CHIP_RATE_HZ,
                rate_den: 1,
                sample_count: (end_gps_s - start_gps_s) as u64 * CHIP_RATE_HZ,
                start_ps,
                end: "stop".to_owned(),
                normalization: "full_scale".to_owned(),
                scale: 1.0,
                peak: 1.0,
                response: RESPONSE,
                data_byte_len: 0,
                data_sha256: String::new(),
                meta_byte_len: 0,
                meta_sha256: String::new(),
            }),
            behavior: "always_on".to_owned(),
            entity_id: entity,
            radar: None,
            dme: None,
            mode_s_address: None,
            pulse: None,
            periodic: None,
            responder: None,
            ssr_interrogator: None,
            mode_ac_transponder: None,
        });
        satellites.push(ResolvedSatellite {
            prn,
            name,
            ephemerides: used
                .iter()
                .map(|s| ResolvedEphemeris {
                    iodc: s.ephemeris.iodc,
                    toe_gps_s: s.ephemeris.toe_gps_s(),
                    from_gps_s: s.from_gps_s,
                })
                .collect(),
            clock_error_s: offset + random,
            clock_drift: drift,
            orbit,
        });
    }
    let u = iono_utc;
    Ok(Some(Constellation {
        gnss: ResolvedGnss {
            path,
            byte_len: bytes.len() as u64,
            sha256: iqsim_contracts::sha256_hex(&bytes),
            format: format!("rinex-nav/{}.{:02}", file.version / 100, file.version % 100),
            gps_utc_offset_s,
            elevation_mask_deg: g.elevation_mask.as_ref().map(|m| m.get_ref().degrees()),
            received_power_dbw,
            alpha: u.alpha,
            beta: u.beta,
            utc: [u.a0, u.a1, u.tot, u.wnt, u.dt_ls, u.wn_lsf, u.dn, u.dt_lsf],
            start_ps,
            satellites,
            omitted,
        },
        antenna: ResolvedAntenna {
            name: ANTENNA.to_owned(),
            model: ResolvedAntennaModel::Isoflux {
                peak_gain_dbi: PEAK_GAIN_DBI,
                polarization: "rhcp".to_owned(),
            },
        },
        mount: ResolvedMount {
            name: MOUNT.to_owned(),
            antenna: ANTENNA.to_owned(),
            lever_arm_m: [0.0; 3],
            orientation_deg: [0.0; 3],
        },
        emitters,
    }))
}

/// Lint reads and checks the navigation file, with the run's nominal end.
pub(crate) fn lint_gnss(s: &Scenario, base: &Path) -> Vec<Diagnostic> {
    let duration = s
        .render
        .as_ref()
        .map_or(0, |r| r.duration.get_ref().get().as_ps());
    let c = match resolve_gnss(s, base, TruthTime::from_ps(duration)) {
        Ok(Some(c)) => c.gnss,
        Ok(None) => return Vec::new(),
        Err(d) => return vec![d],
    };
    let g = s.gnss.as_ref().expect("resolved").get_ref();
    let mut out = Vec::new();
    if !c.omitted.is_empty() {
        out.push(
            Diagnostic::warning(
                g.navigation.path.span(),
                format!(
                    "the navigation file does not cover the run for {}: they are not transmitted",
                    c.omitted.join(", ")
                ),
            )
            .with_help("list gnss.satellites to choose satellites, or supply a complete file"),
        );
    }
    if c.alpha == [0; 4] && c.beta == [0; 4] && s.atmosphere.is_none() {
        out.push(
            Diagnostic::warning(
                g.navigation.path.span(),
                "the message carries zero Klobuchar coefficients, for which GNSS-SDR substitutes its own defaults",
            )
            .with_help("add [atmosphere.broadcast] coefficients, or a file whose header has them"),
        );
    }
    out
}

/// The columns of a stream's `receiver_track` in the truth record.
pub(crate) const TRACK_COLUMNS: [&str; 8] = [
    "time_ps",
    "x_m",
    "y_m",
    "z_m",
    "vx_m_s",
    "vy_m_s",
    "vz_m_s",
    "oscillator_error_s",
];

/// The columns of a satellite's `link_track` in the truth record.
pub(crate) const LINK_COLUMNS: [&str; 5] = [
    "time_ps",
    "received_power_dbw",
    "rx_gain_dbi",
    "elevation_deg",
    "rx_blocked",
];

/// The truth record's `gnss` section (contracts §33.8). For each stream: the antenna's
/// phase centre at every multiple of the truth-state interval, taken as receive time, and
/// for each satellite the receive-time intervals `[from, to)`, in whole seconds from the
/// epoch and limited to the run, in which it is received, with its level at the same
/// instants while it is.
pub(crate) fn truth(plan: &crate::plan::RunPlan) -> Result<serde_json::Value, SceneError> {
    let interval = plan.resolved.truth_state_interval_ps.max(1);
    let mut streams = Vec::new();
    for s in &plan.streams {
        let last = SampleIndex::new(s.resolved.sample_count.saturating_sub(1));
        let start = s.clock.instant(SampleIndex::ZERO)?;
        let end = s.clock.instant(last)?;
        // Every multiple of the interval inside the stream.
        let from = start.ps().as_ps() + i64::from(start.frac() > 0);
        let from = from.div_euclid(interval) + i64::from(from.rem_euclid(interval) > 0);
        let to = end.ps().as_ps().div_euclid(interval);
        let ticks = || (from..=to).map(|k| k * interval);
        let rm = &s.scene.receiver_mount;
        let receiver = Arc::new(iqsim_geo::Mounted::new(
            Arc::clone(&s.scene.receiver),
            rm.lever_arm_body_m,
        )?);
        let mut track = Vec::new();
        for t in ticks() {
            let at = AcqInstant::from_truth_time(TruthTime::from_ps(t));
            let (p, v) = {
                let state = iqsim_geo::Trajectory::state_at(&*receiver, TruthTime::from_ps(t))?;
                (state.position, state.velocity)
            };
            let error = s
                .clock
                .oscillator_time_error(s.clock.index_at_or_after(at)?)?;
            // Q64.64 ps.
            let error = libm::ldexp(error as f64, -64) * 1e-12;
            track.push(serde_json::json!([t, p.x, p.y, p.z, v.x, v.y, v.z, error]));
        }

        let second = |t: AcqInstant| t.ps().as_ps().div_euclid(VISIBILITY_STEP_PS);
        let (first, last) = (second(start), second(end));
        let mut satellites = Vec::new();
        for (i, e) in s.scene.emitters.iter().enumerate() {
            let Some(satellite) = &e.satellite else {
                continue;
            };
            let geometry = crate::geometry::PathGeometry {
                rx: Arc::clone(&receiver) as Arc<dyn iqsim_geo::Trajectory>,
                tx: Arc::new(iqsim_geo::Lookback::new(
                    Arc::clone(&e.trajectory),
                    iqsim_geo::MAX_LOOKBACK,
                )?),
            };
            let mut visible: Vec<[i64; 2]> = Vec::new();
            for t in first..=last {
                let seen = crate::geometry::visible(satellite, &geometry, t).map_err(|error| {
                    SceneError::Fit {
                        index: i,
                        block: 0,
                        error,
                    }
                })?;
                match visible.last_mut() {
                    _ if !seen => {}
                    Some(v) if v[1] == t => v[1] = t + 1,
                    _ => visible.push([t, t + 1]),
                }
            }

            let carrier_hz = e.carrier_uhz as f64 * 1e-6;
            let fail = |message: String| SceneError::Antenna { index: i, message };
            let antennas = iqsim_antenna::link::LinkAntennas {
                tx: e.mount.installation(carrier_hz).map_err(fail)?,
                rx: rm.installation(carrier_hz).map_err(fail)?,
            };
            let mut levels = Vec::new();
            for t in ticks() {
                let sec = t.div_euclid(VISIBILITY_STEP_PS);
                if !visible.iter().any(|v| (v[0]..v[1]).contains(&sec)) {
                    continue;
                }
                let lt = geometry.at(AcqInstant::from_truth_time(TruthTime::from_ps(t)))?;
                let gain = antennas.evaluate(&lt);
                let lambda = SPEED_OF_LIGHT_M_S / carrier_hz;
                let friis = lambda / (4.0 * std::f64::consts::PI * lt.range_m);
                let power = e.power_w * friis * friis * gain.gain.norm_sqr();
                // A gain of exactly zero is null, as in `links`.
                let db = |x: f64| (x > 0.0).then(|| 10.0 * libm::log10(x));
                levels.push(serde_json::json!([
                    t,
                    db(power),
                    db(gain.rx_gain),
                    crate::geometry::receiver_elevation(&lt.tx, &lt.rx)?.to_degrees(),
                    gain.state.rx_blocked,
                ]));
            }
            satellites.push(serde_json::json!({
                "emitter": plan.channel_name(i),
                "visible_s": visible,
                "link_track": levels,
            }));
        }
        streams.push(serde_json::json!({
            "stream": s.resolved.id,
            "receiver_track": track,
            "satellites": satellites,
        }));
    }
    Ok(serde_json::json!({
        "receiver_track_columns": TRACK_COLUMNS,
        "link_track_columns": LINK_COLUMNS,
        "streams": streams,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::Value;

    const FILE: &str = include_str!("../../../examples/gnss/brdc1800_24n_subset.24n");
    const LNAV: &str = include_str!("../../../tests/reference/gnss/lnav.json");

    /// Every subframe of the independent encoder, word for word: subframes 1 to 3 of four
    /// satellites, all 25 pages of 4 and 5, and the frames around a week change.
    #[test]
    fn messages_match_the_reference_encoder() {
        let file = Rinex::parse(FILE).unwrap();
        let reference: Value = serde_json::from_str(LNAV).unwrap();
        let message = |sets| Lnav {
            sets,
            iono_utc: iono_utc(&file, file.klobuchar.unwrap(), 2320, 18),
            health: health(&file),
        };
        let mut count = 0;
        for name in [
            "ephemeris_subframes",
            "cycle_subframes",
            "week_boundary_subframes",
        ] {
            for r in reference[name].as_array().unwrap() {
                let int = |k: &str| r[k].as_i64().unwrap();
                let start = int("week") * WEEK_S + int("tow_s");
                let frame = start - (int("subframe_id") - 1) * 6;
                // The record under test, transmitted from this frame on.
                let of_prn = |e: &&Ephemeris| i64::from(e.prn) == int("prn");
                let e = file.ephemerides.iter().filter(of_prn).find(|e| {
                    r.get("toe_sow").is_none()
                        || (e.toe * 16, e.iodc) == (int("toe_sow"), int("iodc"))
                });
                let words = message(vec![clock_ephemeris(frame, e.unwrap())]).subframe(start);
                let want: Vec<u32> = r["words"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|w| u32::from_str_radix(w.as_str().unwrap(), 16).unwrap())
                    .collect();
                assert_eq!(words.as_slice(), want, "{name} {r}");
                count += 1;
            }
        }
        assert_eq!(count, 102);
    }

    #[test]
    fn leap_seconds_count_only_when_they_are_to_come() {
        let mut file = Rinex::parse(FILE).unwrap();
        let k = file.klobuchar.unwrap();
        let get = |file: &NavFile, offset| {
            let u = iono_utc(file, k, 2320, offset);
            (u.dt_ls, u.wn_lsf, u.dn, u.dt_lsf)
        };
        assert_eq!(get(&file, 18), (18, 2321, 1, 18));
        let leap = |week| {
            Some(iqsim_geo::gnss::rinex::Leap {
                current: 18,
                change: Some([19, week, 7]),
            })
        };
        file.leap = leap(2340);
        assert_eq!(get(&file, 18), (18, 2340, 7, 19));
        // The run uses another offset, or the change is past.
        assert_eq!(get(&file, 17), (17, 2321, 1, 17));
        file.leap = leap(1929);
        assert_eq!(get(&file, 18), (18, 2321, 1, 18));
    }
}
