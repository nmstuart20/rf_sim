//! Hardware-in-the-loop resolution (contracts §27).
//!
//! `[[hil.devices]]` and `[[hil.tx]]` resolve into [`ResolvedHil`]: each radio with
//! its UHD arguments, references and calibration file identity, and each mapped
//! antenna port with the radio frequency (after an optional converter), the path
//! loss to the device under test and the TX gain the calibration table gives for the
//! port's full scale. The record is part of the resolved scenario, so a different
//! mapping or calibration is a different run, but nothing in it reaches IQ samples:
//! the antenna-port stream renders exactly as without hardware (§5.5).
//!
//! The runtime never talks to a radio. It hands this plan and the antenna-port
//! blocks to a [`HardwareSink`] the executable supplies (iqsim-hil), and paces the
//! pipeline with [`crate::pipeline::DevicePaced`]: the sink's blocking sends are the
//! device's backpressure.

use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

use iqsim_contracts::hil::{
    CALIBRATION_FORMAT, HilRecord, PATH_LOSS_FORMAT, PathLossTable, RadioModel, TxCalibration,
};
use iqsim_contracts::sha256_hex;
/// The sample blocks a [`HardwareSink`] receives.
pub use iqsim_receiver::Samples;
use iqsim_scenario::{Diagnostic, Injection, LossSide, Scenario};
use serde::Serialize;

use crate::offline::RunError;
use crate::plan::{ResolveError, check_input};

/// The required sink that carries every transmitted antenna port to the radios.
pub const HIL_SINK: &str = "hil.tx";

/// Default lead before the timed start, ps (500 ms).
pub const DEFAULT_START_DELAY_PS: i64 = 500_000_000_000;
/// Default accepted level error at the DUT, dB.
pub const DEFAULT_LEVEL_TOLERANCE_DB: f64 = 0.25;

/// The identity of an input file.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct FileIdentity {
    /// Absolute path.
    pub path: String,
    /// Byte length.
    pub byte_len: u64,
    /// SHA-256 of the bytes.
    pub sha256: String,
}

/// Every radio and mapping of a run.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedHil {
    /// Radios with at least one mapping, in scenario order.
    pub devices: Vec<ResolvedRadio>,
    /// Mappings, in scenario order.
    pub tx: Vec<ResolvedTx>,
}

/// One radio.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedRadio {
    /// Scenario name.
    pub name: String,
    /// Model.
    pub model: RadioModel,
    /// Motherboard serial.
    pub serial: String,
    /// The full UHD device argument string (`serial=…[,master_clock_rate=…][,extra]`).
    pub args: String,
    /// 10 MHz source (`internal`, `external`, `gpsdo`).
    pub clock_source: String,
    /// PPS source.
    pub time_source: String,
    /// Configured master clock, µHz (`None`: the model default or UHD's choice).
    pub master_clock_uhz: Option<i64>,
    /// Host links connected.
    pub links: u32,
    /// Lead before the timed start, ps.
    pub start_delay_ps: i64,
    /// Accepted level error at the DUT, dB.
    pub level_tolerance_db: f64,
    /// The calibration file.
    pub calibration: FileIdentity,
    /// The parsed calibration (not serialized: its identity is).
    #[serde(skip)]
    pub calibration_data: Arc<TxCalibration>,
}

impl ResolvedRadio {
    /// Whether the radio takes an external or GPSDO PPS (timed starts on whole
    /// seconds of a shared timebase).
    pub fn shared_time(&self) -> bool {
        self.time_source != "internal"
    }
}

/// One element of the RF path between the radio and the DUT.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedLoss {
    /// Label.
    pub name: String,
    /// `port` or `device` side of a converter.
    pub at: String,
    /// The loss at that side's frequency, dB.
    pub loss_db: f64,
    /// The loss table, when tabulated.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub table: Option<FileIdentity>,
}

/// One antenna port transmitted on one radio channel.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedTx {
    /// Antenna-port stream id.
    pub stream: String,
    /// Radio name.
    pub device: String,
    /// Radio TX channel.
    pub channel: u32,
    /// Radio TX antenna port.
    pub antenna: String,
    /// The antenna port's centre (at the DUT), µHz.
    pub port_center_uhz: i64,
    /// The radio's tuned centre (the IF with a converter), µHz.
    pub device_center_uhz: i64,
    /// Converter LO, µHz.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub converter_lo_uhz: Option<i64>,
    /// Whether the converter inverts the spectrum (the sink sends the conjugate).
    pub inverted: bool,
    /// Sample rate (numerator, denominator), S/s.
    pub rate: (u64, u64),
    /// B_out bandwidth, µHz (the radio's analog filter is set at least this wide).
    pub bandwidth_uhz: i64,
    /// The antenna port's full scale (at the DUT), dBm.
    pub target_full_scale_dbm: f64,
    /// The RF path, in order.
    pub losses: Vec<ResolvedLoss>,
    /// Their sum, dB.
    pub path_loss_db: f64,
    /// Full scale needed at the radio's port: target + path loss, dBm.
    pub device_full_scale_dbm: f64,
    /// The TX gain the calibration gives for it, dB (before UHD's coercion).
    pub planned_gain_db: f64,
}

fn read_identity(path: &Path, owner: &str) -> Result<(FileIdentity, Vec<u8>), String> {
    let abs = std::path::absolute(path).map_err(|e| format!("{}: {e}", path.display()))?;
    check_input(&abs, owner).map_err(|e| e.0)?;
    let bytes = std::fs::read(&abs).map_err(|e| format!("{}: {e}", abs.display()))?;
    Ok((
        FileIdentity {
            path: abs.display().to_string(),
            byte_len: bytes.len() as u64,
            sha256: sha256_hex(&bytes),
        },
        bytes,
    ))
}

/// Resolves the `[hil]` section, reading every calibration and loss table. Every
/// problem is a diagnostic at its source span, so `sim lint` reports the same errors
/// resolution would.
pub fn resolve_hil(
    scenario: &Scenario,
    base: &Path,
) -> Result<Option<ResolvedHil>, Vec<Diagnostic>> {
    let Some(h) = &scenario.hil else {
        return Ok(None);
    };
    if h.tx.is_empty() {
        return Ok(None);
    }
    let mut errors = Vec::new();
    let mut devices = Vec::new();
    for d in &h.devices {
        if !h.tx.iter().any(|t| t.device.as_str() == d.name.as_str()) {
            continue;
        }
        let Some(model) = RadioModel::parse(d.model.get_ref()) else {
            continue; // validation reports it
        };
        let owner = format!("radio \"{}\"", d.name.as_str());
        let path = base.join(d.calibration.get_ref());
        let read = read_identity(&path, &owner).and_then(|(id, bytes)| {
            let text = String::from_utf8(bytes).map_err(|e| e.to_string())?;
            TxCalibration::from_json(&text).map(|c| (id, c))
        });
        let (identity, cal) = match read {
            Ok(x) => x,
            Err(e) => {
                errors.push(
                    Diagnostic::new(
                        d.calibration.span(),
                        format!("{owner}: calibration {}: {e}", path.display()),
                    )
                    .with_help(format!(
                        "give a readable {CALIBRATION_FORMAT} file, as `sim calibrate` writes it"
                    )),
                );
                continue;
            }
        };
        if cal.model != model || cal.serial != *d.serial.get_ref() {
            errors.push(
                Diagnostic::new(
                    d.calibration.span(),
                    format!(
                        "{owner}: the calibration is for a {} with serial {}, not this {} with serial {}",
                        cal.model.name(),
                        cal.serial,
                        model.name(),
                        d.serial.get_ref()
                    ),
                )
                .with_help("calibrate this radio with `sim calibrate` and name that file; calibration does not carry over between units"),
            );
            continue;
        }
        let mcr = d
            .master_clock_rate
            .as_ref()
            .map(|m| m.get_ref().as_micro_hz());
        let mcr_text = mcr.map(format_hz);
        let mut args = format!("serial={}", d.serial.get_ref());
        if let Some(m) = &mcr_text {
            args.push_str(&format!(",master_clock_rate={m}"));
        }
        if let Some(extra) = d
            .args
            .as_ref()
            .map(|a| a.get_ref().trim())
            .filter(|a| !a.is_empty())
        {
            args.push(',');
            args.push_str(extra);
        }
        devices.push(ResolvedRadio {
            name: d.name.as_str().to_owned(),
            model,
            serial: d.serial.get_ref().clone(),
            args,
            clock_source: d.clock_source.name().to_owned(),
            time_source: d.time_source.name().to_owned(),
            master_clock_uhz: mcr,
            links: d.links.as_ref().map_or(1, |l| *l.get_ref()),
            start_delay_ps: d
                .start_delay
                .as_ref()
                .map_or(DEFAULT_START_DELAY_PS, |s| s.get_ref().get().as_ps()),
            level_tolerance_db: d
                .level_tolerance
                .as_ref()
                .map_or(DEFAULT_LEVEL_TOLERANCE_DB, |t| t.get_ref().db()),
            calibration: identity,
            calibration_data: Arc::new(cal),
        });
    }

    let mut tx = Vec::new();
    for t in &h.tx {
        let owner = format!("hil.tx entry for port \"{}\"", t.port.as_str());
        let (Some(radio), Some(port)) = (
            devices.iter().find(|d| d.name == t.device.as_str()),
            scenario
                .antenna_ports
                .iter()
                .find(|a| a.name.as_str() == t.port.as_str()),
        ) else {
            continue;
        };
        let channel = *t.channel.get_ref();
        let port_uhz = port.center_frequency.get_ref().as_micro_hz();
        let (device_uhz, lo, inverted) = match &t.converter {
            None => (port_uhz, None, false),
            Some(c) => {
                let lo = c.lo.get_ref().as_micro_hz();
                match c.injection {
                    Injection::Low => (port_uhz - lo, Some(lo), false),
                    Injection::High => (lo - port_uhz, Some(lo), true),
                }
            }
        };
        let mut losses = Vec::new();
        let mut path_loss = 0.0;
        for l in &t.losses {
            let at_uhz = match l.at {
                LossSide::Port => port_uhz,
                LossSide::Device => device_uhz,
            };
            let (loss_db, table) = match (&l.loss, &l.table) {
                (Some(g), None) => (g.get_ref().db(), None),
                (None, Some(p)) => {
                    let path = base.join(p.get_ref());
                    let read = read_identity(&path, &owner).and_then(|(id, bytes)| {
                        let text = String::from_utf8(bytes).map_err(|e| e.to_string())?;
                        let table = PathLossTable::from_json(&text)?;
                        let loss = table.loss_at(at_uhz as f64 / 1e6)?;
                        Ok((loss, id))
                    });
                    match read {
                        Ok((loss, id)) => (loss, Some(id)),
                        Err(e) => {
                            errors.push(
                                Diagnostic::new(
                                    p.span(),
                                    format!(
                                        "{owner}: loss \"{}\" table {}: {e}",
                                        l.name.as_str(),
                                        path.display()
                                    ),
                                )
                                .with_help(format!(
                                    "give a readable {PATH_LOSS_FORMAT} file covering {} MHz",
                                    at_uhz as f64 / 1e12
                                )),
                            );
                            continue;
                        }
                    }
                }
                _ => continue, // validation reports it
            };
            path_loss += loss_db;
            losses.push(ResolvedLoss {
                name: l.name.as_str().to_owned(),
                at: match l.at {
                    LossSide::Port => "port",
                    LossSide::Device => "device",
                }
                .to_owned(),
                loss_db,
                table,
            });
        }
        let target = port.full_scale.map_or(0.0, |p| p.dbm());
        let device_fs = target + path_loss;
        let device_hz = device_uhz as f64 / 1e6;
        let antenna = t
            .antenna
            .as_ref()
            .map_or(radio.model.caps().tx_antennas[0], |a| a.get_ref().as_str());
        let planned = match radio.calibration_data.channel(channel) {
            Some(c) if c.antenna != antenna => Err(format!(
                "channel {channel} was calibrated on {}, requested {antenna}",
                c.antenna
            )),
            None => Err(format!(
                "the calibration of radio \"{}\" has no channel {channel}",
                radio.name
            )),
            Some(c) => c.gain_for(device_hz, device_fs),
        };
        let planned_gain_db = match planned {
            Ok(g) => g,
            Err(e) => {
                errors.push(
                    Diagnostic::new(t.channel.span(), format!(
                        "{owner}: {e} (port full scale {target:.2} dBm + {path_loss:.2} dB path loss = {device_fs:.2} dBm needed at the radio)"
                    ))
                    .with_help("calibrate the channel over this frequency and a gain range reaching that level (`sim calibrate`), change the port's full_scale, or add or remove attenuation"),
                );
                continue;
            }
        };
        let rate = port.sample_rate.get_ref().get();
        tx.push(ResolvedTx {
            stream: port.name.as_str().to_owned(),
            device: radio.name.clone(),
            channel,
            antenna: antenna.to_owned(),
            port_center_uhz: port_uhz,
            device_center_uhz: device_uhz,
            converter_lo_uhz: lo,
            inverted,
            rate: (rate.num(), rate.den()),
            bandwidth_uhz: port.bandwidth.get_ref().as_micro_hz(),
            target_full_scale_dbm: target,
            losses,
            path_loss_db: path_loss,
            device_full_scale_dbm: device_fs,
            planned_gain_db,
        });
    }
    if errors.is_empty() {
        Ok(Some(ResolvedHil { devices, tx }))
    } else {
        Err(errors)
    }
}

/// `40000000` or `30720000.5`: a µHz frequency as decimal hertz for UHD arguments.
fn format_hz(uhz: i64) -> String {
    let (whole, frac) = (uhz / 1_000_000, uhz % 1_000_000);
    if frac == 0 {
        whole.to_string()
    } else {
        format!("{whole}.{}", format!("{frac:06}").trim_end_matches('0'))
    }
}

/// Resolution of the `[hil]` section as a [`ResolveError`].
pub(crate) fn resolve_for_run(
    scenario: &Scenario,
    base: &Path,
) -> Result<Option<ResolvedHil>, ResolveError> {
    resolve_hil(scenario, base).map_err(|errors| {
        ResolveError(
            errors
                .iter()
                .map(|d| d.message.clone())
                .collect::<Vec<_>>()
                .join("; "),
        )
    })
}

/// The `sim lint` pass over the files `[hil]` names (validation covers the rest).
pub(crate) fn lint_hil(scenario: &Scenario, base: &Path) -> Vec<Diagnostic> {
    resolve_hil(scenario, base).err().unwrap_or_default()
}

/// One block for the radios: the transmitted antenna-port streams, in
/// [`ResolvedHil::tx`] order.
pub struct HardwareBlock<'a> {
    /// Zero-based block number.
    pub number: u64,
    /// Samples of each mapping's stream (sc16).
    pub streams: Vec<&'a Samples>,
}

/// The output record path of a transmitted stream: `uhd:<radio>/<channel>#<stream>`.
pub fn record_path(hil: &ResolvedHil, stream: &str) -> String {
    hil.tx.iter().find(|t| t.stream == stream).map_or_else(
        || format!("uhd#{stream}"),
        |t| format!("uhd:{}/{}#{stream}", t.device, t.channel),
    )
}

/// What a finished hardware sink reports.
pub struct HardwareOutput {
    /// Per stream in [`ResolvedHil::tx`] order: (samples sent, SHA-256 hex of the
    /// stream's sc16 little-endian sample bytes, before any converter inversion).
    pub recordings: Vec<(u64, String)>,
    /// What the radios did, for the manifest's `hil` record.
    pub record: HilRecord,
}

/// A sink that owns real radios (contracts §27). It runs on the required-delivery
/// worker. `deliver` blocks while the radios' buffers are full: that backpressure is
/// the run's pacing. Any underflow, late start or failed send is an error.
pub trait HardwareSink: Send {
    /// Sends one block to every radio.
    fn deliver(&mut self, block: HardwareBlock<'_>) -> Result<(), RunError>;
    /// Ends every burst, waits for the radios to confirm it, and reports.
    fn finish(self: Box<Self>, deadline: Option<Instant>) -> Result<HardwareOutput, RunError>;
}

/// Builds the run's hardware sink from the resolved plan. The executable supplies
/// it, so the runtime needs no hardware dependency.
pub type HardwareFactory<'a> =
    dyn FnOnce(&ResolvedHil) -> Result<Box<dyn HardwareSink>, RunError> + 'a;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uhd_frequencies_are_exact_decimal_hertz() {
        assert_eq!(format_hz(40_000_000_000_000), "40000000");
        assert_eq!(format_hz(30_720_000_500_000), "30720000.5");
        assert_eq!(format_hz(1_000_001), "1.000001");
    }
}
