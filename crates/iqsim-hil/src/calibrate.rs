//! Transmit power calibration (`sim calibrate`, contracts §27).
//!
//! For each frequency and each gain setting, the radio transmits a continuous CW tone
//! `backoff_db` below digital full scale, `tone_offset_hz` above the centre (away from
//! LO leakage). The operator reads the tone's power at the radio's port on an analyzer
//! or power meter and types it in. The table stores
//! `full_scale_dbm = measured + backoff_db`: the power a CW tone at sc16 code 32768
//! would have, which is how an antenna port's `full_scale` is defined (§5.5).
//!
//! The tone runs on its own thread while the operator reads, and ends with an
//! end-of-burst before the radio retunes.

use std::io::{BufRead, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use iqsim_contracts::hil::{CALIBRATION_FORMAT, ChannelCalibration, RadioModel, TxCalibration};

use crate::HilError;
use crate::device::{SendMeta, TxDevice};

/// What to measure.
#[derive(Clone, Debug)]
pub struct CalibrationPlan {
    /// Model.
    pub model: RadioModel,
    /// Motherboard serial (checked against the radio).
    pub serial: String,
    /// Device TX channel.
    pub channel: u32,
    /// TX antenna port.
    pub antenna: String,
    /// Centre frequencies, Hz, strictly increasing.
    pub frequencies_hz: Vec<f64>,
    /// Gain settings, dB, strictly increasing.
    pub gains_db: Vec<f64>,
    /// Tone level below full scale, dB.
    pub backoff_db: f64,
    /// Tone offset from the centre, Hz.
    pub tone_offset_hz: f64,
    /// Sample rate of the tone, S/s.
    pub rate: f64,
    /// Free text for the file (instrument, cables).
    pub instrument: String,
}

/// The tone's interleaved sc16 samples `[start, start + len)`.
fn tone(plan: &CalibrationPlan, start: u64, len: usize) -> Vec<i16> {
    let amplitude = 32768.0 * libm::pow(10.0, -plan.backoff_db / 20.0);
    let step = plan.tone_offset_hz / plan.rate;
    let mut out = Vec::with_capacity(2 * len);
    for n in 0..len as u64 {
        // Phase in cycles, reduced before the angle so it stays exact over long runs.
        let cycles = ((start + n) as f64 * step).fract();
        let angle = cycles * std::f64::consts::TAU;
        out.push(clamp(amplitude * libm::cos(angle)));
        out.push(clamp(amplitude * libm::sin(angle)));
    }
    out
}

fn clamp(x: f64) -> i16 {
    x.round().clamp(-32768.0, 32767.0) as i16
}

/// Transmits the tone until `stop`, then ends the burst.
fn transmit(
    dev: &mut dyn TxDevice,
    plan: &CalibrationPlan,
    stop: &AtomicBool,
) -> Result<(), HilError> {
    const CHUNK: usize = 4096;
    let mut at = 0u64;
    let mut first = true;
    loop {
        let buf = tone(plan, at, CHUNK);
        let meta = SendMeta {
            time: None,
            start_of_burst: first,
            end_of_burst: false,
        };
        let n = dev.send(&[&buf], meta, Duration::from_millis(100))?;
        if n == 0 {
            return Err(HilError::transport(
                "calibrate",
                "radio accepted no tone samples",
            ));
        }
        first = false;
        at += n as u64;
        while let Some(e) = dev.poll_event(Duration::ZERO)? {
            check_event(e.code)?;
        }
        if stop.load(Ordering::Relaxed) {
            break;
        }
    }
    dev.send(
        &[&[]],
        SendMeta {
            time: None,
            start_of_burst: false,
            end_of_burst: true,
        },
        Duration::from_secs(1),
    )?;
    let until = std::time::Instant::now() + Duration::from_secs(2);
    while let Some(e) =
        dev.poll_event(until.saturating_duration_since(std::time::Instant::now()))?
    {
        if e.code == crate::device::EventCode::BurstAck {
            return Ok(());
        }
        check_event(e.code)?;
    }
    Err(HilError::transport(
        "calibrate",
        "no end-of-burst acknowledgement",
    ))
}

fn check_event(code: crate::device::EventCode) -> Result<(), HilError> {
    use crate::device::EventCode::*;
    match code {
        Underflow | UnderflowInPacket => Err(HilError::underflow("calibrate", "tone underflow")),
        TimeError | SeqError | SeqErrorInBurst => Err(HilError::transport(
            "calibrate",
            format!("tone interrupted: {code:?}"),
        )),
        _ => Ok(()),
    }
}

/// Asks for one reading. `None`: the operator quit.
fn read_level(
    input: &mut dyn BufRead,
    prompt: &mut dyn Write,
    question: &str,
) -> Result<Option<f64>, HilError> {
    let io = |e: std::io::Error| HilError::setup("calibrate", e.to_string());
    loop {
        write!(prompt, "{question} ").map_err(io)?;
        prompt.flush().map_err(io)?;
        let mut line = String::new();
        if input.read_line(&mut line).map_err(io)? == 0 {
            return Ok(None);
        }
        let text = line.trim().trim_end_matches("dBm").trim();
        if text.eq_ignore_ascii_case("q") {
            return Ok(None);
        }
        match text.parse::<f64>() {
            Ok(v) if v.is_finite() => return Ok(Some(v)),
            _ => writeln!(
                prompt,
                "  enter the measured power in dBm (e.g. -23.4), or q to quit"
            )
            .map_err(io)?,
        }
    }
}

/// Steps every frequency and gain, transmitting the tone and reading levels from
/// `input` (module docs). The radio must already be open; this sets its rate,
/// antenna, frequency and gain and opens a one-channel streamer.
pub fn calibrate(
    dev: &mut dyn TxDevice,
    plan: &CalibrationPlan,
    input: &mut dyn BufRead,
    prompt: &mut dyn Write,
) -> Result<TxCalibration, HilError> {
    let setup = |m: String| HilError::setup("calibrate", m);
    let io = |e: std::io::Error| HilError::setup("calibrate", e.to_string());
    if !plan.rate.is_finite()
        || plan.rate <= 0.0
        || plan.rate > plan.model.caps().max_sample_rate
        || !plan.backoff_db.is_finite()
        || !(0.0..=60.0).contains(&plan.backoff_db)
    {
        return Err(setup(
            "choose a supported sample rate and 0 to 60 dB of tone backoff".into(),
        ));
    }
    if plan.frequencies_hz.is_empty() || plan.gains_db.len() < 2 {
        return Err(setup(
            "calibration needs at least one frequency and two gains".into(),
        ));
    }
    if !plan.tone_offset_hz.is_finite() || plan.tone_offset_hz.abs() >= plan.rate / 2.0 {
        return Err(setup(format!(
            "the tone offset {} Hz must be inside ±{} Hz (half the rate)",
            plan.tone_offset_hz,
            plan.rate / 2.0
        )));
    }
    let mboard = dev.mboard_name()?;
    if !plan.model.matches_mboard(&mboard) {
        return Err(setup(format!(
            "the radio is a {mboard}, not a {}",
            plan.model.name()
        )));
    }
    let serial = dev.serial()?;
    if serial != plan.serial {
        return Err(setup(format!(
            "the radio's serial is {serial}, not {}",
            plan.serial
        )));
    }
    let ch = plan.channel as usize;
    dev.set_tx_antenna(&plan.antenna, ch)?;
    dev.set_tx_rate(plan.rate, ch)?;
    let rate = dev.tx_rate(ch)?;
    if !rate.is_finite() || (rate - plan.rate).abs() > plan.rate * crate::session::RATE_TOLERANCE {
        return Err(setup(format!(
            "requested {} S/s, radio negotiated {rate} S/s",
            plan.rate
        )));
    }
    dev.open_stream(&[ch])?;
    let mut grid = Vec::with_capacity(plan.frequencies_hz.len());
    for &f in &plan.frequencies_hz {
        dev.tune(f, ch)?;
        let actual = dev.tx_freq(ch)?;
        if !actual.is_finite() || (actual - f).abs() > crate::session::FREQUENCY_TOLERANCE_HZ {
            return Err(setup(format!(
                "requested {f} Hz, radio tuned to {actual} Hz"
            )));
        }
        let mut row = Vec::with_capacity(plan.gains_db.len());
        for &g in &plan.gains_db {
            dev.set_tx_gain(g, ch)?;
            let gain = dev.tx_gain(ch)?;
            if (gain - g).abs() > 1e-6 {
                return Err(setup(format!(
                    "the radio set gain {gain} dB instead of {g} dB; choose gains on its gain step"
                )));
            }
            let stop = AtomicBool::new(false);
            let question = format!(
                "[{} MHz, gain {g} dB] tone at {:.6} MHz, {} dB below full scale: measured dBm?",
                f / 1e6,
                (actual + plan.tone_offset_hz) / 1e6,
                plan.backoff_db
            );
            let reading = std::thread::scope(|s| {
                let tx = s.spawn(|| transmit(&mut *dev, plan, &stop));
                let r = read_level(input, prompt, &question);
                stop.store(true, Ordering::Relaxed);
                let sent = tx
                    .join()
                    .unwrap_or_else(|_| Err(setup("the tone thread panicked".into())));
                sent.and(r)
            })?;
            let Some(level) = reading else {
                return Err(setup(
                    "calibration stopped before the last point; nothing written".into(),
                ));
            };
            row.push(level + plan.backoff_db);
        }
        grid.push(row);
    }
    let channel = ChannelCalibration {
        channel: plan.channel,
        antenna: plan.antenna.clone(),
        frequencies_hz: plan.frequencies_hz.clone(),
        gains_db: plan.gains_db.clone(),
        full_scale_dbm: grid,
    };
    channel.validate().map_err(|e| {
        setup(format!(
            "{e}: a level did not rise with gain; check the readings and repeat"
        ))
    })?;
    writeln!(
        prompt,
        "calibrated channel {} over {} points",
        plan.channel,
        plan.frequencies_hz.len() * plan.gains_db.len()
    )
    .map_err(io)?;
    Ok(TxCalibration {
        format: CALIBRATION_FORMAT.to_owned(),
        model: plan.model,
        serial: plan.serial.clone(),
        instrument: plan.instrument.clone(),
        backoff_db: plan.backoff_db,
        tone_offset_hz: plan.tone_offset_hz,
        channels: vec![channel],
    })
}

/// Adds or replaces `new`'s channels in `existing` (same model and serial, same
/// backoff and tone offset).
pub fn merge(mut existing: TxCalibration, new: TxCalibration) -> Result<TxCalibration, String> {
    if existing.model != new.model || existing.serial != new.serial {
        return Err(format!(
            "the existing file is for a {} with serial {}, not this {} with serial {}",
            existing.model.name(),
            existing.serial,
            new.model.name(),
            new.serial
        ));
    }
    if existing.backoff_db != new.backoff_db || existing.tone_offset_hz != new.tone_offset_hz {
        return Err("the existing file used a different backoff or tone offset".into());
    }
    for c in new.channels {
        existing.channels.retain(|x| x.channel != c.channel);
        existing.channels.push(c);
    }
    existing.channels.sort_by_key(|c| c.channel);
    if !new.instrument.is_empty() {
        existing.instrument = new.instrument;
    }
    existing.validate()?;
    Ok(existing)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fake::{FakeDevice, FakeSettings};

    fn plan() -> CalibrationPlan {
        CalibrationPlan {
            model: RadioModel::B205mini,
            serial: "31A5F00".into(),
            channel: 0,
            antenna: "TX/RX".into(),
            frequencies_hz: vec![915e6, 920e6],
            gains_db: vec![0.0, 40.0, 80.0],
            backoff_db: 10.0,
            tone_offset_hz: 100e3,
            rate: 1e6,
            instrument: "test".into(),
        }
    }

    #[test]
    fn steps_frequency_and_gain_and_records_full_scale() {
        let (mut dev, log) = FakeDevice::new(FakeSettings::new("B205mini", "31A5F00", 1), "");
        let input = b"-70\n-30\n0\nnonsense\n-71 dBm\n-31\n-1\n".to_vec();
        let mut prompt = Vec::new();
        let cal = calibrate(&mut dev, &plan(), &mut &input[..], &mut prompt).unwrap();
        assert_eq!(
            cal.channels[0].full_scale_dbm,
            vec![vec![-60.0, -20.0, 10.0], vec![-61.0, -21.0, 9.0]]
        );
        assert!(
            String::from_utf8(prompt)
                .unwrap()
                .contains("enter the measured power")
        );
        let log = log.lock().unwrap();
        // Every point ends its burst before the radio retunes.
        let eobs = log.sends.iter().filter(|s| s.meta.end_of_burst).count();
        assert_eq!(eobs, 6);
        assert!(log.calls.contains(&"freq 0 920000000".to_owned()));
        cal.validate().unwrap();
    }

    #[test]
    fn quitting_writes_nothing_and_bad_tables_are_refused() {
        let (mut dev, _) = FakeDevice::new(FakeSettings::new("B205mini", "31A5F00", 1), "");
        let err = calibrate(&mut dev, &plan(), &mut &b"-70\nq\n"[..], &mut Vec::new()).unwrap_err();
        assert!(err.message.contains("nothing written"));
        let (mut dev, _) = FakeDevice::new(FakeSettings::new("B205mini", "31A5F00", 1), "");
        let err = calibrate(
            &mut dev,
            &plan(),
            &mut &b"-70\n-80\n-90\n-1\n-2\n-3\n"[..],
            &mut Vec::new(),
        )
        .unwrap_err();
        assert!(err.message.contains("did not rise with gain"));
        let (mut dev, _) = FakeDevice::new(FakeSettings::new("B205mini", "OTHER", 1), "");
        assert!(calibrate(&mut dev, &plan(), &mut &b""[..], &mut Vec::new()).is_err());
    }

    #[test]
    fn the_tone_is_backed_off_from_full_scale() {
        let p = plan();
        let t = tone(&p, 0, 10);
        let a = 32768.0 * libm::pow(10.0, -0.5);
        assert_eq!(t[0], a.round() as i16);
        assert_eq!(t[1], 0);
        // Continuous across chunks.
        assert_eq!(tone(&p, 5, 1), t[10..12].to_vec());
    }

    #[test]
    fn merge_replaces_a_channel() {
        let (mut dev, _) = FakeDevice::new(FakeSettings::new("B205mini", "31A5F00", 1), "");
        let input = b"-70\n-30\n0\n-71\n-31\n-1\n";
        let a = calibrate(&mut dev, &plan(), &mut &input[..], &mut Vec::new()).unwrap();
        let mut b = a.clone();
        b.channels[0].full_scale_dbm[0][0] = -65.0;
        let m = merge(a.clone(), b).unwrap();
        assert_eq!(m.channels.len(), 1);
        assert_eq!(m.channels[0].full_scale_dbm[0][0], -65.0);
        let mut other = a.clone();
        other.serial = "X".into();
        assert!(merge(a, other).is_err());
    }
}
