//! Timed SDR input. Only the application supplies a device. Replay binds a verified
//! SigMF reader to the same continuous waveform before the first work list.
use crate::{
    RunError,
    pipeline::{Pacer, WallClock},
    plan::{IqFileSource, ResolveError, ResolvedScenario, RunPlan},
    scene::StaticWaveform,
};
use iqsim_contracts::{hil::RadioModel, manifest::RxRecord};
use iqsim_waveform::ContinuousSource;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{
    fs::{self, File},
    io::{Read, Seek, SeekFrom, Write},
    path::Path,
    sync::mpsc::{self, Receiver},
    thread,
    time::{Duration, Instant},
};

/// Resolved device and exact mapping of sample zero to truth zero.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Config {
    /// Expected radio.
    pub model: RadioModel,
    /// Exact UHD serial.
    pub serial: String,
    /// Device channel.
    pub channel: u32,
    /// Native samples per second as a fraction.
    pub rate: [u64; 2],
    /// Device tuning and emitter RF in microhertz.
    pub center_uhz: i64,
    /// Requested hardware gain.
    pub gain_db: f64,
    /// Simulated power at unit complex amplitude.
    pub full_scale_w: f64,
    /// Fixed output delay.
    pub latency_ps: i64,
    /// Samples in the finite capture.
    pub samples: u64,
}

impl Config {
    pub(crate) fn resolve(
        q: &iqsim_scenario::SdrRxSpec,
        center_uhz: i64,
        full_scale_w: f64,
        duration: i64,
    ) -> Result<Self, ResolveError> {
        let model = RadioModel::parse(&q.model)
            .ok_or_else(|| ResolveError("sdr_rx model must be b205mini or x410".into()))?;
        let caps = model.caps();
        let f = center_uhz as f64 / 1e6;
        let rate = q.sample_rate.get();
        let latency_ps = q.latency.get().as_ps();
        if q.serial.is_empty()
            || !q
                .serial
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || c == '-')
            || latency_ps < 1000
        {
            return Err(ResolveError(
                "sdr_rx needs a device serial and positive latency of at least 1 ns".into(),
            ));
        }
        // Both supported models have symmetric channel counts.
        if q.channel >= caps.tx_channels
            || !(caps.tune_min_hz..=caps.tune_max_hz).contains(&f)
            || rate.num() as f64 / rate.den() as f64 > caps.max_sample_rate
        {
            return Err(ResolveError(format!(
                "sdr_rx channel, frequency or rate exceeds {} limits",
                q.model
            )));
        }
        let samples = (duration as u128 * rate.num() as u128)
            .div_ceil(1_000_000_000_000 * rate.den() as u128) as u64;
        Ok(Self {
            model,
            serial: q.serial.clone(),
            channel: q.channel,
            rate: [rate.num(), rate.den()],
            center_uhz,
            gain_db: q.gain.db(),
            full_scale_w,
            latency_ps,
            samples,
        })
    }
    fn offset(&self, n: u64) -> i128 {
        (n as i128 * 1_000_000_000_000 * self.rate[1] as i128 + self.rate[0] as i128 / 2)
            / self.rate[0] as i128
    }
}

/// Finite, timestamped sc16 source. Errors (including overruns) are terminal.
pub trait Device: Send + 'static {
    /// Arm a timed burst and return its monotonic and device (ps) origins.
    fn start(&mut self, config: &Config) -> Result<(Instant, i64), String>;
    /// Return the count and device timestamp (ps) of the first received pair.
    fn receive(&mut self, buffer: &mut [[i16; 2]]) -> Result<(usize, i64), String>;
}

pub(crate) fn config(s: &ResolvedScenario) -> Option<&Config> {
    s.emitters
        .iter()
        .find_map(|e| e.source.as_ref()?.rx.as_ref())
}
pub(crate) struct Unbound(pub u64);
impl ContinuousSource for Unbound {
    fn len(&self) -> u64 {
        self.0
    }
    fn fill(&mut self, _: u64, _: &mut [[f64; 2]]) -> Result<(), String> {
        Err("sdr_rx requires live capture or verified replay".into())
    }
}
pub(crate) fn bind(plan: &RunPlan, source: impl ContinuousSource + Send + 'static) {
    let i = plan
        .channels
        .iter()
        .position(|&(i, _)| plan.resolved.emitters[i].waveform == "sdr_rx")
        .unwrap();
    let StaticWaveform::Continuous(spec) = &plan.emitters[i].waveform else {
        unreachable!()
    };
    *spec.source.0.lock().unwrap() = Box::new(source);
}

// Publish only complete writes. Absolute reads support retarded, overlapping and
// out-of-order windows without keeping the entire input in memory.
struct Live {
    file: File,
    written: u64,
    len: u64,
    progress: Receiver<Result<u64, String>>,
    /// Why the capture ended. It is sent once, but the streams of a block read in any
    /// order (contracts §19.2) and each must report it.
    failed: Option<String>,
}
impl Live {
    fn wait(&mut self) -> Result<u64, String> {
        if self.failed.is_none() {
            match self.progress.recv() {
                Ok(Ok(written)) => return Ok(written),
                Ok(Err(e)) => self.failed = Some(e),
                Err(_) => self.failed = Some("RX capture stopped".into()),
            }
        }
        Err(self.failed.clone().unwrap_or_default())
    }
}
impl ContinuousSource for Live {
    fn len(&self) -> u64 {
        self.len
    }
    fn fill(&mut self, first: u64, out: &mut [[f64; 2]]) -> Result<(), String> {
        while self.written < first + out.len() as u64 {
            self.written = self.wait()?;
        }
        let mut bytes = vec![0; out.len() * 4];
        self.file
            .seek(SeekFrom::Start(first * 4))
            .and_then(|_| self.file.read_exact(&mut bytes))
            .map_err(|e| e.to_string())?;
        for (y, b) in out.iter_mut().zip(bytes.as_chunks::<4>().0) {
            *y = [
                i16::from_le_bytes([b[0], b[1]]) as f64 / 32768.,
                i16::from_le_bytes([b[2], b[3]]) as f64 / 32768.,
            ];
        }
        Ok(())
    }
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Packet {
    first: u64,
    count: u64,
    device_ps: i64,
}
impl Packet {
    fn check(&self, c: &Config, origin: i64, next: u64) -> Result<u64, String> {
        let end = next
            .checked_add(self.count)
            .filter(|&n| n <= c.samples && n > next)
            .ok_or("RX early stop or invalid count")?;
        if self.first != next
            || (self.device_ps as i128 - origin as i128 - c.offset(next)).abs() > 1
        {
            return Err(format!(
                "RX timestamp gap or overlap at sample {next}: expected {} ps, got {} ps",
                origin as i128 + c.offset(next),
                self.device_ps
            ));
        }
        Ok(end)
    }
}
fn start_delay(c: &Config, command: i64, origin: i64) -> Result<Duration, String> {
    let delta = origin as i128 - command as i128;
    if !(0..=c.latency_ps as i128).contains(&delta) {
        return Err(format!(
            "RX first timestamp {origin} ps outside start budget from {command} ps"
        ));
    }
    Ok(Duration::from_nanos((delta / 1000) as u64))
}

fn metadata(c: &Config, command: i64, origin: i64, packets: &[Packet]) -> Value {
    let accepted = packets.last().map_or(0, |p| p.first + p.count);
    let stop = if accepted == c.samples {
        "sample_count"
    } else {
        "operator_stop"
    };
    json!({
        "global": {
            "core:datatype": "ci16_le",
            "core:sample_rate": c.rate[0] as f64 / c.rate[1] as f64,
            "core:version": "1.2.0",
            "core:num_channels": 1,
            "core:recorder": "iqsim",
            "core:extensions": [{"name":"iqsim","version":"1.0.0","optional":false}],
            "iqsim:source": c,
            "iqsim:command_ps": command,
            "iqsim:device_origin_ps": origin,
            "iqsim:truth_origin_ps": 0,
            "iqsim:packets": packets,
            "iqsim:gap": "none",
            "iqsim:overrun": false,
            "iqsim:stop": stop,
            "iqsim:accepted_samples": accepted
        },
        "captures": [{"core:sample_start":0,"core:frequency":c.center_uhz as f64/1e6}],
        "annotations": []
    })
}

pub(crate) struct Capture {
    epoch: Instant,
    worker: Option<thread::JoinHandle<Result<RxRecord, String>>>,
    cancel: std::sync::Arc<std::sync::atomic::AtomicBool>,
    drained: std::sync::Arc<std::sync::atomic::AtomicBool>,
}
pub(crate) struct InputClock<'a> {
    pub plan: &'a RunPlan,
    pub dir: &'a Path,
    pub device: Option<Box<dyn Device>>,
    pub capture: Option<Capture>,
}
impl Pacer for InputClock<'_> {
    fn arm(&mut self) -> Result<(), RunError> {
        self.capture = Some(Capture::start(
            self.plan,
            self.dir,
            self.device.take().expect("armed once"),
        )?);
        Ok(())
    }
    fn start(&mut self, _: Duration) -> Option<Instant> {
        Some(self.capture.as_ref().expect("armed").epoch)
    }
    fn release(&mut self, b: u64, d: Option<Instant>) -> Result<(), RunError> {
        WallClock.release(b, d)
    }
}
impl Drop for Capture {
    fn drop(&mut self) {
        self.cancel
            .store(true, std::sync::atomic::Ordering::Relaxed);
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
    }
}
impl Capture {
    pub(crate) fn start(
        plan: &RunPlan,
        dir: &Path,
        mut device: Box<dyn Device>,
    ) -> Result<Self, RunError> {
        let c = config(&plan.resolved).unwrap().clone();
        let path = dir.join("rx.sigmf-data");
        let mut data = File::create_new(&path).map_err(io)?;
        let meta = dir.join("rx.sigmf-meta");
        let (tx, progress) = mpsc::channel();
        bind(
            plan,
            Live {
                file: File::open(path).map_err(io)?,
                written: 0,
                len: c.samples,
                progress,
                failed: None,
            },
        );
        let (start, command) = device.start(&c).map_err(RunError::Io)?;
        let (ready, first) = mpsc::channel();
        let cancel = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let stop = cancel.clone();
        let drained = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let early = drained.clone();
        let worker = thread::spawn(move || {
            let result = (|| -> Result<RxRecord, String> {
                let mut packets = Vec::new();
                let mut hash = Sha256::new();
                let mut next = 0;
                let mut origin = command;
                let mut epoch = start + Duration::from_nanos((c.latency_ps / 1000) as u64);
                let mut buf = vec![[0; 2]; 8192];
                let mut bytes = Vec::with_capacity(32768);
                while next < c.samples {
                    if stop.load(std::sync::atomic::Ordering::Relaxed) {
                        return Err("RX cancelled".into());
                    }
                    if early.load(std::sync::atomic::Ordering::Relaxed) {
                        break;
                    }
                    let size = (c.samples - next).min(buf.len() as u64) as usize;
                    let (count, device_ps) = device.receive(&mut buf[..size])?;
                    if count > size {
                        return Err("RX invalid packet length".into());
                    }
                    if next == 0 {
                        origin = device_ps;
                        epoch += start_delay(&c, command, origin)?;
                        ready.send(epoch).map_err(|_| "RX startup cancelled")?;
                    }
                    let packet = Packet {
                        first: next,
                        count: count as u64,
                        device_ps,
                    };
                    let end = packet.check(&c, origin, next)?;
                    bytes.clear();
                    for x in buf[..count].iter().flatten() {
                        bytes.extend(x.to_le_bytes());
                    }
                    hash.update(&bytes);
                    data.write_all(&bytes).map_err(|e| e.to_string())?;
                    if Instant::now() > epoch + Duration::from_nanos((c.offset(next) / 1000) as u64)
                    {
                        return Err(format!("RX latency budget exceeded at sample {next}"));
                    }
                    next = end;
                    packets.push(packet);
                    tx.send(Ok(next)).map_err(|_| "RX reader closed")?;
                }
                data.sync_all().map_err(|e| e.to_string())?;
                let bytes = serde_json::to_vec(&metadata(&c, command, origin, &packets))
                    .map_err(|e| e.to_string())?;
                let mut file = File::create_new(meta).map_err(|e| e.to_string())?;
                file.write_all(&bytes)
                    .and_then(|_| file.sync_all())
                    .map_err(|e| e.to_string())?;
                Ok(RxRecord {
                    data_bytes: next * 4,
                    data_sha256: hex::encode(hash.finalize()),
                    meta_sha256: hex::encode(Sha256::digest(bytes)),
                })
            })();
            if let Err(e) = &result {
                let _ = tx.send(Err(e.clone()));
            }
            result
        });
        let epoch = match first.recv() {
            Ok(epoch) => epoch,
            Err(_) => {
                return Err(RunError::Io(
                    worker
                        .join()
                        .ok()
                        .and_then(Result::err)
                        .unwrap_or_else(|| "RX startup failed".into()),
                ));
            }
        };
        Ok(Self {
            epoch,
            worker: Some(worker),
            cancel,
            drained,
        })
    }
    pub(crate) fn finish(mut self, early: bool) -> Result<RxRecord, RunError> {
        // Every reserved window was consumed. A controlled stop can close
        // acquisition on the next packet boundary without padding the file.
        self.drained
            .store(early, std::sync::atomic::Ordering::Relaxed);
        self.worker
            .take()
            .unwrap()
            .join()
            .map_err(|_| RunError::Io("RX worker failed".into()))?
            .map_err(RunError::Io)
    }
}
fn io(e: std::io::Error) -> RunError {
    RunError::Io(e.to_string())
}

pub(crate) fn verify(
    s: &ResolvedScenario,
    dir: &Path,
    record: Option<&RxRecord>,
    controlled: bool,
) -> Result<Option<IqFileSource>, RunError> {
    let (c, r) = match (config(s), record) {
        (None, None) => return Ok(None),
        (Some(c), Some(r)) => (c, r),
        _ => {
            return Err(RunError::Replay(
                "RX recording does not match scenario".into(),
            ));
        }
    };
    let bad = || RunError::Replay("invalid RX recording, timestamp or decision".into());
    let path = dir.join("rx.sigmf-meta");
    let input = iqsim_io::iq_input::IqInput::open(&path, &dir.join("rx.sigmf-data"))?;
    let bytes = fs::read(path).map_err(io)?;
    if hex::encode(input.summary().sha256) != r.data_sha256
        || input.summary().byte_len != r.data_bytes
        || (r.data_bytes != 4 * c.samples && !controlled)
        || hex::encode(Sha256::digest(&bytes)) != r.meta_sha256
        || hex::encode(input.meta().meta_sha256) != r.meta_sha256
    {
        return Err(bad());
    }
    let v: Value = serde_json::from_slice(&bytes).map_err(|_| bad())?;
    let g = &v["global"];
    let origin = g["iqsim:device_origin_ps"].as_i64().ok_or_else(bad)?;
    let command = g["iqsim:command_ps"].as_i64().ok_or_else(bad)?;
    start_delay(c, command, origin).map_err(RunError::Replay)?;
    let packets: Vec<Packet> =
        serde_json::from_value(g["iqsim:packets"].clone()).map_err(|_| bad())?;
    let mut n = 0;
    for p in &packets {
        n = p.check(c, origin, n).map_err(RunError::Replay)?;
    }
    if n * 4 != r.data_bytes
        || packets.first().map(|p| p.device_ps) != Some(origin)
        || v != metadata(c, command, origin, &packets)
    {
        return Err(bad());
    }
    Ok(Some(IqFileSource {
        // Keep the original timeline and padding. An attempt to read beyond
        // an operator-stopped recording fails in IqFileReader.
        len: c.samples,
        reader: input.reader(64),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_reader_gets_the_capture_fault() {
        let file = std::env::temp_dir().join(format!("iqsim-rx-fault-{}", std::process::id()));
        let (tx, progress) = mpsc::channel();
        let mut live = Live {
            file: File::create(&file).unwrap(),
            written: 0,
            len: 10,
            progress,
            failed: None,
        };
        tx.send(Err("RX overrun".into())).unwrap();
        drop(tx);
        for _ in 0..3 {
            let read = live.fill(0, &mut [[0.0; 2]; 4]);
            assert_eq!(read, Err("RX overrun".into()));
        }
        std::fs::remove_file(file).unwrap();
    }

    #[test]
    fn nonintegral_period_uses_absolute_device_time() {
        let c = Config {
            model: RadioModel::B205mini,
            serial: "a".into(),
            channel: 0,
            rate: [3_000_000, 1],
            center_uhz: 915_000_000_000_000,
            gain_db: 0.,
            full_scale_w: 1.,
            latency_ps: 100_000_000_000,
            samples: 9_000_000,
        };
        let origin = 12_345_678_901_234;
        let first = 6_000_002;
        let mut p = Packet {
            first,
            count: 3,
            device_ps: origin + 2_000_000_666_667,
        };
        assert_eq!(p.check(&c, origin, first).unwrap(), first + 3);
        p.device_ps -= 1;
        assert!(p.check(&c, origin, first).is_ok());
        p.device_ps -= 1;
        assert!(p.check(&c, origin, first).is_err());
        assert!(start_delay(&c, origin, origin - 1).is_err());
        assert!(start_delay(&c, origin, origin + c.latency_ps + 1).is_err());
    }
}
