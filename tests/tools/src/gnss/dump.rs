//! Reader of the tracking dump of GNSS-SDR 0.0.22 (`Tracking_1C.dump=true`): one file per
//! channel of packed little-endian 112-byte records, one per code period until bit
//! synchronisation and one per 20 ms data bit after it.

/// Bytes per record: five correlator magnitudes, prompt I and Q (f32); the sample count
/// (u64); carrier phase (f64); eleven f32, of which the ninth is C/N0 and the tenth the
/// carrier lock test; the sample count again (f64); PRN (u32), time of week (u64), week (u32).
const RECORD: usize = 112;
const SAMPLE: usize = 28;
const DOPPLER: usize = 44;
const CN0: usize = DOPPLER + 8 * 4;
const LOCK_TEST: usize = CN0 + 4;
const PRN: usize = 96;
/// A longer silence ends an arc.
const GAP_S: f64 = 0.1;
/// So does a Doppler jump: a channel that followed noise found the satellite. A turn at 60°
/// of bank changes the Doppler by 90 Hz per second.
const JUMP_HZ: f64 = 500.0;
/// Spacing of the kept C/N0 values.
const KEEP_S: f64 = 0.0195;
/// Noise alone averages 0 on the carrier lock test, a satellite at 33 dB-Hz 0.57. Over
/// [`LOCK_S`], 1991 arcs of noise reached 0.24 at most and the weakest satellite 0.42.
const LOCKED: f64 = 0.4;
/// Time over which the lock test is averaged.
const LOCK_S: f64 = 1.0;
/// Records come once per code period, 1 ms, until the channel has found the data bits, and
/// once per bit, 20 ms, after that.
const BIT_S: f64 = 0.015;

/// One satellite tracked without interruption by one channel.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackedArc {
    /// Satellite number.
    pub prn: u32,
    /// First record, seconds since the first sample of the recording. For a signal, the
    /// noise that the channel followed before it is left out.
    pub first_s: f64,
    /// Last record: where the channel lost the satellite, or the end of the recording.
    pub last_s: f64,
    /// (time, C/N0 in dB-Hz) about every 20 ms, smoothed by GNSS-SDR over half a second.
    pub cn0: Vec<(f64, f64)>,
    /// The highest mean over a second of the carrier lock test, cos 2φ; 0 for a shorter arc.
    pub lock_test: f64,
    /// When the channel had found the data bits, from which on its C/N0 counts. A loop that
    /// locked half a cycle per millisecond beside the carrier never finds them.
    pub synced_s: Option<f64>,
}

impl TrackedArc {
    /// Whether this was a signal and not a channel that followed noise for a while.
    pub fn is_signal(&self) -> bool {
        self.lock_test > LOCKED
    }

    /// Sets the lock test from all records of the arc, (time, value), and drops the noise
    /// before the first second in lock. Means are over time: the 1 ms records of a few
    /// seconds of noise outnumber the 20 ms records of a minute of signal.
    fn finish(&mut self, records: &[(f64, f64)]) {
        let mut best: Option<f64> = None;
        let mut start = None;
        let (mut area, mut end) = (0.0, 0);
        for (k, &(from, value)) in records.iter().enumerate() {
            while end + 1 < records.len() && records[end].0 - from < LOCK_S - 1e-9 {
                area += records[end].1 * (records[end + 1].0 - records[end].0);
                end += 1;
            }
            let span = records[end].0 - from;
            if span < LOCK_S - 1e-9 {
                break;
            }
            let mean = area / span;
            best = Some(best.map_or(mean, |b: f64| b.max(mean)));
            if start.is_none() && mean > LOCKED {
                start = Some(from);
            }
            area -= value * (records[k + 1].0 - from);
        }
        self.lock_test = best.unwrap_or(0.0);
        if let Some(from) = start {
            self.first_s = from;
            self.cn0.retain(|&(t, _)| t >= from);
        }
    }
}

/// Reads one channel's file. An incomplete last record is dropped.
///
/// # Errors
/// A satellite number outside 1–32 or a sample count that runs backwards: not such a file.
pub fn read_tracking_dump(bytes: &[u8], sample_rate_hz: f64) -> Result<Vec<TrackedArc>, String> {
    let f32_at = |r: &[u8], at: usize| {
        f64::from(f32::from_le_bytes([r[at], r[at + 1], r[at + 2], r[at + 3]]))
    };
    let mut arcs: Vec<TrackedArc> = Vec::new();
    let mut records: Vec<(f64, f64)> = Vec::new();
    let mut last_doppler = 0.0;
    for (n, r) in bytes.as_chunks::<RECORD>().0.iter().enumerate() {
        let prn = u32::from_le_bytes([r[PRN], r[PRN + 1], r[PRN + 2], r[PRN + 3]]);
        if !(1..=32).contains(&prn) {
            return Err(format!("tracking dump record {n}: satellite {prn}"));
        }
        let mut sample = [0; 8];
        sample.copy_from_slice(&r[SAMPLE..SAMPLE + 8]);
        let t = u64::from_le_bytes(sample) as f64 / sample_rate_hz;
        let (cn0, lock) = (f32_at(r, CN0), f32_at(r, LOCK_TEST));
        let doppler = f32_at(r, DOPPLER);
        let jump = (doppler - last_doppler).abs() > JUMP_HZ;
        last_doppler = doppler;
        if arcs.last().is_some_and(|a| t < a.last_s) {
            return Err(format!("tracking dump record {n}: time runs backwards"));
        }
        match arcs.last_mut() {
            Some(a) if a.prn == prn && t - a.last_s < GAP_S && !jump => {
                if t - a.last_s > BIT_S {
                    a.synced_s.get_or_insert(t);
                }
                a.last_s = t;
                records.push((t, lock));
                if a.cn0.last().is_none_or(|&(last, _)| t - last >= KEEP_S) {
                    a.cn0.push((t, cn0));
                }
            }
            last => {
                if let Some(a) = last {
                    a.finish(&records);
                }
                records.clear();
                records.push((t, lock));
                arcs.push(TrackedArc {
                    prn,
                    first_s: t,
                    last_s: t,
                    cn0: vec![(t, cn0)],
                    lock_test: 0.0,
                    synced_s: None,
                });
            }
        }
    }
    if let Some(a) = arcs.last_mut() {
        a.finish(&records);
    }
    Ok(arcs)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(sample: u64, cn0: f32, lock: f32, prn: u32) -> Vec<u8> {
        let mut r = vec![0; RECORD];
        r[SAMPLE..SAMPLE + 8].copy_from_slice(&sample.to_le_bytes());
        r[CN0..CN0 + 4].copy_from_slice(&cn0.to_le_bytes());
        r[LOCK_TEST..LOCK_TEST + 4].copy_from_slice(&lock.to_le_bytes());
        r[PRN..PRN + 4].copy_from_slice(&prn.to_le_bytes());
        r
    }

    #[test]
    fn arcs_end_at_gaps_and_satellite_changes() {
        let mut bytes = Vec::new();
        // 1 ms records, then 20 ms ones, a 0.5 s gap, and another satellite on noise.
        for k in 0..100 {
            bytes.extend(record(4000 * k, 40.0, 0.9, 7));
        }
        for k in 0..50 {
            bytes.extend(record(400_000 + 80_000 * k, 44.0, 1.0, 7));
        }
        for k in 0..60 {
            bytes.extend(record(6_320_000 + 80_000 * k, 45.0, 1.0, 7));
        }
        for k in 0..2000 {
            bytes.extend(record(11_120_000 + 4000 * k, 31.0, 0.01, 9));
        }
        bytes.extend([0; 40]);
        let arcs = read_tracking_dump(&bytes, 4e6).unwrap();
        let ends: Vec<_> = arcs.iter().map(|a| (a.prn, a.first_s, a.last_s)).collect();
        assert_eq!(ends, [(7, 0.0, 1.08), (7, 1.58, 2.76), (9, 2.78, 4.779)]);
        assert_eq!(
            arcs.iter().map(TrackedArc::is_signal).collect::<Vec<_>>(),
            [true, true, false]
        );
        assert_eq!(arcs[0].cn0.len(), 5 + 50);
        assert_eq!(arcs[0].cn0.last(), Some(&(1.08, 44.0)));
        // The best second starts 80 ms in: 20 ms at 0.9 and the rest at 1.
        assert!((arcs[0].lock_test - 0.998).abs() < 1e-6);
        assert_eq!(arcs[0].synced_s, Some(0.12));
        assert_eq!(arcs[2].synced_s, None);
    }

    #[test]
    fn a_doppler_jump_separates_noise_from_the_satellite() {
        let mut bytes = Vec::new();
        for k in 0..200u64 {
            let (cn0, lock, doppler) = if k < 100 {
                (30.0, 0.0, 9800.0 + k as f32)
            } else {
                (45.0, 0.95, -5250.0)
            };
            let mut r = record(80_000 * k, cn0, lock, 30);
            r[DOPPLER..DOPPLER + 4].copy_from_slice(&f32::to_le_bytes(doppler));
            bytes.extend(r);
        }
        let arcs = read_tracking_dump(&bytes, 4e6).unwrap();
        let signal: Vec<_> = arcs.iter().map(|a| (a.first_s, a.is_signal())).collect();
        assert_eq!(signal, [(0.0, false), (2.0, true)]);
    }

    #[test]
    fn noise_before_the_signal_hides_neither_it_nor_its_start() {
        // 6 s on noise at 1 ms, 30 s of signal at 20 ms, and no jump between them.
        let mut bytes = Vec::new();
        for k in 0..6000 {
            bytes.extend(record(4000 * k, 30.0, 0.0, 30));
        }
        for k in 0..1500 {
            bytes.extend(record(24_000_000 + 80_000 * k, 45.0, 0.95, 30));
        }
        let arcs = read_tracking_dump(&bytes, 4e6).unwrap();
        assert_eq!(arcs.len(), 1);
        let a = &arcs[0];
        // The first second whose mean passes the limit starts at most a second early.
        assert!(
            a.is_signal() && a.first_s > 5.0 && a.first_s <= 6.0,
            "{a:?}"
        );
        assert!(
            (0.0..0.021).contains(&(a.cn0[0].0 - a.first_s)),
            "{:?}",
            a.cn0[0]
        );
        assert_eq!(a.synced_s, Some(6.02));
        // Noise alone stays noise, and so does an arc shorter than a second.
        let alone = read_tracking_dump(&bytes[..6000 * RECORD], 4e6).unwrap();
        assert!(!alone[0].is_signal() && alone[0].first_s == 0.0);
        let short = read_tracking_dump(&bytes[6000 * RECORD..6040 * RECORD], 4e6).unwrap();
        assert!(!short[0].is_signal());
    }

    #[test]
    fn other_files_are_refused() {
        assert!(read_tracking_dump(&record(0, 0.0, 0.0, 77), 4e6).is_err());
        let back = [record(8000, 40.0, 1.0, 3), record(4000, 40.0, 1.0, 3)].concat();
        assert!(read_tracking_dump(&back, 4e6).is_err());
        assert_eq!(read_tracking_dump(&[1, 2, 3], 4e6), Ok(Vec::new()));
    }
}
