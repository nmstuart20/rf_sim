//! Position reports of an external receiver, drawn on the map (contracts §31).
//!
//! Display only: a report never reaches the scenario, the run, its journal or its
//! manifest. Each UDP datagram holds JSON objects or one GNSS-SDR `MonitorPvt` message.

use super::Result;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::collections::VecDeque;
use std::net::SocketAddr;
use std::sync::{Arc, Mutex};
use tokio::net::UdpSocket;

/// Most fixes kept, over all tracks: more than an hour at ten a second.
const KEPT: usize = 50_000;
/// Most fixes in one reply.
const PAGE: usize = 5_000;
/// Longest track name or time text, in characters.
const TEXT: usize = 64;

/// One reported position. Also the JSON form, where unknown fields are ignored.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Fix {
    track: String,
    /// WGS84 degrees.
    lat: f64,
    lon: f64,
    /// Height above the ellipsoid, metres.
    #[serde(skip_serializing_if = "Option::is_none")]
    alt_m: Option<f64>,
    /// The receiver's own time of the fix, shown as it came.
    #[serde(skip_serializing_if = "Option::is_none")]
    time: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ellipse: Option<Ellipse>,
}

/// The horizontal error that the receiver itself expects: one standard deviation along
/// the two axes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
struct Ellipse {
    major_m: f64,
    minor_m: f64,
    /// Direction of the major axis, degrees from north through east.
    azimuth_deg: f64,
}

impl Ellipse {
    /// From the ECEF covariance xx, yy, zz, xy, yz, zx (m²) at a position. `None` if it
    /// is no covariance, or zero.
    fn from_ecef([xx, yy, zz, xy, yz, zx]: [f64; 6], lat: f64, lon: f64) -> Option<Self> {
        let (sp, cp) = libm::sincos(lat.to_radians());
        let (sl, cl) = libm::sincos(lon.to_radians());
        let east = [-sl, cl, 0.0];
        let north = [-sp * cl, -sp * sl, cp];
        let rows = [[xx, xy, zx], [xy, yy, yz], [zx, yz, zz]];
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let term = |a, b| dot(a, rows.map(|row| dot(row, b)));
        let (ee, nn, en) = (term(east, east), term(north, north), term(east, north));
        let mean = (ee + nn) / 2.0;
        let half = libm::hypot((nn - ee) / 2.0, en);
        // Rounding may leave the minor variance just below zero.
        let ellipse = Self {
            major_m: libm::sqrt(mean + half),
            minor_m: libm::sqrt((mean - half).max(0.0)),
            azimuth_deg: (0.5 * libm::atan2(2.0 * en, nn - ee)).to_degrees(),
        };
        (mean - half >= -1e-6 * mean && ellipse.check()).then_some(ellipse)
    }

    fn check(&self) -> bool {
        self.major_m.is_finite()
            && self.major_m > 0.0
            && (0.0..=self.major_m).contains(&self.minor_m)
            && self.azimuth_deg.is_finite()
    }
}

impl Fix {
    fn check(self) -> std::result::Result<Self, String> {
        let text = |s: &str| s.chars().count() <= TEXT && !s.chars().any(char::is_control);
        if self.track.trim().is_empty() || !text(&self.track) {
            return Err(format!("track needs a name of 1 to {TEXT} characters"));
        }
        if !self.time.as_deref().is_none_or(text) {
            return Err(format!("time has more than {TEXT} characters"));
        }
        if !(-90.0..=90.0).contains(&self.lat) || !(-180.0..=180.0).contains(&self.lon) {
            return Err("lat or lon is out of range (degrees)".into());
        }
        if self.alt_m.is_some_and(|a| !a.is_finite()) {
            return Err("alt_m is not finite".into());
        }
        if self.ellipse.is_some_and(|e| !e.check()) {
            return Err("ellipse needs major_m > 0, minor_m from 0 to major_m, azimuth_deg".into());
        }
        Ok(self)
    }
}

/// The next `N` bytes of a message.
fn take<const N: usize>(data: &mut &[u8]) -> Option<[u8; N]> {
    let (head, rest) = data.split_first_chunk::<N>()?;
    *data = rest;
    Some(*head)
}

fn varint(data: &mut &[u8]) -> Option<u64> {
    let mut value = 0;
    for shift in (0..64).step_by(7) {
        let [byte] = take(data)?;
        value |= u64::from(byte & 0x7f) << shift;
        if byte < 0x80 {
            return Some(value);
        }
    }
    None
}

/// The fields this display needs of GNSS-SDR's `monitor_pvt.proto`: 11 to 16 the ECEF
/// covariance (xx, yy, zz, xy, yz, zx, m²), 17 latitude, 18 longitude (degrees),
/// 19 height (metres, ellipsoid) and 30 UTC time. `None` if the bytes are no such
/// message.
fn monitor_pvt(mut data: &[u8], track: String) -> Option<Fix> {
    let (mut lat, mut lon, mut alt_m, mut time) = (None, None, None, None);
    let mut covariance = [0.0; 6];
    while !data.is_empty() {
        let key = varint(&mut data)?;
        match key & 7 {
            0 => {
                varint(&mut data)?;
            }
            1 => {
                let value = f64::from_le_bytes(take(&mut data)?);
                match key >> 3 {
                    field @ 11..=16 => covariance[field as usize - 11] = value,
                    17 => lat = Some(value),
                    18 => lon = Some(value),
                    19 => alt_m = Some(value),
                    _ => {}
                }
            }
            2 => {
                let length = usize::try_from(varint(&mut data)?).ok()?;
                let (body, rest) = data.split_at_checked(length)?;
                data = rest;
                if key >> 3 == 30 {
                    time = Some(std::str::from_utf8(body).ok()?.to_owned());
                }
            }
            5 => {
                take::<4>(&mut data)?;
            }
            _ => return None,
        }
    }
    // proto3 leaves out a field that is exactly zero, but not both.
    if lat.is_none() && lon.is_none() {
        return None;
    }
    let (lat, lon) = (lat.unwrap_or(0.0), lon.unwrap_or(0.0));
    Some(Fix {
        track,
        lat,
        lon,
        alt_m,
        time,
        ellipse: Ellipse::from_ecef(covariance, lat, lon),
    })
}

#[derive(Default)]
struct Log {
    fixes: VecDeque<Fix>,
    /// Number of the next fix. The kept ones have the numbers just below it.
    next: usize,
    rejected: u64,
    error: Option<String>,
}

impl Log {
    fn clear(&mut self) {
        *self = Log {
            next: self.next,
            ..Log::default()
        };
    }

    fn add(&mut self, fix: std::result::Result<Fix, String>) {
        match fix.and_then(Fix::check) {
            Ok(fix) => {
                if self.fixes.len() == KEPT {
                    self.fixes.pop_front();
                }
                self.fixes.push_back(fix);
                self.next += 1;
            }
            Err(e) => {
                self.rejected += 1;
                self.error = Some(e);
            }
        }
    }

    fn datagram(&mut self, data: &[u8], from: SocketAddr) {
        if data.first() == Some(&b'{') {
            for fix in serde_json::Deserializer::from_slice(data).into_iter() {
                self.add(fix.map_err(|e| format!("JSON: {e}")));
            }
        } else {
            // A second receiver on the machine sends from another port.
            let track = format!("gnss-sdr:{}", from.port());
            self.add(monitor_pvt(data, track).ok_or_else(|| {
                "expected a JSON object or a GNSS-SDR position (PVT.enable_protobuf=true)".into()
            }));
        }
    }

    /// The fixes numbered `after` and up. `first` is the oldest one still kept.
    fn since(&self, after: usize) -> Value {
        let first = self.next - self.fixes.len();
        let from = if after > self.next {
            first
        } else {
            after.max(first)
        };
        let fixes: Vec<_> = self.fixes.iter().skip(from - first).take(PAGE).collect();
        json!({"first":first,"from":from,"next":from+fixes.len(),"fixes":fixes,
            "rejected":self.rejected,"error":self.error})
    }
}

/// The UDP listener of `--positions`.
pub(super) struct Positions {
    /// The bound address.
    pub addr: SocketAddr,
    log: Arc<Mutex<Log>>,
    task: tokio::task::JoinHandle<()>,
}

// The task owns the socket and a log handle, never the listener itself.
impl Drop for Positions {
    fn drop(&mut self) {
        self.task.abort();
    }
}

impl Positions {
    pub fn listen(addr: &str) -> Result<Arc<Self>> {
        let addr: SocketAddr = addr
            .parse()
            .map_err(|_| format!("--positions {addr:?}: expected ADDRESS:PORT"))?;
        let socket =
            std::net::UdpSocket::bind(addr).map_err(|e| format!("--positions {addr}: {e}"))?;
        socket.set_nonblocking(true)?;
        let socket = UdpSocket::from_std(socket)?;
        let addr = socket.local_addr()?;
        let log = Arc::new(Mutex::new(Log::default()));
        let sink = log.clone();
        let task = tokio::spawn(async move {
            let mut data = vec![0; 65_536];
            loop {
                match socket.recv_from(&mut data).await {
                    Ok((n, from)) => sink.lock().unwrap().datagram(&data[..n], from),
                    Err(e) => {
                        sink.lock().unwrap().add(Err(e.to_string()));
                        tokio::time::sleep(std::time::Duration::from_millis(100)).await;
                    }
                }
            }
        });
        Ok(Arc::new(Self { addr, log, task }))
    }

    /// Forgets the tracks of the previous run.
    pub fn clear(&self) {
        self.log.lock().unwrap().clear();
    }

    pub fn since(&self, after: usize) -> Value {
        self.log.lock().unwrap().since(after)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn from() -> SocketAddr {
        "127.0.0.1:4000".parse().unwrap()
    }

    fn double(field: u8, value: f64) -> Vec<u8> {
        // Fields 16 and up take a two-byte key.
        let key = (u16::from(field) << 3) | 1;
        let mut out = vec![(key & 0x7f) as u8 | 0x80, (key >> 7) as u8];
        out.extend(value.to_le_bytes());
        out
    }

    #[test]
    fn json_objects() {
        let mut log = Log::default();
        log.datagram(
            b"{\"track\":\"a\",\"lat\":1.5,\"lon\":-2,\"speed\":3}\n{\"track\":\"b\",\"lat\":0,\"lon\":0,\"alt_m\":12,\"time\":\"T\"}",
            from(),
        );
        let all = log.since(0);
        assert_eq!(all["fixes"][0], json!({"track":"a","lat":1.5,"lon":-2.0}));
        assert_eq!(
            all["fixes"][1],
            json!({"track":"b","lat":0.0,"lon":0.0,"alt_m":12.0,"time":"T"})
        );
        for bad in [
            "{\"track\":\"a\",\"lat\":91,\"lon\":0}",
            "{\"track\":\"\",\"lat\":1,\"lon\":0}",
            "{\"track\":\"a\",\"lon\":0}",
            "{\"track\":\"a\",\"lat\":1",
            "{\"track\":\"a\",\"lat\":1,\"lon\":0,\"ellipse\":{\"major_m\":1,\"minor_m\":2,\"azimuth_deg\":0}}",
        ] {
            log.datagram(bad.as_bytes(), from());
        }
        assert_eq!((log.next, log.rejected), (2, 5));
        let ellipse = json!({"major_m":20.0,"minor_m":5.0,"azimuth_deg":30.0});
        let fix = json!({"track":"a","lat":1.0,"lon":0.0,"ellipse":ellipse});
        log.datagram(fix.to_string().as_bytes(), from());
        assert_eq!(log.since(2)["fixes"][0], fix);
        assert!(log.error.is_some());
    }

    #[test]
    fn gnss_sdr_message() {
        let time = "2024-06-28T12:26:10.000Z";
        let mut message = vec![0x08, 0xb0, 0xf6, 0x1a]; // time of week, a varint
        message.extend(double(17, 40.0));
        message.extend(double(18, -105.25));
        message.extend(double(19, 4000.5));
        message.extend([0xa0, 0x01, 9]); // satellites
        message.extend([0xbd, 0x01, 0, 0, 0, 0]); // a float
        message.extend([0xf2, 0x01, time.len() as u8]);
        message.extend(time.as_bytes());
        let mut log = Log::default();
        log.datagram(&message, from());
        assert_eq!(
            log.since(0)["fixes"],
            json!([{"track":"gnss-sdr:4000","lat":40.0,"lon":-105.25,"alt_m":4000.5,"time":time}])
        );
        // A cut message, one without a position, an unrelated one and an empty one.
        for bad in [&message[..message.len() - 1], &message[..4], b"$GPGGA", b""] {
            log.datagram(bad, from());
        }
        assert_eq!((log.next, log.rejected), (1, 4));
    }

    /// A covariance built from axes in the local frame comes back as those axes.
    #[test]
    fn ellipse_from_ecef_covariance() {
        for (lat, lon) in [(40.0, -105.25), (-33.0, 151.0), (0.0, 0.0), (80.0, 179.0)] {
            for azimuth in [0.0_f64, 30.0, 90.0, 135.0] {
                let (sa, ca) = libm::sincos(azimuth.to_radians());
                let ned =
                    iqsim_geo::LocalNed::new(iqsim_geo::Geodetic::from_degrees(lat, lon, 0.0));
                // Axes of 12 m and 5 m on the ground, 20 m up.
                let axes = [
                    ([ca, sa, 0.0], 12.0),
                    ([-sa, ca, 0.0], 5.0),
                    ([0.0, 0.0, 1.0], 20.0),
                ];
                let mut c = [0.0; 6];
                for (axis, sigma) in axes {
                    let v = ned.vector_to_ecef(iqsim_geo::Vec3::new(axis[0], axis[1], axis[2]));
                    let products = [
                        v.x * v.x,
                        v.y * v.y,
                        v.z * v.z,
                        v.x * v.y,
                        v.y * v.z,
                        v.z * v.x,
                    ];
                    for (c, p) in c.iter_mut().zip(products) {
                        *c += sigma * sigma * p;
                    }
                }
                let e = Ellipse::from_ecef(c, lat, lon).unwrap();
                assert!(
                    (e.major_m - 12.0).abs() < 1e-9 && (e.minor_m - 5.0).abs() < 1e-9,
                    "{e:?}"
                );
                let turn = (e.azimuth_deg - azimuth).rem_euclid(180.0);
                assert!(turn.min(180.0 - turn) < 1e-9, "{azimuth} {e:?}");
            }
        }
        assert_eq!(Ellipse::from_ecef([0.0; 6], 40.0, 0.0), None);
        assert_eq!(Ellipse::from_ecef([-1.0; 6], 40.0, 0.0), None);
        assert_eq!(Ellipse::from_ecef([f64::NAN; 6], 40.0, 0.0), None);
    }

    #[test]
    fn paging_eviction_and_clear() {
        let mut positions = Log::default();
        for _ in 0..KEPT + 10 {
            let fix = b"{\"track\":\"a\",\"lat\":1,\"lon\":1}";
            positions.datagram(fix, from());
        }
        let page = positions.since(0);
        assert_eq!((&page["first"], &page["from"]), (&json!(10), &json!(10)));
        assert_eq!(page["next"], 10 + PAGE);
        assert_eq!(
            positions.since(KEPT + 9)["fixes"].as_array().unwrap().len(),
            1
        );
        positions.clear();
        // The numbers go on, so a browser sees that its older fixes are gone.
        let empty = positions.since(KEPT + 10);
        assert_eq!(
            (&empty["first"], &empty["next"]),
            (&json!(KEPT + 10), &json!(KEPT + 10))
        );
        // A browser that outlived the server starts over.
        assert_eq!(positions.since(KEPT + 11)["from"], KEPT + 10);
    }
}
