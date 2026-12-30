//! Tropospheric excess delay (contracts §32.2).
//!
//! **General model.** `10⁻⁶·∫N ds` along the straight ray. `N` depends only on the
//! height above sea level. Below sea level it keeps its sea-level value, and above
//! the profile's top it is zero. Refractivity is ITU-R P.453-14 in total pressure P
//! and vapour pressure e (hPa), `N = 77.6·P/T − 5.6·e/T + 3.75·10⁵·e/T²`, with either
//! the P.835-7 mean annual global atmosphere or exponentials from surface weather.
//!
//! **Quadrature.** Heights are monotone on each side of the ray's lowest point. Each
//! side is cut where it crosses [`BREAKS_M`] and the top, and every panel takes 6-point
//! Gauss–Legendre. The rate differentiates the same integral analytically in the
//! same pass, so it costs no extra solves.
//!
//! **Closed forms.** Saastamoinen zenith delays with either a 1/sin E or the Niell
//! (1996) mapping, for links from the lower atmosphere to space.

use crate::geodetic::{Ecef, Geodetic, WGS84_A_M, WGS84_F};
use crate::{GeoError, Vec3};

/// Molar constant g·M/R of P.835, K/m′.
const HYDROSTATIC_K_PER_M: f64 = 0.034_163;
/// Water-vapour scale height of both profiles, m (P.835).
pub const WET_SCALE_HEIGHT_M: f64 = 2_000.0;
/// Mean gravity of the Saastamoinen hydrostatic delay, m/s². It makes the vertical
/// integral of the exponential dry profile equal `10⁻⁶·77.6·R·P₀/g`.
pub const MEAN_GRAVITY_M_S2: f64 = 9.784;
/// Top of the P.835 reference profile, geometric metres.
pub const REFERENCE_TOP_M: f64 = 86_000.0;
/// Top of the surface-weather profile, metres.
pub const SURFACE_TOP_M: f64 = 100_000.0;
/// Heights (m above sea level) where the quadrature starts a new panel: sea level,
/// two heights that resolve the vapour, and the P.835 layer boundaries, where N has kinks.
pub const BREAKS_M: [f64; 9] = [
    0.0,
    2_500.0,
    6_000.0,
    11_019.067_832,
    20_063.123_681_701,
    32_161.903_222_981,
    47_350.092_222_12,
    51_412.479_625_79,
    71_801.970_674_696,
];
/// The closed forms apply when the lower end is at most this high (ellipsoid
/// height, m), as in GNSS-SDR's `tropmodel`.
pub const CLOSED_FORM_MAX_HEIGHT_M: f64 = 10_000.0;
/// Lowest elevation of the closed forms, radians (2°). Lower rays use this value.
pub const CLOSED_FORM_MIN_ELEVATION_RAD: f64 = 2.0 * core::f64::consts::PI / 180.0;

const LAYERS: [(f64, f64); 7] = [
    (0.0, -0.0065),
    (11_000.0, 0.0),
    (20_000.0, 0.001),
    (32_000.0, 0.0028),
    (47_000.0, 0.0),
    (51_000.0, -0.0028),
    (71_000.0, -0.002),
];

/// Positive nodes and weights of 6-point Gauss–Legendre on [−1, 1].
const GAUSS: [(f64, f64); 3] = [
    (0.238_619_186_083_196_9, 0.467_913_934_572_691),
    (0.661_209_386_466_264_5, 0.360_761_573_048_138_6),
    (0.932_469_514_203_152, 0.171_324_492_379_170_36),
];

/// Weather at a surface station.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceWeather {
    /// Static pressure at the station, Pa.
    pub pressure_pa: f64,
    /// Air temperature, K.
    pub temperature_k: f64,
    /// Relative humidity over water, 0 to 1.
    pub relative_humidity: f64,
    /// Station height above sea level, m.
    pub height_m: f64,
}

/// Elevation dependence of the closed-form model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mapping {
    /// 1/sin E for both parts, as GNSS-SDR's `tropmodel` applies it.
    Cosecant,
    /// Niell (1996), hydrostatic with height correction, and wet.
    Niell,
}

/// Saturation vapour pressure over water, hPa (P.453-14 §2, with its enhancement
/// factor), at `t_c` °C and total pressure `p_hpa`.
pub fn saturation_vapour_hpa(t_c: f64, p_hpa: f64) -> f64 {
    let enhancement = 1.0 + 1e-4 * (7.2 + p_hpa * (0.0320 + 5.9e-6 * (t_c * t_c)));
    enhancement * 6.1121 * libm::exp((18.678 - t_c / 234.5) * t_c / (t_c + 257.14))
}

/// One geopotential layer of the reference atmosphere.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Layer {
    base_m: f64,
    lapse: f64,
    t_base: f64,
    p_base: f64,
}

impl Layer {
    fn at(&self, h: f64) -> (f64, f64) {
        let dh = h - self.base_m;
        let t = self.t_base + self.lapse * dh;
        let p = if self.lapse == 0.0 {
            self.p_base * libm::exp(-HYDROSTATIC_K_PER_M * dh / self.t_base)
        } else {
            self.p_base * libm::pow(self.t_base / t, HYDROSTATIC_K_PER_M / self.lapse)
        };
        (p, t)
    }
}

/// Refractivity against height.
#[derive(Clone, Debug, PartialEq)]
enum Profile {
    /// P.835-7 with total pressure scaled by `pressure_scale`.
    Reference {
        layers: [Layer; 7],
        pressure_scale: f64,
    },
    /// Exponentials through a surface station.
    Surface {
        dry: f64,
        dry_scale_m: f64,
        wet: f64,
        station_m: f64,
    },
}

impl Profile {
    fn top_m(&self) -> f64 {
        match self {
            Self::Reference { .. } => REFERENCE_TOP_M,
            Self::Surface { .. } => SURFACE_TOP_M,
        }
    }

    /// N and dN/dh at `h` metres above sea level.
    fn at(&self, h: f64) -> (f64, f64) {
        if h >= self.top_m() {
            return (0.0, 0.0);
        }
        let (h, below) = if h < 0.0 { (0.0, true) } else { (h, false) };
        let (n, slope) = match self {
            Self::Reference {
                layers,
                pressure_scale,
            } => {
                let r0 = super::R0_GEOPOTENTIAL_M;
                let ratio = r0 / (r0 + h);
                let hp = ratio * h;
                let layer = layers
                    .iter()
                    .rev()
                    .find(|l| hp >= l.base_m)
                    .unwrap_or(&layers[0]);
                let (p, t) = layer.at(hp);
                let p = p * pressure_scale;
                let (dt, dp) = (layer.lapse, -(HYDROSTATIC_K_PER_M * p / t));
                let geopotential = ratio * ratio;
                let dry = 77.6 * p / t;
                let dry_slope = 77.6 * (dp / t - p * dt / (t * t)) * geopotential;
                // e = ρT/216.7, so −5.6·e/T + 3.75·10⁵·e/T² = ρ/216.7·(3.75·10⁵/T − 5.6).
                let rho = 7.5 * libm::exp(-h / WET_SCALE_HEIGHT_M) / 216.7;
                let wet = rho * (3.75e5 / t - 5.6);
                let wet_slope =
                    -wet / WET_SCALE_HEIGHT_M - rho * (3.75e5 * dt / (t * t)) * geopotential;
                (dry + wet, dry_slope + wet_slope)
            }
            Self::Surface {
                dry,
                dry_scale_m,
                wet,
                station_m,
            } => {
                let dh = h - station_m;
                let d = dry * libm::exp(-dh / dry_scale_m);
                let w = wet * libm::exp(-dh / WET_SCALE_HEIGHT_M);
                (d + w, -d / dry_scale_m - w / WET_SCALE_HEIGHT_M)
            }
        };
        (n, if below { 0.0 } else { slope })
    }
}

/// One end of a straight ray in an Earth-fixed frame shared by both ends.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RayEnd {
    /// Position, m.
    pub position: Ecef,
    /// Velocity in that frame, m/s (for the rates).
    pub velocity: Vec3,
}

/// Ellipsoid height and outward normal without trigonometry: one Bowring step.
/// Within 10⁻⁶ m of [`Ecef::to_geodetic`] up to 100 km. Points more than about
/// 16 km below the ellipsoid return an approximate, still negative, height.
pub(super) fn height_and_up(p: Vec3) -> (f64, Vec3) {
    let r = p.norm();
    if r < 6_340_000.0 {
        return (r - WGS84_A_M, if r > 0.0 { p * (1.0 / r) } else { Vec3::Z });
    }
    let b = WGS84_A_M * (1.0 - WGS84_F);
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let ep2 = e2 / (1.0 - e2);
    let q = libm::sqrt(p.x * p.x + p.y * p.y);
    let (sn, cs) = (p.z * WGS84_A_M, q * b);
    let k = 1.0 / libm::sqrt(sn * sn + cs * cs);
    let (sb, cb) = (sn * k, cs * k);
    let num = p.z + ep2 * b * (sb * sb * sb);
    let den = q - e2 * WGS84_A_M * (cb * cb * cb);
    let k = 1.0 / libm::sqrt(num * num + den * den);
    let (sf, cf) = (num * k, den * k);
    let h = q * cf + p.z * sf - WGS84_A_M * libm::sqrt(1.0 - e2 * (sf * sf));
    let up = if q > 0.0 {
        Vec3::new(p.x / q * cf, p.y / q * cf, sf)
    } else {
        Vec3::new(0.0, 0.0, sf)
    };
    (h, up)
}

/// A tropospheric model for a run.
#[derive(Clone, Debug, PartialEq)]
pub struct Troposphere {
    profile: Profile,
    weather: Option<SurfaceWeather>,
    closed_form: Option<Mapping>,
}

impl Troposphere {
    /// The P.835-7 mean annual global atmosphere, with total pressure scaled for a
    /// sea-level pressure of 101 325 Pa + `pressure_offset_pa` (contracts §12.6).
    pub fn reference(pressure_offset_pa: f64) -> Result<Self, GeoError> {
        let pressure_scale = super::Atmosphere::new(pressure_offset_pa)?.factor();
        let mut layers = [Layer {
            base_m: 0.0,
            lapse: LAYERS[0].1,
            t_base: 288.15,
            p_base: 1013.25,
        }; 7];
        for i in 1..layers.len() {
            let (p_base, t_base) = layers[i - 1].at(LAYERS[i].0);
            layers[i] = Layer {
                base_m: LAYERS[i].0,
                lapse: LAYERS[i].1,
                t_base,
                p_base,
            };
        }
        Ok(Self {
            profile: Profile::Reference {
                layers,
                pressure_scale,
            },
            weather: None,
            closed_form: None,
        })
    }

    /// Exponential dry and wet refractivity through surface weather. The dry scale
    /// height is `R·T₀/g`, about 8.45 km, and the wet one is 2 km.
    pub fn surface(weather: SurfaceWeather) -> Result<Self, GeoError> {
        let w = weather;
        for (value, range, what) in [
            (w.pressure_pa, 30_000.0..=110_000.0, "surface pressure, Pa"),
            (w.temperature_k, 180.0..=340.0, "surface temperature, K"),
            (w.relative_humidity, 0.0..=1.0, "relative humidity"),
            (w.height_m, -500.0..=9_000.0, "station height, m"),
        ] {
            if !range.contains(&value) {
                return Err(GeoError::AtmosphereRange { value, what });
            }
        }
        let (p, t) = (w.pressure_pa * 0.01, w.temperature_k);
        let e = w.vapour_hpa();
        Ok(Self {
            profile: Profile::Surface {
                dry: 77.6 * p / t,
                dry_scale_m: super::R_AIR * t / MEAN_GRAVITY_M_S2,
                wet: -5.6 * e / t + 3.75e5 * e / (t * t),
                station_m: w.height_m,
            },
            weather: Some(w),
            closed_form: None,
        })
    }

    /// Use Saastamoinen zenith delays with `mapping` on links from at most 10 km to
    /// above the atmosphere. Other links keep the refractivity integral. Without
    /// surface weather the closed form takes GNSS-SDR's standard atmosphere at 70%
    /// relative humidity.
    pub fn with_closed_form(mut self, mapping: Mapping) -> Self {
        self.closed_form = Some(mapping);
        self
    }

    /// Refractivity N at `h_msl_m` metres above sea level.
    pub fn refractivity(&self, h_msl_m: f64) -> f64 {
        self.profile.at(h_msl_m).0
    }

    /// Closed-form selection for a ray whose lower and upper ellipsoid heights are
    /// given.
    pub(super) fn uses_closed_form(&self, lower_h_m: f64, upper_h_m: f64) -> bool {
        self.closed_form.is_some()
            && lower_h_m <= CLOSED_FORM_MAX_HEIGHT_M
            && upper_h_m >= SURFACE_TOP_M
    }

    /// Closed-form slant delay, metres, from the lower end `at`, `h_msl_m` above sea
    /// level, at `elevation_rad`
    /// on (fractional) day of year `doy`.
    pub(super) fn closed_form_m(
        &self,
        at: Geodetic,
        h_msl_m: f64,
        elevation_rad: f64,
        doy: f64,
    ) -> f64 {
        let h = h_msl_m.max(0.0);
        let (p, t, e) = match self.weather {
            Some(w) => {
                let dh = h - w.height_m;
                let scale = super::R_AIR * w.temperature_k / MEAN_GRAVITY_M_S2;
                (
                    w.pressure_pa * 0.01 * libm::exp(-dh / scale),
                    w.temperature_k,
                    w.vapour_hpa() * libm::exp(-dh / WET_SCALE_HEIGHT_M),
                )
            }
            None => {
                let t = 288.16 - 6.5e-3 * h;
                (
                    1013.25 * libm::pow(1.0 - 2.2557e-5 * h, 5.2568),
                    t,
                    6.108 * 0.7 * libm::exp((17.15 * t - 4684.0) / (t - 38.45)),
                )
            }
        };
        let (dry, wet) = saastamoinen_zenith_m(p, t, e, at.lat_rad, h);
        let el = elevation_rad.max(CLOSED_FORM_MIN_ELEVATION_RAD);
        match self.closed_form {
            Some(Mapping::Niell) => {
                let (mh, mw) = niell(at.lat_rad, h, doy, el);
                dry * mh + wet * mw
            }
            _ => (dry + wet) / libm::sin(el),
        }
    }

    /// `10⁻⁶·∫N ds` in metres and its rate in m/s for the straight ray `a`→`b`.
    /// `undulation_m` is the geoid height at each end, interpolated along the ray.
    pub fn integral(&self, a: RayEnd, b: RayEnd, undulation_m: (f64, f64)) -> (f64, f64) {
        let (p, d) = (a.position.vec(), b.position.vec() - a.position.vec());
        let len = d.norm();
        if len == 0.0 {
            return (0.0, 0.0);
        }
        let dir = d * (1.0 / len);
        let dv = b.velocity - a.velocity;
        let len_rate = dir.dot(dv);
        let mut low = (-p.dot(dir)).clamp(0.0, len);
        let top = self.profile.top_m();
        // The geoid is within ±110 m of the ellipsoid.
        if (p + dir * low).norm() > WGS84_A_M + top + 200.0 {
            return (0.0, 0.0);
        }
        let point = |s: f64| {
            let u = s / len;
            let q = p + dir * s;
            let (h, up) = height_and_up(q);
            let msl = h - (undulation_m.0 + u * (undulation_m.1 - undulation_m.0));
            (u, q, msl, up)
        };
        let (mut value, mut rate) = (0.0, 0.0);
        let mut panel = |s0: f64, s1: f64| {
            let (mid, half) = (0.5 * (s0 + s1), 0.5 * (s1 - s0));
            for (x, w) in GAUSS {
                for s in [mid - half * x, mid + half * x] {
                    let (u, _, h, up) = point(s);
                    let (n, slope) = self.profile.at(h);
                    let w = w * half.abs();
                    value += w * n;
                    rate += w * (slope * up.dot(a.velocity + dv * u) + n * (len_rate / len));
                }
            }
        };
        // The point nearest the Earth's centre can be 21 km from the lowest geodetic
        // height, because the ellipsoid's surface tilts. Newton steps on dh/ds = 0.
        for _ in 0..3 {
            let (_, q, _, up) = point(low);
            let slope = dir.dot(up);
            low = (low - slope * q.norm() / (1.0 - slope * slope).max(1e-9)).clamp(0.0, len);
        }
        let (_, q, h_low, up_low) = point(low);
        let r_low = q.norm();
        for sign in [1.0, -1.0] {
            let reach = if sign > 0.0 { len - low } else { low };
            if reach <= 0.0 {
                continue;
            }
            // On a sphere, r(x)² = r_low² + 2·m·x + x² at distance x from the lowest
            // point. Newton steps then find the crossing of the geodetic height.
            let m = (r_low * dir.dot(up_low) * sign).max(0.0);
            let crossing = |height: f64| {
                let r = r_low - h_low + height;
                let mut x = libm::sqrt((m * m + (r * r - r_low * r_low)).max(0.0)) - m;
                for _ in 0..3 {
                    let (_, _, h, up) = point(low + sign * x);
                    let slope = dir.dot(up) * sign;
                    if slope <= 0.0 {
                        break;
                    }
                    x -= (h - height) / slope;
                }
                x.clamp(0.0, reach)
            };
            let mut from = 0.0;
            for height in BREAKS_M.into_iter().chain([top]) {
                if height <= h_low {
                    continue;
                }
                let x = crossing(height).max(from);
                if x > from {
                    panel(low + sign * from, low + sign * x);
                }
                from = x;
                if x >= reach {
                    break;
                }
            }
        }
        (value * 1e-6, rate * 1e-6)
    }
}

impl SurfaceWeather {
    /// Vapour pressure, hPa.
    pub fn vapour_hpa(&self) -> f64 {
        self.relative_humidity
            * saturation_vapour_hpa(self.temperature_k - 273.15, self.pressure_pa * 0.01)
    }
}

/// Saastamoinen zenith hydrostatic and wet delays, metres, from pressure and vapour
/// pressure (hPa), temperature (K), geodetic latitude and height (m).
pub fn saastamoinen_zenith_m(p_hpa: f64, t_k: f64, e_hpa: f64, lat: f64, h_m: f64) -> (f64, f64) {
    let gravity = 1.0 - 0.00266 * libm::cos(2.0 * lat) - 0.00028 * (h_m * 1e-3);
    (
        0.002_276_8 * p_hpa / gravity,
        0.002_277 * (1255.0 / t_k + 0.05) * e_hpa,
    )
}

/// Niell (1996) Table 3 at 15°, 30°, 45°, 60° and 75°: hydrostatic average and
/// amplitude (a, b, c), then wet (a, b, c).
const NIELL: [[f64; 5]; 9] = [
    [
        1.2769934e-3,
        1.2683230e-3,
        1.2465397e-3,
        1.2196049e-3,
        1.2045996e-3,
    ],
    [
        2.9153695e-3,
        2.9152299e-3,
        2.9288445e-3,
        2.9022565e-3,
        2.9024912e-3,
    ],
    [
        62.610505e-3,
        62.837393e-3,
        63.721774e-3,
        63.824265e-3,
        64.258455e-3,
    ],
    [0.0, 1.2709626e-5, 2.6523662e-5, 3.4000452e-5, 4.1202191e-5],
    [0.0, 2.1414979e-5, 3.0160779e-5, 7.2562722e-5, 11.723375e-5],
    [0.0, 9.0128400e-5, 4.3497037e-5, 84.795348e-5, 170.37206e-5],
    [
        5.8021897e-4,
        5.6794847e-4,
        5.8118019e-4,
        5.9727542e-4,
        6.1641693e-4,
    ],
    [
        1.4275268e-3,
        1.5138625e-3,
        1.4572752e-3,
        1.5007428e-3,
        1.7599082e-3,
    ],
    [
        4.3472961e-2,
        4.6729510e-2,
        4.3908931e-2,
        4.4626982e-2,
        5.4736038e-2,
    ],
];

/// Niell (1996) hydrostatic (height-corrected) and wet mapping functions at geodetic
/// latitude `lat` (rad), height `h_m`, fractional day of year `doy` and elevation.
pub fn niell(lat: f64, h_m: f64, doy: f64, elevation_rad: f64) -> (f64, f64) {
    let sine = libm::sin(elevation_rad);
    let fraction = |[a, b, c]: [f64; 3]| {
        (1.0 + a / (1.0 + b / (1.0 + c))) / (sine + a / (sine + b / (sine + c)))
    };
    let x = ((lat.abs() * 180.0 / core::f64::consts::PI - 15.0) / 15.0).clamp(0.0, 4.0);
    let i = (libm::floor(x) as usize).min(3);
    let f = x - i as f64;
    let table = |row: usize| NIELL[row][i] + f * (NIELL[row][i + 1] - NIELL[row][i]);
    let year = (doy - 28.0) / 365.25 + if lat < 0.0 { 0.5 } else { 0.0 };
    let season = libm::cos(2.0 * core::f64::consts::PI * year);
    let hydro = fraction([0, 1, 2].map(|k| table(k) - table(k + 3) * season));
    let height = 1.0 / sine - fraction([2.53e-5, 5.49e-3, 1.14e-3]);
    (
        hydro + height * (h_m * 1e-3),
        fraction([6, 7, 8].map(table)),
    )
}
