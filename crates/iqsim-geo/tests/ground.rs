//! Ground platforms following a surface that is not flat (prompt 22; contracts §13.8).
//!
//! The surface is analytic: a ramp north plus a sinusoid east, with exact first and
//! second derivatives, so the checks measure the clamp and not an interpolator.

use iqsim_core::{AcqInstant, TruthDuration, TruthTime};
use iqsim_geo::altitude::AltitudeModel;
use iqsim_geo::trajectory::{
    AttitudeMode, Flight, Ground, GroundSurface, Heights, Limits, Primitive, Start, Trajectory,
    TurnDirection, TurnEnd, TurnRate, Waypoint,
};
use iqsim_geo::{GeoError, Geodetic, WGS84_A_M, WGS84_F};
use iqsim_units::{Altitude, AltitudeRef};

const DEG: f64 = core::f64::consts::PI / 180.0;
const LAT0: f64 = 30.0 * DEG;
const LON0: f64 = 30.0 * DEG;

/// Meridian (M) and prime-vertical (N) radii at latitude φ.
fn radii(lat: f64) -> (f64, f64) {
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let s = libm::sin(lat);
    let w = libm::sqrt(1.0 - e2 * s * s);
    (WGS84_A_M * (1.0 - e2) / (w * w * w), WGS84_A_M / w)
}

/// h = 100 + slope·y + amp·sin(2π x / wavelength), with y = (φ − φ0)·M0 and
/// x = (λ − λ0)·N0 cos φ0 (fixed scale factors), so the derivatives per metre of local
/// displacement divide by the local M and N cos φ.
#[derive(Debug)]
struct Wavy {
    slope: f64,
    amp: f64,
    wavelength: f64,
    /// Longitude beyond which the surface has no data.
    lon_limit: f64,
}

impl Wavy {
    fn scales() -> (f64, f64) {
        let (m0, n0) = radii(LAT0);
        (m0, n0 * libm::cos(LAT0))
    }
}

impl Ground for Wavy {
    fn height_m(&self, lat: f64, lon: f64) -> Result<f64, GeoError> {
        Ok(self.surface(lat, lon)?.height_m)
    }

    fn surface(&self, lat: f64, lon: f64) -> Result<GroundSurface, GeoError> {
        if lon > self.lon_limit {
            return Err(GeoError::Terrain(format!(
                "no terrain at longitude {}°",
                lon / DEG
            )));
        }
        let (sy, sx) = Self::scales();
        let (m, n) = radii(lat);
        let (y, x) = ((lat - LAT0) * sy, (lon - LON0) * sx);
        let k = 2.0 * core::f64::consts::PI / self.wavelength;
        let (s, c) = libm::sincos(k * x);
        // Per metre north: dφ = 1/M; per metre east: dλ = 1/(N cos φ).
        let fy = sy / m;
        let fx = sx / (n * libm::cos(lat));
        Ok(GroundSurface {
            height_m: 100.0 + self.slope * y + self.amp * s,
            d_north: self.slope * fy,
            d_east: self.amp * k * c * fx,
            d_north_north: 0.0,
            d_north_east: 0.0,
            d_east_east: -(self.amp * k * k * s) * fx * fx,
        })
    }

    fn resolution_m(&self) -> Option<f64> {
        Some(self.wavelength / 16.0)
    }
}

const WAVY: Wavy = Wavy {
    slope: 0.03,
    amp: 12.0,
    wavelength: 400.0,
    lon_limit: 31.0 * DEG,
};

fn model() -> AltitudeModel {
    AltitudeModel::default()
}

fn agl(m: f64) -> Altitude {
    Altitude::new(m, AltitudeRef::Agl).unwrap()
}

fn start(ground: &dyn Ground, agl_m: f64, track_deg: f64, speed: f64) -> Start {
    Start {
        time: TruthTime::from_ps(0),
        position: Geodetic::new(LAT0, LON0, ground.height_m(LAT0, LON0).unwrap() + agl_m),
        speed_m_s: speed,
        track_rad: Some(track_deg * DEG),
    }
}

fn secs(s: f64) -> TruthDuration {
    TruthDuration::from_ps((s * 1.0e12) as i64)
}

/// Largest |h − (S + agl)| over `n` samples of the flight from `from` to its end.
fn worst_height_error(f: &Flight, ground: &dyn Ground, agl_m: f64, from: i64, n: i64) -> f64 {
    let end = f.span().end.unwrap().as_ps();
    let mut worst = 0.0_f64;
    for i in 0..=n {
        let t = from + (end - from) / n * i;
        let g = f
            .state_at(TruthTime::from_ps(t))
            .unwrap()
            .position
            .to_geodetic()
            .unwrap();
        let s = ground.height_m(g.lat_rad, g.lon_rad).unwrap();
        worst = worst.max((g.h_m - (s + agl_m)).abs());
    }
    worst
}

#[test]
fn a_ground_platform_follows_the_surface_at_its_commanded_speed() {
    let m = model();
    let heights = Heights {
        model: &m,
        ground: &WAVY,
    };
    let prims = [
        Primitive::Straight {
            duration: secs(30.0),
        },
        Primitive::Turn {
            rate: TurnRate::Rate(6.0 * DEG),
            direction: Some(TurnDirection::Left),
            end: TurnEnd::By(120.0 * DEG),
        },
        Primitive::Speed { speed_m_s: 8.0 },
        Primitive::Straight {
            duration: secs(20.0),
        },
    ];
    let f = Flight::maneuvers(
        start(&WAVY, 2.5, 70.0, 15.0),
        Limits::default(),
        AttitudeMode::Ground,
        &prims,
        heights,
    )
    .unwrap();
    // The flown path stays on the surface (Hermite pieces at most a sixteenth of a
    // wavelength apart).
    let worst = worst_height_error(&f, &WAVY, 2.5, 0, 4000);
    assert!(worst < 2.0e-3, "height error {worst} m");
    // The commanded speed is the speed along the surface; the vertical rate is real.
    let mut max_climb = 0.0_f64;
    for t in [1.0, 7.3, 12.9, 22.2] {
        let st = f.state_at(TruthTime::from_ps((t * 1.0e12) as i64)).unwrap();
        // Exact at nodes; the quintic between them is within a few µm/s.
        assert!(
            (st.velocity.norm() - 15.0).abs() < 1.0e-4,
            "speed at {t} s: {}",
            st.velocity.norm()
        );
        let up = st.position.to_geodetic().unwrap();
        max_climb = max_climb.max(st.velocity.dot(normal(up.lat_rad, up.lon_rad)).abs());
    }
    assert!(
        max_climb > 1.0,
        "the platform climbs and descends ({max_climb} m/s)"
    );
    // Position, velocity and acceleration agree at every knot (C2).
    let pieces = f.path().pieces();
    assert!(pieces.len() > 50);
    for w in pieces.windows(2) {
        let (a, b) = (&w[0], &w[1]);
        let tau = (a.end.as_ps() - a.start.as_ps()) as f64 / 1.0e12;
        let (ka, kb) = (a.eval(tau), b.eval(0.0));
        assert!(ka.p.distance(kb.p) < 1.0e-6);
        assert!((ka.v - kb.v).norm() < 1.0e-6);
        assert!((ka.a - kb.a).norm() < 1.0e-5, "{:?} vs {:?}", ka.a, kb.a);
    }
    // Speeds at nodes are exact.
    let k = pieces[10].eval(0.0);
    assert!((k.v.norm() - 15.0).abs() < 1.0e-9);
    let st = f
        .state(AcqInstant::from_truth_time(pieces[10].start))
        .unwrap();
    assert!((st.velocity.norm() - 15.0).abs() < 1.0e-9);
}

fn normal(lat: f64, lon: f64) -> iqsim_geo::Vec3 {
    let (sp, cp) = libm::sincos(lat);
    let (sl, cl) = libm::sincos(lon);
    iqsim_geo::Vec3::new(cp * cl, cp * sl, sp)
}

#[test]
fn routes_change_the_agl_offset_and_appends_keep_following() {
    let m = model();
    let heights = Heights {
        model: &m,
        ground: &WAVY,
    };
    let wp = Waypoint {
        lat_rad: LAT0 + 0.004 * DEG,
        lon_rad: LON0 + 0.006 * DEG,
        altitude: agl(6.0),
        speed_m_s: None,
    };
    let mut f = Flight::route(
        Start {
            track_rad: None,
            ..start(&WAVY, 2.0, 0.0, 12.0)
        },
        Limits::default(),
        AttitudeMode::Ground,
        &[wp],
        heights,
    )
    .unwrap();
    let end = f.span().end.unwrap();
    let g = f.state_at(end).unwrap().position.to_geodetic().unwrap();
    let s = WAVY.height_m(g.lat_rad, g.lon_rad).unwrap();
    assert!((g.h_m - (s + 6.0)).abs() < 1.0e-3, "AGL at the waypoint");
    assert!((g.lat_rad - wp.lat_rad).abs() < 1.0e-9);

    // A runtime maneuver keeps every earlier instant and keeps following.
    let t = TruthTime::from_ps(end.as_ps() / 2);
    let before = f
        .state_at(TruthTime::from_ps(t.as_ps() - 1_000_000_000))
        .unwrap();
    f.append(
        t,
        &[Primitive::Straight {
            duration: secs(40.0),
        }],
        heights,
    )
    .unwrap();
    let after = f
        .state_at(TruthTime::from_ps(t.as_ps() - 1_000_000_000))
        .unwrap();
    assert_eq!(before, after);
    // The AGL offset at t (mid-transition) is kept from there on.
    let gt = f.state_at(t).unwrap().position.to_geodetic().unwrap();
    let agl_t = gt.h_m - WAVY.height_m(gt.lat_rad, gt.lon_rad).unwrap();
    let worst = worst_height_error(&f, &WAVY, agl_t, t.as_ps() + 5_000_000_000_000, 2000);
    assert!(worst < 0.05, "height error after the append {worst} m");
}

#[test]
fn leaving_the_surface_fails_and_non_agl_waypoints_are_refused() {
    let m = model();
    let short = Wavy {
        lon_limit: LON0 + 0.002 * DEG,
        ..WAVY
    };
    let heights = Heights {
        model: &m,
        ground: &short,
    };
    let err = Flight::maneuvers(
        start(&short, 2.0, 90.0, 20.0),
        Limits::default(),
        AttitudeMode::Ground,
        &[Primitive::Straight {
            duration: secs(60.0),
        }],
        heights,
    )
    .unwrap_err();
    assert!(matches!(err, GeoError::Terrain(_)), "{err}");

    let heights = Heights {
        model: &m,
        ground: &WAVY,
    };
    let err = Flight::route(
        Start {
            track_rad: None,
            ..start(&WAVY, 2.0, 0.0, 12.0)
        },
        Limits::default(),
        AttitudeMode::Ground,
        &[Waypoint {
            lat_rad: LAT0 + 0.004 * DEG,
            lon_rad: LON0,
            altitude: Altitude::new(150.0, AltitudeRef::Msl).unwrap(),
            speed_m_s: None,
        }],
        heights,
    )
    .unwrap_err();
    assert!(err.to_string().contains("AGL"), "{err}");
}

#[test]
fn aircraft_ignore_the_ground_surface() {
    // Only ground platforms follow; an aircraft over the same ground is unchanged.
    let m = model();
    let flat = iqsim_geo::trajectory::FlatGround::ELLIPSOID;
    let fly = |ground: &dyn Ground| {
        Flight::maneuvers(
            Start {
                time: TruthTime::from_ps(0),
                position: Geodetic::new(LAT0, LON0, 3000.0),
                speed_m_s: 120.0,
                track_rad: Some(0.3),
            },
            Limits::default(),
            AttitudeMode::Derived {
                angle_of_attack_rad: 0.0,
                wind_ned_m_s: iqsim_geo::Vec3::ZERO,
            },
            &[Primitive::Straight {
                duration: secs(10.0),
            }],
            Heights { model: &m, ground },
        )
        .unwrap()
    };
    assert_eq!(fly(&WAVY).path(), fly(&flat).path());
}

/// h = 100 + slope·x + ½k·max(x − x₀, 0)² east (x as in [`Wavy`]): C1, with a jump of
/// k in the second derivative at x₀, like the bicubic terrain surface at a post line.
#[derive(Debug)]
struct Kinked {
    slope: f64,
    x0: f64,
    k: f64,
    /// East distance beyond which the surface has no data, metres.
    x_limit: f64,
    resolution: f64,
}

impl Ground for Kinked {
    fn height_m(&self, lat: f64, lon: f64) -> Result<f64, GeoError> {
        Ok(self.surface(lat, lon)?.height_m)
    }

    fn surface(&self, lat: f64, lon: f64) -> Result<GroundSurface, GeoError> {
        let (_, sx) = Wavy::scales();
        let x = (lon - LON0) * sx;
        if x > self.x_limit {
            return Err(GeoError::Terrain(format!("no terrain {x} m east")));
        }
        let (_, n) = radii(lat);
        let fx = sx / (n * libm::cos(lat));
        let e = (x - self.x0).max(0.0);
        Ok(GroundSurface {
            height_m: 100.0 + self.slope * x + 0.5 * self.k * e * e,
            d_north: 0.0,
            d_east: (self.slope + self.k * e) * fx,
            d_north_north: 0.0,
            d_north_east: 0.0,
            d_east_east: if x > self.x0 { self.k * fx * fx } else { 0.0 },
        })
    }

    fn resolution_m(&self) -> Option<f64> {
        Some(self.resolution)
    }
}

/// Review fix: short pieces over a surface with curvature jumps still meet in position
/// at every knot (the short-piece displacement formula is not used when following).
#[test]
fn short_pieces_over_a_kinked_surface_stay_continuous() {
    let m = model();
    let ground = Kinked {
        slope: 0.0,
        x0: 1.6,
        k: 0.1,
        x_limit: 1.0e6,
        resolution: 1.0,
    };
    let heights = Heights {
        model: &m,
        ground: &ground,
    };
    let prims: Vec<Primitive> = (0..25)
        .map(|_| Primitive::Straight {
            duration: secs(0.04),
        })
        .collect();
    let f = Flight::maneuvers(
        start(&ground, 2.0, 90.0, 20.0),
        Limits::default(),
        AttitudeMode::Ground,
        &prims,
        heights,
    )
    .unwrap();
    let pieces = f.path().pieces();
    assert!(pieces.len() >= 25);
    for w in pieces.windows(2) {
        let (a, b) = (&w[0], &w[1]);
        let tau = (a.end.as_ps() - a.start.as_ps()) as f64 / 1.0e12;
        assert!(tau < 0.1, "short pieces under test");
        let (ka, kb) = (a.eval(tau), b.eval(0.0));
        assert!(
            ka.p.distance(kb.p) < 1.0e-6,
            "jump {} m",
            ka.p.distance(kb.p)
        );
        assert!((ka.v - kb.v).norm() < 1.0e-6);
    }
    // Between knots the quintic smooths the curvature jump (C1 surface, 5 cm nodes).
    let worst = worst_height_error(&f, &ground, 2.0, 0, 500);
    assert!(worst < 5.0e-3, "height error {worst} m");
}

/// Review fixes: an AGL rate that no horizontal speed can give on a downslope is an
/// error (not a wrong speed); a route on a steep slope converges with the physical
/// horizontal speed; an accelerating leg whose first trial would overshoot the end of
/// the terrain still plans.
#[test]
fn infeasible_rates_steep_routes_and_overshooting_trials() {
    let m = model();
    let (_, sx) = Wavy::scales();
    let east = |x_m: f64| LON0 + x_m / sx;

    // Downslope g = −0.75 (eastbound), speed 3 m/s, AGL rate up to 5 m/s.
    let steep_down = Kinked {
        slope: -0.75,
        x0: 1.0e9,
        k: 0.0,
        x_limit: 1.0e6,
        resolution: 10.0,
    };
    let heights = Heights {
        model: &m,
        ground: &steep_down,
    };
    let limits = Limits {
        climb_rate_m_s: 5.0,
        ..Limits::default()
    };
    let err = Flight::route(
        Start {
            track_rad: None,
            ..start(&steep_down, 2.0, 90.0, 3.0)
        },
        limits,
        AttitudeMode::Ground,
        &[Waypoint {
            lat_rad: LAT0,
            lon_rad: east(300.0),
            altitude: agl(60.0),
            speed_m_s: None,
        }],
        heights,
    )
    .unwrap_err();
    assert!(err.to_string().contains("cannot be held"), "{err}");

    // A 45° upslope: the leg converges and arrives.
    let steep_up = Kinked {
        slope: 1.0,
        ..steep_down
    };
    let heights = Heights {
        model: &m,
        ground: &steep_up,
    };
    let wp = Waypoint {
        lat_rad: LAT0 + 0.002 * DEG,
        lon_rad: east(400.0),
        altitude: agl(2.0),
        speed_m_s: None,
    };
    let f = Flight::route(
        Start {
            track_rad: None,
            ..start(&steep_up, 2.0, 90.0, 10.0)
        },
        Limits::default(),
        AttitudeMode::Ground,
        &[wp],
        heights,
    )
    .unwrap();
    let g = f
        .state_at(f.span().end.unwrap())
        .unwrap()
        .position
        .to_geodetic()
        .unwrap();
    assert!((g.lat_rad - wp.lat_rad).abs() < 1.0e-9 && (g.lon_rad - wp.lon_rad).abs() < 1.0e-9);

    // 10 → 20 m/s over 1 km with terrain to 1.1 km: a first trial at the start speed
    // would run ~1.9 km and leave the terrain.
    let edge = Kinked {
        slope: 0.02,
        x_limit: 1100.0,
        ..steep_down
    };
    let heights = Heights {
        model: &m,
        ground: &edge,
    };
    let f = Flight::route(
        Start {
            track_rad: None,
            ..start(&edge, 2.0, 90.0, 10.0)
        },
        Limits::default(),
        AttitudeMode::Ground,
        &[Waypoint {
            lat_rad: LAT0,
            lon_rad: east(1000.0),
            altitude: agl(2.0),
            speed_m_s: Some(20.0),
        }],
        heights,
    )
    .unwrap();
    let st = f.state_at(f.span().end.unwrap()).unwrap();
    assert!((st.velocity.norm() - 20.0).abs() < 1e-6);
}
