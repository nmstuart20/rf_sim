//! Installed blockage by solid cylinders and thin convex plates in body coordinates.
use crate::jones::{finite, unit};
use iqsim_geo::Vec3;
use std::{error::Error, fmt};

/// Minimum ray distance and minimum cylinder penetration length in metres.
pub const RAY_EPSILON_M: f64 = 1e-6;

/// Invalid geometry or shadow loss.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AirframeError(&'static str);
impl fmt::Display for AirframeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.0)
    }
}
impl Error for AirframeError {}

fn length(v: Vec3) -> f64 {
    libm::hypot(libm::hypot(v.x, v.y), v.z)
}

/// Solid circular cylinder with flat end caps.
#[derive(Clone, Copy, Debug)]
pub struct Cylinder {
    /// Centre of the first cap, in body-frame metres.
    pub start: Vec3,
    /// Centre of the other cap, in body-frame metres.
    pub end: Vec3,
    /// Cylinder radius in metres.
    pub radius_m: f64,
}

impl Cylinder {
    fn validate(&self) -> Result<(), AirframeError> {
        let axis = self.end - self.start;
        if !finite(self.start)
            || !finite(self.end)
            || !length(axis).is_finite()
            || axis == Vec3::ZERO
        {
            return Err(AirframeError(
                "cylinder needs two distinct finite axis points and a finite length",
            ));
        }
        if !(self.radius_m > 0.0 && self.radius_m.is_finite()) {
            return Err(AirframeError("cylinder radius must be positive and finite"));
        }
        Ok(())
    }
    fn contains(&self, p: Vec3) -> bool {
        let axis = self.end - self.start;
        let axis_len = length(axis);
        let a = unit(axis);
        let offset = p - self.start;
        let z = offset.dot(a);
        let radial = length(offset.cross(a));
        RAY_EPSILON_M < z && z < axis_len - RAY_EPSILON_M && radial < self.radius_m - RAY_EPSILON_M
    }
    fn blocks(&self, origin: Vec3, dir: Vec3) -> bool {
        let axis = self.end - self.start;
        let axis_len = length(axis);
        let a = unit(axis);
        let offset = origin - self.start;
        let z = offset.dot(a);
        let dz = dir.dot(a);
        let (mut lo, mut hi) = (RAY_EPSILON_M, f64::INFINITY);
        if dz == 0.0 {
            if !(0.0 < z && z < axis_len) {
                return false;
            }
        } else {
            let t0 = -z / dz;
            let t1 = (axis_len - z) / dz;
            lo = lo.max(t0.min(t1));
            hi = hi.min(t0.max(t1));
        }
        // Crossing with the unit axis maps the perpendicular plane isometrically.
        let p = offset.cross(a);
        let velocity = dir.cross(a);
        let speed = length(velocity);
        if speed == 0.0 {
            if length(p) >= self.radius_m {
                return false;
            }
        } else {
            let along = unit(velocity);
            let miss = length(p.cross(along));
            if miss >= self.radius_m {
                return false;
            }
            let half_chord = libm::sqrt(self.radius_m - miss) * libm::sqrt(self.radius_m + miss);
            let centre = -p.dot(along);
            lo = lo.max((centre - half_chord) / speed);
            hi = hi.min((centre + half_chord) / speed);
        }
        hi - lo > RAY_EPSILON_M
    }
}

/// Zero-thickness convex polygon with ordered coplanar body-frame corners.
#[derive(Clone, Debug)]
pub struct Plate {
    corners: Vec<Vec3>,
    normal: Vec3,
    inward: Vec<Vec3>,
}

impl Plate {
    /// Validates winding, convexity and coplanarity (within 10⁻⁹ times the
    /// largest distance from the first corner). Either winding is accepted.
    pub fn new(corners: Vec<Vec3>) -> Result<Self, AirframeError> {
        if corners.len() < 3 || !corners.iter().copied().all(finite) {
            return Err(AirframeError("plate needs at least three finite corners"));
        }
        let base = corners[0];
        let size = corners
            .iter()
            .map(|&p| length(p - base))
            .fold(0.0, f64::max);
        if !(size > 0.0 && size.is_finite()) {
            return Err(AirframeError("invalid plate size"));
        }
        let local: Vec<_> = corners
            .iter()
            .map(|&p| {
                let d = p - base;
                Vec3::new(d.x / size, d.y / size, d.z / size)
            })
            .collect();
        let pairs = local.iter().zip(local.iter().cycle().skip(1));
        let area = pairs
            .clone()
            .fold(Vec3::ZERO, |sum, (&p, &q)| sum + p.cross(q));
        if area == Vec3::ZERO {
            return Err(AirframeError("plate has zero oriented area"));
        }
        let normal = unit(area);
        if local.iter().any(|p| p.dot(normal).abs() > 1e-9) {
            return Err(AirframeError("plate corners are not coplanar"));
        }
        let mut inward = Vec::with_capacity(corners.len());
        for (i, (&p, &q)) in pairs.enumerate() {
            if local[i + 1..].contains(&p) {
                return Err(AirframeError("repeated plate corner"));
            }
            let inside = unit(normal.cross(q - p));
            // Every edge must support the whole polygon. This also excludes
            // star polygons that pass a consecutive-turn check.
            if inside == Vec3::ZERO
                || local
                    .iter()
                    .any(|&r| (r - p).dot(inside) < -16.0 * f64::EPSILON)
            {
                return Err(AirframeError(
                    "plate corners must form an ordered convex polygon",
                ));
            }
            inward.push(inside);
        }
        Ok(Self {
            corners,
            normal,
            inward,
        })
    }
    /// Ordered corners in body-frame metres.
    pub fn corners(&self) -> &[Vec3] {
        &self.corners
    }

    fn blocks(&self, origin: Vec3, dir: Vec3) -> bool {
        let rate = dir.dot(self.normal);
        if rate == 0.0 {
            return false;
        }
        let t = (self.corners[0] - origin).dot(self.normal) / rate;
        if t <= RAY_EPSILON_M {
            return false;
        }
        self.corners.iter().zip(&self.inward).all(|(&p, &inside)| {
            let hit = (origin - p) + dir * t;
            // Include an edge when cancellation in its dot product is
            // within rounding error, including at the far endpoint.
            let magnitude =
                (hit.x * inside.x).abs() + (hit.y * inside.y).abs() + (hit.z * inside.z).abs();
            hit.dot(inside) >= -8.0 * f64::EPSILON * magnitude
        })
    }
}

/// Installed blockage primitives with one amplitude loss per blocked ray.
#[derive(Clone, Debug)]
pub struct Airframe {
    /// Solid fuselage or other cylindrical obstructions.
    pub cylinders: Vec<Cylinder>,
    /// Wing, tail or other thin obstructions.
    pub plates: Vec<Plate>,
    /// Shadow attenuation in dB.
    pub shadow_loss_db: f64,
}
impl Airframe {
    /// Default installed shadow attenuation in dB.
    pub const DEFAULT_SHADOW_LOSS_DB: f64 = 20.0;
    /// Validates cylinders and a finite, nonnegative loss.
    pub fn new(
        cylinders: Vec<Cylinder>,
        plates: Vec<Plate>,
        shadow_loss_db: f64,
    ) -> Result<Self, AirframeError> {
        for cylinder in &cylinders {
            cylinder.validate()?;
        }
        if !shadow_loss_db.is_finite() || shadow_loss_db < 0.0 {
            return Err(AirframeError("shadow loss must be finite and nonnegative"));
        }
        Ok(Self {
            cylinders,
            plates,
            shadow_loss_db,
        })
    }
    /// Tests a ray of arbitrary direction length. A solid must contain more
    /// than ε metres of the ray beyond ε. Outward and tangent surface rays
    /// are clear. A plate crossing beyond ε includes edges and vertices.
    /// A coplanar ray and a ray departing the plate surface are clear.
    pub fn blocked(&self, origin: Vec3, dir: Vec3) -> bool {
        if !finite(origin) || !finite(dir) || dir == Vec3::ZERO {
            return false;
        }
        let d = unit(dir);
        self.cylinders.iter().any(|c| c.blocks(origin, d))
            || self.plates.iter().any(|p| p.blocks(origin, d))
    }
    /// Whether `point` (body metres) lies inside a cylinder by more than
    /// [`RAY_EPSILON_M`]: an antenna phase centre there is blocked in every
    /// direction. Points on a surface are outside.
    pub fn contains(&self, point: Vec3) -> bool {
        finite(point) && self.cylinders.iter().any(|c| c.contains(point))
    }
    /// Blocked voltage multiplier 10^(−loss/20).
    pub fn shadow_factor(&self) -> f64 {
        libm::pow(10.0, -self.shadow_loss_db / 20.0)
    }
}
