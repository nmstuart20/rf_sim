//! Spherical tangent frames and reciprocal antenna coupling.
use crate::C64;
use iqsim_geo::{Quat, Vec3};
use std::f64::consts::PI;

/// Complex 3-vector in a real Cartesian frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CVec3 {
    /// Component along x.
    pub x: C64,
    /// Component along y.
    pub y: C64,
    /// Component along z.
    pub z: C64,
}

impl CVec3 {
    /// Bilinear dot product Σ aᵢbᵢ.
    pub fn dot(self, o: Self) -> C64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    /// Applies a unit quaternion to the real and imaginary vectors separately.
    pub fn rotate(self, q: Quat) -> Self {
        let re = q.rotate(Vec3::new(self.x.re, self.y.re, self.z.re));
        let im = q.rotate(Vec3::new(self.x.im, self.y.im, self.z.im));
        Self {
            x: C64::new(re.x, im.x),
            y: C64::new(re.y, im.y),
            z: C64::new(re.z, im.z),
        }
    }
    /// Total power in all three components.
    pub fn norm_sqr(self) -> f64 {
        self.x.norm_sqr() + self.y.norm_sqr() + self.z.norm_sqr()
    }
    pub(crate) fn project(self, axis: Vec3) -> C64 {
        self.x * axis.x + self.y * axis.y + self.z * axis.z
    }
}

/// Spherical coordinates and their real transverse basis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SphericalDir {
    /// Colatitude from +z, in radians.
    pub theta: f64,
    /// Azimuth from +x toward +y, in radians.
    pub phi: f64,
    /// Tangent toward increasing colatitude.
    pub theta_hat: Vec3,
    /// Tangent toward increasing azimuth.
    pub phi_hat: Vec3,
}

pub(crate) fn finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

// Scaling before normalization handles both subnormal and very long rays.
pub(crate) fn unit(v: Vec3) -> Vec3 {
    let scale = v.x.abs().max(v.y.abs()).max(v.z.abs());
    if scale == 0.0 {
        return Vec3::ZERO;
    }
    let w = Vec3::new(v.x / scale, v.y / scale, v.z / scale);
    w * (1.0 / libm::sqrt(w.dot(w)))
}

/// Resolves a finite direction of any length. Both poles use φ = 0.
/// The zero vector selects the +z basis.
pub fn spherical(dir: Vec3) -> SphericalDir {
    let d = unit(dir);
    let radial = libm::hypot(d.x, d.y);
    let (theta, phi, ct, cp, sp) = if dir.x == 0.0 && dir.y == 0.0 {
        if d.z < 0.0 {
            (PI, 0.0, -1.0, 1.0, 0.0)
        } else {
            (0.0, 0.0, 1.0, 1.0, 0.0)
        }
    } else {
        let phi = libm::atan2(dir.y, dir.x);
        let (cp, sp) = if radial.is_normal() {
            (d.x / radial, d.y / radial)
        } else {
            // Keep azimuth even if normalizing the full ray underflows x/y.
            let az = unit(Vec3::new(dir.x, dir.y, 0.0));
            (az.x, az.y)
        };
        (
            libm::atan2(radial, d.z),
            if phi == -PI { PI } else { phi },
            d.z,
            cp,
            sp,
        )
    };
    SphericalDir {
        theta,
        phi,
        theta_hat: Vec3::new(ct * cp, ct * sp, -radial),
        phi_hat: Vec3::new(-sp, cp, 0.0),
    }
}

/// Complex field in the θ̂/φ̂ basis, scaled to realized gain.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FieldGain {
    /// Complex component along θ̂.
    pub e_theta: C64,
    /// Complex component along φ̂.
    pub e_phi: C64,
}

impl FieldGain {
    /// A field null.
    pub const ZERO: Self = Self {
        e_theta: C64::ZERO,
        e_phi: C64::ZERO,
    };
    /// Linear realized gain relative to isotropic.
    pub fn gain(&self) -> f64 {
        self.e_theta.norm_sqr() + self.e_phi.norm_sqr()
    }
    /// Reconstructs the transverse Cartesian vector.
    pub fn to_vector(&self, s: &SphericalDir) -> CVec3 {
        let component = |t, p| self.e_theta * t + self.e_phi * p;
        CVec3 {
            x: component(s.theta_hat.x, s.phi_hat.x),
            y: component(s.theta_hat.y, s.phi_hat.y),
            z: component(s.theta_hat.z, s.phi_hat.z),
        }
    }
    /// Projects a Cartesian field onto the real tangent basis.
    pub fn from_vector(v: CVec3, s: &SphericalDir) -> Self {
        Self {
            e_theta: v.project(s.theta_hat),
            e_phi: v.project(s.phi_hat),
        }
    }
    /// Applies an amplitude to the unit transverse projection of a real reference.
    /// A parallel or zero reference gives zero.
    pub fn linear(p: Vec3, s: &SphericalDir, amplitude: C64) -> Self {
        let reference = unit(p);
        let (t, f) = (reference.dot(s.theta_hat), reference.dot(s.phi_hat));
        let norm = libm::hypot(t, f);
        if norm == 0.0
            || (norm <= 4.0 * f64::EPSILON && (spherical(p) == *s || spherical(-p) == *s))
        {
            return Self::ZERO;
        }
        Self {
            e_theta: amplitude * (t / norm),
            e_phi: amplitude * (f / norm),
        }
    }
    pub(crate) fn times(self, a: C64) -> Self {
        Self {
            e_theta: self.e_theta * a,
            e_phi: self.e_phi * a,
        }
    }
}

/// Reciprocal voltage coupling of two transmit fields expressed in a common frame.
///
/// Lorentz reciprocity makes the receive effective length proportional to the
/// antenna's transmit field toward the source. The induced voltage is its
/// bilinear projection against the incident electric field. The two transmit
/// directions are opposite, so facing antennas of the same circular hand
/// already have opposite complex rotations in the common frame. Conjugation
/// here would interchange matched and crossed hands. For unit fields the
/// squared modulus of the result is the polarization efficiency.
pub fn coupling(e_tx: CVec3, e_rx: CVec3) -> C64 {
    e_tx.dot(e_rx)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pole_frames_and_branch_cut() {
        for sign in [1.0, -1.0] {
            let s = spherical(Vec3::Z * sign);
            assert_eq!(s.phi, 0.0);
            assert_eq!(s.theta, if sign > 0.0 { 0.0 } else { PI });
            assert_eq!(s.theta_hat, Vec3::X * sign);
            assert_eq!(s.phi_hat, Vec3::Y);
        }
        assert_eq!(spherical(Vec3::new(-8.0, -0.0, 0.0)).phi, PI);
        assert!(spherical(-Vec3::Y).phi < 0.0);
    }
    #[test]
    fn projected_reference_and_rotation() {
        let p = Vec3::new(1.0, 2.0, 3.0);
        let s = spherical(p);
        assert_eq!(FieldGain::linear(p, &s, C64::ONE), FieldGain::ZERO);
        assert_eq!(FieldGain::linear(-p, &s, C64::ONE), FieldGain::ZERO);
        let near = spherical(Vec3::new(1e-17, 0.0, 1.0));
        assert_eq!(FieldGain::linear(Vec3::Z, &near, C64::ONE).gain(), 1.0);
        let e = FieldGain::linear(Vec3::X, &s, C64::J);
        assert!((e.gain() - 1.0).abs() < 1e-15);
        let v = e.to_vector(&s);
        assert!((FieldGain::from_vector(v, &s).e_theta - e.e_theta).abs() < 1e-15);
        let q = Quat::from_euler_zyx(PI / 2.0, 0.0, 0.0);
        let v = CVec3 {
            x: C64::ONE,
            y: C64::J,
            z: C64::ZERO,
        }
        .rotate(q);
        assert!((v.x + C64::J).abs() < 1e-15 && (v.y - C64::ONE).abs() < 1e-15);
    }
}
