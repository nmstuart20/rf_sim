//! Complex arithmetic for control-plane fields.
use std::ops::{Add, AddAssign, Mul, Neg, Sub};

/// Double-precision complex scalar.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct C64 {
    /// Real component.
    pub re: f64,
    /// Imaginary component.
    pub im: f64,
}

impl C64 {
    /// Additive identity.
    pub const ZERO: Self = Self::new(0.0, 0.0);
    /// Multiplicative identity.
    pub const ONE: Self = Self::new(1.0, 0.0);
    /// Positive imaginary unit.
    pub const J: Self = Self::new(0.0, 1.0);

    /// Constructs a scalar from Cartesian components.
    pub const fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }
    /// Constructs r exp(jθ), with θ in radians.
    pub fn from_polar(r: f64, theta_rad: f64) -> Self {
        let (s, c) = libm::sincos(theta_rad);
        Self::new(r * c, r * s)
    }
    /// Complex conjugate.
    pub fn conj(self) -> Self {
        Self::new(self.re, -self.im)
    }
    /// Squared magnitude.
    pub fn norm_sqr(self) -> f64 {
        self.re * self.re + self.im * self.im
    }
    /// Magnitude.
    pub fn abs(self) -> f64 {
        libm::hypot(self.re, self.im)
    }
    /// Principal phase in radians.
    pub fn arg(self) -> f64 {
        libm::atan2(self.im, self.re)
    }
    /// Multiplies both components by a real scalar.
    pub fn scale(self, k: f64) -> Self {
        Self::new(self.re * k, self.im * k)
    }
}

impl Add for C64 {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self::new(self.re + rhs.re, self.im + rhs.im)
    }
}
impl AddAssign for C64 {
    fn add_assign(&mut self, rhs: Self) {
        *self = *self + rhs;
    }
}
impl Sub for C64 {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.re - rhs.re, self.im - rhs.im)
    }
}
impl Neg for C64 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.re, -self.im)
    }
}
impl Mul for C64 {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        Self::new(
            self.re * rhs.re - self.im * rhs.im,
            self.re * rhs.im + self.im * rhs.re,
        )
    }
}
impl Mul<f64> for C64 {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        self.scale(rhs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cartesian_and_polar() {
        let a = C64::new(3.0, 4.0);
        let b = C64::new(2.0, -1.0);
        let mut sum = a;
        sum += b;
        assert_eq!(sum - b, a);
        assert_eq!(a + -a, C64::ZERO);
        assert_eq!(a * b, C64::new(10.0, 5.0));
        assert_eq!(a * a.conj(), C64::ONE * 25.0);
        assert_eq!(a.abs(), 5.0);
        assert_eq!(a.norm_sqr(), 25.0);
        assert!((C64::from_polar(a.abs(), a.arg()) - a).abs() < 1e-15);
    }
}
