//! Complex antenna patterns and installed antenna effects.
//! Per the plan section "Antennas and propagation", this crate owns polarized
//! patterns, parametric antenna models, body-frame mounts, lever arms,
//! and airframe blockage evaluated at emission or reception time as appropriate.
//!
//! Dependencies: iqsim-core, iqsim-units, iqsim-geo.
//!
//! The right-handed antenna frame measures θ from +z in [0, π] and φ from
//! +x toward +y in (−π, π]. For a direction (x,y,z), θ = atan2(hypot(x,y),z)
//! and φ = atan2(y,x), with φ = 0 at either pole. The real tangent basis is
//! θ̂ = (cosθ cosφ, cosθ sinφ, −sinθ), φ̂ = (−sinφ, cosφ, 0).
//! Directional antennas point along +z, and +z is the wire axis for dipoles
//! and monopoles. SSR elevation is asin(x) for a unit ray (+x up), and
//! azimuth is atan2(y,z). Array positions share the element's frame.
//!
//! With time dependence exp(+jωt), IEEE RHCP toward +z has Cartesian field
//! (x̂ − jŷ)/√2. Its local Jones vector is exp(−jφ)(θ̂ − jφ̂)/√2.
//! LHCP reverses both signs. Phase refers to the antenna-frame origin.
//! The squared field norm is realized gain relative to isotropic, including
//! efficiency. A lossless pattern integrates to 4π over solid angle.
//!
//! [`complex`] supplies field arithmetic, [`jones`] supplies polarization
//! and frame changes, and [`pattern`] defines pattern evaluation and grid
//! import. [`parametric`] implements analytic antennas and weighted arrays.
//! [`airframe`] evaluates installed shadow loss in body coordinates.

#![forbid(unsafe_code)]

pub mod airframe;
pub mod complex;
pub mod jones;
pub mod link;
pub mod parametric;
pub mod pattern;

pub use airframe::{Airframe, AirframeError, Cylinder, Plate, RAY_EPSILON_M};
pub use complex::C64;
pub use jones::{CVec3, FieldGain, SphericalDir, coupling, spherical};
pub use parametric::{
    Array, Dipole, Dish, Isoflux, Isotropic, Monopole, Patch, Polarization, SsrAntenna, SsrChannel,
    SsrParams,
};
pub use pattern::{Pattern, PatternError, PatternGrid};
