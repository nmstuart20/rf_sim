//! Directional fields and import of rectangular complex-field grids.
use crate::{C64, FieldGain, spherical};
use iqsim_geo::Vec3;
use std::{error::Error, fmt};

/// Far field of an antenna in its own frame.
pub trait Pattern: Send + Sync + fmt::Debug {
    /// Far field toward a finite, nonzero direction of arbitrary length.
    fn field(&self, dir: Vec3) -> FieldGain;
    /// Largest linear gain, including one-sided limits at a region edge or
    /// a polarization null. The link uses this value for its reference voltage.
    /// Arrays may supply a conservative upper bound (see [`crate::Array`]).
    fn peak_gain(&self) -> f64;
    /// Whether the antenna adapts to incident polarization (isotropic elements).
    fn polarization_agnostic(&self) -> bool {
        false
    }
    /// Index of the smooth region containing this direction. A change of index
    /// marks a possible discontinuity of the field or its derivative.
    fn region(&self, _dir: Vec3) -> u32 {
        0
    }
}

/// Invalid antenna parameters or pattern data. File errors include a one-based line number.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PatternError(String);
impl PatternError {
    pub(crate) fn new(message: &str) -> Self {
        Self(message.into())
    }
    fn at(line: usize, message: impl fmt::Display) -> Self {
        Self(format!("line {line}: {message}"))
    }
}
impl fmt::Display for PatternError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}
impl Error for PatternError {}

/// Rectangular θ-major grid of complex Jones components.
///
/// Interpolation blends the two φ nodes on each row, then blends those
/// results in θ, using (1−t)a + tb on each real and imaginary component.
/// φ wraps through the seam. Pole rows follow the same rule, so the producer
/// should express one physical pole field in each node's local basis.
/// Gain peaks at a node because the interpolant is a convex combination of
/// four complex vectors and squared norm is convex.
#[derive(Clone, Debug)]
pub struct PatternGrid {
    theta: Vec<f64>,
    phi: Vec<f64>,
    e_theta: Vec<C64>,
    e_phi: Vec<C64>,
    peak: f64,
}

fn check_axis(nodes: &[f64], theta: bool) -> Result<(), PatternError> {
    let valid_range = if theta {
        nodes.first() == Some(&0.0) && nodes.last() == Some(&180.0) && nodes.len() >= 2
    } else {
        !nodes.is_empty() && nodes.iter().all(|n| (0.0..360.0).contains(n))
    };
    if valid_range && nodes.iter().all(|n| n.is_finite()) && nodes.windows(2).all(|w| w[0] < w[1]) {
        Ok(())
    } else {
        Err(PatternError::new(if theta {
            "expected increasing theta nodes from 0 to 180 degrees"
        } else {
            "expected increasing phi nodes in [0, 360) degrees"
        }))
    }
}

fn grid_size(m: usize, n: usize) -> Result<usize, PatternError> {
    m.checked_mul(n)
        .filter(|&count| u32::try_from(count - n - 1).is_ok())
        .ok_or_else(|| PatternError::new("grid exceeds the region index range"))
}

impl PatternGrid {
    /// Constructs a grid in degrees. Both component arrays use index i·nφ+j.
    pub fn new(
        theta_deg: Vec<f64>,
        phi_deg: Vec<f64>,
        e_theta: Vec<C64>,
        e_phi: Vec<C64>,
    ) -> Result<Self, PatternError> {
        check_axis(&theta_deg, true)?;
        check_axis(&phi_deg, false)?;
        let count = grid_size(theta_deg.len(), phi_deg.len())?;
        if e_theta.len() != count || e_phi.len() != count {
            return Err(PatternError::new(
                "field count does not match grid dimensions",
            ));
        }
        let mut peak = 0.0_f64;
        for (t, p) in e_theta.iter().zip(&e_phi) {
            let gain = t.norm_sqr() + p.norm_sqr();
            if !gain.is_finite() {
                return Err(PatternError::new("non-finite node gain"));
            }
            peak = peak.max(gain);
        }
        Ok(Self {
            theta: theta_deg,
            phi: phi_deg,
            e_theta,
            e_phi,
            peak,
        })
    }

    /// Parses `iqsim-pattern v1`. After the header come `theta` and `phi` lines
    /// listing degrees, then rows of θ, φ, Re Eθ, Im Eθ, Re Eφ, Im Eφ.
    /// Rows must match the declared θ-major node order exactly. Blank lines
    /// and comments starting at `#` are ignored. Missing input names the EOF line.
    pub fn parse(text: &str) -> Result<Self, PatternError> {
        let eof = text.lines().count() + 1;
        let mut lines = text.lines().enumerate().filter_map(|(i, line)| {
            let data = line.split('#').next()?.trim();
            (!data.is_empty()).then_some((i + 1, data))
        });
        let mut next = |what: &str| {
            lines
                .next()
                .ok_or_else(|| PatternError::at(eof, format!("missing {what}")))
        };
        let (line, header) = next("header")?;
        if header != "iqsim-pattern v1" {
            return Err(PatternError::at(line, "expected iqsim-pattern v1"));
        }
        fn number(s: &str, line: usize) -> Result<f64, PatternError> {
            s.parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .ok_or_else(|| PatternError::at(line, format!("invalid finite number '{s}'")))
        }
        let mut axis = |name: &str| {
            let (line, data) = next(name)?;
            let mut words = data.split_whitespace();
            if words.next() != Some(name) {
                return Err(PatternError::at(line, format!("expected {name} nodes")));
            }
            let nodes = words
                .map(|s| number(s, line))
                .collect::<Result<Vec<_>, _>>()?;
            check_axis(&nodes, name == "theta").map_err(|e| PatternError::at(line, e))?;
            Ok((line, nodes))
        };
        let (_, theta) = axis("theta")?;
        let (phi_line, phi) = axis("phi")?;
        grid_size(theta.len(), phi.len()).map_err(|e| PatternError::at(phi_line, e))?;
        let (mut et, mut ep) = (Vec::new(), Vec::new());
        for &t in &theta {
            for &p in &phi {
                let (line, data) = next("field row")?;
                let mut words = data.split_whitespace();
                let mut values = [0.0; 6];
                for v in &mut values {
                    *v = number(
                        words
                            .next()
                            .ok_or_else(|| PatternError::at(line, "expected six columns"))?,
                        line,
                    )?;
                }
                let [rt, rp, tr, ti, pr, pi] = values;
                if words.next().is_some() {
                    return Err(PatternError::at(line, "extra field column"));
                }
                if rt != t || rp != p {
                    return Err(PatternError::at(line, format!("expected node ({t}, {p})")));
                }
                let field = FieldGain {
                    e_theta: C64::new(tr, ti),
                    e_phi: C64::new(pr, pi),
                };
                if !field.gain().is_finite() {
                    return Err(PatternError::at(line, "non-finite node gain"));
                }
                et.push(field.e_theta);
                ep.push(field.e_phi);
            }
        }
        if let Some((line, _)) = lines.next() {
            return Err(PatternError::at(line, "extra field row"));
        }
        Self::new(theta, phi, et, ep).map_err(|e| PatternError::at(eof, e))
    }

    fn cell(&self, dir: Vec3) -> (usize, usize, f64, f64) {
        let s = spherical(dir);
        let theta = s.theta.to_degrees();
        let phi = s.phi.to_degrees().rem_euclid(360.0);
        let n = self.phi.len();
        let i = self
            .theta
            .partition_point(|&v| v <= theta)
            .saturating_sub(1)
            .min(self.theta.len() - 2);
        let j = self
            .phi
            .partition_point(|&v| v <= phi)
            .checked_sub(1)
            .unwrap_or(n - 1);
        let t = (theta - self.theta[i]) / (self.theta[i + 1] - self.theta[i]);
        let p = if n == 1 {
            0.0
        } else if j + 1 == n {
            let delta = if phi < self.phi[j] {
                (360.0 - self.phi[j]) + phi
            } else {
                phi - self.phi[j]
            };
            delta / ((360.0 - self.phi[j]) + self.phi[0])
        } else {
            (phi - self.phi[j]) / (self.phi[j + 1] - self.phi[j])
        };
        (i, j, t, p)
    }
}

impl Pattern for PatternGrid {
    fn field(&self, dir: Vec3) -> FieldGain {
        let (i, j, t, p) = self.cell(dir);
        let n = self.phi.len();
        let k = (j + 1) % n;
        let blend = |a: C64, b: C64, w: f64| a * (1.0 - w) + b * w;
        let component = |v: &[C64]| {
            let row = |r: usize| blend(v[r * n + j], v[r * n + k], p);
            blend(row(i), row(i + 1), t)
        };
        FieldGain {
            e_theta: component(&self.e_theta),
            e_phi: component(&self.e_phi),
        }
    }
    fn peak_gain(&self) -> f64 {
        self.peak
    }
    fn region(&self, dir: Vec3) -> u32 {
        let (i, j, _, _) = self.cell(dir);
        (i * self.phi.len() + j) as u32
    }
}
