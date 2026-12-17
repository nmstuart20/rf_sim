//! Reciprocal coupling of facing antenna frames.
use iqsim_antenna::*;
use iqsim_geo::{Quat, Vec3};
use std::f64::consts::PI;

fn facing_efficiency(tx: Polarization, rx: Polarization, roll: f64) -> f64 {
    let tx = Patch::new(2.0, tx).unwrap();
    let rx = Patch::new(2.0, rx).unwrap();
    let attitude = Quat::from_euler_zyx(roll, 0.0, PI);
    let rx_direction = attitude.conj().rotate(-Vec3::Z);
    let tx_vec = tx.field(Vec3::Z).to_vector(&spherical(Vec3::Z));
    let rx_vec = rx
        .field(rx_direction)
        .to_vector(&spherical(rx_direction))
        .rotate(attitude);
    coupling(tx_vec, rx_vec).norm_sqr() / (tx.peak_gain() * rx.peak_gain())
}

#[test]
fn facing_patches() {
    let x = Polarization::Linear { reference: Vec3::X };
    let y = Polarization::Linear { reference: Vec3::Y };
    assert!((facing_efficiency(x, x, 0.0) - 1.0).abs() < 1e-15);
    assert!(facing_efficiency(x, y, 0.0) < 1e-30);
    for roll in [0.0, 0.6, -1.9, PI] {
        let half = facing_efficiency(x, Polarization::Rhcp, roll);
        assert!((half - 0.5).abs() < 1e-15);
        assert!((10.0 * libm::log10(half) + 3.0103).abs() < 1e-6);
        assert!((facing_efficiency(Polarization::Lhcp, y, roll) - 0.5).abs() < 1e-15);
        assert!(
            (facing_efficiency(Polarization::Rhcp, Polarization::Rhcp, roll) - 1.0).abs() < 2e-15
        );
        assert!(facing_efficiency(Polarization::Rhcp, Polarization::Lhcp, roll) < 1e-29);
    }
}
#[test]
fn circular_phase_references_the_antenna_axes() {
    let phi = 0.57;
    let (s, c) = libm::sincos(phi);
    let dir = Vec3::new(c, s, 1.5);
    for (pol, sign) in [(Polarization::Rhcp, -1.0), (Polarization::Lhcp, 1.0)] {
        let field = Patch::new(1.0, pol).unwrap().field(dir);
        assert!((field.e_theta.arg() - sign * phi).abs() < 2e-15);
        assert!((field.e_phi - field.e_theta * C64::J * sign).abs() < 2e-15);
    }
}
