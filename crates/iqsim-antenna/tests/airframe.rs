//! Surface, tangent, edge, and self-crossing cases for body-frame rays.
use iqsim_antenna::{Airframe, Cylinder, Plate, RAY_EPSILON_M};
use iqsim_geo::Vec3;

fn fuselage() -> Cylinder {
    Cylinder {
        start: Vec3::X * 15.0,
        end: Vec3::X * (-15.0),
        radius_m: 2.0,
    }
}
fn wing() -> Vec<Vec3> {
    vec![
        Vec3::new(-2.0, 1.0, 0.0),
        Vec3::new(2.0, 1.0, 0.0),
        Vec3::new(1.0, 8.0, 0.0),
        Vec3::new(-1.0, 8.0, 0.0),
    ]
}
#[test]
fn belly_antenna_and_cylinder_caps() {
    let frame = Airframe::new(vec![fuselage()], vec![], Airframe::DEFAULT_SHADOW_LOSS_DB).unwrap();
    let belly = Vec3::Z * 2.0; // +z points down in body axes.
    for (d, blocked) in [
        (Vec3::Z, false),
        (-Vec3::Z, true),
        (Vec3::Z - Vec3::Y, false),
        (-Vec3::Z - Vec3::Y, true),
        (Vec3::Y, false),
        (Vec3::X, false),
    ] {
        assert_eq!(frame.blocked(belly, d * 17.0), blocked);
    }
    assert_eq!(frame.shadow_factor(), 0.1);
    assert!(frame.blocked(Vec3::X * 15.0, -Vec3::X));
    assert!(!frame.blocked(Vec3::X * 15.0, Vec3::X));
    assert!(!frame.blocked(Vec3::X * 15.0, Vec3::Y));
    assert!(frame.blocked(Vec3::X * 80.0, -Vec3::X));
    assert!(!frame.blocked(Vec3::X * 80.0 + Vec3::Z * 2.0, -Vec3::X));
    assert!(!frame.blocked(Vec3::Z * (2.0 - 1.5 * RAY_EPSILON_M), Vec3::Z));
    assert!(frame.blocked(Vec3::Z * (2.0 - 2.5 * RAY_EPSILON_M), Vec3::Z));
}
#[test]
fn wing_crossing_and_edge_policy() {
    for reverse in [false, true] {
        let mut corners = wing();
        if reverse {
            corners.reverse();
        }
        let plate = Plate::new(corners.clone()).unwrap();
        assert_eq!(plate.corners(), corners);
        let frame = Airframe::new(vec![], vec![plate], 0.0).unwrap();
        let origin = Vec3::new(0.0, 3.0, 2.0);
        assert!(frame.blocked(origin, -Vec3::Z));
        assert!(!frame.blocked(origin + Vec3::X * 5.0, -Vec3::Z));
        assert!(frame.blocked(Vec3::new(0.0, 8.0, 2.0), -Vec3::Z));
        assert!(frame.blocked(corners[0] + Vec3::Z, -Vec3::Z));
        assert!(!frame.blocked(Vec3::Y * 4.0, -Vec3::Z));
        assert!(!frame.blocked(Vec3::Y * 4.0, Vec3::Y));
    }
}
#[test]
fn reject_bad_primitives() {
    for radius in [0.0, -2.0, f64::NAN] {
        assert!(
            Airframe::new(
                vec![Cylinder {
                    radius_m: radius,
                    ..fuselage()
                }],
                vec![],
                20.0
            )
            .is_err()
        );
    }
    assert!(
        Airframe::new(
            vec![Cylinder {
                end: fuselage().start,
                ..fuselage()
            }],
            vec![],
            0.0
        )
        .is_err()
    );
    assert!(Airframe::new(vec![], vec![], -0.1).is_err());
    assert!(Airframe::new(vec![], vec![], f64::INFINITY).is_err());
    assert!(Plate::new(vec![Vec3::X, Vec3::Y]).is_err());
    let mut bent = wing();
    bent[0].z = 1e-6;
    assert!(Plate::new(bent).is_err());
    let mut concave = wing();
    concave[2] = Vec3::new(0.0, 2.0, 0.0);
    assert!(Plate::new(concave).is_err());
    let mut crossed = wing();
    crossed.swap(2, 3);
    assert!(Plate::new(crossed).is_err());
}

/// Review regression: a phase centre inside the fuselage is reported, so resolution
/// can reject it instead of blocking every ray; surface and outside points are not.
#[test]
fn containment_of_phase_centres() {
    let a = Airframe::new(vec![fuselage()], vec![Plate::new(wing()).unwrap()], 20.0).unwrap();
    assert!(a.contains(Vec3::ZERO));
    assert!(a.contains(Vec3::new(14.0, 0.0, 1.9)));
    assert!(!a.contains(Vec3::new(0.0, 0.0, 2.0)), "on the surface");
    assert!(!a.contains(Vec3::new(0.0, 0.0, 2.0 - 0.5 * RAY_EPSILON_M)));
    assert!(
        !a.contains(Vec3::new(16.0, 0.0, 0.0)),
        "beyond the nose cap"
    );
    assert!(!a.contains(Vec3::new(0.0, 5.0, 0.0)), "on a plate");
}
