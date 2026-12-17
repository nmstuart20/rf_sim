//! Node, cell, periodic seam and file-format checks.
use iqsim_antenna::{C64, FieldGain, Pattern, PatternGrid};
use iqsim_geo::Vec3;

const DATA: &str = "iqsim-pattern v1
# angular grid
theta 0 60 120 180
phi 0 90 350 # wraps to 360
0 0 0 0 0 0
0 90 0 0 0 0
0 350 0 0 0 0

60 0 1 -1 2 3
60 90 5 3 -2 7
60 350 -3 -5 6 -1
120 0 3 5 4 1
120 90 11 1 8 -3
120 350 7 -7 -4 9
180 0 0 0 0 0
180 90 0 0 0 0
180 350 0 0 0 0";

fn dir(theta: f64, phi: f64) -> Vec3 {
    if theta == 0.0 {
        return Vec3::Z;
    }
    if theta == 180.0 {
        return -Vec3::Z;
    }
    let (r, z) = libm::sincos(theta.to_radians());
    let (s, c) = libm::sincos(phi.to_radians());
    Vec3::new(r * c, r * s, z)
}
fn field(g: &PatternGrid, t: f64, p: f64, tr: f64, ti: f64, pr: f64, pi: f64) {
    let f = g.field(dir(t, p));
    assert!((f.e_theta - C64::new(tr, ti)).abs() < 5e-14, "{f:?}");
    assert!((f.e_phi - C64::new(pr, pi)).abs() < 5e-14, "{f:?}");
}
#[test]
fn corners_blends_and_seams() {
    let g = PatternGrid::parse(DATA).unwrap();
    for row in DATA
        .lines()
        .filter(|l| l.starts_with(|c: char| c.is_ascii_digit()))
    {
        let vals: Vec<f64> = row.split_whitespace().map(|v| v.parse().unwrap()).collect();
        field(&g, vals[0], vals[1], vals[2], vals[3], vals[4], vals[5]);
    }
    // φ weight 1/4: row vectors become (2+0j,1+4j) and (5+4j,5+0j).
    field(&g, 90.0, 22.5, 3.5, 2.0, 3.0, 2.0);
    field(&g, 60.0, -5.0, -1.0, -3.0, 4.0, 1.0);
    assert_eq!(g.region(dir(90.0, -5.0)), 5);
    assert_eq!(g.region(dir(90.0, 5.0)), 3);
    assert_eq!(g.region(dir(119.99, 95.0)), 4);
    assert_eq!(g.region(dir(120.01, 95.0)), 7);
    assert_eq!(g.peak_gain(), 7.0 * 7.0 + 49.0 + 16.0 + 81.0);
    let ring = PatternGrid::new(
        vec![0.0, 180.0],
        vec![80.0],
        vec![C64::ONE; 2],
        vec![C64::ZERO; 2],
    )
    .unwrap();
    for phi in [10.0, 90.0, 190.0] {
        assert_eq!(
            ring.field(dir(90.0, phi)),
            FieldGain {
                e_theta: C64::ONE,
                e_phi: C64::ZERO
            }
        );
    }
    // A periodic interval that straddles zero with neither endpoint at zero.
    let offset = PatternGrid::new(
        vec![0.0, 180.0],
        vec![10.0, 350.0],
        vec![C64::ZERO, C64::ONE, C64::ZERO, C64::ONE],
        vec![C64::ZERO; 4],
    )
    .unwrap();
    field(&offset, 90.0, 0.0, 0.5, 0.0, 0.0, 0.0);
}
#[test]
fn malformed_files_name_the_offending_physical_line() {
    let cases = [
        (DATA.replace("v1", "v2"), 1),
        (DATA.replace("theta 0 60 120 180", ""), 4),
        (DATA.replace("phi 0 90 350", ""), 5),
        (DATA.replace("60 120 180", "120 60 180"), 3),
        (DATA.replace("theta 0", "theta 1"), 3),
        (DATA.replace("120 180\n", "120 170\n"), 3),
        (DATA.replace("90 350 #", "90 360 #"), 4),
        (DATA.replace("90 350 #", "90 90 #"), 4),
        (DATA.replace("60 0 1 -1", "61 0 1 -1"), 9),
        (DATA.replace("60 0 1 -1", "60 0 NaN -1"), 9),
        (DATA.replace("2 3\n", "2\n"), 9),
        (DATA.replace("2 3\n", "2 3 4\n"), 9),
        (DATA.lines().take(16).collect::<Vec<_>>().join("\n"), 17),
        (format!("{DATA}\n0 0 0 0 0 0"), 18),
    ];
    for (text, line) in cases {
        let msg = PatternGrid::parse(&text).unwrap_err().to_string();
        assert!(
            msg.starts_with(&format!("line {line}:")),
            "{msg} (expected {line})"
        );
    }
    assert!(
        PatternGrid::new(
            vec![0.0, 180.0],
            vec![0.0],
            vec![C64::ZERO; 1],
            vec![C64::ONE; 2]
        )
        .is_err()
    );
}
