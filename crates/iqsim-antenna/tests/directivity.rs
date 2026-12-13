//! Independent solid-angle integrals and directional checks of the public models.
use iqsim_antenna::*;
use iqsim_geo::Vec3;
use std::{
    f64::consts::{FRAC_PI_2, PI},
    sync::Arc,
    time::Instant,
};

fn mid(lo: f64, hi: f64, n: usize, f: impl Fn(f64) -> f64) -> f64 {
    let step = (hi - lo) / n as f64;
    (0..n).map(|i| f(lo + (i as f64 + 0.5) * step)).sum::<f64>() * step
}
fn close(value: f64, expected: f64, tol: f64) {
    assert!(
        (value - expected).abs() <= tol,
        "got {value:.16}, expected {expected:.16} ± {tol:e}"
    );
}
fn mean(label: &str, value: f64, expected: f64) {
    eprintln!(
        "{label}: mean gain {value:.12}, relative error {:.3e}",
        (value / expected - 1.0).abs()
    );
    close(value / expected, 1.0, 1e-6)
}
// Axisymmetric patterns allow the azimuth integral to be done exactly.
// Midpoints exclude the single-valued horizon from both hemisphere integrals.
fn axial_mean(pattern: &dyn Pattern) -> f64 {
    let f = |theta| {
        let (r, z) = libm::sincos(theta);
        pattern.field(Vec3::new(r, 0.0, z)).gain() * r
    };
    0.5 * (mid(0.0, FRAC_PI_2, 32768, f) + mid(FRAC_PI_2, PI, 32768, f))
}
#[test]
fn wire_and_aperture_power() {
    let short = Dipole::short().unwrap();
    let half = Dipole::half_wave().unwrap();
    let blade = Monopole::blade(None).unwrap();
    let finite = Monopole::new(0.31, Some(2.0)).unwrap();
    let isotropic = Isotropic;
    for (label, p) in [
        ("isotropic", &isotropic as &dyn Pattern),
        ("short", &short),
        ("half-wave", &half),
        ("infinite ground", &blade),
        ("finite ground", &finite),
    ] {
        mean(label, axial_mean(p), 1.0);
    }
    close(short.peak_gain(), 1.5, 0.0);
    close(half.peak_gain(), 1.640922, 1e-6);
    close(blade.peak_gain(), 3.281844, 1e-4);
    close(half.field(Vec3::X).gain(), half.peak_gain(), 2e-15);
    assert_eq!(blade.field(Vec3::X), FieldGain::ZERO);
    assert_eq!(blade.region(Vec3::X), 1);
    assert!(finite.field(-Vec3::Z + Vec3::X * 8.0).gain() > 0.0);
    assert_eq!(short.field(-Vec3::Z), FieldGain::ZERO);
    for q in [1.0, 2.0, 4.5] {
        let patch = Patch::new(q, Polarization::Rhcp).unwrap();
        mean(&format!("patch q={q}"), axial_mean(&patch), 1.0);
        close(patch.peak_gain(), 2.0 * (q + 1.0), 0.0);
        close(patch.field(Vec3::Z).gain(), patch.peak_gain(), 4e-15);
        assert_eq!(patch.field(Vec3::X), FieldGain::ZERO);
    }
    let k = 10.0 * PI;
    let dish = Dish::new(10.0, 0.6, Polarization::Lhcp).unwrap();
    assert_eq!(dish.peak_gain(), 0.6 * (k * k));
    close(dish.field(Vec3::Z).gain(), dish.peak_gain(), 4e-13);
    mean(
        "Airy dish",
        axial_mean(&dish),
        0.6 * (1.0 - libm::j1(2.0 * k) / k),
    );
    assert_eq!(dish.region(-Vec3::Z), 1);
    assert_eq!(dish.field(-Vec3::Z), FieldGain::ZERO);
}

fn ssr_dir(az: f64, el: f64) -> Vec3 {
    let (sa, ca) = libm::sincos(az);
    let (se, ce) = libm::sincos(el);
    Vec3::new(se, ce * sa, ce * ca)
}
fn ssr(channel: SsrChannel) -> SsrAntenna {
    SsrAntenna::new(SsrParams {
        az_beamwidth_deg: 2.4,
        el_peak_deg: 8.0,
        el_cutoff_deg: -5.0,
        control_fill_db: -20.0,
        channel,
    })
    .unwrap()
}
#[test]
fn ssr_power_and_cuts() {
    let top = 8.0_f64.to_radians();
    let cut = (-5.0_f64).to_radians();
    let b = 1.2_f64.to_radians();
    let sum = ssr(SsrChannel::Sum);
    let diff = ssr(SsrChannel::Difference);
    let control = ssr(SsrChannel::Control);
    for (label, p, reference) in [
        ("sum", &sum, 0.0),
        ("difference", &diff, b),
        ("control", &control, PI * b / 1.391557),
    ] {
        // Evaluate the separated solid-angle integral from *public field* cuts.
        let gain = |a, e| p.field(ssr_dir(a, e)).gain();
        let az = mid(-PI, PI, 131072, |a| gain(a, top));
        let el = mid(cut, top, 8192, |e| gain(reference, e) * libm::cos(e))
            + mid(top, FRAC_PI_2, 32768, |e| gain(reference, e) * libm::cos(e));
        let peak = gain(reference, top);
        mean(label, az * el / (4.0 * PI * peak), 1.0);
        close(peak / p.peak_gain(), 1.0, 1e-12);
        // Off both principal cuts, check that separability holds.
        close(
            gain(0.07, 0.31),
            gain(0.07, top) * gain(reference, 0.31) / peak,
            1e-12,
        );
        assert_eq!(gain(0.0, cut - 0.01), 0.0);
        assert_ne!(
            p.region(ssr_dir(0.0, cut - 1e-5)),
            p.region(ssr_dir(0.0, cut + 1e-5))
        );
        assert_ne!(
            p.region(ssr_dir(0.0, top - 1e-5)),
            p.region(ssr_dir(0.0, top + 1e-5))
        );
    }
    let gain = |p: &SsrAntenna, a| p.field(ssr_dir(a, top)).gain();
    close(gain(&sum, b) / sum.peak_gain(), 0.5, 1e-6);
    close(gain(&control, 0.0) / control.peak_gain(), 0.01, 1e-14);
    assert_eq!(gain(&diff, 0.0), 0.0);
    for sign in [-1.0, 1.0] {
        let d = ssr_dir(sign * b, top);
        assert!(diff.field(d).to_vector(&spherical(d)).x.re * sign > 0.0);
    }
    let first_null = PI * b / 1.391557;
    let mut margin = f64::INFINITY;
    for i in 0..4096 {
        let az = first_null + (PI - first_null) * i as f64 / 4095.0;
        margin = margin.min(gain(&control, az) / gain(&sum, az));
    }
    eprintln!(
        "SSR minimum control-to-sidelobe margin {:.3} dB",
        10.0 * libm::log10(margin)
    );
    assert!(10.0 * libm::log10(margin) >= 3.0);
}
fn full_sphere(p: &dyn Pattern, n: usize) -> f64 {
    mid(0.0, PI, n, |t| {
        let (r, z) = libm::sincos(t);
        r * mid(-PI, PI, 96, |phi| {
            let (s, c) = libm::sincos(phi);
            p.field(Vec3::new(r * c, r * s, z)).gain()
        })
    }) / (4.0 * PI)
}
#[test]
fn uniform_and_steered_arrays() {
    for n in [2, 4, 8] {
        let positions = (0..n).map(|i| Vec3::Y * (i as f64 * 0.5)).collect();
        let start = Instant::now();
        let a = Array::new(Arc::new(Isotropic), positions, vec![C64::ONE; n]).unwrap();
        eprintln!(
            "{n}-element construction {:?}, peak error {:.3e}",
            start.elapsed(),
            (a.peak_gain() - n as f64).abs()
        );
        close(a.peak_gain(), n as f64, 1e-6);
        close(a.field(Vec3::Z).gain(), n as f64, 1e-6);
        assert!(a.polarization_agnostic());
        // Richardson extrapolation of two independent θ-midpoint rules.
        mean(
            &format!("array {n}"),
            (4.0 * full_sphere(&a, 192) - full_sphere(&a, 96)) / 3.0,
            1.0,
        );
    }
    let steered = Array::new(
        Arc::new(Isotropic),
        vec![Vec3::ZERO, Vec3::Y * 0.25],
        vec![C64::ONE, C64::J],
    )
    .unwrap();
    assert!(steered.field(Vec3::Y).gain() < 1e-25);
    close(steered.field(-Vec3::Y).gain(), 2.0, 1e-12);
    // Translation by 1/4 λ on +z adds +j at boresight. Element efficiency survives.
    let dish = Dish::new(3.0, 0.4, Polarization::Rhcp).unwrap();
    let translated = Array::new(Arc::new(dish), vec![Vec3::Z * 0.25], vec![C64::ONE]).unwrap();
    let expected = dish.field(Vec3::Z).e_theta * C64::J;
    assert!((translated.field(Vec3::Z).e_theta - expected).abs() < 2e-15);
    assert_eq!(translated.region(-Vec3::Z), dish.region(-Vec3::Z));
    assert!(!translated.polarization_agnostic());
}

#[test]
fn reject_invalid_models() {
    assert!(Monopole::new(0.0, None).is_err());
    assert!(Monopole::new(0.51, None).is_err());
    assert!(Monopole::blade(Some(f64::NAN)).is_err());
    assert!(Patch::new(-1.0, Polarization::Rhcp).is_err());
    assert!(
        Patch::new(
            1.0,
            Polarization::Linear {
                reference: Vec3::ZERO
            }
        )
        .is_err()
    );
    assert!(Dish::new(2.0, 1.01, Polarization::Lhcp).is_err());
    assert!(Array::new(Arc::new(Isotropic), vec![], vec![]).is_err());
    assert!(
        Array::new(
            Arc::new(Isotropic),
            vec![Vec3::ZERO; 2],
            vec![C64::ONE, -C64::ONE]
        )
        .is_err()
    );
}

#[test]
fn long_baseline_retains_directional_element_power_and_complex_phase() {
    // For the q=1 patch the normalized gain measure is 2x dx in x=cosθ>0.
    // At an integer number of wavelengths ∫₀¹ 2x exp(jkx) dx = −2j/k.
    let baseline = 256.0;
    let patch = Patch::new(1.0, Polarization::Lhcp).unwrap();
    let array = Array::new(
        Arc::new(patch),
        vec![Vec3::ZERO, Vec3::Z * baseline],
        vec![C64::ONE, C64::J],
    )
    .unwrap();
    let relative_power = 2.0 + 4.0 / (2.0 * PI * baseline);
    close(array.field(Vec3::Z).gain(), 8.0 / relative_power, 1e-11);
    // A short opposed pair cannot align its two phasors in any direction.
    let pair = Array::new(
        Arc::new(Isotropic),
        vec![Vec3::ZERO, Vec3::X * 0.1],
        vec![C64::ONE, -C64::ONE],
    )
    .unwrap();
    close(pair.field(Vec3::X).gain(), pair.peak_gain(), 2e-12);
}

#[test]
fn signed_array_peak_is_tighter_than_the_sum_of_weight_magnitudes() {
    // With u=exp(jπ d_y), |1+u−u²|² = 3−2 cos(2π d_y).
    // Its mean is 3 and its peak is 5, attained off the coordinate axes.
    let array = Array::new(
        Arc::new(Isotropic),
        vec![Vec3::ZERO, Vec3::Y * 0.5, Vec3::Y],
        vec![C64::ONE, C64::ONE, -C64::ONE],
    )
    .unwrap();
    close(array.peak_gain(), 5.0 / 3.0, 1e-6);
}

#[test]
fn reference_bound_covers_an_unresolved_element_peak() {
    #[derive(Debug)]
    struct NarrowPeak(Vec3);
    impl Pattern for NarrowPeak {
        fn field(&self, dir: Vec3) -> FieldGain {
            let distance = dir.normalized() - self.0;
            let amplitude = 1.0 + 99.0 * libm::exp(-1e16 * distance.dot(distance));
            FieldGain {
                e_theta: C64::new(amplitude, 0.0),
                e_phi: C64::ZERO,
            }
        }
        fn peak_gain(&self) -> f64 {
            10_000.0
        }
    }
    let d = Vec3::new(2.0, 3.0, 5.0).normalized();
    let array = Array::new(
        Arc::new(NarrowPeak(d)),
        vec![Vec3::ZERO, Vec3::X * 0.5],
        vec![C64::ONE, C64::from_polar(1.0, -PI * d.x)],
    )
    .unwrap();
    assert!(array.peak_gain() >= array.field(d).gain() * (1.0 - 1e-6));
}

#[test]
fn narrow_ssr_beams_keep_sidelobe_coverage_after_normalization() {
    for width in [0.01_f64, 0.1, 1.0, 4.0] {
        let params = SsrParams {
            az_beamwidth_deg: width,
            el_peak_deg: 6.0,
            el_cutoff_deg: -5.0,
            control_fill_db: -3.0,
            channel: SsrChannel::Sum,
        };
        let sum = SsrAntenna::new(params).unwrap();
        let control = SsrAntenna::new(SsrParams {
            channel: SsrChannel::Control,
            ..params
        })
        .unwrap();
        let b = 0.5 * width.to_radians();
        for az in [
            4.4934 * b / 1.391557,
            7.7253 * b / 1.391557,
            10.9041 * b / 1.391557,
            FRAC_PI_2,
            PI,
        ] {
            let d = ssr_dir(az, params.el_peak_deg.to_radians());
            assert!(control.field(d).gain() > sum.field(d).gain());
        }
    }
}

/// Review regression: an SSR seen from directly overhead. The field is the
/// transverse projection of x̂ times the beam, so it falls to zero at the zenith and
/// its polarization vector does not flip there (a unit projection flipped sign with
/// |E| near −26 dB of the peak voltage, a gain step the fitter cannot resolve).
#[test]
fn ssr_field_vanishes_smoothly_at_the_zenith() {
    let sum = ssr(SsrChannel::Sum);
    assert_eq!(sum.field(Vec3::X).gain(), 0.0);
    // Through the zenith along the boresight plane (az 0 → az π): the ECI-frame field
    // vector is continuous and small near the top.
    let at = |el: f64| {
        let d = ssr_dir(0.0, el);
        sum.field(d).to_vector(&spherical(d))
    };
    let peak = sum.peak_gain();
    for eps in [1e-3, 1e-5] {
        let before = at(FRAC_PI_2 - eps);
        let after = at(FRAC_PI_2 + eps);
        let gap = libm::sqrt(
            (before.x - after.x).norm_sqr()
                + (before.y - after.y).norm_sqr()
                + (before.z - after.z).norm_sqr(),
        );
        assert!(gap < 4.0 * eps * libm::sqrt(peak), "eps {eps}: gap {gap}");
    }
    // cos(el) shapes the gain off the peak elevation.
    let el = 0.6_f64;
    let g = sum.field(ssr_dir(0.0, el)).gain();
    let b = libm::sin(8.0_f64.to_radians()).max(0.05);
    let x_top = libm::sin(8.0_f64.to_radians());
    let shape = b / (b + libm::sin(el) - x_top);
    let ratio = g / peak;
    let want = shape * shape * libm::cos(el) * libm::cos(el)
        / (libm::cos(8.0_f64.to_radians()) * libm::cos(8.0_f64.to_radians()));
    close(ratio, want, 1e-12);
}
