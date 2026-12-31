//! Broadcast orbit and clock against the independent high-precision reference in
//! `tests/reference/gnss_reference.py` (contracts §33.2, §33.3).

use iqsim_geo::gnss::{Ephemeris, Rinex};
use serde_json::Value;

const V2: &str = include_str!("../../../examples/gnss/brdc1800_24n_subset.24n");
const V3: &str = include_str!("../../../examples/gnss/BRDC00IGS_R_20241800000_01D_MN_subset.rnx");
const REFERENCE: &str = include_str!("../../../tests/reference/gnss/orbit.json");

fn check_raw(e: &Ephemeris, raw: &Value) {
    for (name, value) in [
        ("prn", i64::from(e.prn)),
        ("toe_week", e.toe_week),
        ("codes_on_l2_raw", e.codes_on_l2),
        ("ura_index_raw", e.ura_index),
        ("sv_health_raw", e.health),
        ("iodc_raw", e.iodc),
        ("l2p_data_flag_raw", e.l2p_flag),
        ("tgd_raw", e.tgd),
        ("toc_raw", e.toc),
        ("af2_raw", e.af2),
        ("af1_raw", e.af1),
        ("af0_raw", e.af0),
        ("iode_raw", e.iode),
        ("crs_raw", e.crs),
        ("delta_n_raw", e.delta_n),
        ("m0_raw", e.m0),
        ("cuc_raw", e.cuc),
        ("e_raw", e.e),
        ("cus_raw", e.cus),
        ("sqrt_a_raw", e.sqrt_a),
        ("toe_raw", e.toe),
        ("fit_interval_flag_raw", e.fit_flag),
        ("cic_raw", e.cic),
        ("omega0_raw", e.omega0),
        ("cis_raw", e.cis),
        ("i0_raw", e.i0),
        ("crc_raw", e.crc),
        ("omega_raw", e.omega),
        ("omega_dot_raw", e.omega_dot),
        ("idot_raw", e.idot),
    ] {
        assert_eq!(raw[name], value, "PRN {} {name}", e.prn);
    }
    assert_eq!(raw.as_object().unwrap().len(), 30);
}

#[test]
fn orbits_and_clocks_match_the_reference() {
    let reference: Value = serde_json::from_str(REFERENCE).unwrap();
    let list = |name: &str| reference[name].as_array().unwrap().clone();
    // The reference sorts its records.
    let sorted = |text| {
        let mut v = Rinex::parse(text).unwrap().ephemerides;
        v.sort_by_key(|e| (e.prn, e.toe_week, e.toe, e.iodc));
        v
    };
    let (v2, v3) = (sorted(V2), sorted(V3));
    let records = list("rinex2_records");
    assert_eq!(
        (v2.len(), v3.len()),
        (records.len(), list("rinex3_records").len())
    );
    for (e, r) in v3.iter().zip(list("rinex3_records")) {
        check_raw(e, &r["raw"]);
    }
    let vector = |v: &Value| [0, 1, 2].map(|i| v[i].as_f64().unwrap());
    let off = |a: iqsim_geo::Vec3, b: [f64; 3]| a.distance(iqsim_geo::Vec3::new(b[0], b[1], b[2]));
    // Largest differences: position, velocity, acceleration, clock, clock rate, and how
    // far the acceleration model of Table 20-IV sheet 4 is from the exact derivative.
    let mut worst = [0.0_f64; 6];
    for (e, r) in v2.iter().zip(&records) {
        check_raw(e, &r["raw"]);
        for at in r["epochs"].as_array().unwrap() {
            let dt = at["dt_s"].as_f64().unwrap();
            let m = e.motion(dt);
            let dt_toc = dt + (e.toe_gps_s() - e.toc_gps_s()) as f64;
            let clock = e.clock(dt_toc, dt);
            let scalar = |name: &str| at[name].as_f64().unwrap();
            assert_eq!(e.tgd_s(), scalar("tgd_s"));
            for (w, d) in worst.iter_mut().zip([
                off(m.position, vector(&at["position_m"])),
                off(m.velocity, vector(&at["velocity_m_s"])),
                off(m.acceleration, vector(&at["accel_deriv_m_s2"])),
                (clock.offset_s - scalar("dtsv_s")).abs(),
                (clock.rate - scalar("dtsv_rate_s_s")).abs(),
                off(m.acceleration, vector(&at["accel_icd_m_s2"])),
            ]) {
                *w = w.max(d);
            }
        }
    }
    println!("{worst:?}");
    // The design asks for 1 mm. The rest is rounding.
    for (w, bound) in worst.iter().zip([1e-6, 1e-9, 1e-12, 1e-18, 1e-20, 2e-5]) {
        assert!(*w < bound, "{worst:?}");
    }
}
