use super::lnav::Ephemeris;
use super::model::{dll_sigma_m, predict_doppler_hz, sv_link_geometry};
use super::pvt::{PVT_RECORD_LEN, PvtRecord, pair_clock_drifts, parse_pvt_bytes};
use super::rinex::{
    Klobuchar, NavRecord, ObsEpoch, RinexNav, RinexObs, SatObs, parse_rinex_nav, parse_rinex_obs,
};
use super::score::{ReceiverCorrections, ScoreConfig, ScoreJob, TrackingParams, score_gnss};
use super::time::{add_gps, parse_iso8601_utc, utc_to_gps};
use super::truth::{
    AtmoKnot, LinkSample, ReceiverKnot, ReceiverTrack, SatTruth, TruthData, parse_truth_json,
};
use super::{GPS_PI, L1_HZ, SPEED_OF_LIGHT_MPS};
use crate::geodesy::{Geo, V3, enu_axes, to_ecef, to_geo};
use serde_json::{Value, json};
use std::collections::BTreeMap;

const TEST_EPOCH_UTC: &str = "2024-06-28T12:00:00Z";
const TEST_LEAP_S: f64 = 18.0;

fn nav_record_from_ephemeris(prn: u8, full_week: i32, eph: &Ephemeris) -> NavRecord {
    let toc = libm::ldexp(f64::from(eph.t_oc), 4);
    let toe = libm::ldexp(f64::from(eph.t_oe), 4);
    NavRecord {
        prn,
        toc_week: full_week,
        toc,
        af0: libm::ldexp(f64::from(eph.a_f0), -31),
        af1: libm::ldexp(f64::from(eph.a_f1), -43),
        af2: libm::ldexp(f64::from(eph.a_f2), -55),
        iode: f64::from(eph.iode_sf2),
        crs: libm::ldexp(f64::from(eph.c_rs), -5),
        delta_n: libm::ldexp(f64::from(eph.delta_n), -43) * GPS_PI,
        m0: libm::ldexp(f64::from(eph.m_0), -31) * GPS_PI,
        cuc: libm::ldexp(f64::from(eph.c_uc), -29),
        e: libm::ldexp(f64::from(eph.e), -33),
        cus: libm::ldexp(f64::from(eph.c_us), -29),
        sqrt_a: libm::ldexp(f64::from(eph.sqrt_a), -19),
        toe_week: full_week,
        toe,
        cic: libm::ldexp(f64::from(eph.c_ic), -29),
        omega0: libm::ldexp(f64::from(eph.omega_0), -31) * GPS_PI,
        cis: libm::ldexp(f64::from(eph.c_is), -29),
        i0: libm::ldexp(f64::from(eph.i_0), -31) * GPS_PI,
        crc: libm::ldexp(f64::from(eph.c_rc), -5),
        omega: libm::ldexp(f64::from(eph.omega), -31) * GPS_PI,
        omega_dot: libm::ldexp(f64::from(eph.omega_dot), -43) * GPS_PI,
        idot: libm::ldexp(f64::from(eph.idot), -43) * GPS_PI,
        codes_on_l2: f64::from(eph.codes_on_l2),
        l2_p_data_flag: f64::from(u8::from(eph.l2_p_data_flag)),
        sv_accuracy_m: 2.0,
        sv_health: f64::from(eph.sv_health),
        tgd: libm::ldexp(f64::from(eph.t_gd), -31),
        iodc: f64::from(eph.iodc),
        t_tm: toe - 7200.0,
        fit_interval_h: 4.0,
    }
}

/// Build a 6-satellite synthetic constellation well above 20 deg elevation over Boulder, CO
/// (`40N, 105.25W, 1650 m`) at `2024-06-28T12:00:18` GPS (`week 2320, sow 475218`).
fn synthetic_constellation() -> (Geo, RinexNav) {
    let site = Geo {
        lat_deg: 40.0,
        lon_deg: -105.25,
        h_m: 1650.0,
    };
    let rx_ecef = to_ecef(site).0;
    let (ud, us) = parse_iso8601_utc(TEST_EPOCH_UTC).unwrap();
    let (w0, s0) = utc_to_gps(ud, us, TEST_LEAP_S);

    // Pick orbital planes & anomalies that place 6 satellites high above Boulder.
    let mut records = Vec::new();
    let mut prn = 1u8;
    for plane in 0..6 {
        for slot in 0..6 {
            let om0_rad = -2.4 + (plane as f64) * core::f64::consts::FRAC_PI_3;
            let m0_rad = -2.8 + (slot as f64) * core::f64::consts::FRAC_PI_3;
            let rec = NavRecord {
                prn,
                toc_week: w0,
                toc: 482_400.0,
                af0: (f64::from(prn) - 4.0) * 1.0e-4,
                af1: 2.0e-12 * f64::from(prn),
                af2: 0.0,
                iode: 21.0,
                crs: 8.5,
                delta_n: 4.2e-9,
                m0: m0_rad,
                cuc: 5.0e-7,
                e: 0.008,
                cus: 6.0e-6,
                sqrt_a: 5153.68,
                toe_week: w0,
                toe: 482_400.0,
                cic: 4.0e-8,
                omega0: om0_rad,
                cis: -5.0e-8,
                i0: 0.96,
                crc: 210.0,
                omega: 0.7,
                omega_dot: -8.0e-9,
                idot: 1.0e-10,
                codes_on_l2: 1.0,
                l2_p_data_flag: 0.0,
                sv_accuracy_m: 2.0,
                sv_health: 0.0,
                tgd: -1.0e-8,
                iodc: 21.0,
                t_tm: 475_200.0,
                fit_interval_h: 4.0,
            }
            .quantized();
            let g = sv_link_geometry(&rec, rx_ecef, site, w0, s0);
            if g.el_rad.to_degrees() > 22.0 {
                records.push(rec);
                prn += 1;
                if records.len() == 6 {
                    break;
                }
            }
        }
        if records.len() == 6 {
            break;
        }
    }
    assert_eq!(records.len(), 6, "expected 6 high-elevation synthetic SVs");

    let nav = RinexNav {
        version_major: 3,
        klobuchar: Some(Klobuchar {
            alpha: [1.77e-8, 2.235e-8, -1.192e-7, -1.192e-7],
            beta: [1.249e5, 1.638e5, -1.966e5, -3.277e5],
        }),
        records,
    };
    (site, nav)
}

fn default_cfg() -> ScoreConfig {
    ScoreConfig {
        quantize_nav: true,
        epoch_utc: TEST_EPOCH_UTC.to_string(),
        gps_utc_offset_s: TEST_LEAP_S,
        receiver_corrections: ReceiverCorrections::Off,
        broadcast: None,
        noise_dbw_hz: Some(-204.0),
        settle_s: 0.0,
        from_s: 0.0,
        to_s: 1.0e9,
        lock_threshold_db_hz: 25.0,
        tracking: TrackingParams {
            dll_bw_hz: 2.0,
            integration_s: 0.001,
            early_late_chips: 0.5,
        },
    }
}

fn blank_pvt(
    week: u32,
    rx_time_s: f64,
    clock_offset_s: f64,
    pos: [f64; 3],
    vel: [f64; 3],
) -> PvtRecord {
    let g = to_geo(V3(pos));
    PvtRecord {
        tow_ms: (libm::round(rx_time_s * 1000.0) as u64 % 604_800_000) as u32,
        week,
        rx_time_s,
        clock_offset_s,
        ecef_pos_m: pos,
        ecef_vel_m_s: vel,
        cov: [1.0, 1.0, 1.0, 0.0, 0.0, 0.0],
        lat_deg: g.lat_deg,
        lon_deg: g.lon_deg,
        height_m: g.h_m,
        nsat: 6,
        stat: 5,
        sol_type: 0,
        ratio: 0.0,
        thres: 0.0,
        gdop: 2.0,
        pdop: 1.8,
        hdop: 1.1,
        vdop: 1.4,
        n_has: 0,
    }
}

#[test]
fn nav_record_matches_lnav_ephemeris_including_week_rollover() {
    let eph = Ephemeris {
        wn: 272,
        codes_on_l2: 1,
        ura_index: 0,
        sv_health: 0,
        iodc: 0x15A,
        l2_p_data_flag: false,
        t_gd: -11,
        t_oc: 37_799, // 604_784 s (16 s before week rollover)
        a_f2: -1,
        a_f1: -420,
        a_f0: -125_432,
        iode_sf2: 0x5A,
        c_rs: -1_024,
        delta_n: 12_345,
        m_0: -512_345_678,
        c_uc: -1_450,
        e: 42_000_000,
        c_us: 3_210,
        sqrt_a: 2_701_975_552,
        t_oe: 37_799,
        fit_interval_flag: false,
        aodo: 7,
        c_ic: -82,
        omega_0: 823_456_789,
        c_is: 95,
        i_0: 656_000_000,
        c_rc: 7_890,
        omega: -412_345_678,
        omega_dot: -22_000,
        iode_sf3: 0x5A,
        idot: -450,
    };

    let mut rec = nav_record_from_ephemeris(7, 2320, &eph);
    // Perturb slightly (< 0.25 LSB) and verify `.quantized()` snaps right back to exact LNAV values.
    rec.sqrt_a += 0.2 * libm::ldexp(1.0, -19);
    rec.m0 -= 0.2 * libm::ldexp(1.0, -31) * GPS_PI;
    rec.af0 += 0.2 * libm::ldexp(1.0, -31);
    let q = rec.quantized();

    // Check before and after Saturday-midnight GPS week rollover (week 2320 -> 2321).
    for &(week, sow) in &[(2320, 604_790.0), (2321, 25.0), (2321, 1800.0)] {
        let (pos_nav, clk_nav) = q.position_and_clock_l1(week, sow);
        let pos_eph = eph.position(sow);
        let clk_eph = eph.clock_l1_ca(sow);
        for k in 0..3 {
            assert!(
                (pos_nav[k] - pos_eph[k]).abs() < 1.0e-7,
                "axis {k}: {} vs {}",
                pos_nav[k],
                pos_eph[k]
            );
        }
        assert!(
            (clk_nav - clk_eph).abs() < 1.0e-16,
            "clk: {clk_nav} vs {clk_eph}"
        );
    }
}

#[test]
fn rinex_parsers_handle_v2_v3_mixed_and_reject_malformed_inputs() {
    let nav_v2 = concat!(
        "     2.11           N: GPS NAV DATA                         RINEX VERSION / TYPE\n",
        "    1.7700D-08  2.2350D-08 -1.1920D-07 -1.1920D-07          ION ALPHA\n",
        "    1.2490D+05  1.6380D+05 -1.9660D+05 -3.2770D+05          ION BETA\n",
        "                                                            END OF HEADER\n",
        " 2 24  6 28 11 59 44.0-4.092878662050D-04 7.162270776462D-12 0.000000000000D+00\n",
        "    2.000000000000D+01 5.656250000000D+00 4.260177453491D-09 2.760266778339D+00\n",
        "    4.991888999939D-07 1.599065947812D-02 9.762123227119D-06 5.153702114105D+03\n",
        "    4.751840000000D+05 3.296881914139D-07 1.434152582097D+00 1.154839992523D-07\n",
        "    9.671295597081D-01 1.884062500000D+02-1.169109124693D+00-7.779609766259D-09\n",
        "   -2.489389407347D-10 1.000000000000D+00 2.320000000000D+03 0.000000000000D+00\n",
        "    2.000000000000D+00 0.000000000000D+00-1.769512891769D-08 2.000000000000D+01\n",
        "    4.680180000000D+05 4.000000000000D+00\n",
    );
    let parsed_v2 = parse_rinex_nav(nav_v2).expect("valid RINEX 2.11 nav");
    assert_eq!(parsed_v2.version_major, 2);
    assert_eq!(parsed_v2.records.len(), 1);
    assert_eq!(parsed_v2.records[0].prn, 2);
    let klob2 = parsed_v2.klobuchar.expect("klobuchar v2");
    assert!((klob2.alpha[0] - 1.77e-8).abs() < 1.0e-15);
    assert!((klob2.beta[3] - (-3.277e5)).abs() < 1.0e-6);
    // toe = 475184 -> toe - 7200 = 467984 -> rounded up to 30 s boundary = 468000.
    assert_eq!(parsed_v2.records[0].start_of_use_gps(), (2320, 468_000.0));

    let nav_v3 = concat!(
        "     3.02           N: GNSS NAV DATA    M: MIXED            RINEX VERSION / TYPE\n",
        "GPSA    .1770D-07   .2235D-07  -.1192D-06  -.1192D-06       IONOSPHERIC CORR\n",
        "GPSB    .1249D+06   .1638D+06  -.1966D+06  -.3277D+06       IONOSPHERIC CORR\n",
        "                                                            END OF HEADER\n",
        "R01 2024 06 27 23 45 00 8.969567716122E-05 9.094947017729E-13 4.302000000000E+05\n",
        "    -2.184834912109E+04 1.558311462402E+00-0.000000000000E+00 0.000000000000E+00\n",
        "    -6.487039550781E+03 2.193880081177E-01-1.862645149231E-09 1.000000000000E+00\n",
        "     1.144016699219E+04 3.101889610291E+00-0.000000000000E+00 0.000000000000E+00\n",
        "G02 2024 06 28 14 00 00 -.409235712141D-03  .716227077646D-11  .000000000000D+00\n",
        "      .210000000000D+02  .784375000000D+01  .427624955153D-08 -.247039601972D+01\n",
        "      .538304448128D-06  .159916690318D-01  .937283039093D-05  .515370038414D+04\n",
        "      .482400000000D+06  .763684511185D-07  .143409588963D+01  .258907675743D-06\n",
        "      .967128816546D+00  .199031250000D+03 -.116913442294D+01 -.770210653794D-08\n",
        "     -.735744932444D-10  .100000000000D+01  .232000000000D+04  .000000000000D+00\n",
        "      .200000000000D+01  .000000000000D+00 -.176951289177D-07  .210000000000D+02\n",
        "      .476796000000D+06  .400000000000D+01\n",
        "E02 2024 06 27 23 30 00 1.389264944009E-04 2.970068635477E-12 0.000000000000E+00\n",
        "     8.200000000000E+01 7.571875000000E+01 3.361568594254E-09-2.828853141157E+00\n",
        "     3.635883331299E-06 1.722830347717E-04 5.077570676804E-06 5.440611190796E+03\n",
        "     4.302000000000E+05 2.980232238770E-08-5.251397281661E-01 9.313225746155E-08\n",
        "     9.662414426231E-01 2.339062500000E+02 1.419771431750E-01-5.805956127092E-09\n",
        "     4.000166622996E-11 5.170000000000E+02 2.320000000000E+03\n",
        "     3.120000000000E+00 0.000000000000E+00-2.095475792885E-09-3.492459654808E-09\n",
        "     4.308660000000E+05\n",
    );
    let parsed_v3 = parse_rinex_nav(nav_v3).expect("valid mixed RINEX 3.02 nav");
    assert_eq!(parsed_v3.version_major, 3);
    assert_eq!(parsed_v3.records.len(), 1);
    assert_eq!(parsed_v3.records[0].prn, 2);
    assert!((parsed_v3.records[0].af0 - (-4.092_357_121_41e-4)).abs() < 1.0e-15);
    assert_eq!(parsed_v3.klobuchar, Some(klob2));

    let obs_v3 = concat!(
        "     3.02           OBSERVATION DATA    M                   RINEX VERSION / TYPE\n",
        "G    4 C1C L1C D1C S1C                                      SYS / # / OBS TYPES\n",
        "                                                            END OF HEADER\n",
        "> 2024 06 28 12 26 36.0000000  2  1\n",
        "COMMENT INSIDE STREAM                                       COMMENT\n",
        "> 2024 06 28 12 26 37.0000000  0  2       0.000021012935\n",
        "R01  21000000.000 7 112000000.000 7      -500.000 7        44.000\n",
        "G02  25611362.236 7 134588618.00017     -4135.736 7        42.170\n",
        "> 2024 06 28 12 26 38.0000000  1  1\n",
        "G02  25612150.928                 7     -4136.658 7        42.339\n",
    );
    let parsed_obs = parse_rinex_obs(obs_v3).expect("valid RINEX 3.02 obs");
    assert_eq!(parsed_obs.epochs.len(), 2);
    assert_eq!(parsed_obs.epochs[0].flag, 0);
    assert_eq!(parsed_obs.epochs[0].clock_offset_s, Some(0.000_021_012_935));
    assert_eq!(parsed_obs.epochs[0].sats.len(), 1);
    assert_eq!(parsed_obs.epochs[0].sats[0].l1c_lli, 1);
    assert_eq!(parsed_obs.epochs[1].flag, 1);
    assert_eq!(parsed_obs.epochs[1].clock_offset_s, None);
    assert_eq!(parsed_obs.epochs[1].sats[0].l1c, None);

    // Malformed inputs must return Err, never panic.
    let bad_navs = [
        "",
        "not a rinex header",
        "     3.02           OBSERVATION DATA    G                   RINEX VERSION / TYPE\n",
        "     3.02           N: GNSS NAV DATA    G: GPS              RINEX VERSION / TYPE\n",
        "     3.02           N: GNSS NAV DATA    G: GPS              RINEX VERSION / TYPE\n                                                            END OF HEADER\nG02 2024 06 28 14 00 00 0.0 0.0 0.0\n",
        "     3.02           N: GNSS NAV DATA    G: GPS              RINEX VERSION / TYPE\n                                                            END OF HEADER\nG99 2024 06 28 14 00 00 0.0 0.0 0.0\n",
        "ééééééééééééééééééééééééééééééééééééééééééééééééééééééééééééRINEX VERSION / TYPE\n",
    ];
    for bad in bad_navs {
        assert!(parse_rinex_nav(bad).is_err(), "expected Err for nav: {bad}");
    }

    let bad_obs = [
        "",
        nav_v3,
        "     2.11           OBSERVATION DATA    G                   RINEX VERSION / TYPE\n",
        "     3.02           OBSERVATION DATA    G                   RINEX VERSION / TYPE\n                                                            END OF HEADER\n> 2024 06 28 12 26 37.0000000  0  2\nG02  25611362.236\n",
        "     3.02           OBSERVATION DATA    G                   RINEX VERSION / TYPE\nG    4 C1C L1C D1C S1C                                      SYS / # / OBS TYPES\n                                                            END OF HEADER\n> 2024 06 28 12 26 37.0000000  9  0\n",
        "ééééééééééééééééééééééééééééééééééééééééééééééééééééééééééééRINEX VERSION / TYPE\n",
    ];
    for bad in bad_obs {
        assert!(parse_rinex_obs(bad).is_err(), "expected Err for obs: {bad}");
    }

    assert!(parse_pvt_bytes(&[0u8; PVT_RECORD_LEN - 1]).is_err());
    assert!(parse_pvt_bytes(&[0u8; PVT_RECORD_LEN + 1]).is_err());
    assert!(ScoreJob::from_json(&json!({})).is_err());
    assert!(parse_truth_json(&json!({}), "rx.l1", None).is_err());
}

#[test]
fn scorer_recovers_code_bias_noise_slip_doppler_cn0_step_and_lock_loss() {
    let (site, nav) = synthetic_constellation();
    let rx_ecef = to_ecef(site).0;
    let (ud, us) = parse_iso8601_utc(TEST_EPOCH_UTC).unwrap();
    let (w0, s0) = utc_to_gps(ud, us, TEST_LEAP_S);
    let lambda = SPEED_OF_LIGHT_MPS / L1_HZ;
    let prns: Vec<u8> = nav.records.iter().map(|r| r.prn).collect();

    // Zero-mean per-satellite code biases on the four constant-C/N0 satellites (0, 1, 2, 4),
    // and 0.0 on the C/N0-step satellite (3) and lock-loss satellite (5) so 1/sigma^2-weighted
    // common removal has exact zero weighted mean at every epoch.
    let code_biases = [2.4, -2.4, 1.2, 0.0, -1.2, 0.0];
    let noise_dbw = -204.0;
    let global_cn0_offset_db = 1.25;

    // Build truth with link tracks:
    // - PRNs 0..4 stay at -159 dBW (45 dB-Hz predicted);
    // - PRN index 3 has an rx_blocked step at t = 20 s (-6 dB: 45 -> 39 dB-Hz, both >= 30 dB-Hz);
    // - PRN index 5 drops from 35 dB-Hz (t = 24 s) to 15 dB-Hz (t = 26 s), crossing 25 dB-Hz at t = 25.0 s,
    //   and loses lock after t = 25 s!
    let mut sat_truths = BTreeMap::new();
    for (idx, &prn) in prns.iter().enumerate() {
        let mut lt = Vec::new();
        for sec in 0..=50 {
            let t = sec as f64;
            let (pwr, blocked) = if idx == 3 {
                if sec >= 20 {
                    (-165.0, true)
                } else {
                    (-159.0, false)
                }
            } else if idx == 5 {
                if sec <= 24 {
                    (-169.0, false) // 35 dB-Hz
                } else if sec == 25 {
                    (-179.0, true) // 25 dB-Hz
                } else {
                    (-189.0, true) // 15 dB-Hz
                }
            } else {
                (-159.0, false) // 45 dB-Hz
            };
            lt.push(LinkSample {
                t_s: t,
                received_power_dbw: Some(pwr),
                rx_blocked: blocked,
                elevation_deg: 45.0,
                interference_w_hz: 0.0,
            });
        }
        sat_truths.insert(
            prn,
            SatTruth {
                visible_s: vec![[0.0, 50.0]],
                link_track: lt,
            },
        );
    }

    let truth = TruthData {
        receiver: ReceiverTrack {
            knots: vec![
                ReceiverKnot {
                    t_s: 0.0,
                    pos_m: rx_ecef,
                    vel_m_s: [0.0; 3],
                    osc_err_s: 1.0e-5,
                },
                ReceiverKnot {
                    t_s: 50.0,
                    pos_m: rx_ecef,
                    vel_m_s: [0.0; 3],
                    osc_err_s: 1.0e-5,
                },
            ],
        },
        other_receiver: None,
        satellites: sat_truths,
        has_atmosphere: false,
        atmosphere: BTreeMap::new(),
    };

    // Generate 50 epochs (t = 0..50 s, even count so +-0.4 m alternating noise averages to 0.0)
    // from the physics model + known perturbations.
    let mut epochs = Vec::with_capacity(50);
    for sec in 0..50usize {
        let t_true = sec as f64;
        let dt_clk = 1.0e-5;
        let t_tag = t_true + dt_clk;
        let (ep_w, ep_s) = add_gps(w0, s0, t_tag);
        let (gw, gs) = add_gps(w0, s0, t_true);

        // Zero-sum alternating code noise across satellites so common removal stays exact even after PRN[5] drops.
        let noise_amp = if sec % 2 == 0 { 0.4 } else { -0.4 };
        let active_n = if sec <= 25 { 6 } else { 5 };
        let mut sats = Vec::with_capacity(active_n);

        for idx in 0..active_n {
            let prn = prns[idx];
            let eph = nav.select(prn, gw, gs).unwrap();
            let g = sv_link_geometry(eph, rx_ecef, site, gw, gs);
            let dop_true = predict_doppler_hz(eph, &truth, prn, w0, s0, t_true);

            // Balanced zero-sum noise pattern on the four constant-C/N0 satellites (0, 1, 2, 4).
            let sat_sign = match idx {
                0 | 2 => 1.0,
                1 | 4 => -1.0,
                _ => 0.0,
            };
            let code_pert = code_biases[idx] + noise_amp * sat_sign;

            let pred_cn0 = truth.satellites[&prn]
                .predicted_cn0_at(t_true, noise_dbw)
                .unwrap();
            let meas_cn0 = pred_cn0 + global_cn0_offset_db;

            // Carrier: constant ambiguity + tiny 0.01-cycle alternating ripple on idx 0,
            // PLUS a +1.0 cycle slip on idx 1 starting at sec == 20!
            let slip_cycles = if idx == 1 && sec >= 20 { 1.0 } else { 0.0 };
            let phase_noise = if idx == 0 {
                if sec % 2 == 0 { 0.01 } else { -0.01 }
            } else {
                0.0
            };
            let l1c = (g.vac_range_m + SPEED_OF_LIGHT_MPS * dt_clk) / lambda
                + 1000.0 * (idx as f64)
                + slip_cycles
                + phase_noise;

            // Common LO offset -500 Hz on all satellites, plus +4.5 Hz Doppler bias on idx 2!
            let dop_bias = if idx == 2 { 4.5 } else { 0.0 };
            let d1c = dop_true - 500.0 + dop_bias;

            sats.push(SatObs {
                prn,
                c1c: Some(g.vac_range_m + SPEED_OF_LIGHT_MPS * dt_clk + code_pert),
                l1c: Some(l1c),
                l1c_lli: 0,
                d1c: Some(d1c),
                s1c: Some(meas_cn0),
            });
        }

        epochs.push(ObsEpoch {
            week: ep_w,
            sow: ep_s,
            flag: 0,
            clock_offset_s: Some(dt_clk),
            sats,
        });
    }

    let obs = RinexObs {
        gps_obs_types: vec!["C1C".into(), "L1C".into(), "D1C".into(), "S1C".into()],
        epochs,
    };
    let cfg = default_cfg();
    let out = score_gnss(&cfg, &obs, &nav, &[], None, None, &truth).expect("score succeeds");

    assert_eq!(out["window"]["epochs"], 50);
    assert!((out["window"]["epoch_interval_s"].as_f64().unwrap() - 1.0).abs() < 1.0e-6);
    assert!((out["cn0_offset_db"].as_f64().unwrap() - global_cn0_offset_db).abs() < 1.0e-6);

    let sats_out = out["satellites"].as_array().unwrap();
    assert_eq!(sats_out.len(), 6);

    // Check code bias & RMS on satellite 0 (bias +2.4 m, noise +-0.4 m -> rms = sqrt(2.4^2 + 0.4^2)).
    let s0_mean = sats_out[0]["code"]["none"]["mean"].as_f64().unwrap();
    let s0_rms = sats_out[0]["code"]["none"]["rms"].as_f64().unwrap();
    let expected_rms0 = (2.4f64 * 2.4 + 0.4 * 0.4).sqrt();
    assert!((s0_mean - 2.4).abs() < 1.0e-5, "s0_mean={s0_mean}");
    assert!((s0_rms - expected_rms0).abs() < 1.0e-5, "s0_rms={s0_rms}");
    let expected_sig = dll_sigma_m(45.0 + global_cn0_offset_db, 2.0, 0.5, 0.001);
    assert!((sats_out[0]["code_sigma_m"].as_f64().unwrap() - expected_sig).abs() < 1.0e-6);

    // Check 1-cycle slip on satellite 1 and post-fit carrier SD unaffected by the 1-cycle jump.
    assert_eq!(sats_out[1]["slips"], 1);
    assert!(sats_out[1]["carrier_sd_cycles"].as_f64().unwrap() < 0.005);
    assert_eq!(sats_out[0]["slips"], 0);
    assert!(
        (sats_out[0]["carrier_sd_cycles"].as_f64().unwrap() - 0.01 * (5.0 / 6.0)).abs() < 0.003
    );

    // Check +4.5 Hz Doppler bias on satellite 2.
    assert!((sats_out[2]["doppler"]["mean"].as_f64().unwrap() - 4.5).abs() < 1.0e-3);
    assert!((sats_out[2]["doppler"]["rms"].as_f64().unwrap() - 4.5).abs() < 1.0e-3);
    assert!(sats_out[0]["doppler"]["rms"].as_f64().unwrap() < 1.0e-3);
    for s in sats_out {
        let el = |key: &str| s[key].as_f64().unwrap();
        let (first, last) = (el("elevation_first_deg"), el("elevation_last_deg"));
        if first.min(last) > 5.5 {
            assert_eq!(s["doppler"]["rms_above_mask"], s["doppler"]["rms"]);
        }
    }

    // Check -6 dB C/N0 step at t = 20.0 s on satellite 3.
    let steps3 = sats_out[3]["cn0"]["steps"].as_array().unwrap();
    assert_eq!(steps3.len(), 1);
    assert!((steps3[0]["time_s"].as_f64().unwrap() - 20.0).abs() < 1.0e-3);
    assert!((steps3[0]["predicted_db"].as_f64().unwrap() - (-6.0)).abs() < 1.0e-3);
    assert!((steps3[0]["measured_db"].as_f64().unwrap() - (-6.0)).abs() < 1.0e-3);

    // Check lock loss at t = 25.0 s on satellite 5.
    assert_eq!(sats_out[5]["arcs"].as_array().unwrap().len(), 1);
    let ll5 = sats_out[5]["lock_losses"].as_array().unwrap();
    assert_eq!(ll5.len(), 1);
    assert!((ll5[0]["time_s"].as_f64().unwrap() - 25.0).abs() < 1.0e-3);
    assert!((ll5[0]["predicted_s"].as_f64().unwrap() - 25.0).abs() < 1.0e-2);
    let pl5 = sats_out[5]["predicted_losses"].as_array().unwrap();
    assert_eq!(pl5.len(), 1);
    assert_eq!(pl5[0]["held"], true);
    assert!((pl5[0]["lost_s"].as_f64().unwrap() - 25.0).abs() < 1.0e-3);
    assert!(sats_out[0]["lock_losses"].as_array().unwrap().is_empty());
}

#[test]
fn scorer_recovers_unmodelled_iono_divergence_and_opposite_code_carrier_signs() {
    let (site, nav) = synthetic_constellation();
    let rx_ecef = to_ecef(site).0;
    let (ud, us) = parse_iso8601_utc(TEST_EPOCH_UTC).unwrap();
    let (w0, s0) = utc_to_gps(ud, us, TEST_LEAP_S);
    let lambda = SPEED_OF_LIGHT_MPS / L1_HZ;
    let prns: Vec<u8> = nav.records.iter().map(|r| r.prn).collect();

    // 140 s run so first 60 s [0..60] and last 60 s [80..140] are disjoint (centers shifted by 80 s).
    // Satellite 0 gets linear ionospheric delay growing from 1.0 m at t=0 to 5.2 m at t=140 s (0.03 m/s).
    let mut atmo = BTreeMap::new();
    for (idx, &prn) in prns.iter().enumerate() {
        let iono0_m = if idx == 0 { 1.0 } else { 1.5 };
        let iono1_m = if idx == 0 { 5.2 } else { 1.5 };
        atmo.insert(
            prn,
            vec![
                AtmoKnot {
                    t_s: 0.0,
                    trop_delay_s: 2.4 / SPEED_OF_LIGHT_MPS,
                    iono_delay_s: iono0_m / SPEED_OF_LIGHT_MPS,
                },
                AtmoKnot {
                    t_s: 140.0,
                    trop_delay_s: 2.4 / SPEED_OF_LIGHT_MPS,
                    iono_delay_s: iono1_m / SPEED_OF_LIGHT_MPS,
                },
            ],
        );
    }

    let truth = TruthData {
        receiver: ReceiverTrack {
            knots: vec![ReceiverKnot {
                t_s: 0.0,
                pos_m: rx_ecef,
                vel_m_s: [0.0; 3],
                osc_err_s: 0.0,
            }],
        },
        other_receiver: None,
        satellites: BTreeMap::new(),
        has_atmosphere: true,
        atmosphere: atmo,
    };

    let mut epochs = Vec::with_capacity(141);
    for sec in 0..=140usize {
        let t = sec as f64;
        let (gw, gs) = add_gps(w0, s0, t);
        let mut sats = Vec::with_capacity(6);
        for &prn in &prns {
            let eph = nav.select(prn, gw, gs).unwrap();
            let g = sv_link_geometry(eph, rx_ecef, site, gw, gs);
            let (trop_m, iono_m) = truth.atmo_delays_m(prn, t);
            // Code is delayed (+iono_m), carrier is advanced (-iono_m).
            let c1c = g.vac_range_m + trop_m + iono_m;
            let l1c = (g.vac_range_m + trop_m - iono_m) / lambda + 500.0;
            sats.push(SatObs {
                prn,
                c1c: Some(c1c),
                l1c: Some(l1c),
                l1c_lli: 0,
                d1c: Some(0.0),
                s1c: Some(45.0),
            });
        }
        epochs.push(ObsEpoch {
            week: gw,
            sow: gs,
            flag: 0,
            clock_offset_s: Some(0.0),
            sats,
        });
    }

    let obs = RinexObs {
        gps_obs_types: vec!["C1C".into(), "L1C".into(), "D1C".into(), "S1C".into()],
        epochs,
    };
    let cfg = default_cfg();
    let out = score_gnss(&cfg, &obs, &nav, &[], None, None, &truth).expect("iono score");
    let s0 = &out["satellites"][0];

    // Truth model removes atmosphere completely; `none` leaves the growing iono delay.
    assert!(s0["code"]["truth"]["rms"].as_f64().unwrap() < 1.0e-6);
    assert!(s0["code"]["none"]["rms"].as_f64().unwrap() > 1.0);
    assert!(s0["carrier_sd_cycles"].as_f64().unwrap() < 1.0e-6);

    // Over 140 s at 0.03 m/s (5/6 after 6-sat common removal = 0.025 m/s), 30 s boxcar centers span 110 s -> ~2.75 m.
    let excess = s0["code_excess_range_m"].as_f64().unwrap();
    assert!((excess - 2.75).abs() < 0.05, "excess={excess}");

    // First 60 s [0..=59] center = 29.5 s, last 60 s [81..=140] center = 110.5 s -> delta_t = 81 s -> delta_iono = 2.43 m -> 2x = +4.86 m!
    let cmc = s0["code_minus_carrier_change_m"].as_f64().unwrap();
    let iono2x = s0["ionosphere_change_2x_m"].as_f64().unwrap();
    assert!((cmc - 4.86).abs() < 1.0e-3, "cmc={cmc}");
    assert!((iono2x - 4.86).abs() < 1.0e-3, "iono2x={iono2x}");
    assert!(out["position_bias_prediction"]["enu_m"].is_array());
}

#[test]
fn scorer_recovers_pvt_enu_offset_clock_drift_and_1ms_jump() {
    let (site, nav) = synthetic_constellation();
    let p0 = to_ecef(site);
    let [e_ax, n_ax, _] = enu_axes(site);
    let (ud, us) = parse_iso8601_utc(TEST_EPOCH_UTC).unwrap();
    let (w0, s0) = utc_to_gps(ud, us, TEST_LEAP_S);

    // Moving receiver trajectory (10 m/s East) over 130 s with +2.0 ppm truth oscillator drift.
    let v_true = e_ax.scale(10.0);
    let truth = TruthData {
        receiver: ReceiverTrack {
            knots: vec![
                ReceiverKnot {
                    t_s: 0.0,
                    pos_m: p0.0,
                    vel_m_s: v_true.0,
                    osc_err_s: 1.0e-5,
                },
                ReceiverKnot {
                    t_s: 130.0,
                    pos_m: p0.plus(v_true.scale(130.0)).0,
                    vel_m_s: v_true.0,
                    osc_err_s: 1.0e-5 + 2.0e-6 * 130.0,
                },
            ],
        },
        other_receiver: Some(ReceiverTrack {
            knots: vec![
                ReceiverKnot {
                    t_s: 0.0,
                    pos_m: p0.plus(n_ax.scale(8.0)).0,
                    vel_m_s: v_true.0,
                    osc_err_s: 0.0,
                },
                ReceiverKnot {
                    t_s: 130.0,
                    pos_m: p0.plus(v_true.scale(130.0)).plus(n_ax.scale(8.0)).0,
                    vel_m_s: v_true.0,
                    osc_err_s: 0.0,
                },
            ],
        }),
        satellites: BTreeMap::new(),
        has_atmosphere: false,
        atmosphere: BTreeMap::new(),
    };

    // First test clean drift error (+2.25 ppm PVT slope vs +2.0 ppm truth -> 0.25 ppm slope error over 60 s windows).
    // Apply exact local ENU offset [+1.5, -2.0, +3.5] m and velocity offset [+0.1, -0.2, +0.3] m/s at each fix's true position.
    let mut pvt_drift = Vec::new();
    for k in 0..=125usize {
        let t_true = k as f64;
        let clk = 1.0e-5 + 2.25e-6 * t_true;
        let (pw, ps) = add_gps(w0, s0, t_true + clk);
        let (p_tr, v_tr, _, _) = truth.receiver.state_at(t_true);
        let [le, ln, lu] = enu_axes(to_geo(V3(p_tr)));
        let dp_local = le.scale(1.5).plus(ln.scale(-2.0)).plus(lu.scale(3.5));
        let dv_local = le.scale(0.1).plus(ln.scale(-0.2)).plus(lu.scale(0.3));
        pvt_drift.push(blank_pvt(
            pw as u32,
            ps,
            clk,
            V3(p_tr).plus(dp_local).0,
            V3(v_tr).plus(dv_local).0,
        ));
    }

    // Paired ANSI-coloured stdout + log drift lines (+2.4 ppm reported vs +2.0 ppm truth -> +0.4 ppm error).
    let mut stdout_lines = String::new();
    let mut log_lines = String::new();
    for sec in 0..=25usize {
        let mm = sec / 60;
        let ss = sec % 60;
        stdout_lines.push_str(&format!(
            "\x1b[1m\x1b[32mPosition at 2024-Jun-28 12:{mm:02}:{ss:02}.000000 UTC using 6 observations\x1b[0m\n"
        ));
        log_lines
            .push_str("I0628 12:00:00.000000 1 rtklib_pvt_gs.cc:4001] RX clock drift: 2.4 [ppm]\n");
    }
    assert_eq!(
        pair_clock_drifts(Some(&stdout_lines), Some(&log_lines), ud, us)
            .unwrap()
            .len(),
        26
    );

    // Round-trip through binary 188-byte encoding!
    let mut pvt_bytes = Vec::with_capacity(pvt_drift.len() * PVT_RECORD_LEN);
    for r in &pvt_drift {
        pvt_bytes.extend_from_slice(&r.to_le_bytes());
    }
    let parsed_pvt = parse_pvt_bytes(&pvt_bytes).expect("valid 188-byte PVT dump");

    let empty_obs = RinexObs {
        gps_obs_types: vec!["C1C".into()],
        epochs: Vec::new(),
    };
    let cfg = default_cfg();
    let out = score_gnss(
        &cfg,
        &empty_obs,
        &nav,
        &parsed_pvt,
        Some(&stdout_lines),
        Some(&log_lines),
        &truth,
    )
    .expect("pvt/clock score");

    let pos = &out["position"];
    assert_eq!(pos["fixes"], 126);
    let mean_enu = pos["mean_enu_m"].as_array().unwrap();
    assert!((mean_enu[0].as_f64().unwrap() - 1.5).abs() < 1.0e-6);
    assert!((mean_enu[1].as_f64().unwrap() - (-2.0)).abs() < 1.0e-6);
    assert!((mean_enu[2].as_f64().unwrap() - 3.5).abs() < 1.0e-6);
    assert!((pos["mean_horizontal_m"].as_f64().unwrap() - 2.5).abs() < 1.0e-6);
    assert!((pos["mean_vertical_m"].as_f64().unwrap() - 3.5).abs() < 1.0e-6);
    assert!((pos["p95_horizontal_m"].as_f64().unwrap() - 2.5).abs() < 1.0e-6);
    assert!((pos["p95_vertical_m"].as_f64().unwrap() - 3.5).abs() < 1.0e-6);
    let mean_vel = pos["mean_velocity_enu"].as_array().unwrap();
    assert!((mean_vel[0].as_f64().unwrap() - 0.1).abs() < 1.0e-6);
    assert!((mean_vel[1].as_f64().unwrap() - (-0.2)).abs() < 1.0e-6);
    assert!((mean_vel[2].as_f64().unwrap() - 0.3).abs() < 1.0e-6);
    // Distance from PVT (+1.5 E, -2.0 N, +3.5 U) to other_stream (0 E, +8.0 N, 0 U) = sqrt(1.5^2 + (-10)^2 + 3.5^2) = sqrt(114.5).
    assert!(
        (pos["mean_distance_to_other_stream_m"].as_f64().unwrap() - 114.5f64.sqrt()).abs() < 1.0e-2
    );

    let clk = &out["clock"];
    assert!((clk["offset_error_drift_max_ppm"].as_f64().unwrap() - 0.25).abs() < 1.0e-4);
    assert!((clk["drift_first_ppm"].as_f64().unwrap() - 2.4).abs() < 1.0e-6);
    assert!((clk["drift_error_mean_ppm"].as_f64().unwrap() - 0.4).abs() < 1.0e-6);
    assert!((clk["drift_error_max_ppm"].as_f64().unwrap() - 0.4).abs() < 1.0e-6);
    assert!(clk["jumps"].as_array().unwrap().is_empty());

    // Now inject a +1.0 ms clock jump at k = 40 s and verify `clock.jumps` catches it.
    let mut pvt_jump = parsed_pvt;
    for r in pvt_jump.iter_mut().skip(40) {
        r.clock_offset_s += 1.0e-3;
        r.rx_time_s += 1.0e-3;
    }
    let out_jump =
        score_gnss(&cfg, &empty_obs, &nav, &pvt_jump, None, None, &truth).expect("jump score");
    let jumps = out_jump["clock"]["jumps"].as_array().unwrap();
    assert_eq!(jumps.len(), 1);
    assert!((jumps[0]["time_s"].as_f64().unwrap() - 40.0).abs() < 1.0e-3);
    assert!((jumps[0]["ms"].as_f64().unwrap() - 1.0).abs() < 1.0e-4);
}

#[test]
fn scorer_handles_broadcast_receiver_model_lli_slip_and_settle_after_gap() {
    use super::model::{klobuchar_l1_m, saastamoinen_m};

    let (site, nav) = synthetic_constellation();
    let rx_ecef = to_ecef(site).0;
    let (lat_rad, lon_rad) = (site.lat_deg.to_radians(), site.lon_deg.to_radians());
    let (ud, us) = parse_iso8601_utc(TEST_EPOCH_UTC).unwrap();
    let (w0, s0) = utc_to_gps(ud, us, TEST_LEAP_S);
    let lambda = SPEED_OF_LIGHT_MPS / L1_HZ;
    let prns: Vec<u8> = nav.records.iter().map(|r| r.prn).collect();
    let klob = nav.klobuchar;

    // Log the exact broadcast Klobuchar + Saastamoinen delays in truth atmosphere.
    let mut atmo = BTreeMap::new();
    for &prn in &prns {
        let mut knots = Vec::new();
        for sec in 0..=20usize {
            let t = sec as f64;
            let (gw, gs) = add_gps(w0, s0, t);
            let eph = nav.select(prn, gw, gs).unwrap();
            let g = sv_link_geometry(eph, rx_ecef, site, gw, gs);
            let trop_m = saastamoinen_m(lat_rad, site.h_m, g.el_rad);
            let iono_m = klobuchar_l1_m(lat_rad, lon_rad, g.el_rad, g.az_rad, gs, klob.as_ref());
            knots.push(AtmoKnot {
                t_s: t,
                trop_delay_s: trop_m / SPEED_OF_LIGHT_MPS,
                iono_delay_s: iono_m / SPEED_OF_LIGHT_MPS,
            });
        }
        atmo.insert(prn, knots);
    }

    let truth = TruthData {
        receiver: ReceiverTrack {
            knots: vec![ReceiverKnot {
                t_s: 0.0,
                pos_m: rx_ecef,
                vel_m_s: [0.0; 3],
                osc_err_s: 0.0,
            }],
        },
        other_receiver: None,
        satellites: BTreeMap::new(),
        has_atmosphere: true,
        atmosphere: atmo,
    };

    // Settle = 3.0 s. PRN[5] has a gap at t = 9..=11 s (re-acquires at t = 12 s) with a 100 m
    // pull-in transient at t = 12..14 s that must be dropped by settle_s = 3.0 s!
    // PRN[0] has an LLI bit-0 flag set at t = 10 s (with only a 0.2-cycle phase step < 0.4).
    let mut epochs = Vec::new();
    for sec in 0..=20usize {
        let t = sec as f64;
        let (gw, gs) = add_gps(w0, s0, t);
        let mut sats = Vec::new();
        for (idx, &prn) in prns.iter().enumerate() {
            if idx == 5 && (9..=11).contains(&sec) {
                continue;
            }
            let eph = nav.select(prn, gw, gs).unwrap();
            let g = sv_link_geometry(eph, rx_ecef, site, gw, gs);
            let (trop_m, iono_m) = truth.atmo_delays_m(prn, t);
            let pull_in_err = if idx == 5 && (sec < 3 || (12..15).contains(&sec)) {
                100.0
            } else {
                0.0
            };
            let (lli, phase_off) = if idx == 0 && sec == 10 {
                (1u8, 0.2)
            } else if idx == 0 && sec > 10 {
                (0u8, 0.2)
            } else {
                (0u8, 0.0)
            };
            sats.push(SatObs {
                prn,
                c1c: Some(g.vac_range_m + trop_m + iono_m + pull_in_err),
                l1c: Some((g.vac_range_m + trop_m - iono_m) / lambda + phase_off),
                l1c_lli: lli,
                d1c: Some(0.0),
                s1c: Some(45.0),
            });
        }
        epochs.push(ObsEpoch {
            week: gw,
            sow: gs,
            flag: 0,
            clock_offset_s: Some(0.0),
            sats,
        });
    }

    let obs = RinexObs {
        gps_obs_types: vec!["C1C".into(), "L1C".into(), "D1C".into(), "S1C".into()],
        epochs,
    };
    let mut cfg = default_cfg();
    cfg.settle_s = 3.0;
    cfg.receiver_corrections = ReceiverCorrections::Broadcast;

    let out = score_gnss(&cfg, &obs, &nav, &[], None, None, &truth).expect("bcast score");
    // Epochs 0, 1, 2 dropped by settle_s = 3.0 -> 18 scored epochs (3..=20).
    assert_eq!(out["window"]["epochs"], 18);
    let sats_out = out["satellites"].as_array().unwrap();
    // Both `truth` and `receiver` residuals are ~0 (pull-in 100 m errors on PRN[5] were dropped!).
    for s in sats_out {
        assert!(s["code"]["receiver"]["rms"].as_f64().unwrap() < 1.0e-5);
        assert!(s["code"]["truth"]["rms"].as_f64().unwrap() < 1.0e-5);
        assert!(s["carrier_sd_cycles"].as_f64().unwrap() < 1.0e-5);
    }
    // LLI bit 0 slip on PRN[0] at sec == 10 was counted and split into a new carrier sub-arc.
    assert_eq!(sats_out[0]["slips"], 1);
    // PRN[5] had 2 raw arcs ([0..8], [12..20]) and 1 lock loss at 8.0 s, and 12 settled epochs (3..=8 and 15..=20).
    assert_eq!(sats_out[5]["arcs"].as_array().unwrap().len(), 2);
    assert_eq!(sats_out[5]["lock_losses"].as_array().unwrap().len(), 1);
    assert_eq!(sats_out[5]["epochs"], 12);
    // Broadcast corrections match truth atmosphere -> predicted position bias is [0, 0, 0].
    let bias_bcast = out["position_bias_prediction"]["enu_m"].as_array().unwrap();
    for v in bias_bcast {
        assert!(v.as_f64().unwrap().abs() < 1.0e-6);
    }
    // With receiver_corrections = Off, unmodelled trop+iono predicts a positive upward bias (~several metres).
    cfg.receiver_corrections = ReceiverCorrections::Off;
    let out_off = score_gnss(&cfg, &obs, &nav, &[], None, None, &truth).expect("off score");
    let bias_off = out_off["position_bias_prediction"]["enu_m"]
        .as_array()
        .unwrap();
    assert!(bias_off[2].as_f64().unwrap().abs() > 1.0);
}

/// What `degraded` changes in otherwise perfect observations, 200 epochs of 20 ms: drops
/// (epoch, satellite index) pairs and adds carrier cycles and Doppler.
fn degraded(
    drop: impl Fn(usize, usize) -> bool,
    cycles: impl Fn(usize, usize) -> f64,
    doppler_hz: f64,
) -> Value {
    let (site, nav) = synthetic_constellation();
    let rx_ecef = to_ecef(site).0;
    let (ud, us) = parse_iso8601_utc(TEST_EPOCH_UTC).unwrap();
    let (w0, s0) = utc_to_gps(ud, us, TEST_LEAP_S);
    let lambda = SPEED_OF_LIGHT_MPS / L1_HZ;
    // An oscillator 1 ppm fast, 1 µs off at the start.
    let knot = |t_s: f64| ReceiverKnot {
        t_s,
        pos_m: rx_ecef,
        vel_m_s: [0.0; 3],
        osc_err_s: 1.0e-6 + 1.0e-6 * t_s,
    };
    let truth = TruthData {
        receiver: ReceiverTrack {
            knots: vec![knot(0.0), knot(10.0)],
        },
        other_receiver: None,
        satellites: BTreeMap::new(),
        has_atmosphere: false,
        atmosphere: BTreeMap::new(),
    };
    let mut epochs = Vec::new();
    for k in 0..200usize {
        let t = k as f64 * 0.02;
        let dt = 1.0e-6 + 1.0e-6 * t;
        let (gw, gs) = add_gps(w0, s0, t);
        let (week, sow) = add_gps(w0, s0, t + dt);
        let mut sats = Vec::new();
        for (idx, r) in nav.records.iter().enumerate() {
            if drop(k, idx) {
                continue;
            }
            let eph = nav.select(r.prn, gw, gs).unwrap();
            let range =
                sv_link_geometry(eph, rx_ecef, site, gw, gs).vac_range_m + SPEED_OF_LIGHT_MPS * dt;
            let shift = predict_doppler_hz(eph, &truth, r.prn, w0, s0, t) - 1.0e-6 * L1_HZ;
            sats.push(SatObs {
                prn: r.prn,
                c1c: Some(range),
                l1c: Some(range / lambda + cycles(k, idx)),
                l1c_lli: 0,
                d1c: Some(shift + doppler_hz),
                s1c: Some(45.0),
            });
        }
        if !sats.is_empty() {
            epochs.push(ObsEpoch {
                week,
                sow,
                flag: 0,
                clock_offset_s: Some(dt),
                sats,
            });
        }
    }
    let obs = RinexObs {
        gps_obs_types: vec!["C1C".into(), "L1C".into(), "D1C".into(), "S1C".into()],
        epochs,
    };
    score_gnss(&default_cfg(), &obs, &nav, &[], None, None, &truth).unwrap()
}

fn slips(v: &Value) -> Vec<u64> {
    let list = v["satellites"].as_array().unwrap();
    list.iter().map(|s| s["slips"].as_u64().unwrap()).collect()
}

/// One epoch left out for all satellites loses none of them, but a slip inside the hole
/// shows, and a satellite away for 0.2 s was lost.
#[test]
fn one_missing_epoch_is_not_a_lost_satellite() {
    let out = degraded(
        |k, idx| k == 50 || idx == 5 && (100..110).contains(&k),
        |k, idx| if idx == 0 && k > 50 { 1.0 } else { 0.0 },
        0.0,
    );
    for (idx, s) in out["satellites"].as_array().unwrap().iter().enumerate() {
        let lost = usize::from(idx == 5);
        assert_eq!(s["arcs"].as_array().unwrap().len(), 1 + lost, "{s}");
        assert_eq!(s["lock_losses"].as_array().unwrap().len(), lost, "{s}");
        for l in s["lock_losses"].as_array().unwrap() {
            let off =
                l["elevation_deg"].as_f64().unwrap() - s["elevation_first_deg"].as_f64().unwrap();
            assert!(off.abs() < 0.1, "{s}");
        }
    }
    assert_eq!(slips(&out), [1, 0, 0, 0, 0, 0]);
}

/// Every residual loses a common term, so errors of all satellites at once have their own
/// numbers, and so has a slip in a hole of one satellite alone.
#[test]
fn common_errors_and_slips_in_holes_show() {
    let common = |v: &Value, key: &str| v["common"][key].as_f64().unwrap();
    let good = degraded(|_, _| false, |_, _| 0.0, 0.0);
    assert!(common(&good, "doppler_error_hz").abs() < 1.0e-3, "{good}");
    assert!(common(&good, "carrier_step_max_cycles") < 0.01, "{good}");
    assert_eq!(good["common"]["slips"], 0);

    let shifted = degraded(|_, _| false, |_, _| 0.0, 1.0);
    assert!((common(&shifted, "doppler_error_hz") - 1.0).abs() < 1.0e-3);

    let jump = degraded(|_, _| false, |k, _| if k >= 80 { 1.0 } else { 0.0 }, 0.0);
    assert_eq!(jump["common"]["slips"], 1);
    assert_eq!(slips(&jump), [0; 6]);

    let hole = degraded(
        |k, idx| idx == 2 && k == 120,
        |k, idx| if idx == 2 && k > 120 { 1.0 } else { 0.0 },
        0.0,
    );
    assert_eq!(slips(&hole), [0, 0, 1, 0, 0, 0]);
}
