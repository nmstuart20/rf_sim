//! Opt-in conducted timing test only. Zero IQ can still leak LO power.
//! Connect a terminated, attenuated path before setting IQSIM_B205MINI_SERIAL.
#![forbid(unsafe_code)]
#![cfg(feature = "uhd")]

use iqsim_contracts::hil::{RadioModel, TxCalibration};
use iqsim_hil::{
    HilErrorKind,
    session::{ChannelConfig, RadioConfig, TxSession},
    uhd,
};
use std::{sync::Arc, time::Duration};

#[test]
#[ignore = "transmits two short zero-IQ bursts at 915 MHz, minimum gain"]
fn timed_burst_and_underflow() {
    let serial = std::env::var("IQSIM_B205MINI_SERIAL")
        .expect("set IQSIM_B205MINI_SERIAL after terminating the RF path");
    assert!(!serial.is_empty() && serial.chars().all(|c| c.is_ascii_alphanumeric()));
    // The illustrative grid is used only to force gain zero. No level measurement.
    let mut table = TxCalibration::from_json(include_str!(
        "../../../examples/hil/b205mini_calibration.json"
    ))
    .unwrap();
    table.serial.clone_from(&serial);
    let level = table.channels[0].full_scale_at(915e6, 0.0).unwrap();
    let cfg = RadioConfig {
        name: "conducted".into(),
        model: RadioModel::B205mini,
        args: format!("type=b200,serial={serial},master_clock_rate=32000000"),
        serial,
        clock_source: "internal".into(),
        time_source: "internal".into(),
        master_clock_hz: Some(32e6),
        rate: (1_000_000, 1),
        start_delay: Duration::from_millis(150),
        level_tolerance_db: 1e-6,
        calibration: Arc::new(table),
        channels: vec![ChannelConfig {
            stream: "zeros".into(),
            stream_index: 0,
            channel: 0,
            antenna: "TX/RX".into(),
            frequency_hz: 915e6,
            bandwidth_hz: 800e3,
            inverted: false,
            target_full_scale_dbm: level,
            path_loss_db: 0.0,
            planned_gain_db: 0.0,
        }],
    };
    let open = |c| TxSession::open(vec![c], &*uhd::opener(), uhd::version(), 1);
    let bad = RadioConfig {
        rate: (3_000_000, 1),
        ..cfg.clone()
    };
    let error = open(bad).err().expect("32 MHz cannot yield 3 MS/s");
    assert!(error.message.contains("negotiated"), "{error}");
    let zeros = [0; 8192];
    let mut session = open(cfg.clone()).unwrap();
    for _ in 0..120 {
        session.deliver(&[&zeros]).unwrap();
    }
    let (_, report) = session.finish(None).unwrap();
    let ch = &report.devices[0].channels[0];
    assert_eq!(ch.samples, 491520);
    assert_eq!(ch.gain_db, 0.0);
    assert_eq!(ch.rate_hz, 1e6);
    let mut stalled = open(cfg).unwrap();
    stalled.deliver(&[&zeros]).unwrap();
    std::thread::sleep(Duration::from_millis(350));
    let e = stalled.finish(None).unwrap_err();
    assert_eq!(e.kind, HilErrorKind::Underflow, "{e}");
}
