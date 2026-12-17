//! Recover protocol fields from independently generated complex recordings.
mod common;
use common::Signal;
use iqsim_testtools::{
    gillham::altitude_ft,
    modeac::{CodeBit::*, InterrogationMode::*, ReplyCode, find_interrogations, find_replies},
    pulses::{Pulse, detect},
};

const START: f64 = 10e-6;
const RATE: f64 = 10e6;

fn pulses(signal: &Signal) -> Vec<Pulse> {
    detect(&signal.iq, signal.rate, &Default::default())
}

fn interrogation(delay: f64, p2: Option<f64>) -> Signal {
    let mut signal = Signal::new(RATE, 1024);
    signal.pulse(START, 0.8e-6, 0.5);
    signal.pulse(START + delay, 0.8e-6, 0.5);
    if let Some(a) = p2 {
        signal.pulse(START + 2e-6, 0.8e-6, a);
    }
    signal
}

#[test]
fn interrogations() {
    for (delay, mode) in [(8e-6, A), (17e-6, B), (21e-6, C), (25e-6, D)] {
        for p2 in [None, Some(0.8), Some(0.1)] {
            let signal = interrogation(delay, p2);
            let matches = find_interrogations(&pulses(&signal), &Default::default());
            assert_eq!(matches.len(), 1);
            let pair = matches[0];
            assert_eq!(pair.mode, mode);
            assert!((pair.p1_lead_s - START).abs() <= 5e-9);
            assert!((pair.p3_lead_s - START - delay).abs() <= 5e-9);
            assert!((pair.p1_amplitude - 0.5).abs() < 0.02);
            assert!((pair.p3_amplitude - 0.5).abs() < 0.02);
            assert_eq!(pair.p2_amplitude.is_some(), p2.is_some());
            if let Some(a) = p2 {
                assert!((pair.p2_amplitude.unwrap() - a).abs() < 0.02);
            }
        }
    }
}

#[test]
fn spacing_and_consumption() {
    let invalid = interrogation(8.3e-6, None);
    assert!(find_interrogations(&pulses(&invalid), &Default::default()).is_empty());
    let mut signal = interrogation(8e-6, None);
    signal.pulse(START + 16e-6, 0.8e-6, 0.5);
    let matches = find_interrogations(&pulses(&signal), &Default::default());
    assert_eq!(matches.len(), 1);
    assert!((matches[0].p1_lead_s - START).abs() <= 5e-9);
    let mut signal = interrogation(8.15e-6, None);
    signal.pulse(START + 21e-6, 0.8e-6, 0.5);
    let mut measured = pulses(&signal);
    measured.reverse();
    assert_eq!(
        find_interrogations(&measured, &Default::default())[0].mode,
        C
    );
    measured[0].amplitude *= 0.25;
    assert_eq!(
        find_interrogations(&measured, &Default::default())[0].mode,
        A
    );
}

// Independent one-hot squawks at the thirteen physical positions.
const MASKS: [u16; 13] = [
    0o0010, 0o1000, 0o0020, 0o2000, 0o0040, 0o4000, 0, 0o0100, 0o0001, 0o0200, 0o0002, 0o0400,
    0o0004,
];

fn add_reply(signal: &mut Signal, t: f64, bits: u16, spi: bool) {
    signal.pulse(t, 0.45e-6, 0.5);
    for (i, mask) in MASKS.iter().enumerate() {
        if bits & mask != 0 {
            signal.pulse(t + (i + 1) as f64 * 1.45e-6, 0.45e-6, 0.5);
        }
    }
    signal.pulse(t + 20.3e-6, 0.45e-6, 0.5);
    if spi {
        signal.pulse(t + 24.65e-6, 0.45e-6, 0.5);
    }
}

fn downlink(bits: u16, spi: bool) -> Signal {
    let mut signal = Signal::new(RATE, 1024);
    add_reply(&mut signal, START, bits, spi);
    signal
}

#[test]
fn squawks_and_spi() {
    for bits in [0, 0o7777, 0o4321, 0o1200] {
        for spi in [false, true] {
            let signal = downlink(bits, spi);
            let replies = find_replies(&pulses(&signal), &Default::default());
            // Slot 3 and SPI also form an apparent framing pair.
            let phantom = spi && bits & 0o0020 != 0;
            assert_eq!(replies.len(), 1 + usize::from(phantom));
            if phantom {
                assert!((replies[1].f1_lead_s - START - 4.35e-6).abs() < 5e-9);
                assert!(replies[1].garbled);
            }
            let r = replies[0];
            assert_eq!(r.code.bits, bits);
            assert_eq!(r.code.squawk(), format!("{bits:04o}"));
            assert_eq!(r.spi, spi);
            assert!(!r.x_pulse && !r.garbled);
            assert!((r.amplitude - 0.5).abs() < 0.02);
            assert!((r.f1_lead_s - START).abs() < 5e-9);
            assert!((r.f2_lead_s - START - 20.3e-6).abs() < 5e-9);
        }
    }
    for s in ["123", "01234", "+123", "9765", " 123", "a111"] {
        assert_eq!(ReplyCode::from_squawk(s), None);
    }
    assert_eq!(
        ReplyCode::from_squawk("0123").unwrap().squawk_digits(),
        [0, 1, 2, 3]
    );
}

#[test]
fn every_code_bit() {
    for (k, bit) in [C1, A1, C2, A2, C4, A4, B1, D1, B2, D2, B4, D4]
        .into_iter()
        .enumerate()
    {
        let mut signal = downlink(0, false);
        let slot = k + 1 + usize::from(k >= 6);
        signal.pulse(START + slot as f64 * 1.45e-6, 0.45e-6, 0.5);
        let r = find_replies(&pulses(&signal), &Default::default())[0];
        assert!(r.code.bit(bit));
        assert_eq!(r.code.bits, MASKS[slot - 1]);
        assert!(!r.garbled);
    }
}

#[test]
fn pressure_altitudes_from_published_squawks() {
    for (bits, feet) in [(0o6520, 10000), (0o0040, -1200)] {
        let signal = downlink(bits, false);
        let r = find_replies(&pulses(&signal), &Default::default())[0];
        assert_eq!(altitude_ft(r.code), Some(feet));
    }
}

#[test]
fn x_pulse_and_interleaving() {
    let mut signal = downlink(0, false);
    signal.pulse(START + 10.15e-6, 0.45e-6, 0.5);
    let r = find_replies(&pulses(&signal), &Default::default())[0];
    assert!(r.x_pulse);
    assert_eq!(r.code.bits, 0);
    let mut signal = downlink(0o1200, false);
    add_reply(&mut signal, START + 2e-6, 0o4321, false);
    let replies = find_replies(&pulses(&signal), &Default::default());
    assert_eq!(replies.len(), 2, "{replies:?}");
    assert!(replies.iter().all(|r| r.garbled));
}

#[test]
fn framing_and_garble_rules() {
    let frame = pulses(&downlink(0, false));
    let mut extra = frame[0];
    extra.lead_s += 1.45e-6;
    extra.trail_s += 1.45e-6;
    let decode = |p| find_replies(&[frame[0], frame[1], p], &Default::default());
    assert!(!decode(extra)[0].garbled);
    for rejected in [
        Pulse {
            amplitude: 0.1,
            ..extra
        },
        Pulse {
            trail_s: extra.trail_s + 0.3e-6,
            ..extra
        },
    ] {
        let r = decode(rejected)[0];
        assert!(r.garbled);
        assert_eq!(r.code.bits, 0);
    }
    assert!(
        decode(Pulse {
            overlapped: true,
            ..extra
        })[0]
            .garbled
    );
    let mut second = frame[1];
    second.lead_s += 0.05e-6;
    second.trail_s += 0.05e-6;
    let both = decode(second);
    assert_eq!(both.len(), 2);
    assert!(both.iter().all(|r| r.garbled));
    for bad in [
        Pulse {
            amplitude: 0.1,
            ..second
        },
        Pulse {
            trail_s: second.trail_s + 1e-6,
            ..second
        },
        Pulse {
            lead_s: second.lead_s + 0.1e-6,
            trail_s: second.trail_s + 0.1e-6,
            ..second
        },
    ] {
        assert!(find_replies(&[frame[0], bad], &Default::default()).is_empty());
    }
}

#[test]
fn noisy_frames() {
    let mut signal = interrogation(21e-6, Some(0.8));
    signal.noise(0.05);
    let q = find_interrogations(&pulses(&signal), &Default::default())[0];
    assert_eq!(q.mode, C);
    assert!(q.p2_amplitude.is_some());
    assert!((q.p1_lead_s - START).abs() <= 15e-9, "{q:?}");
    let mut within_15_ns = 0;
    for bits in [0, 0o7777, 0o4321, 0o1200] {
        for spi in [false, true] {
            let mut signal = downlink(bits, spi);
            signal.noise(0.05);
            let r = find_replies(&pulses(&signal), &Default::default())[0];
            assert_eq!(r.code.bits, bits);
            assert_eq!(r.spi, spi);
            assert!(!r.garbled);
            let error = (r.f1_lead_s - START).abs();
            within_15_ns += usize::from(error <= 15e-9);
            assert!(error <= 36e-9, "{r:?}");
        }
    }
    eprintln!("20 dB replies within 15 ns: {within_15_ns}/8");
    assert!(within_15_ns >= 6);
}

#[test]
fn phantoms_inside_a_clean_reply_are_marked() {
    // The first F2 and the second reply's A2 are 14 slots apart.
    // Even the second F1 fits a valid slot inside that phantom frame.
    let mut signal = downlink(0o6520, false);
    add_reply(&mut signal, START + 24.0 * 1.45e-6, 0o3520, false);
    let replies = find_replies(&pulses(&signal), &Default::default());
    let words: Vec<_> = replies.iter().map(|r| r.code.bits).collect();
    assert_eq!(words, [0o6520, 0o1400, 0o0604, 0o3520]);
    // Both phantoms start inside the first reply and are marked; the second reply,
    // which starts after the first one ends, stays clean.
    assert!(replies[1].garbled);
    assert!(replies[2].garbled);
    assert!(!replies[0].garbled);
    assert!(!replies[3].garbled);
}

#[test]
fn much_weaker_pulses_neither_garble_nor_add_bits() {
    // An off-grid pulse inside the frame: 30 dB down it is ignored, 10 dB down it
    // garbles (and on a code slot 30 dB down it sets no bit).
    for (amplitude, garbled) in [(0.5 / 31.6, false), (0.5 / 3.16, true)] {
        let mut signal = downlink(0o4521, false);
        signal.pulse(START + 5.0e-6, 0.45e-6, amplitude);
        let r = find_replies(&pulses(&signal), &Default::default())[0];
        assert_eq!(r.garbled, garbled, "{amplitude}");
        assert_eq!(r.code.bits, 0o4521);
    }
    let mut signal = downlink(0, false);
    signal.pulse(START + 1.45e-6, 0.45e-6, 0.5 / 31.6);
    let r = find_replies(&pulses(&signal), &Default::default())[0];
    assert_eq!(r.code.bits, 0);
    assert!(!r.garbled);
}
