//! DTED reader checks against MIL-PRF-89020B (prompt 22; contracts §25.1).
//!
//! The files come from `iqsim_terrain::synth`; the layout checks below use literal
//! offsets from the specification, not the reader's field table.

use iqsim_terrain::dted::{self, HEADER_LEN};
use iqsim_terrain::synth::{DtedSpec, dted_bytes};

fn hill(lat: f64, lon: f64) -> Option<i16> {
    Some((100.0 + 1000.0 * (lat - lat.floor()) - 400.0 * (lon - lon.floor())) as i16)
}

fn text(b: &[u8], at: usize, len: usize) -> &str {
    std::str::from_utf8(&b[at..at + len]).unwrap()
}

#[test]
fn the_layout_follows_the_specification_offsets() {
    let spec = DtedSpec::new(1, 34, -118);
    let b = dted_bytes(&spec, hill);
    // UHL (80 bytes).
    assert_eq!(text(&b, 0, 4), "UHL1");
    assert_eq!(text(&b, 4, 8), "1180000W");
    assert_eq!(text(&b, 12, 8), "0340000N");
    assert_eq!(text(&b, 20, 4), "0030");
    assert_eq!(text(&b, 24, 4), "0030");
    assert_eq!(text(&b, 47, 4), "1201");
    assert_eq!(text(&b, 51, 4), "1201");
    // DSI (648 bytes from 80).
    assert_eq!(text(&b, 80, 3), "DSI");
    assert_eq!(text(&b, 80 + 59, 5), "DTED1");
    assert_eq!(text(&b, 80 + 141, 3), "MSL");
    assert_eq!(text(&b, 80 + 144, 5), "WGS84");
    assert_eq!(text(&b, 80 + 185, 9), "340000.0N");
    assert_eq!(text(&b, 80 + 194, 10), "1180000.0W");
    assert_eq!(text(&b, 80 + 204, 15), "340000N1180000W");
    assert_eq!(text(&b, 80 + 234, 15), "350000N1170000W");
    assert_eq!(text(&b, 80 + 273, 16), "0030003012011201");
    // ACC (2700 bytes from 728), then the first record.
    assert_eq!(text(&b, 728, 3), "ACC");
    assert_eq!(HEADER_LEN, 3428);
    assert_eq!(b[3428], 0xAA);
    assert_eq!(b.len(), 3428 + 1201 * (12 + 2 * 1201));
}

#[test]
fn every_level_parses_with_latitude_dependent_longitude_spacing() {
    // (level, south, rows, cols)
    for (level, south, rows, cols) in [
        (0, 10, 121, 121),
        (0, -61, 121, 61),
        (1, 50, 1201, 601),
        (1, 72, 1201, 401),
        (1, -80, 1201, 301),
        (2, 80, 3601, 601),
    ] {
        let spec = DtedSpec::new(level, south, 20);
        assert_eq!(spec.shape(), (rows, cols));
        let t = dted::parse(&dted_bytes(&spec, hill)).unwrap();
        assert_eq!(t.header.level, level);
        assert_eq!(
            (t.grid.rows, t.grid.cols),
            (rows, cols),
            "level {level} at {south}°"
        );
        assert_eq!(t.grid.south_deg, f64::from(south));
        assert_eq!(t.grid.north_deg(), f64::from(south) + 1.0);
        assert!((t.grid.east_deg() - 21.0).abs() < 1e-12);
        // Spot-check posts against the generating function.
        for (r, c) in [
            (0, 0),
            (rows - 1, cols - 1),
            (rows / 3, cols / 2),
            (7, cols - 2),
        ] {
            let lat = f64::from(south) + r as f64 * t.grid.dlat_deg;
            let lon = 20.0 + c as f64 * t.grid.dlon_deg;
            assert_eq!(
                t.grid.post(r, c),
                hill(lat, lon).map(f32::from),
                "level {level} post ({r}, {c})"
            );
        }
    }
}

#[test]
fn voids_and_negative_heights() {
    let spec = DtedSpec::new(0, 0, 0);
    let b = dted_bytes(&spec, |lat, lon| {
        if lat > 0.5 && lon > 0.5 {
            None
        } else {
            Some(-35)
        }
    });
    let t = dted::parse(&b).unwrap();
    assert_eq!(t.grid.post(0, 0), Some(-35.0));
    assert_eq!(t.grid.post(120, 120), None);
    assert_eq!(t.grid.void_count(), 60 * 60);
    // A void is signed magnitude 0xFFFF in the file.
    let rec = HEADER_LEN + 120 * (12 + 2 * 121);
    assert_eq!(&b[rec + 8 + 2 * 120..rec + 10 + 2 * 120], &[0xFF, 0xFF]);
}

fn patch(b: &mut [u8], at: usize, s: &str) {
    b[at..at + s.len()].copy_from_slice(s.as_bytes());
}

fn rejects(b: &[u8], needle: &str) {
    let e = dted::parse(b).unwrap_err().to_string();
    assert!(e.contains(needle), "expected {needle:?} in {e:?}");
}

#[test]
fn violations_are_rejected() {
    let spec = DtedSpec::new(1, 34, 10);
    let good = dted_bytes(&spec, hill);
    let rec0 = HEADER_LEN;

    let mut b = good.clone();
    b[rec0 + 20] ^= 1;
    rejects(&b, "checksum");

    let mut b = good.clone();
    b[rec0] = 0xAB;
    rejects(&b, "sentinel");

    let mut b = good.clone();
    b[rec0 + 3] = 5;
    rejects(&b, "block count");

    rejects(&good[..good.len() - 1], "bytes");

    let mut b = good.clone();
    patch(&mut b, 0, "UHL2");
    rejects(&b, "UHL1");

    let mut b = good.clone();
    patch(&mut b, 80 + 59, "DTED3");
    rejects(&b, "series");

    let mut b = good.clone();
    patch(&mut b, 80 + 144, "WGS72");
    rejects(&b, "horizontal datum");

    let mut b = good.clone();
    patch(&mut b, 80 + 141, "HAE");
    rejects(&b, "vertical datum");

    let mut b = good.clone();
    patch(&mut b, 80 + 234, "360000N");
    rejects(&b, "north-east corner");

    let mut b = good.clone();
    patch(&mut b, 728, "ACX");
    rejects(&b, "ACC");

    // A zone I longitude spacing claimed for a zone II cell: 3″ at 50°N must be 6″.
    let mut b = dted_bytes(&DtedSpec::new(1, 50, 10), hill);
    patch(&mut b, 20, "0030");
    rejects(&b, "longitude interval");

    // Level 2 latitude spacing in a Level 1 file.
    let mut b = good.clone();
    patch(&mut b, 24, "0010");
    rejects(&b, "latitude interval");

    // Counts that disagree with the spacing.
    let mut b = good.clone();
    patch(&mut b, 51, "1200");
    rejects(&b, "counts");

    // UHL and DSI disagree.
    let mut b = good.clone();
    patch(&mut b, 80 + 194, "0110000.0E");
    rejects(&b, "DSI origin");

    // A non-whole-degree origin.
    let mut b = good.clone();
    patch(&mut b, 12, "0343000N");
    rejects(&b, "whole degree");

    let mut b = good.clone();
    patch(&mut b, 80 + 3, "X");
    rejects(&b, "classification");

    rejects(&good[..100], "shorter");
}

/// Review fix: the UHL absolute vertical accuracy is right-justified by the
/// specification ("  NA", "  25"); left-justified fields from other producers parse too.
#[test]
fn accuracy_fields_parse_with_either_justification() {
    let spec = DtedSpec::new(1, 34, 10);
    let good = dted_bytes(&spec, hill);
    assert_eq!(&good[28..32], b"  NA");
    assert_eq!(dted::parse(&good).unwrap().header.vertical_accuracy_m, None);
    for (text, want) in [
        (&b"NA  "[..], None),
        (b"  25", Some(25)),
        (b"25  ", Some(25)),
        (b"0025", Some(25)),
    ] {
        let mut b = good.clone();
        b[28..32].copy_from_slice(text);
        assert_eq!(
            dted::parse(&b).unwrap().header.vertical_accuracy_m,
            want,
            "{:?}",
            std::str::from_utf8(text)
        );
    }
    let mut b = good.clone();
    b[28..32].copy_from_slice(b" 2 5");
    assert!(dted::parse(&b).is_err());
}
