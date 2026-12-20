//! GeoTIFF reader checks (prompt 22; contracts §25.2).

use iqsim_terrain::geotiff::{self, VerticalDatum};
use iqsim_terrain::synth::{GeoTiffSpec, RasterType, SampleType, geotiff_bytes};

fn ramp(lat: f64, lon: f64) -> f64 {
    (500.0 + 300.0 * (lat - 45.0) - 200.0 * (lon - 7.0)).round()
}

#[test]
fn area_and_point_rasters_place_posts_correctly() {
    for raster in [RasterType::Area, RasterType::Point] {
        let spec = GeoTiffSpec::geographic(40, 30, 7.0, 45.3, 0.01, 0.01, raster);
        let t = geotiff::parse(&geotiff_bytes(&spec, ramp)).unwrap();
        let h = &t.header;
        assert_eq!((h.width, h.height), (40, 30));
        assert_eq!(h.vertical, Some(VerticalDatum::Msl));
        assert_eq!(h.vertical_epsg, Some(5773));
        assert_eq!(h.geographic_epsg, 4326);
        let off = if raster == RasterType::Area {
            0.005
        } else {
            0.0
        };
        assert!((h.west_deg - (7.0 + off)).abs() < 1e-12);
        assert!((h.south_deg - (45.3 - off - 29.0 * 0.01)).abs() < 1e-12);
        // Grid row 0 is the south (last file) row.
        for (r, c) in [(0, 0), (29, 39), (12, 5)] {
            let (lat, lon) = (h.south_deg + r as f64 * 0.01, h.west_deg + c as f64 * 0.01);
            let (slat, slon) = spec.post(29 - r, c);
            assert_eq!(
                t.grid.post(r, c),
                Some(ramp(slat, slon) as f32),
                "{raster:?} ({r}, {c})"
            );
            assert!((slat - lat).abs() < 1e-12 && (slon - lon).abs() < 1e-12);
        }
    }
}

#[test]
fn tiled_float_rasters_with_nodata_and_nan() {
    let mut spec = GeoTiffSpec::geographic(37, 21, -3.0, 52.0, 0.002, 0.001, RasterType::Area);
    spec.sample = SampleType::F32;
    spec.tile = Some(16);
    spec.nodata = Some("-9999".to_owned());
    let t = geotiff::parse(&geotiff_bytes(&spec, |lat, lon| {
        if lon > -2.95 && lat > 51.99 {
            -9999.0
        } else if lon < -2.99 {
            f64::NAN
        } else {
            12.25
        }
    }))
    .unwrap();
    assert_eq!(t.header.layout, "tiles");
    assert_eq!(t.header.sample, "f32");
    assert_eq!(t.header.nodata, Some(-9999.0));
    assert!(t.grid.void_count() > 0);
    assert_eq!(t.grid.post(0, 10), Some(12.25));
    assert_eq!(t.grid.post(0, 0), None);
    assert_eq!(t.grid.post(20, 36), None);
    for s in [
        SampleType::I16,
        SampleType::U16,
        SampleType::I32,
        SampleType::F64,
    ] {
        let mut spec = GeoTiffSpec::geographic(5, 4, 0.0, 1.0, 0.1, 0.1, RasterType::Point);
        spec.sample = s;
        let t = geotiff::parse(&geotiff_bytes(&spec, |_, _| 42.0)).unwrap();
        assert_eq!(t.grid.post(1, 1), Some(42.0), "{s:?}");
    }
}

#[test]
fn deflate_and_lzw_rasters_decode() {
    use tiff::encoder::{Compression, DeflateLevel, TiffEncoder, colortype};
    use tiff::tags::Tag;
    for compression in [
        Compression::Deflate(DeflateLevel::Balanced),
        Compression::Lzw,
    ] {
        let (w, h) = (24_u32, 18_u32);
        let data: Vec<i16> = (0..w * h).map(|i| (i % 300) as i16 - 50).collect();
        let mut buf = std::io::Cursor::new(Vec::new());
        {
            let mut enc = TiffEncoder::new(&mut buf)
                .unwrap()
                .with_compression(compression);
            let mut img = enc.new_image::<colortype::GrayI16>(w, h).unwrap();
            let e = img.encoder();
            e.write_tag(Tag::ModelPixelScaleTag, &[0.5_f64, 0.25, 0.0][..])
                .unwrap();
            e.write_tag(
                Tag::ModelTiepointTag,
                &[0.0_f64, 0.0, 0.0, 10.0, 20.0, 0.0][..],
            )
            .unwrap();
            let keys: [u16; 20] = [
                1, 1, 0, 4, 1024, 0, 1, 2, 1025, 0, 1, 2, 2048, 0, 1, 4326, 4096, 0, 1, 4979,
            ];
            e.write_tag(Tag::GeoKeyDirectoryTag, &keys[..]).unwrap();
            img.write_data(&data).unwrap();
        }
        let t = geotiff::parse(buf.get_ref()).unwrap();
        assert_ne!(t.header.compression, 1);
        assert_eq!(t.header.vertical, Some(VerticalDatum::Ellipsoid));
        assert_eq!(t.header.raster_type, "point");
        assert_eq!((t.grid.west_deg, t.grid.north_deg()), (10.0, 20.0));
        // File row 0 (north) is grid row h − 1.
        assert_eq!(t.grid.post(h as usize - 1, 3), Some(f32::from(data[3])));
        assert_eq!(
            t.grid.post(0, 0),
            Some(f32::from(data[((h - 1) * w) as usize]))
        );
    }
}

fn rejects(spec: &GeoTiffSpec, needle: &str) {
    let e = geotiff::parse(&geotiff_bytes(spec, |_, _| 1.0))
        .unwrap_err()
        .to_string();
    assert!(e.contains(needle), "expected {needle:?} in {e:?}");
}

#[test]
fn unsupported_georeferencing_is_rejected() {
    let base = GeoTiffSpec::geographic(4, 4, 0.0, 1.0, 0.1, 0.1, RasterType::Area);

    let mut s = base.clone();
    s.set_key(1024, Some(1));
    rejects(&s, "projected");

    let mut s = base.clone();
    s.set_key(2048, Some(4269));
    rejects(&s, "not WGS84");

    let mut s = base.clone();
    s.set_key(4096, Some(5703));
    rejects(&s, "vertical CRS EPSG:5703");

    let mut s = base.clone();
    s.set_key(4099, Some(9002));
    rejects(&s, "metres");

    let mut s = base.clone();
    s.set_key(2054, Some(9101));
    rejects(&s, "degrees");

    let mut s = base.clone();
    s.set_key(1025, Some(3));
    rejects(&s, "GTRasterTypeGeoKey");

    let mut s = base.clone();
    s.geokeys.clear();
    rejects(&s, "GTModelTypeGeoKey");

    let mut s = base.clone();
    s.dlat_deg = -0.1;
    rejects(&s, "north-up");

    let mut s = base.clone();
    s.nodata = Some("none".to_owned());
    rejects(&s, "GDAL_NODATA");

    let mut s = base.clone();
    s.west_deg = 179.9;
    s.dlon_deg = 0.5;
    rejects(&s, "outside the globe");

    // A user-defined WGS84 CRS is accepted; no vertical key leaves the datum open.
    let mut s = base.clone();
    s.set_key(2048, Some(32767));
    s.set_key(2050, Some(6326));
    s.set_key(4096, None);
    let t = geotiff::parse(&geotiff_bytes(&s, |_, _| 1.0)).unwrap();
    assert_eq!(t.header.geographic_epsg, 0);
    assert_eq!(t.header.vertical, None);
}

/// Review fixes: nodata compares in the sample's own type, non-heights are refused,
/// 64-bit integers decode, a vertical transform is refused, oversized GeoKey
/// parameter references do not allocate.
#[test]
fn nodata_in_the_source_type_and_sample_checks() {
    // A fractional Float32 sentinel and the common −FLT_MAX one.
    for sentinel in ["-9999.1", "-3.4028235e38", "-3.40282346638529e+38"] {
        let mut spec = GeoTiffSpec::geographic(4, 4, 7.0, 45.0, 0.01, 0.01, RasterType::Point);
        spec.sample = SampleType::F32;
        spec.nodata = Some(sentinel.to_owned());
        let n: f64 = sentinel.parse().unwrap();
        let t = geotiff::parse(&geotiff_bytes(
            &spec,
            |lat, _| {
                if lat > 44.985 { n } else { 12.5 }
            },
        ))
        .unwrap();
        assert_eq!(t.grid.void_count(), 8, "{sentinel}");
        assert_eq!(t.grid.post(0, 0), Some(12.5));
    }
    // Integers: exact match only; 64-bit types (signed and unsigned).
    for sample in [SampleType::I64, SampleType::U64, SampleType::I32] {
        let mut spec = GeoTiffSpec::geographic(4, 4, 7.0, 45.0, 0.01, 0.01, RasterType::Point);
        spec.sample = sample;
        spec.nodata = Some("65535".to_owned());
        let t = geotiff::parse(&geotiff_bytes(&spec, |lat, _| {
            if lat > 44.995 { 65535.0 } else { 321.0 }
        }))
        .unwrap();
        assert_eq!(t.grid.void_count(), 4, "{sample:?}");
        assert_eq!(t.grid.post(0, 3), Some(321.0));
        let h =
            geotiff::read_header(std::io::Cursor::new(geotiff_bytes(&spec, |_, _| 1.0))).unwrap();
        assert!(h.sample.ends_with("64") || sample == SampleType::I32);
    }
    // Infinity, a Float64 beyond f32 and an undeclared sentinel are not heights.
    for (sample, bad) in [
        (SampleType::F32, f64::INFINITY),
        (SampleType::F64, 1e300),
        (SampleType::F64, -1e39),
        (SampleType::I32, -999_999.0),
    ] {
        let mut spec = GeoTiffSpec::geographic(3, 3, 7.0, 45.0, 0.01, 0.01, RasterType::Point);
        spec.sample = sample;
        let bytes = geotiff_bytes(&spec, |lat, lon| {
            if lat > 44.995 && lon < 7.005 {
                bad
            } else {
                1.0
            }
        });
        let e = geotiff::parse(&bytes).unwrap_err().to_string();
        assert!(e.contains("is not a height"), "{sample:?} {bad}: {e}");
    }
    // A vertical scale or offset is refused, the identity accepted.
    for (vertical, ok) in [
        ([0.0, 0.0, 0.0], true),
        ([1.0, 0.0, 0.0], true),
        ([0.1, 0.0, 0.0], false),
        ([0.0, 0.0, 5.0], false),
        ([0.0, 3.0, 0.0], false),
    ] {
        let mut spec = GeoTiffSpec::geographic(3, 3, 7.0, 45.0, 0.01, 0.01, RasterType::Point);
        spec.vertical = vertical;
        let r = geotiff::parse(&geotiff_bytes(&spec, |_, _| 1.0));
        assert_eq!(r.is_ok(), ok, "{vertical:?}: {r:?}");
        if !ok {
            let e = r.unwrap_err().to_string();
            assert!(e.contains("not supported"), "{e}");
        }
    }
    // Many keys over one large double range: range-checked, not copied.
    let mut spec = GeoTiffSpec::geographic(3, 3, 7.0, 45.0, 0.01, 0.01, RasterType::Point);
    spec.double_params = vec![0.5; 60_000];
    for k in 0..2000_u16 {
        spec.geokeys.push([5000 + k, 34736, 60_000, 0]);
    }
    spec.geokeys.sort_by_key(|k| k[0]);
    assert!(geotiff::parse(&geotiff_bytes(&spec, |_, _| 1.0)).is_ok());
    spec.geokeys.push([9000, 34736, 2, 59_999]);
    let e = geotiff::parse(&geotiff_bytes(&spec, |_, _| 1.0))
        .unwrap_err()
        .to_string();
    assert!(e.contains("points past GeoDoubleParams"), "{e}");
}
