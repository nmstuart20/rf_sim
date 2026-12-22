//! Local hillshade at the current map extent. Zero denotes missing coverage.

use super::Result;
use iqsim_geo::Geoid;
use iqsim_terrain::{Terrain, TileIndex};
use serde::Deserialize;
use std::path::PathBuf;

pub(super) struct Relief {
    pub path: PathBuf,
    pub center: [f64; 2],
    terrain: Terrain,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct View {
    south: f64,
    north: f64,
    west: f64,
    east: f64,
    width: usize,
    height: usize,
}

impl Relief {
    pub fn open(path: &str) -> Result<Self> {
        let path = std::fs::canonicalize(path)?;
        let tiles = TileIndex::scan(&path, &|_| Ok(()))?.select(None, None, &|_| Ok(()))?;
        let first = &tiles.first().ok_or("no elevation tiles found")?.info;
        let center = [
            (first.south_deg + first.north_deg()) / 2.,
            (first.west_deg + first.east_deg()) / 2.,
        ];
        Ok(Self {
            path,
            center,
            terrain: Terrain::new(tiles, iqsim_terrain::DEFAULT_CACHE_BYTES, Geoid::Zero),
        })
    }

    pub fn shade(&self, view: View) -> Result<Vec<u8>> {
        let View {
            south,
            north,
            west,
            east,
            width,
            height,
        } = view;
        if !(1..=900).contains(&width)
            || !(1..=900).contains(&height)
            || !(1e-7..=180.).contains(&(north - south))
            || !(1e-7..=360.).contains(&(east - west))
            || south < -90.
            || north > 90.
            || west < -360.
            || east > 360.
        {
            return Err("invalid map extent or resolution".into());
        }
        let dlat = (north - south) / height as f64;
        let dlon = (east - west) / width as f64;
        let stride = width + 2;
        let mut pixels = Vec::with_capacity(width * height);
        let mut posts = vec![None; stride * 3];
        for row in 0..height + 2 {
            let lat = north - (row as f64 - 0.5) * dlat;
            for col in 0..stride {
                let lon = west + (col as f64 - 0.5) * dlon;
                posts[(row % 3) * stride + col] = self
                    .terrain
                    .elevation(lat, (lon + 180.).rem_euclid(360.) - 180.)?
                    .ellipsoid_m();
            }
            if row < 2 {
                continue;
            }
            let rad = (lat + dlat).to_radians();
            let (m, n) = iqsim_terrain::terrain::radii(rad);
            let dx = dlon.to_radians() * n * libm::cos(rad);
            let dy = dlat.to_radians() * m;
            for col in 1..=width {
                let i = ((row - 1) % 3) * stride + col;
                let Some(z) = posts[i] else {
                    pixels.push(0);
                    continue;
                };
                // Exaggerate slopes fourfold and illuminate from the northwest.
                let x = 2. * (posts[i + 1].unwrap_or(z) - posts[i - 1].unwrap_or(z)) / dx;
                let y = 2.
                    * (posts[(row % 3) * stride + col].unwrap_or(z)
                        - posts[((row - 2) % 3) * stride + col].unwrap_or(z))
                    / dy;
                let light = (0.5 * x + 0.5 * y + std::f64::consts::FRAC_1_SQRT_2)
                    / libm::sqrt(1. + x * x + y * y);
                pixels.push((45. + 210. * light).clamp(1., 255.) as u8);
            }
        }
        Ok(pixels)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iqsim_terrain::synth::{DtedSpec, dted_bytes};

    #[test]
    fn dted_slopes_and_gaps() {
        let dir = std::env::temp_dir().join(format!("hillshade-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let bytes = dted_bytes(&DtedSpec::new(0, 51, 0), |_, lon| {
            Some((10000. * (lon - 0.5).abs()) as i16)
        });
        std::fs::write(dir.join("test.dt0"), bytes).unwrap();
        let relief = Relief::open(dir.to_str().unwrap()).unwrap();
        let pixels = relief
            .shade(View {
                south: 51.2,
                north: 51.8,
                west: -0.1,
                east: 1.1,
                width: 120,
                height: 30,
            })
            .unwrap();
        assert_eq!(pixels.len(), 3600);
        assert_eq!(pixels[0], 0);
        assert!(pixels[30] > 0 && pixels[30] < pixels[90]);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
