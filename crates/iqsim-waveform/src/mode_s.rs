//! Mode S downlink words and pulse-position modulation. Bit layouts follow
//! The 1090 MHz Riddle, chapters 5, 7, 10 and 13 (see contracts §29).

/// Platform state at transmission, using local ground-relative velocity.
#[derive(Clone, Copy, Debug)]
pub struct Aircraft {
    /// Geodetic latitude in degrees.
    pub latitude: f64,
    /// Geodetic longitude in degrees.
    pub longitude: f64,
    /// Pressure altitude in feet.
    pub altitude_ft: f64,
    /// North, east and down velocities in m/s.
    pub ned: [f64; 3],
}

// MSB first, generator 0x1fff409. DF4 overlays the address on parity.
fn finish(data: u128, bits: usize, overlay: u32) -> Vec<u8> {
    let mut parity = 0u32;
    for i in (0..bits).rev() {
        let feedback = (parity >> 23) ^ ((data >> i) as u32 & 1);
        parity = (parity << 1) & 0xffffff;
        if feedback != 0 {
            parity ^= 0xfff409;
        }
    }
    let word = data << 24 | u128::from(parity ^ overlay);
    word.to_be_bytes()[16 - (bits + 24) / 8..].to_vec()
}

// 25 ft increments with Q inserted. Report unavailable outside the Q range.
fn altitude(ft: f64) -> u128 {
    let n = libm::round((ft + 1000.) / 25.);
    if !(0.0..=2047.).contains(&n) {
        return 0;
    }
    let n = n as u128;
    (n >> 4) << 5 | 16 | (n & 15)
}

/// DF4 airborne surveillance altitude reply, M=0, address parity.
pub fn reply(address: u32, altitude_ft: f64) -> Vec<u8> {
    let a = altitude(altitude_ft);
    finish(4 << 27 | (a >> 6) << 7 | (a & 63), 32, address & 0xffffff)
}

fn zones(lat: f64) -> u32 {
    if lat.abs() >= 87. {
        return if lat.abs() == 87. { 2 } else { 1 };
    }
    let c = libm::cos(lat.to_radians());
    let angle = libm::acos(1. - (1. - libm::cos(std::f64::consts::PI / 30.)) / (c * c));
    ((std::f64::consts::TAU / angle) as u32).clamp(2, 59)
}

fn cpr(degrees: f64, zones: u32) -> u128 {
    let x = degrees * f64::from(zones) / 360.;
    (libm::floor(131072. * (x - libm::floor(x)) + 0.5) as u128) & 0x1ffff
}

fn position(a: Aircraft, odd: bool) -> u128 {
    let f = u32::from(odd);
    let lat = cpr(a.latitude, 60 - f);
    let lon = cpr(a.longitude, (zones(a.latitude) - f).max(1));
    11 << 51 | altitude(a.altitude_ft) << 36 | u128::from(f) << 34 | lat << 17 | lon
}

// Zero means unavailable. A stationary component therefore encodes as 1.
fn signed(x: f64, bits: u32) -> u128 {
    let mag = libm::round(x.abs()) as u128;
    if mag >= (1 << bits) - 1 {
        return 0;
    }
    u128::from(x < 0.) << bits | (mag + 1)
}

fn velocity(a: Aircraft) -> u128 {
    let [n, e, d] = a.ned;
    let knots = 3600. / 1852.;
    let fast = libm::round(n.abs().max(e.abs()) * knots) > 1022.;
    let scale = if fast { knots / 4. } else { knots };
    let subtype = if fast { 2 } else { 1 };
    19 << 51
        | subtype << 48
        | signed(e * scale, 10) << 32
        | signed(n * scale, 10) << 21
        | signed(-d * 60. / (0.3048 * 64.), 9) << 10
}

/// DF17 with airborne capability, alternating position (even, odd) and
/// ground velocity. The first four emissions are even, velocity, odd, velocity.
pub fn squitter(address: u32, aircraft: Aircraft, index: u64) -> Vec<u8> {
    let me = if index & 1 == 0 {
        position(aircraft, index & 2 != 0)
    } else {
        velocity(aircraft)
    };
    finish(
        0x8d << 80 | u128::from(address & 0xffffff) << 56 | me,
        88,
        0,
    )
}

/// Occupied half-microsecond slots, including the four-pulse preamble.
pub fn slots(word: &[u8]) -> impl Iterator<Item = usize> + '_ {
    [0, 2, 7, 9].into_iter().chain((0..word.len() * 8).map(|i| {
        let bit = word[i / 8] >> (7 - i % 8) & 1;
        16 + 2 * i + usize::from(1 - bit)
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn published_even_position_and_polar_zones() {
        // The 1090 MHz Riddle, globally decoded even frame.
        let a = Aircraft {
            latitude: 52.2572021484375,
            longitude: 3.91937255859375,
            altitude_ft: 38000.,
            ned: [0.; 3],
        };
        let data = 0x8d40621d_u128 << 56 | position(a, false);
        assert_eq!(
            finish(data, 88, 0),
            0x8d40621d58c382d690c8ac2863a7_u128.to_be_bytes()[2..]
        );
        assert_eq!([zones(0.), zones(87.), zones(-89.)], [59, 2, 1]);
        assert_eq!(altitude(51000.), 0);
        assert_eq!(signed(1023., 10), 0);
    }
}
