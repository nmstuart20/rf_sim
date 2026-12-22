# sgp4 2.4.0

MIT source from [crates.io](https://crates.io/crates/sgp4/2.4.0). Only the library and license ship here.

The upstream no_std build uses num-traits for floating point. Cargo unifies its std feature with Parquet, and even a no_std caller can resolve inherent float methods on newer toolchains. The det_ methods in src/math.rs bind explicitly to libm. Small positive integer powers use fixed products. Four unchecked TLE UTF-8 conversions now use checked parsing. The manifest omits upstream development tools. The runtime fingerprints these sources and packaging includes LICENSE.

TLE epoch parsing also uses integer multiples of 864000 ns for the eight fractional day digits. This keeps equivalent OMM and TLE times identical. The verification vectors are exercised by `iqsim-geo`.
