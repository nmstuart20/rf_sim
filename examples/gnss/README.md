# GPS navigation files

Two small excerpts of public broadcast ephemerides for 28 June 2024. Both are **derived subsets, not the original files**. Records are copied unchanged; other records and header comments are removed, and header comments name the source.

| File | Format | Contents | SHA-256 |
| --- | --- | --- | --- |
| `brdc1800_24n_subset.24n` | RINEX 2.11 | every GPS record with a reference time from 11:59:44 to 16:00:00 GPS time | `b007207155630c289860049a710cb58979e93ab325bac0d48d4b18d0706bd973` |
| `BRDC00IGS_R_20241800000_01D_MN_subset.rnx` | RINEX 3.04, mixed | 11 of the same GPS records and a few of other systems, for the reader's tests | `615d5a1447d392dbd8c358773b7c2c4f7287ca4d289af101aed90693de648c15` |

## Sources and licences

- **`brdc1800_24n_subset.24n`** comes from the NOAA/National Geodetic Survey CORS network, published through the NOAA Open Data Dissemination program: <https://noaa-cors-pds.s3.amazonaws.com/rinex/2024/180/brdc1800.24n.gz> (uncompressed SHA-256 `02cdddb3e92e8baed6e8cec8d3da2271dfdddbfedae0eeb3db075f9513c99170`). NOAA data are open to the public and may be used as desired. NOAA does not endorse this project or this modified file.
- **`BRDC00IGS_R_20241800000_01D_MN_subset.rnx`** comes from the International GNSS Service merged broadcast file, from the Geoscience Australia archive: <https://ga-gnss-data-rinex-v1.s3.amazonaws.com/public/daily/2024/180/BRDC00IGS_R_20241800000_01D_MN.rnx.gz> (uncompressed SHA-256 `64b2b399b7225aa29ec4d0fd7b65be02d941889cb0af524bc23f7c38e8245417`). © Commonwealth of Australia (Geoscience Australia), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), modified as described above. Data credit: International GNSS Service.

`gnss-sdr-live.conf` is a GNSS-SDR configuration written for this repository. It receives live IQ from the map editor and sends its positions back to the map ([quickstart](../../docs/quickstart.md#live-positions-on-the-map)). `gnss-sdr-live-corrected.conf` is the same with atmospheric corrections on, for a scenario with an atmosphere.

`examples/gnss_static.toml` uses the first file. Any RINEX 2.10, 2.11 or 3.02 to 3.05 navigation file that covers the run works in its place.
