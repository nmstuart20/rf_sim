<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 22 — Terrain data (2026-12-19)

**What was built**

- **iqsim-terrain** (was a stub), contracts §25:
  - `dted`: in-house DTED Level 0/1/2 reader (UHL, DSI, ACC, records, checksums, zone-dependent longitude spacing; every UHL/DSI field cross-checked, WGS84 and MSL required).
  - `geotiff`: GeoTIFF elevation reader. The container goes through the `tiff` crate; GeoKeys, tiepoint, pixel scale, raster type, vertical CRS and `GDAL_NODATA` are parsed in-house. Geographic WGS84 only. Vertical MSL (EGM96, EGM2008, generic MSL) or ellipsoidal, or deferred to `[terrain] vertical_datum`.
  - `index`: a sorted recursive directory scan that reads headers only, with selection by bounds (positive-area overlap) and per-tile SHA-256. A damaged tile is an error, not silently skipped.
  - `cache`: an in-memory tile cache with an LRU byte limit that re-hashes each file on every load.
  - `terrain`: tile priority (finer first, then path); bilinear `elevation`; the bicubic Catmull-Rom `surface` with per-metre first and second derivatives (neighbour tiles on the same lattice fill the stencil, otherwise linear extrapolation); `profile` with documented slerp sampling at most `resolution_m` apart; `TerrainGround` (implements `iqsim_geo::trajectory::Ground`).
  - `synth`: synthetic DTED and GeoTIFF writers. Every terrain test generates its tiles; no binary tiles are checked in.
- **iqsim-geo**:
  - `Ground::height_m` is now fallible.
  - New `Ground::surface`, `is_flat` and `resolution_m`.
  - Ground platforms over a non-flat ground follow the surface: the climb channel becomes the AGL offset, speed is measured along the surface, and nodes and RK4 steps are limited to `resolution_m / v_max`. The formulas are in the `flight` module docs.
  - `FlatGround` keeps the prompt 8 code path, so no existing trajectory changed by a bit.
  - Appends over terrain keep earlier instants bit-identical.
- **iqsim-scenario**: `[terrain]` (`path`, optional `bounds`, `vertical_datum`, `cache_mib`) with lint checks. Library templates rewrite a relative `terrain.path` like other file paths. Schema regenerated.
- **iqsim-runtime** (`terrain` module):
  - Resolution scans through the input guard, selects and hashes the tiles, and builds the `Terrain`.
  - `world.terrain` records `smooth_earth` or the tile list with format, level, spacing, extent and datums.
  - The `SMOOTH_EARTH_WARNING` manifest warning marks the explicit fallback.
  - Each selected tile is a `terrain_tile` asset (`terrain/<rel>`, format `dted0/1/2` or `geotiff`, metadata JSON with geometry, CRS, vertical datum and the geoid identity for MSL tiles).
  - `map_input_paths` covers the directory and the tiles. Resolver version 10 → 11.
  - Static AGL positions, AGL track points, ground platforms and runtime appends (`pipeline/changes.rs`) all use the run's ground (`ResolvedScenario::ground`).
  - Replay names the terrain when re-resolution selects different tiles.
  - Bundles carry the selected tiles. A bundle's terrain directory counts as bundled when it canonically holds indexed files.
- **Dry run**: the terrain section reports status (`smooth_earth` or `loaded`), source, formats, bounds, finest spacing, tiles, and per-platform coverage of positions sampled at bin starts and the run end. A platform outside coverage or over void posts gets a warning. Text and JSON.
- **Tests**:
  - iqsim-terrain:
    - DTED: literal header offsets, all levels and zones, voids and negative heights, and every violation rejected.
    - GeoTIFF: area and point rasters, tiled, nodata and NaN, all sample types, Deflate and LZW, unsupported georeferencing rejected.
    - Index, selection and guard.
    - Bilinear queries and DTED edge continuity.
    - The surface through posts, finite-difference derivatives and C1 across tile edges.
    - Priority, the ellipsoid datum, the geoid and the default vertical datum.
    - Cache eviction and verification, profiles, and `TerrainGround`.
  - iqsim-geo `tests/ground.rs`: following an analytic surface (< 2 mm), AGL route changes, appends, errors off the surface, and aircraft unaffected.
  - iqsim-runtime `tests/terrain.rs`:
    - Validation table "Replay inputs": a modified, removed or newly selected tile is rejected before rendering, and an added tile outside the bounds is ignored.
    - Asset records and metadata.
    - AGL statics and a ground vehicle following terrain.
    - Bundle replay with the original directory deleted.
    - Error messages.
  - iqsim-cli: the golden `cli/dry_run_terrain` and JSON checks.

**Golden changes (blessed)**: the nine `tests/golden/cli/dry_run_*.txt` files change in one line each: "Terrain coverage: not modeled (…)" becomes "Terrain coverage: smooth Earth (…)". New: `cli/dry_run_terrain.txt`. No sample, truth or manifest golden changed. Runs without `[terrain]` render the same bits. Their manifests gain the smooth-Earth warning and `world.terrain`, under resolver 11.

**Deviations**

- **Tiles are read into memory, not memory-mapped** (user decision this session). Mapping needs `unsafe`, which AGENTS.md forbids in iqsim-terrain, and a mapped file can change after its hash is checked. Tiles are read into owned buffers on first use, verified against the resolution-time SHA-256 on every load, and evicted LRU under `cache_mib`. Eviction changes timing only.
- **Two interpolants.** Point elevations and profiles are bilinear, as the prompt asks. The ground that platforms follow and AGL heights use a bicubic Catmull-Rom surface. Bilinear is only C0 across cells, and a C0 surface gives a ground vehicle unbounded accelerations at every cell edge. Catmull-Rom passes through every post, so the two agree at posts and differ by a fraction of the local relief inside a cell. Prompt 23 should decide which one line of sight uses (probably the bilinear profile).
- **The flight remains C2, but the surface is only C1.** The vehicle tracks the surface within the node spacing. The test shows < 2 mm at 1/16-wavelength spacing. At a tile edge with no same-lattice neighbour, the stencil extrapolates and the surface is C0 there.
- **Commanded speed is along the surface** (3-D speed with the vertical rate of the terrain included), not horizontal speed. That matches an odometer and keeps flat-ground behaviour unchanged.
- **The geoid's slope is not differentiated** in the surface derivatives (it is below 10⁻⁴, against terrain slopes of 10⁻² and more). Heights include N exactly.
- **Selection is by `bounds` or the whole directory.** It is not derived from platform positions, which would need the trajectories, which need the terrain. A platform leaving coverage is a resolution error for AGL heights and ground platforms, and a dry-run warning otherwise.
- **No example scenario with `[terrain]`.** Examples must lint clean and run, and no binary tiles are checked in. The CLI test generates a terrain directory beside a copy of `examples/minimal.toml`.

**New dependencies**

- `tiff` 0.11.3 (MIT), iqsim-terrain only, `default-features = false, features = ["deflate", "lzw"]`.
  - What it does: decodes the TIFF container (IFDs, strips and tiles, compression, predictors, sample formats).
  - Why not in-house: a correct TIFF decoder with Deflate and LZW is several thousand lines, while the GeoTIFF-specific part (the keys) is small and is done in-house.
  - Transitive (all pure Rust, vendor cleanly, no build-time network): flate2 1.1.11 (MIT/Apache), miniz_oxide 0.9.1 (MIT/Zlib/Apache), adler2 2.0.1, crc32fast 1.5.6, simd-adler32 0.3.10 (MIT), weezl 0.1.12, quick-error 2.0.1, and the existing half and zerocopy.
  - `zlib-rs` 0.6.10 (Zlib) is in `Cargo.lock` as an optional flate2 backend but is not built.
  - No JPEG, WebP or fax decoders.
- iqsim-terrain also uses the existing workspace `sha2`, `hex` and `libm` (and `proptest` as a dev-dependency). iqsim-cli gains `iqsim-terrain` as a dev-dependency (test tile generation). No new internal edges.

**Open questions**

- Prompt 23: should line of sight and diffraction sample the bilinear profile (the prompt's queries) or the bicubic ground surface? And should ground platforms' antennas then sit on the bicubic surface while the LOS terrain is bilinear?
- Should `[terrain]` also accept a list of directories or a tile manifest file, for large DTED holdings where a recursive scan reads thousands of headers? A scan currently reads every recognised header, even outside the bounds.
- GeoTIFF vertical CRSs beyond EGM96, EGM2008, generic MSL and WGS84 3D are refused. Is any other datum needed (e.g. NAVD88 with its own geoid)?
- Dry-run coverage samples only at bin starts, so a short excursion between samples is missed. A run still fails safely at resolution for AGL and ground platforms.

## Prompt 22 review fixes (2026-12-19)

A Codex review (read-only) of the prompt 22 working tree reported 17 findings. All were fixed, and each fix has a regression test. The review found no ordinary replay path that accepts a changed, removed or newly selected tile.

**Readers**

- **GeoTIFF:**
  - GeoKeys stored in the double and ASCII parameter tags are now only range-checked, never copied. Before, many keys over one range could allocate gigabytes from a small file.
  - Rasters are capped at 2²⁸ posts, and samples decode straight into the grid with no extra `Vec<f64>`.
  - Nodata now compares in the sample type: floats use GDAL's cast-to-type rule (`-9999.1` and `-3.4028235e38` now match Float32 samples), and integers need an exact i128 match.
  - Non-finite heights and heights beyond ±100 km are refused.
  - A vertical scale or offset (`ScaleZ` not 0 or 1, or a nonzero tie K or Z) is refused instead of misread.
  - Int64 and UInt64 samples are supported, as the docs already claimed.
  - Synth gained the `I64` and `U64` sample types and a `vertical` transform field.
- **DTED:** accuracy fields parse with padding on either side. The synthetic writer now emits the specification's right-justified `"  NA"`.

**Selection, cache and bundles**

- **Selection:** each tile is read once to take both its SHA-256 and its header information, which must equal the scan's. A same-size replacement with a different header between scan and selection is refused (`index::info_from_bytes`).
- **Cache loads:**
  - Every load re-derives the header from the verified bytes and compares all of it (datums, CRS, details), not only the geometry.
  - Every load passes the run's input check (`InputCheck`, `Terrain::with_input_check`), lazy loads and reloads after eviction included.
  - The runtime's input guard is now `Arc<dyn Fn + Send + Sync>`, and the terrain keeps it for the whole run.
- **Bundles:** a terrain directory equal to the bundle's files root relocates, because `Relocation::rest` now accepts the root itself.

**Queries**

- **Tile lookup** (`first_containing`) searches every whole-degree bucket within the 10⁻⁹° edge tolerance and both representations of longitudes near ±180°. A point at 30° that arrives as 29.999999999999996° after a radian round trip now finds its tile. Tiles across the antimeridian supply each other's stencil posts, so the surface is C1 across ±180°.
- **Profiles:**
  - Sampling uses the polar radius of curvature a/√(1−e²), an upper bound on every normal-section radius, so every chord is at most the step. The Gaussian radius gave 100.29 m chords at a 100 m step on the equator.
  - Counts are capped at 2²⁴ points with checked arithmetic.

**Ground following** (iqsim-geo)

- **Short pieces:** following pieces use the actual displacement (`Piece::hermite_exact`). The short-piece formula assumes smooth motion and left 5.3 mm position jumps at knots over a surface with a curvature jump; the test confirms this when the fix is reverted. Very short pieces now carry acceleration rounding noise instead (about 6·10⁻² m/s² at 1 ms). FlatGround still uses `Piece::hermite` (bit-identical).
- **Infeasible AGL rate:** a negative discriminant (no horizontal speed gives the commanded speed at that AGL rate on that slope) is now an error. Before, it was clamped to 0, which gave a wrong speed and a vanishing denominator. That denominator is √disc.
- **Route shooting:** uses the physical horizontal speed taken from the end velocity, not the AGL-rate channel. The first guess uses the faster of the start and waypoint speeds. A trial that leaves the terrain is shortened towards the shortest legal leg and retried; the accepted leg always lies on the terrain. Aircraft and flat-ground routes are unchanged.

**Dry run**: coverage instants are now integer picoseconds from the bin width in blocks. Summing float seconds could count the end twice.

**Tests added**
- iqsim-terrain:
  - Nodata, sample and vertical-transform checks; 64-bit types; oversized GeoKey references.
  - DTED accuracy justification.
  - Whole-degree edges after radian round trips, and the antimeridian.
  - Profile chord bound at the equator and the pole, and the count cap.
  - A same-size header change between scan and selection; the input check on loads and reloads.
- iqsim-geo:
  - Knot continuity of short pieces over a kinked surface.
  - An infeasible AGL rate.
  - A 45° route.
  - An accelerating leg near the terrain edge.
- iqsim-runtime:
  - A bundle with `path = "."`.
  - 11 coverage samples for a 1 s run in 100 ms bins.
- iqsim-scenario: `[terrain]` lint checks, and template terrain paths.

**Not changed:** no golden hashes, dependencies or graph edges. Contracts §22.4 and §25 were updated.

**Open questions**: none beyond the prompt 22 entry. Bilinear vs bicubic for line of sight remains for prompt 23.
