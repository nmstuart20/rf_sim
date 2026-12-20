<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 23b — Propagation decisions and line of sight (2026-12-19)

**What was built**

- **Decisions** (contracts §26.1; the `project_plan.md` Terrain paragraph). Prompt 22's open question is resolved.
  - **Interpolation:** line of sight and diffraction use the bilinear `Terrain::profile`. The bicubic surface stays for AGL heights and ground following. Bilinear never rises above a cell's posts, so it cannot create false ridge obstructions, and the two interpolants agree at every post.
  - **Datum:** WGS84 ellipsoid heights for both phase centres and terrain.
  - **Sampling:** the existing slerp profile (default step `resolution_m`; 100 m on the smooth Earth). The minimum is taken over interior samples only.
  - **Curvature:** the P.526 / 23a effective-Earth convention, applied once. aₑ = k·R_α, with R_α the WGS84 normal-section radius in the path azimuth at the midpoint. k must be finite and positive, default 4/3.
  - **Grazing:** clear (minimum clearance ≥ 0).
  - **Endpoints:** the terminals' own ground samples are never obstacles. Each phase centre's height above its ground sample is reported, and there is no guard zone.
  - **Gaps:** void or uncovered samples take the smooth-Earth height (the ellipsoid) and are counted. A missing terrain configuration reports `Coverage::SmoothEarth` instead.
  - **Short links:** visible, with no minimum.
  - The smooth-Earth warning is unchanged.
- **iqsim-terrain:**
  - New `los` module: `clearance`, `LosParams`, `Clearance`, `Coverage`, `PathProfile`, `PathSample`, `GroundSource`, `DEFAULT_K_FACTOR` and `SMOOTH_EARTH_STEP_M`.
  - The returned `PathProfile` follows the 23a fixture convention (distances, ellipsoid heights without curvature, terminal heights, aₑ, a per-sample clearance and source), which is the input 23c needs.
  - Endpoints are put in canonical order first, so swapping them gives bit-identical visibility and clearances.
  - New error variant `TerrainError::Query`.
  - The slerp path sampling moved out of `Terrain::profile` into a shared `sample_path`. A digest of profile output over four paths was identical before and after the move. That temporary test is removed; the existing profile tests still pass.
- No runtime, scenario or schema changes. Runtime wiring belongs to 23f and 23g.

**Tests**

- iqsim-terrain unit tests: R_α equals M (north-south) and N (east-west) within 10⁻⁷, √(MN) for zero length, and is symmetric; invalid k and step are refused.
- `tests/los.rs`, 9 tests, all on synthetic GeoTIFF tiles from `synth`:
  - A clear path, and a ridge that masks it. Every interior clearance matches the analytic terrain, ray and bulge to within 2·10⁻⁴ m.
  - A raised endpoint restores visibility.
  - Grazing at ±1 cm.
  - The smooth-Earth horizon √(2aₑh₁) + √(2aₑh₂) at 0.99 and 1.01 of its distance, for k = 4/3, 1 and 2. A 65 km link is visible only with k = 4/3.
  - k = 1 against the straight ECEF segment's lowest ellipsoid height, found independently: they agree to **0.8 mm**, with a 1 cm tolerance. Applying the bulge twice would be off by about 20 m.
  - Vertical, 30 m and coincident links.
  - Void and outside gaps are counted and filled; a link beyond the horizon over uncovered ground stays blocked; the smooth-Earth status is distinct from uncovered samples.
  - Determinism and reciprocity.
  - Invalid k, step, phase centre and antipodal endpoints.
- `cargo xtask ci` passed (exit 0): format, clippy with `-D warnings`, every test, rustdoc with `-D warnings`, and the dependency graph.

**Deviations**

- **aₑ = k·R_α instead of P.526's k × 6371 km.** It is within 0.3 % of the true local curvature (0.8 mm at k = 1 on 33 km). The 23a fixtures carry aₑ explicitly, so 23c is unaffected.
- **Small-angle model for all rays.** For steep rays (an aircraft close to a ground station) the clearance is vertical, and the ray's slope errs by about h/R, roughly 0.8 m at 1 km from the station for a ray climbing at 0.5 to 10 km altitude. This is documented, and such rays rarely pass close to terrain.

**Open questions**

- **23c:** on the smooth Earth, or over long smooth gaps, the knife-edge method sees one long grouped obstruction (the 23a `smooth_dish_112b` fixture). Its loss is far below spherical-Earth diffraction (P.526 §3) for paths well beyond the horizon. Should 23c accept that, cap it, or add §3 later?
- **Gap fill at the ellipsoid:** over seas or coastal voids the sea surface is at the geoid N (up to ±100 m), not at h = 0. The fill could use the run's geoid when one is configured. It is kept at the ellipsoid for now, to match the existing smooth-Earth convention.
- **Performance (for 23g):** a 300 km link at DTED Level 2 spacing samples about 10,000 points per query. Geometry-rate evaluation may need caching or a coarser step for long links.
- From 23a, still open: whether `cargo xtask ci` should run the Python reference checks.
