<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 10: Antennas, mounts and airframe blockage (2026-12-12)

**Built** (contracts §15)

- `iqsim-antenna` (pattern library written by Codex CLI to my spec in a separate git worktree, reviewed, two call-site adaptations only):
  - `C64`, `CVec3`, `FieldGain` (θ̂/φ̂ field, |E|² = realized gain), `spherical`, and `coupling` (bilinear, no conjugate, reciprocity).
  - The `Pattern` trait (`field`, `peak_gain`, `polarization_agnostic`, `region`) and `PatternGrid` with the `iqsim-pattern v1` text format.
  - The parametric library: isotropic, short and half-wave dipoles, monopole and blade over an infinite or finite ground plane, SSR sum/difference/control, Airy dish, `cos^q` patch (linear or circular), and weighted arrays of any element. Normalisations are computed once by fixed-order quadratures.
  - `Airframe` (solid cylinders and convex plates, ray tests in body coordinates, a constant shadow loss).
  - `link` (mine): `Installation`, `LinkAntennas::evaluate(&LightTime)`. Directions go ECI → ECEF → body → antenna, TX at the emission instant and RX at the receive instant; both fields are coupled in ECI; blockage applies per end; `GainState` holds the regions and blocked flags.
- `iqsim-geo::trajectory::Mounted`: a phase centre at a body-frame lever arm (p + q·l, v + q·(ω × l), a + q·(ω × (ω × l))).
- `iqsim-runtime`:
  - `antenna`: resolves `[[antennas]]`, mounts and airframes into the resolved scenario. Pattern grids are keyed by file SHA-256, and airframe files are read and validated once. `MountPlan` turns a resolved mount into an `Installation` at a carrier.
  - `scene`: a non-origin end is wrapped as `Lookback(Mounted(platform))`, and its `LinkAntennas` are kept unless both ends are trivial.
  - `geometry`:
    - the exact model multiplies the amplitude by |c| and adds arg c to the phase;
    - gain-state changes between checks are bisected to a split (`blockage`, `pattern_region`);
    - the antenna phase is taken on a continuous branch with a signed amplitude, so nulls are smooth sign changes;
    - residuals are complex, with the null floor at 10⁻² of the block-start V_ref and phase unchecked below it;
    - a new angular-step residual (≤ 0.25° per check step);
    - a general `Boundary { at, side: Emit | Receive }` list (`boundary` splits).
    - `PathModel::exact` and `gain_residuals` expose the exact model for dense validation.
  - `offline`: truth schema 3 (per-link `antennas` and `geometry_fit.v_ref_volts`); pattern and airframe files registered as assets. `RESOLVER_VERSION` 4. `iqsim-contracts`: `AssetKind::Airframe`.
- `iqsim-scenario`:
  - `[[antennas]]`, mount `lever_arm` and `orientation`, and `platforms.airframe` (inline or a file);
  - `parse_airframe` and `validate_airframe_file`;
  - lint for every field (contracts §11.4). A mount's antenna must now resolve (`isotropic` is built in).
  - The schema is regenerated.
- `examples/antennas.toml` (+ `examples/airframes/narrowbody.toml`): a belly blade on an airframe, an SSR sum pattern on a 12 m mast, and a vertical half-wave dipole. `sim lint`, `sim run` and `sim replay` pass. Truth shows co-polarized links (0 dB mismatch), 25.3 dBi SSR gain at 8.5° elevation, and a π coupling phase on the dipole link.
- Tests:
  - antenna 18 (Codex: directivity, polarization, grid, airframe) and 3 link unit tests;
  - geo 3 (`Mounted` against finite differences in a turn);
  - scenario 2 new, 1 updated;
  - runtime 6 in `tests/antennas.rs`, 1 in `tests/antenna_assets.rs`, and updated geometry and moving tests.

  Measured:
  - **Directivity** (Codex, independent quadratures): every pattern within 4.4·10⁻⁷ relative of its closed form or of 4π. Short and half-wave dipoles, the λ/4 monopole (3.2818), the patch 2(q+1) and the dish mean gain are exact forms; 2-, 4- and 8-element broadside array peaks equal N within 9·10⁻¹³.
  - **Polarization:** linear → circular −3.0103 dB at any roll, co-polar 0 dB, crossed linear and opposite hands below 10⁻²⁹. Through the full link chain: two vertical dipoles 10 km apart give |c| = 1.5; a horizontal receive dipole is cross-polarized (p < 10⁻¹²).
  - **Lever arm:** a 20 m arm toward the receiver shortens the fitted delay by 20 m/c (66.71 ns) within 10⁻⁴ samples; a sideways arm changes it by < 10⁻³ samples.
  - **Banked turn:** in a 30° left bank, the fuselage hides a site 20 km abeam (8.5° below the horizon) on the inside of the turn from a belly blade. A top blade loses a site on the outside. The belly blade keeps the outside site. The blocked link's amplitude falls by more than 20 dB, and so does the rendered power.
  - **Blockage boundary:** the block where the site disappears splits at a pattern region (the ray crosses the blade's ground plane, sample 264) and then at `blockage` (sample 267). Sample 267 is the first blocked sample. Every sample of the block meets every budget, and output is identical across 1, 3 and 8 threads.
  - **Monopulse null:** an aircraft crossing an SSR difference beam at 20 km. The exact gain dips to 4·10⁻⁸ V. The fitted signed amplitude changes sign inside one 1 ms block with no split, and every sample is within 2·10⁻⁶ of its budgets.
  - **Zenith null:** a vertical ground dipole and a belly blade, with the aircraft directly overhead. Both patterns are zero there. The 20 blocks around it meet the complex below-floor bound at every sample with a margin over 10⁶.
  - **Boundaries:** an emission-time boundary cuts at the first sample whose emission instant is at or after it; a receive-time one cuts at its own sample.
  - **Assets:** a grid and an airframe file register as `antenna_pattern` and `airframe`. Replay rejects one changed pattern value, a changed airframe and a missing airframe before rendering. A malformed grid fails resolution.

**Golden hashes (re-blessed with `cargo xtask bless`, each explained)**

- `runtime/minimal_truth`, `runtime/moving_truth`, `runtime/iq_file_truth`: truth schema 3. Each link gains `antennas` (`path_gain_db` 0, null mounts), `geometry_fit.max_residuals.angular_step` (0) and `geometry_fit.v_ref_volts`. I diffed the old and new `iq_file` truth field by field: nothing else changed.
- **No sample hash changed.** Isotropic origin mounts take the prompt 9 path unchanged (no `Mounted` wrapper, no antenna evaluation), and the old and new example sample files are byte-identical. The new null-floor rule (phase unchecked below 10⁻²·V_ref) changed no refinement in the existing examples.

**Contracts changed** (numeric contract still version 0)

- New §15: antenna frame and field convention, the parametric library and its approximations, the grid format, mounts and phase centres, coupling, airframe blockage, and the gain in the fitter.
- §2: the V_ref formula with peak gains, logged per path.
- §6: resolver 4, truth schema 3, and the new asset kinds.
- §9: placements.
- §11.4: the antenna, mount and airframe fields and their lint; `sim run` applies antennas.
- §12.3: lever arms are used.
- §14.1, §14.3, §14.4: phase centres, the amplitude model, complex residuals, the angular step, boundaries and the new split reasons.

**Decisions and deviations**

- **The prompt's banked-turn wording versus the physics.** The prompt says a belly antenna "loses sight of a ground site on the outside of a banked turn". A bank toward the inside of the turn points the belly toward the *outside*, so a belly blade loses a site on the *inside* (the low-wing side) once the bank exceeds the depression angle; a top antenna loses the outside one. The test checks all three cases, and I confirmed them by diagnosis before writing the assertions. Tell me if the prompt meant something else.
- **Phase centres via a trajectory wrapper** (`Lookback(Mounted(platform))`), so light time, knots and fingerprints stay untouched. α × l is omitted from the acceleration (declared).
- **Signed amplitude through nulls** instead of a π phase jump, with the branch restarted in each interval.
- **Blockage is a hard step** (default 20 dB), not band-limited, and placed at the first sample of the new state. Diffraction around the airframe is not modelled.
- **Discontinuities are found by bisection between checks**, with a 0.25° angular-step residual so that narrow features cannot hide between checks; anything narrower is a declared limit. Patterns declare smooth regions (`Pattern::region`); there are no explicit boundary surfaces.
- **Isotropic is polarization-agnostic**, so isotropic mounts change nothing. An agnostic end keeps its own complex amplitude (an array factor for an array of isotropic elements). With one agnostic end the partner's pattern phase and sign are dropped, so its zeros become kinks the fitter refines around (declared).
- **V_ref is the block start's** in the fitter (§2). Truth logs its [min, max] per path, not per block, to keep the record small.
- **Patterns are built at the emitter's carrier**, and both ends of a path use it. A wideband emitter's pattern does not vary across its band.
- **Velocity aberration** (≤ |v|/c) is not modelled.
- The runtime passes no `Boundary` list yet; behaviour (prompt 11 on) will. The API and its emission/receive mapping are tested.
- Unknown mount antennas are now lint errors. One existing lint test used undeclared antennas ("iso", "dipole") and now uses `isotropic`.

**Dependencies**

- No new external crates. `iqsim-antenna` gains `libm` (already a workspace dependency, MIT). No new internal edges: runtime → antenna already existed (`cargo xtask deps` passes).

**Open questions**

- **Gain steps in the band-limited model.** A blockage step is applied at sample resolution. A truly band-limited step would need an edge-table treatment of amplitude steps, as for pulse edges. Is that wanted, or is the declared approximation enough until terrain diffraction (prompt 22)?
- **SSR model fidelity.** The analytic SSR beam is a stand-in. Prompt 12 (scan, monopulse) may want measured LVA grids, which `grid` already supports.
- **Per-link pattern frequency.** Should a receiver's pattern use the channel centre, not the emitter carrier? They differ only for out-of-band emitters.

**Independent review**

- Codex wrote the `iqsim-antenna` pattern library (complex, jones, pattern, parametric, airframe, and their 18 tests) to my spec in a separate git worktree. I reviewed it and brought it in unchanged. The two call sites I adapted were in the runtime (its dipole constructors return `Result`).
- The Codex read-only review stopped at its usage limit before reporting anything. At the user's request I did the review myself, against the same brief: the fitter, the link chain, `Mounted`, resolution and assets, lint, the patterns, and whether the tests fail when the feature is broken. Findings, each fixed with a regression test unless noted:
  - **P1, unmounted ends blocked by their own airframe.** An emitter or stream without a mount on a platform with an airframe was an isotropic point at the platform origin, inside the fuselage cylinder, so every ray lost the shadow loss (−20 dB on every link). Origin ends now ignore the airframe, and a mount whose phase centre is inside a cylinder is a resolution error (on the surface is fine). The test fails on the old code (it showed `tx_blocked` and −20 dB).
  - **P1, SSR polarization flip at the zenith.** The SSR used the *unit* transverse projection of x̂, which flips sign through the zenith while |E| is near −26 dB of the peak voltage. That is a gain step: 1 ms blocks refine to sample resolution, but with long blocks the 12-halving limit cannot reach a sample, so an overflight would fail with `FitError::Budget`. The field is now the unnormalised projection (|E| ∝ cos el, zero overhead), renormalised. The independent 4π integral still holds, and a new test checks that the field is continuous through the zenith.
  - **P2, an agnostic array lost its phase.** An array of isotropic elements is agnostic, and c was √(G_tx·G_rx), which dropped its array factor's phase and sign. Agnostic ends now keep their own complex amplitude; the isotropic antenna is unchanged (A = 1, bit-identical).
  - **P3, a zero-gain node reset the phase branch** to ψ = 0, which can flip the sign of later nodes (for ψ beyond ±π/2). The checks would catch it and refine, so it cost segments rather than accuracy. A zero node now keeps the branch (unit test with ψ = 1.7).
  - **Defensive, no bug.** Receive-side boundaries outside the block are now skipped before any clock lookup, as Emit-side ones were. With the ideal clock the old lookup was harmless: instants before its epoch map to sample 0, which is filtered.
  - Also fixed earlier in my pass: the fitter's null floor now uses the block-start V_ref (§2); two identical match arms in `link.rs` were merged; the example's description had claimed a blockage its geometry does not produce.
- **No issues found** in:
  - `Mounted` kinematics (ω relative to ECEF in body axes, checked against finite differences);
  - the ECI → ECEF → body → antenna chain and its instants (checked end to end by the co- and cross-polarized dipole tests and by the wall blockage test);
  - state-split termination (a split is strictly inside its interval);
  - consistency of the signed amplitude with the phase D0 and the residuals;
  - grid keying and replay verification of asset files;
  - the lint coverage against §11.4;
  - region numbering against field discontinuities (monopole horizon, dish and patch back hemisphere, SSR elevation kinks and rear zones, grid cells).
- The runtime tests would fail with the feature broken (by inspection of their assertions; the two regressions above were also run against the old code where noted): with gains ignored, the null and blockage tests fail their depth and amplitude assertions; with lever arms ignored, the delay test fails.
