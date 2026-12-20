# Prompt 23c — Direct-path diffraction loss (2026-12-19)

## Changes and decisions

`iqsim_terrain::diffraction_loss(&clearance.profile, frequency_hz)` returns a `DiffractionLoss` with `raw_loss_db`, `obstructed`, applied `loss_db` and `voltage_factor`. The implementation is in [diffraction.rs](../../crates/iqsim-terrain/src/diffraction.rs). [Contracts §26.2](../contracts.md#262-direct-path-diffraction-prompt-23c) records the model and §10 marks the validation check as tested.

- The approved plan uses the [23a reference method](../../tests/reference/README.md) throughout, including smooth Earth and long coverage gaps. ITU-R P.526-16 §4.4 with zero cylinder radii gives multiple knife edges. Use eq. 31 for J, the three Attachment 1 vertex cases, Attachment 2 sub-path losses and the spreading correction.
- The profile supplies actual distances, uncorrected heights, terminal phase centres and aₑ. Stored interior clearances preserve §26.1 visibility down to grazing. They only select obstacles. The diffraction calculation uses the original heights, applying curvature once. Synthetic profiles can omit clearances and represent flat Earth with aₑ = +∞.
- Equal elevation angles select the farthest sample. Group adjacent interior string contacts only if consecutive in the original profile and ≤ 250 m apart. Sub-path ties keep the first minimum from the transmitting end, with zero loss for p ≥ q or ν ≤ −0.78.
- Two samples alone give zero loss even if their sub-points coincide, as required by §26.1. Reject shorter profiles, other duplicate or decreasing distances, nonzero starting distance, invalid numeric inputs, unordered vertices and nonfinite losses with `TerrainError::Query`.
- Clear rays, including grazing, have exactly unity voltage gain even when a sub-path contributes raw loss. Keep the obstructed direct ray and multiply its complex gain by 10^(−loss_db/20) once in 23g. The single-edge transition is about 6.03 dB and needs a split in 23h.
- No runtime wiring, scenario, schema, version, golden, Python or fixture changes. The next prompt is **23d** (specular reflection geometry).

## Implementation and review

Two algebraically equivalent changes keep long profiles tractable.

1. The stretched string is the upper hull of h(d) − d²/(2aₑ). For two points measured from the same contact s, slopes in these coordinates differ from eq. 44 by the same constant −dₛ/aₑ. A stack compares the local eq. 44 angles, pushing and popping each sample at most once. This takes linear time even when every smooth-Earth sample is on the string.
2. Eqs. 46–48 can overflow if evaluated as two products before division. At three consecutive vertex positions p, x and z (including the terminals), let d₁ = x − p and d₂ = z − x. Extending the chain through x multiplies 1/C_N² by x(d₁ + d₂)/(zd₁) = 1 + (p/z)(d₂/d₁). Accumulate 10 log₁₀ of these factors in order. The first term is zero dB.

## Validation

- `python3 -I -B -m unittest discover -s tests/reference -p 'test_*.py'` passed all 18 tests. `python3 -I -B tests/reference/p526_reference.py check` matched the stored fixtures byte for byte.
- `cargo test --locked -p iqsim-terrain -- --nocapture` passed all 44 tests. To repeat just the reference comparisons and frequency sweep, run `cargo test --locked -p iqsim-terrain --test diffraction -- --nocapture`.
- All **25/25** indexed cases passed the **0.1 dB per case** budget. The largest absolute error over raw and applied loss was **7.105427357601002 × 10⁻¹⁵ dB** on **`multi_ridge_3`**. The Rust test verifies the fixture hashes, obstruction flags, exact unity on clear paths and the voltage-to-dB inverse on blocked paths. Holding the same ridge fixed, 100 MHz, 1030 MHz and 10 GHz give approximately 7.80345, 11.50498 and 19.21136 dB.
- Unit tests cover ties, terminal replacement, empty and singleton sub-path ranges, the J cutoff, 250 m vs 250.5 m, a skipped sample, invalid profiles, two-terminal paths and the closed-form spreading correction for 127 equally spaced obstacles. A synthetic GeoTIFF test uses real §26.1 profiles in both directions with one endpoint raised and lowered.
- A separate temporary cross-check compared Rust with the untouched Python function on 2,048 additional profiles with signed clearances, irregular spacing, varying heights, three carriers and four curvature choices including flat Earth. Maximum absolute difference 1.42 × 10⁻¹⁴ dB. No extra fixtures were saved.
- `cargo xtask ci` passed outside the sandbox (exit 0), including formatting, Clippy, workspace tests, rustdoc with warnings denied and dependency boundaries. The sandboxed run stopped in ZeroMQ's IPC signaler during `receive_framed_confirms_a_strict_stream_from_sim_run`. Both that test and the previously flaky quickstart passed on the full rerun.

## Dependencies

Tests reuse the workspace's `serde` 1.0.229 and `serde_json` 1.0.154 (both MIT OR Apache-2.0). Typed deserialization and float round-tripping avoid a custom JSON parser and preserve the fixture numbers. Both packages and their transitive trees were already present. Only the terrain package's dependency list changed in Cargo.lock. No production dependency or internal graph change.

## Limitations and open decisions

The approved uncapped knife-edge approximation can underestimate far-horizon loss for long smooth groups and overestimate it for closely spaced separate edges. Extremely large losses can round the f64 voltage factor to zero. There is no additional diffraction model or loss floor. No new decisions are needed for 23c. Whether to require Python in CI and how to handle gap heights and geometry-rate terrain sampling remain open as recorded in [progress](../progress.md).
