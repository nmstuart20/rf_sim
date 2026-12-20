# Prompt 23l — Full propagation validation (2026-12-20)

## Scope and method

The user approved the plan in the shared prompt sequence. This session adds integration tests and documentation only. The tests generate TOML, GeoTIFF and a relative ground table in temporary directories. They run the normal offline pipeline through resolution, geometry, work lists, CPU rendering, finalization and SigMF. The expected fields use input dimensions, independent WGS84 arithmetic, Friis, Fresnel and the single-edge P.526 equations. No expected value comes from simulator geometry, a generated work list or a truth field.

- [Runtime tests](../../crates/iqsim-runtime/tests/devices/propagation.rs) use the CPU device helpers in `tests/devices.rs`. [Shared scenes](../../crates/iqsim-runtime/tests/common/propagation.rs) also feed [CUDA CLI replay](../../crates/iqsim-cli/tests/backend.rs). Each scenario uses a 1 W isotropic 1090 MHz CW source, 100 kS/s on both taps and −20 dBm full scale. The quantitative comparisons use unquantized cf32 and no thermal noise. The transition cases enable the virtual ADC and verify that the two streams have distinct hashes.
- **Plane.** Four equal-height posts at ±0.001° latitude and longitude share one ECEF X coordinate. Their two triangles form one plane. The north/south terminals at ±0.0005° latitude and zero longitude cancel first-order Sagnac. The oracle includes the difference between the plane and ellipsoid heights. It derives lengths D and R from the terminal separation and twice the height above that plane. At horizontal polarization the normal wave numbers are proportional to twice the height and √(εᵣR² − D²). Their difference divided by their sum gives Γ. A synthetic lossless dielectric with εᵣ = 10000 gives a deep finite null.
- **Sweep.** Select nine equal terminal heights for excesses λ/2 through 3λ/2 in steps of λ/8, round the input heights to micrometres and recompute both lengths. Compare every sample with the sum of the two complex fields, each with phase −2πL/λ and voltage proportional to 1/L. Enforce 10⁻⁵ V_ref complex error throughout, plus 0.01 dB and 0.01 rad above the §2 floor. The measured range was 0.0038847–1.9977631 V_ref. Worst errors were 1.107 × 10⁻⁷ V_ref, 8.264 × 10⁻⁷ dB and 6.608 × 10⁻⁸ rad. Initial testing with default ADC quantization showed the expected code rounding, which exceeds the null budget.
- **Ridges.** Two northbound platforms fly side by side at 100 m/s with reflection disabled. The 16.7 m baseline and 11 m post spacing give a single interior profile sample. Its bilinear elevation is triangular in time. Compute clearance including default k and the equatorial normal-section radius. The independent sign changes and all 6000 samples of each tap agree with the logged LOS pieces. Reconstruct absolute split indices from the block number and local sample. Check the measured amplitude against the single-edge loss from P.526-16 (26), (31), interpolated in dB on the §26.7 grid.

| Peak / terminal HAE | First obstructed / clear sample | Worst error vs held model | Worst difference vs instantaneous loss |
| --- | --- | --- | --- |
| 2 m / 1.73 m | 1508 / 4493 | 0.000037 dB | 0.008553 dB |
| 11 m / 9.5 m | 1493 / 4508 | 0.000989 dB | 0.580268 dB |

The steep ridge exposed the effect of interpolating a nonlinear loss curve for 10 ms. Both cases enforce 0.01 dB against the independently interpolated values. The gentle case additionally enforces 0.1 dB at every instant. The 0.1 dB validation criterion for the diffraction algorithm applies to a given profile. It does not bound temporal interpolation between surveys. No update policy changed.

## Transitions, determinism and replay

- A northbound transmitter moves the bounce into and out of a narrow tile. An eastbound receiver above a V-shaped valley switches walls while the reflection remains present. Both taps require the expected ordered split reasons. Replacing the dielectric with air in a fresh run isolates the echo at the start, 30 ms and last sample. The strip adds energy only at the middle probe, and the valley contributes at all three.
- Compare each sample-stream SHA-256 and canonical truth SHA-256 after a one-thread run, three-thread repeat and two CPU devices with whole-channel and split assignments. Replay each baseline and require a named asset mismatch after separate same-length edits to the table and tile. The CUDA test records each scene on CPU in the CUDA build, then replays with each available GPU and with both channel and split assignments across all GPUs. Replay verifies both stream digests and the regenerated canonical truth digest. The 4 × T1000 target host was unavailable.
- No new dependencies, internal edges, contracts, versions, schemas, goldens or runtime changes. No bless. ITM remains deferred. Existing questions about gap heights, crease flicker, window cost and making Python a CI dependency remain open. The steep ridge measurement motivates considering a shorter or adaptive survey interval if accuracy between surveys becomes a requirement.

## Original prompt 23 coverage

| Original requirement | Evidence |
| --- | --- |
| Independent reference first, multiple knife edges within 0.1 dB | [23a](prompt-23a.md) preceded the Rust implementation. Python self-tests and fixture check, terrain `tests/diffraction.rs::every_p526_case_within_one_tenth_db`. P.526-16 §4.4 with R = 0, J from (31). |
| Terrain LOS, curvature, default and variable k, direct voltage loss | Terrain `tests/los.rs` covers k = 1, horizon shifts, grazing and a ridge. Runtime `propagation_geometry.rs` checks unchanged direct timing. `ridge_masks_then_clears` checks moving IQ and split indices. |
| Specular search, distinct delay and phase, polarization, P.527 presets and roughness | Terrain `tests/specular.rs` and `src/ground.rs`, runtime `src/reflection.rs` Snell-law sweep and installed Jones tests, `propagation_geometry.rs` planar and moving checks, and `planar_two_ray_iq`. |
| Separate work-list paths, geometry-rate updates, polynomials, transitions and smooth fit tolerances | Runtime `propagation_render.rs` covers CW, both pulse modes, continuous IQ, headroom, culling and tap isolation. `propagation_windows.rs` covers late echoes and in-flight changes. `propagation_fit.rs` checks per-sample residuals, Brewster null, switch, LOS and block edges. `antennas.rs` checks banked blockage and nulls. The new transition tests exercise both taps through replay. |
| Manifest, verified tables, deterministic outputs and truth | Runtime `bundle::tests::ground_table_replay_preflight_and_relocation`, `tests/terrain.rs`, `transitions_replay_and_partitions` and CLI `replay_propagation_transitions_on_every_gpu`. CLI dry-run tests cover diagnostics and consumer isolation. |
| Optional ITM | Permitted deferral in [contracts §26.11](../contracts.md#2611-deferred-longleyrice-integration-prompt-23k). CLI `propagation_reports_match_truth_and_keep_consumer_metadata_unchanged` checks the absence of active ITM. |

## Verification

- `python3 -I -m unittest discover -s tests/reference -p 'test_*.py'` passed 18 tests. `python3 -I tests/reference/p526_reference.py check` reproduced the fixtures.
- `cargo test -p iqsim-terrain --test diffraction -- --nocapture` passed both tests. All 25 cases met 0.1 dB. Worst absolute error was 7.105427357601002 × 10⁻¹⁵ dB on `multi_ridge_3`.
- `cargo test -p iqsim-runtime --test devices propagation -- --nocapture` passed all three tests. `cargo test -p iqsim-cli --release --features cuda --test backend replay_propagation -- --nocapture` passed on the RTX 3060 and GTX 1660 SUPER.
- `cargo xtask ci` passed with localhost access for ZeroMQ. There were 867 passes, 0 failures and 8 ignored measurements. Formatting, Clippy, rustdoc and dependency boundaries passed. The matched-medium IQ assertions added during CI also passed a separate `cargo test --workspace --offline --locked --test devices propagation -- --nocapture` and focused Clippy run.
- `cargo xtask gpu-test` passed with host device access, including the new CLI replay test, 3000 random work lists (10,319,316 samples), CUDA feature checks and throughput measurement. The sandbox alone exposed no NVIDIA devices. `git diff --check` passed.

Prompt 23 is complete. Next is **24**, SDR TX through uhd-rs.
