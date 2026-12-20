# Prompt 23k — Path reporting and optional ITM (2026-12-20)

## Approved plan and implementation

The user approved strongest-ray link estimates, constructive clip estimates, a privileged truth version bump including listener loss, and the documented ITM deferral. [Contracts §§26.10–11](../contracts.md#2610-path-diagnostics-and-truth-schema-5-prompt-23k) define the reporting semantics and deferred interface.

- In `iqsim-runtime/src/geometry.rs`, `fit_paths` clips each held terrain piece to the fitted block, drops the previous-sample overlap, and uses the geometry clock at the first included sample. One held query gives both delays. `PathObservation` includes absolute sample bounds, obstruction, applied P.526 loss and nullable reflected delay. This adds no corridor search to fitting.
- In `scene.rs`, `PathLog` carries observations and `BlockLog` identifies the ray of each kept segment in work-list order. This keeps the render ABI and hashes unchanged. `dry_run.rs` accounts for both fits and all transition reasons, even for a geometrically present but culled reflection. The optional `links[].propagation` object extends dry-run schema 1. Text shows delays in ns, sample intervals and direct LOS status. Terrain notes now follow the actual settings.
- Link peak levels and SNR follow the strongest kept ray. The clip advisory combines the peak voltages of both rays per link before applying the existing across-link estimate. Both estimates can differ from coherent IQ. The headroom proof is unchanged.
- In `pipeline.rs` the stream owner accumulates each ray separately, including reflected-only epochs. Rust callers now use `PathFitSummary.direct` and `.reflected` for the two `RayFitSummary` values. In `offline.rs` the initial snapshot uses a fresh held query on the initial scene even for a silent transmitter. Direct power includes diffraction once. Reflection fields include range, delay, excess, Doppler, emission time and power. `geometry_fit` remains the direct fit, with separate `reflected_geometry_fit` and `path_observations`.
- Receptions include `obstructed` and `diffraction_loss_db` in JSON and `exports.rs` Parquet. Listener and first-pulse behavior arrivals retain direct timing. Render diagnostics supply echo timing. No consumer writer or render kernel changed.

## Verification and review

- `iqsim-cli/tests/dry_run.rs` runs a fixed receiver and a CW source on both taps with propagation omitted, clear direct, clear two-ray and obstructed paths. It compares repeated JSON, checks text and split labels, checks the Friis power ratio and observation agreement with truth, rejects an ITM option and compares both SigMF metadata files and consumer knowledge byte for byte. Changing the receiver position in the first fixture correctly changed the published survey, so the final fixture varies only the transmitter.
- The short link's direct and reflected delays are about 3713.572 and 3715.065 ns. The strongest peak is −4.13 dBFS on the virtual receiver, and the combined estimate is +1.74 dBFS. At 0.6° separation the direct loss is 28.056 dB with no visible bounce. A first test rounded the masked expected power too coarsely. The final test derives it from range, carrier and the specified loss.
- `iqsim-runtime/tests/behavior.rs` compares a low 70 km listener's JSON and Parquet records, checks that the full excess over Friis equals the recorded diffraction within 10⁻¹⁰ dB, and compares canonical truth and outputs at one and three threads. The first loss is 30.248 dB. `tests/propagation_fit.rs` checks the observation boundaries against the existing independent sample scans for LOS and reflection appearance and disappearance.
- The first sandboxed CI run stopped in the ZeroMQ socket signaler. The localhost-enabled run passed that test and exposed the rounded power expectation above.
- Final `cargo xtask ci` with localhost access passed, including formatting, Clippy, 864 tests passed, 0 failed, 8 ignored, rustdoc with warnings denied and dependency boundaries. `git diff --check` passed. GPU validation belongs to 23l.

## Golden changes and versions

- `cargo xtask bless --test validation --test behavior --test mode_ac --test reference --test moving --test iq_file` updated six runtime truth digests. Minimal, moving and IQ-file change only from schema 4 to 5. Behavior, Mode A/C and reference also add false and zero loss on 8, 192 and 9,774 receptions respectively. A separate offline run of each example matched the new digest. Removing only those two fields and reverting the version in memory reproduced all six old digests byte for byte. No IQ digest changed.
- `cargo xtask bless --test dry_run terrain_coverage_is_reported` changed only the obsolete future-tense free-space note in `cli/dry_run_terrain.txt`. Manifest 3, resolver 12, numeric contract 0, scenario and control schemas are unchanged. No new dependencies, features or internal edges.

## Limitations and next step

- The timeline samples loss and delays at interval starts and retains one record per fitted block-piece intersection. Long runs incur proportional memory and export cost. A scheduled link without an emission selection can have gaps. No coherent power prediction is attempted.
- ITM remains deferred. The proposed median-loss adapter has no active configuration, dependency or runtime effect. Future activation requires a pinned model and validation, including the proposed rule for avoiding duplicate diffraction.
- No new decision required for 23l. Next is **23l**, full propagation validation and the final requirements mapping.
