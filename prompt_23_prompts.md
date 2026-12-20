# Prompt 23 — Propagation paths

Run **23a through 23l in order**, one fresh session per prompt, after prompt 22 and its review fixes. Each prompt builds on the previous handoff. The original scope is [prompt 23 in agent_prompts.md](agent_prompts.md#phase-8-terrain). Stop before HIL and atmospheric delay modeling.

| Sessions | Goal | Evidence to carry forward |
| --- | --- | --- |
| 23a–23c | Direct path | Independent fixtures, ridge visibility and worst diffraction error |
| 23d–23f | Reflection and settings | Verified specular geometry, complex coefficients and replayable ground data |
| 23g–23i | Timing and fitting | Path solutions, split indices, residuals and arrival windows |
| 23j–23l | Rendering and validation | Two-ray IQ, path diagnostics, ITM decision and replay checks |

To start a session, replace `23a` with the next ID and send the agent this instruction.

> Read AGENTS.md and prompt_23_prompts.md. Follow the shared instructions and complete only 23a. Show me the plan before implementation. Finish with the changes, test results, open decisions and the next prompt ID.

## Shared instructions

- Read `docs/progress.md`, plus the full handoffs `docs/history/prompt-22.md` and `docs/history/prompt-23*.md` for completed subprompts, then `docs/contracts.md`, then “Antennas and propagation” and “Validation strategy” in `project_plan.md`. Recheck prompt 23 in `agent_prompts.md`. Stop and ask if the design, contracts and task disagree.
- **Finish 23a before writing any Rust for prompt 23**, including test code and scaffolding. Keep the Python reference independent throughout.
- Plan first and get the plan approved before implementation. Keep intermediate changes buildable. Exercise unfinished pieces through tests until they can be enabled end to end. Never silently accept a scenario option that has no effect.
- Follow the repository Definition of Done each session. Test the new behavior, document public APIs, update contracts when changed, regenerate any affected schema with `cargo xtask schema`, review the diff and run `cargo xtask ci`. Write the numbered handoff to `docs/history/prompt-23<x>.md` with results, decisions, deviations, dependencies and open questions, and add its summary and open questions to `docs/progress.md` (AGENTS.md, "Progress log"). Explain intentional golden changes and use only `cargo xtask bless` for them. Commit only on request.

## 23a — Generate the independent diffraction reference

Create `tests/reference/` and write a standalone Python generator directly from the ITU-R P.526 recommendation. Identify the edition, sections, equations and chosen **multiple knife-edge** method. Document the profile distance and height conventions, units, frequency, curvature treatment and how to regenerate the fixtures offline.

Generate small, named fixtures containing inputs and expected loss in dB. Include clear, grazing, single-edge, unequal double-edge and multi-ridge profiles. Vary frequency and edge spacing. Distinguish the method's raw result from the simulator's decision to apply it only on obstructed links. Keep the inputs precise enough to reproduce the expected answers.

**Check** a simple case by hand, add Python self-tests and regenerate twice into separate directories. Require identical output. Include the generator, fixtures and regeneration command in the handoff. No Rust changes.

## 23b — Define propagation decisions and implement line of sight

Resolve prompt 22's interpolation question in the plan. Compare the bilinear `Terrain::profile` with the bicubic ground surface used for AGL and explain how mounted endpoints near the ground are treated. Record the choice in the contracts alongside the height datum, sampling rule, curvature convention, grazing rule, treatment of gaps and smooth-Earth fallback. Keep the existing no-terrain warning.

Implement a deterministic clearance query in `iqsim-terrain` for two phase centres. Include Earth curvature with a finite positive refraction factor **k = 4/3 by default**. Return visibility, signed minimum clearance and enough profile information for 23c. Apply curvature once. Distinguish uncovered or void samples from a missing terrain configuration.

**Check** a clear path, a synthetic ridge that masks the link, a raised endpoint that restores visibility, grazing, a smooth-Earth horizon that moves with k, invalid k, short links and gaps. Generate tiles with `iqsim_terrain::synth`.

## 23c — Compute direct-path diffraction loss

Implement the P.526 method selected in 23a in `iqsim-terrain`. Consume 23b's profile with the same distance and height conventions as the reference. Specify deterministic edge selection, tie handling and behavior on degenerate profiles. Return loss in dB and provide the corresponding voltage factor `10^(-loss_db/20)`. A clear direct ray has unity diffraction gain. Keep the obstructed direct ray available for rendering.

**Check** every stored reference case in a normal Rust test, with **absolute error ≤ 0.1 dB per case**. Report the worst case and its ID. Test the voltage conversion and verify that changing only the carrier frequency affects the expected obstructed case. Investigate discrepancies against the recommendation without tuning the fixtures to Rust.

## 23d — Solve the specular reflection geometry

Implement the terrain specular-point search in `iqsim-terrain`. Specify the search domain, surface normals, convergence limits and deterministic choice among candidate points. Check visibility on both legs. Return the point, normal, ray directions, leg lengths and a stable way to detect a change of reflecting solution as the endpoints move. Distinguish physical absence, input errors and numerical failure.

**Check** a planar surface against the mirror-source construction for unequal endpoint heights, including the bounce location, equal angles and total distance. Add a sloped surface, an obstructed leg, a competing candidate and a moving endpoint. Verify that the same inputs give the same result regardless of query order.

## 23e — Compute the complex reflected field

Implement ground-constant presets from ITU-R P.527 categories. Cite the edition and source for each preset, document units and frequency limits, and define a validated representation for external tables. Implement both complex Fresnel coefficients and a documented roughness reduction factor.

Use the incident and reflected directions from 23d to transform the polarized fields into and out of the local plane of incidence. Work with `iqsim-antenna`'s Jones and installed-antenna conventions. Keep the complex phase and apply each gain once. Respect the existing crate graph when composing terrain and antenna results.

**Check** both polarizations against independent values, including a sign-sensitive case, near-normal and grazing incidence, a low-reflection angle and a lossy ground. Verify unity roughness factor at zero roughness and reduced magnitude for a rougher surface. Test invalid table data.

## 23f — Resolve settings and verify ground assets

Define scenario settings, defaults and validation for k, reflection, ground preset or external table, and roughness. Document which paths are active with and without terrain, including the effect on existing scenarios. Implement parsing, lint, schema and resolved configuration in `iqsim-scenario` and `iqsim-runtime`. Keep public activation coordinated with 23j.

Follow the terrain asset flow in `iqsim-runtime/src/terrain.rs`, `plan.rs` and `bundle.rs`. Register every external ground table in the manifest with content hash and format metadata. Preserve guarded reads, relative paths, relocation, replay checks and resolved identity. Record built-in preset identity. Review schema and resolver versions under contracts §6.

**Check** defaults, invalid combinations and units, a relative table path, successful resolution from a relocated bundle, and refusal of changed or missing tables before rendering. Retain terrain-tile replay tests. Exercise full IQ replay after activation in 23j.

## 23g — Evaluate direct and reflected paths at geometry time

Extend `iqsim-runtime/src/geometry.rs` and the antenna integration to evaluate a link's direct and reflected paths at an actual `ClockMap` acquisition instant. Run path updates at the geometry rate and preserve the direct ECI light-time solution. Multiply its complex gain by 23c's voltage factor when obstructed.

For reflection, solve for the retarded transmit time and bounce consistent with both legs and Earth rotation. Derive the reflected delay, delay rate, carrier phase and waveform coordinate from its own propagation time. Evaluate TX at emission and RX at reception using their respective rays, including mounted phase centres, airframe shadow and 23e's complex coefficient. Support forward mapping of emission events as needed by §§14–16. Keep this work on the control plane.

**Check** direct-only agreement in a clear case, forward/inverse time consistency, reflected excess delay and wrapped phase against an analytic planar case, and moving-path Doppler against an independent finite difference. Verify that one blocked leg can remove the reflection while preserving the direct path.

## 23h — Fit smooth intervals and split path transitions

Extend `PathModel`, `fit_path`, `SplitReason` and the existing refinement logic in `geometry.rs`. Fit each present path independently. Detect appearance, disappearance, a switch of specular solution, LOS crossings and antenna blockage changes. Cut at the first sample in the new state. Preserve trajectory knots and receive- and emission-time boundaries, mapped through the appropriate path. Record split reasons and document the detection resolution.

Use the block-start direct-path `V_ref` from §2. Enforce §§14–15 delay, phase, amplitude and below-floor complex-gain budgets on smooth intervals, including signed gain through nulls. Keep absent intervals empty and the render inputs in the existing polynomial representations.

**Check** moving cases against exact per-sample evaluations in short test blocks. Include a change and return within one block, a reflection switching branches while still present, a block-edge crossing and a deep null. Assert split indices and residual budgets separately.

## 23i — Keep scheduled emissions until all paths have arrived

Review `iqsim-runtime/src/link.rs`, `pipeline.rs`, `pipeline/changes.rs` and the behavior engine against §§4 and 16. Define how the single `LinkReport` represents a multipath link for listener timing and sensitivity. Document that policy and keep direct diffraction consistent with the renderer. Preserve the event and emission identities.

Make render windows and retirement cover delayed reflected energy, including filter support and a path present for only part of a pulse train. Preserve the exclusive commit boundary, replay ordering and in-flight emission parameters when a maneuver revises uncommitted arrivals.

**Check** an echo arriving in a later block after the direct pulse has ended, an appearance during a train, a sensitivity threshold behind a ridge, and a maneuver with energy in flight. Compare window selection with a test that retains every emission. Repeat the comparison at IQ level in 23j.

## 23j — Render separate paths through the existing work lists

In `iqsim-runtime/src/scene.rs`, replace the one-fit-per-link assumption in `build_block_with` and its helpers. Emit separate direct and reflected contributions for CW, scheduled and static pulses, and continuous IQ. Preserve deterministic ordering and source identity. Use each path's own timing for active epochs, pulse extents, Doppler-dependent responses and source windows. Enable the resolved settings through the normal runtime.

Sum simultaneous path bounds in the headroom proof. Check culling, device reservations and partitioning with the extra paths. Preserve tap isolation, integer reduction and once-only receiver finalization. Keep the CPU and CUDA renderers driven by the same flat work lists.

**Check** work-list entries and rendered samples for each waveform family. Verify the delayed-echo case from 23i against rendering with all emissions retained, including a partial last block. Test combined headroom rejection, split versus unsplit sums and antenna-port isolation.

## 23k — Report path behavior and settle optional ITM

Update dry-run reporting, fit logs and privileged truth where they assume a single free-space path. Make direct visibility, diffraction, reflection presence, path timing and split reasons inspectable. Document the meaning of reported power or SNR when paths interfere. Keep truth out of all consumer streams. Recheck deterministic serialization and version changes.

Choose one option allowed by prompt 23 for Longley–Rice. Either document a deferred integration hook with inputs, units, output, eligibility and composition with diffraction, or integrate the NTIA C++ implementation behind an optional feature consistent with the repository's dependency and unsafe-code rules. ITM supplies statistical excess loss only for beyond-line-of-sight links. It creates no propagation path.

**Check** dry-run text and JSON, privileged truth and consumer metadata for clear, obstructed and reflected links. For a deferred hook, verify no ITM loss is applied or advertised as active. For an implementation, also test feature-off behavior, LOS exclusion and a reference BLOS case.

## 23l — Validate the full propagation chain

Add end-to-end tests that use the production scenario, geometry, work-list and CPU rendering paths. Keep expected results independent of the simulator calculations.

1. **Flat-earth two-ray interference.** Compute direct and mirror-source lengths analytically and sum the two complex fields with an independently known reflection coefficient. Sweep height or range through constructive and destructive interference. Compare complex IQ, including phase and nulls, using the contract budgets. Isolate the flat geometry explicitly so Earth curvature cannot obscure the comparison.
2. **Ridge masking and diffraction.** Move a link from clear to obstructed and back over generated terrain. Check the LOS state, exact split samples and direct amplitude loss with reflection isolated. Re-run the full 23a fixture suite and report the maximum error against 0.1 dB.
3. **Path transitions and replay.** Exercise reflection appearance, loss and topology changes, both taps, replay with verified assets, and changed-asset refusal. Compare sample and canonical truth hashes across repeated runs and supported partitions. Run `cargo xtask gpu-test` when CUDA hardware is available and distinguish unrun checks from passes.

Close prompt 23 only after mapping the original requirements to passing tests or the permitted ITM deferral. Record measured errors, commands, limitations, any intentional golden changes and remaining questions in `docs/progress.md`.
