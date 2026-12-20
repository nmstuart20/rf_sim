<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 17 — Libraries and templates (2026-12-19)

**Built**

- **Library items** (`iqsim_scenario::library`, contracts §20). Five kinds, each a TOML file `<root>/<kind dir>/<name>.toml` holding `schema_version = 1`, an optional `description` and one kind table: platform templates (`platforms/`, airframe, mounts and default emitters), antennas (`antennas/`), waveform presets (`waveforms/`), receiver profiles (`receivers/`) and emitter presets (`emitters/`, covering interrogator and transponder presets). A scenario references them by name: platform `template`, emitter `preset`, receiver `profile`, `[[antennas]] preset`, and bare antenna or waveform names that are neither declared nor built in.
- **Expansion on the TOML tree, before the strict parse.** `load(text, name, base, search)` merges items under the referencing tables (`toml::de::DeTable`, spans kept) and then runs the usual typed parse and `validate`, so every existing check applies to the expanded scenario. `Sources` gives each library file its own range of the span space, so a diagnostic names the file and line that supplied the value (scenario or library file). Nested references (a template's mounts naming library antennas, a preset naming a waveform preset or control antenna, a library array naming its element) resolve over repeated whole passes, at most 64. Only the final pass's diagnostics and used files count.
- **Merge rule.** The referencing table wins. Tables merge key by key. Non-empty arrays of tables with a string `name` (mounts, channels, a template's emitters) merge by name: the library's order first, then the scenario's new names. Everything else, including arrays of scalars and an empty array, is replaced, so `mounts = []` clears a template's mounts. A template's emitters become top-level emitters named `<platform>_<name>`, placed after the scenario's own. Library antennas are appended to `[[antennas]]` in order of first reference.
- **Resolution order.** Only the scenario's `[library] paths`, relative to its real directory, in order. The first root that holds the file wins. Names declared in the scenario, `isotropic` and the built-in waveforms are never looked up. Names are plain identifiers. Items cannot set their own name, position or reference key, and cannot reference files.
- **Manifest and replay** (resolver 10). Every item used is a `library_item` asset (`<kind dir>/<name>`, format `iqsim-library/1`). The resolved scenario records the items' sizes and hashes (not their paths) and the SHA-256 of the canonical expanded scenario. A run writes `run/expanded_scenario.json` and `run/library/` (a byte-copy bundle). The default replay verifies each item at its recorded path and re-expands on the scenario's paths, requiring the same asset list. So changed content, a removed file, or a new file earlier on the path (even with the same bytes) is rejected before rendering. `sim replay --library-bundle <dir>` (`replay_with`) verifies every recorded item inside `<dir>` and expands from `<dir>` only.
- **`sim new --template <name> <dir>`** (and `--list`, `--library <dir>`) instantiates scenario templates from `<root>/scenarios/`. Roots are searched in this order: `--library`, `$IQSIM_LIBRARY_PATH`, `<exe>/../share/iqsim/library`, then the workspace `library/` in development builds. Library paths and every other relative file path become absolute, and `metadata.name` becomes the directory name, by span edits that keep comments and layout. The result must lint before `<dir>/scenario.toml` is created with `create_new`. `sim lint` resolves the library too.
- **Starter library** (`library/`, with README): `generic_transport` and `generic_business_jet` templates (airframe primitives, top and bottom L-band blades on `l_band_blade`, default `xpdr` transponder); `ssr_site`; `lva_sum` and `lva_control`; `ssr_terminal` and `ssr_enroute` interrogator presets; `mode_ac_transponder`; `dual_1030_1090` and `wideband` receiver profiles; `pulse_1us`; the `terminal_area` scenario template.
- **Reference scenario converted.** `examples/reference_modeac.toml` now uses `ssr_site`, `lva_*`, `ssr_terminal`, `mode_ac_transponder` and `dual_1030_1090`. `crates/iqsim-runtime/tests/library.rs` checks that it resolves to exactly the scenario it replaced (the old file is kept as a fixture). Its sample and truth goldens are unchanged, and no golden was blessed.
- **Schema.** `schema/scenario.schema.json` now describes authored files. It has `Authored{Platform,Emitter,Receiver,Antenna}` definitions with the reference keys and partial tables that keep `name` required. The full requirements apply when the reference is absent, and so does a partial `pulse` (a waveform preset can supply it). `StandalonePlatformEmitter` requires complete emitters on a platform without a template.

**Tests**

- Scenario crate (`tests/library.rs`, 14 tests, plus a `Sources` unit test):
  - Expansion of every kind, ordering and the reported item list.
  - First root wins; declared names and built-ins are never looked up; an explicit search list.
  - The merge rule, including clearing an array.
  - Waveform presets; nested references; a template emitter name collision.
  - Diagnostics in library files (parse, unknown field, semantic check).
  - Every file-format and forbidden-key error.
  - Missing items, missing paths and non-directory paths.
  - Template instantiation, including a path that contains `'`.
  - The schema structure.
  - The whole starter library in one scenario, checking every shipped file is used.
- Runtime (`tests/library.rs`):
  - The converted reference matches the inline fixture.
  - Manifest assets match the files and the bundle copies, and the expanded hash is recorded.
  - Replay rejects changed, shadowing and removed items.
  - A bundle replays after the library breaks and also from a copy. A changed or missing bundle item is rejected, and so is a bundle linking outside itself.
  - A case-folding name collision fails the run.
- CLI (`tests/library.rs`):
  - `sim new` creates a scenario that lints, runs and replays from the library and from its bundle. A tampered bundle is rejected.
  - Errors for a non-empty directory and an unknown template.
  - `--library` precedence and `--list`.
  - `sim lint` reports errors in library files and follows symlinked scenarios like `sim run`.
- Existing test changes: `examples_lint_clean` now loads every example through the library, and `reference.rs` points its scratch copy at the workspace library.

**Codex review.** A read-only Codex review found real gaps. All are fixed, with regression tests:

- A bundle could link outside itself.
- `sim new` could truncate a file in an unreadable directory, and had a check-then-write race (now `create_new`).
- `sim lint` and `sim run` took relative library paths from different directories for a symlinked scenario.
- A template's emitters could carry `iq_file`.
- A path-like waveform name bypassed the library check.
- Templates with other relative file paths broke once copied.
- Case-folding collisions silently left an incomplete bundle.
- `u64` values above `i64::MAX` became strings in the expanded JSON.
- The schema rejected valid waveform-preset overrides and accepted nameless merge entries and incomplete standalone platform emitters.
- Integration tests lacked `#![forbid(unsafe_code)]`.

One P3 finding is open: when a library's vector (for example `lever_arm`) is merged with a scenario override of one component, an error in the library's component is reported at the merged table's span, which is in the scenario.

**Deviations**

- Emitter presets cover the plan's "interrogator presets". An interrogator or transponder preset is an emitter preset whose `behavior` selects it, so one kind serves both.
- Library items cannot reference files (pattern grids, airframe files, IQ recordings). Their base directory and bundle layout would need defining, and the starter library needs none.
- Runs search only the scenario's `[library] paths`. There is no environment or command-line search path, so the hashed scenario bytes fix the resolution. `IQSIM_LIBRARY_PATH` is used only by `sim new` to find templates.
- The reference aircraft keep inline platforms rather than `generic_transport`. The template's airframe and blade mounts would change the reference geometry and its goldens. `thermal_noise = true` stays explicit in the reference channels for the same reason.
- The JSON Schema is advisory for library references (it cannot see item contents). `sim lint` is authoritative.

**Dependencies.** None added. `iqsim-scenario` now reads library files with std. No new internal edges.

**Open questions**

- Should library files get a JSON Schema of their own (one per kind, built from the `Partial*` definitions)?
- What base directory and bundle layout should file references inside items use, if they are allowed later?
- Should shadowing (the same item in two roots) be a lint warning?
- The `jsonschema` cross-check of examples against the schema was run by hand (Python) and is not in CI.
- Should spans be kept per vector component after a merge (the open P3 finding above)?
