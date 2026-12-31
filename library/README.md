# Starter library

Library items for iqsim scenarios (`docs/contracts.md` §20). A scenario finds them through
its `[library] paths`, for example `paths = ["../library"]` from `examples/`.

| Directory | Kind | Referenced as | Items |
| --- | --- | --- | --- |
| `platforms/` | platform templates (airframe, mounts, default emitters) | `template = "<name>"` on a platform | `generic_transport`, `generic_business_jet`, `ssr_site` |
| `antennas/` | antennas | a mount's `antenna`, a control antenna, an array element, or `preset` on `[[antennas]]` | `l_band_blade`, `lva_sum`, `lva_control` |
| `emitters/` | emitter presets (interrogators, transponders) | `preset = "<name>"` on an emitter | `ssr_terminal`, `ssr_enroute`, `mode_ac_transponder` |
| `receivers/` | receiver profiles | `profile = "<name>"` on a receiver | `dual_1030_1090`, `wideband`, `gnss_l1` |
| `waveforms/` | waveform presets | an emitter's `waveform = "<name>"` | `pulse_1us` |
| `scenarios/` | scenario templates for `sim new --template <name> <dir>` | | `terminal_area` |

Each item file is `schema_version = 1`, an optional `description`, and one table named after
its kind (`[platform]`, `[antenna]`, `[emitter]`, `[receiver]`, `[waveform]`) holding the
fields it supplies. The scenario's own fields win: tables merge key by key, named arrays
(mounts, channels, a template's emitters) merge by name, and anything else the scenario sets
replaces the item's value. A template's emitter `xpdr` on platform `ac1` becomes the emitter
`ac1_xpdr`; override it with `[[platforms.emitters]] name = "xpdr"` on that platform.

Every item a run uses is hashed into its manifest and copied to `run/library/`, which
`sim replay <manifest> --library-bundle <out>/run/library` accepts in place of the search
path.
