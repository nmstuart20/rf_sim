<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 18 — Full lint and dry-run (2026-12-19)

**Built**

- **Actionable diagnostics** (`iqsim_scenario::Diagnostic`). Diagnostics now have a `severity` (error or warning) and an optional `help`, rendered as `  = help: …` after the caret. An unknown reference lists the declared names of its kind (or says none are declared). A duplicate name says which kinds share the namespace. An unused mount, a bad headroom and every new advisory carry help. The scenario's MTL check now points at the MTL value, not the emitter name: `Emitter.power` and `mtl` keep their spans.
- **Advisories** (`iqsim_scenario::advise`, contracts §21.2). Warnings for:
  - unattached `[[antennas]]` entries and unused scenario mounts;
  - emitters, receivers and antenna ports without a mount (help: name the platform's mounts, or declare an explicit isotropic mount, which renders bit-identically, checked by hand on `minimal.toml`);
  - overlapping channels of one receiver (exact, in doubled µHz, with a note at the other channel);
  - values outside the cited plausibility table (`PLAUSIBILITY`: transponder power and MTL, SSR power and PRF, any emitter power, noise figure, gain), for example a 10 W transponder.

  Library shadowing (the same item in a later root) is a warning at the winning file (`Loaded::warnings`), which answers prompt 17's open question.
- **Output/resource budget** (`iqsim_scenario::budget`, contracts §8), counted block by block over one second as the sinks send it (see the review notes below for the exact VITA-49, TCP and decimation rules).
  - Per sink: payload, framing and packet overhead, and acknowledgements. Strict framed ZMQ counts 72-byte IQSF headers and ZMTP frames, TCP segmentation at a 1448-byte MSS with Ethernet framing, delayed TCP ACKs and IQSF ACKs inbound. VITA-49 counts packets at the sink's MTU with VRT, UDP, IP and Ethernet headers, plus context packets. Preview counts one message per block. Fan-out copies (one per consumer) are counted too.
  - Emitter-partition transfers (16 B per complex sample per partition), summed on named NICs, disks, USB controllers and PCIe links. `budget_with` takes the partitions prompt 21 will supply.
  - New `[[resources]] headroom` field (0–0.9, default 0.1). NICs and PCIe are checked per direction, disks and USB on the sum.
  - Per-sink and per-resource tables. Over budget is an error in real time and a warning offline; the warning gives the slow-down and flags UDP/PUB sinks that pacing cannot protect. An unknown capacity, or a sink with no resource, is unverified, with a measurement command per kind. Remedies are tailored: cf32→ci16 only for cf32 sinks, fan-out only where there are copies, "move a sink" only when several share the resource.
  - `vita49::CONTEXT_PACKET_BYTES` (60) was added to contracts.
- **`sim run --realtime` refuses a known overload** (`RunError::Budget`, exit 1) before opening sinks or creating the output directory.
- **`sim lint [--realtime|--offline] <FILE>`** prints errors, warnings, library shadowing, advisories and the budget. Summary: `FILE: ok`, `FILE: ok (N warnings)` (exit 0) or `FILE: N errors, M warnings` (exit 1).
- **`sim dry-run [--realtime|--offline] [--json] [--bin <SECONDS>] <FILE>`** (`iqsim_runtime::dry_run`, contracts §21.3).
  - Mechanism: `Pipeline::new_survey` builds work lists for every stream (with or without sinks) and `survey_step` advances behavior and builds the next block's lists without rendering.
  - Per link: band (pass/transition/stop), visible intervals in bins (path at or above the ¼ LSB cull threshold), peak power at the target plane (×|H(f_off)| for pulsed and sampled emissions, whose response lives in edge tables and kernels), peak SNR against k·T₀·F·B_n with B_n = ∫|H_rx|², and dBFS.
  - Per target: noise floor, full scale, a clip check (always-on links summed plus the strongest pulse), fit segments and splits by reason, and render cost (path-samples per second by emission kind; pulses within their extents; dense).
  - Also reported: out-of-band emitters (with the nearest target), silent in-band links (one warning per emitter channel; a transponder with no interrogator is called out), terrain coverage as a stub, and the budget.
  - Output is text, or JSON (`iqsim-dry-run/1`), with every diagnostic located and with help. The reference dry run takes about 1 s in release and 4 s in debug.
  - Sanity check: the dry run flags `rx.uplink` of the reference scenario at +0.5 dBFS (ssr_s). The rendered run counts 4 clipped ADC components there and none on `rx.downlink`.
- **`examples/streaming.toml`**: its loopback `lan` resource is now 10 Gb/s, with a comment. Its three sinks need about 1.2 Gb/s, which overloaded the 1 Gb/s it declared. Resources are not part of the resolved scenario, so no golden changed.
- **Testkit**: `assert_golden_text` / `check_text_golden_in` keep whole text goldens (`tests/golden/<name>.txt`), bless with `IQSIM_BLESS=1`, and report the first differing line.

**Tests**

- Scenario (`tests/advise.rs`, 14 tests, 5 of them review regressions):
  - Two 20 MS/s sc16 VITA-49 streams on 1 GbE: each fits alone, together exactly 1.28 Gb/s of payload plus headers, an error in real time and a warning offline.
  - Headroom and per-direction checks; fan-out ×3.
  - Unknown capacity and unmapped sinks.
  - PCIe partitions through `budget_with`.
  - The 10 W transponder; unattached antenna, mountless emitter and overlapping channels.
  - The plausibility table; headroom out of range.
- Scenario: `tests/library.rs` adds the shadowing warning; there are diagnostic unit tests for warning and help rendering, and budget unit tests.
- Runtime (`tests/dry_run.rs`, 4 review regressions): an inactive IQ file, latency admission under survey, stop-band wording, sub-millisecond times and huge bins.
- CLI (`tests/dry_run.rs`, 8 tests). Golden lint and dry-run text (`tests/golden/cli/`) for:
  - the reference scenario and the minimal example;
  - an over-budget sink (real time);
  - two sinks overloading a shared NIC (real time) and a shared disk (offline);
  - fan-out copies (offline, and real time via `--realtime`);
  - unknown capacity;
  - advisories.

  The file also tests the pacing overrides, `sim run --realtime` refusing an overload without writing, the JSON report's sections, and that every diagnostic has a help line.
- Existing tests updated:
  - `cli.rs`: dry-run is implemented; the clean-lint check uses `examples/antennas.toml`, because `minimal.toml` now has a legitimate mount warning; the new summary line; new usage errors.
  - `library.rs` (CLI): the summary line.
- No golden hash changed. Only new text goldens were added.

**Codex review.** A read-only Codex review found 3 P1, 6 P2 and several P3 issues. All but one are fixed, with regression tests (`iqsim-scenario/tests/advise.rs`, `iqsim-runtime/tests/dry_run.rs`, `iqsim-cli/tests/dry_run.rs`, budget unit tests):

- P1: the VITA-49 budget ignored the packetizer's cuts at context boundaries (two 20 MS/s streams with 5 µs contexts passed a 2 Gb/s NIC while sending 1.96 Gb/s). The budget now counts packets block by block exactly as the packetizer cuts them.
- P1: TCP segmentation assumed perfectly packed segments, which missed overloads with small blocks (a one-block window cannot coalesce). Each message now takes whole segments of its own.
- P1: the dry run took visibility and power from fitted paths, so an IQ file starting after the run showed as visible at full power. It now uses only the segments the work list keeps, mapped to emitters through `coord_source`. As a consequence, far stop-band pulses that the renderer keeps (edge transients above ¼ LSB) now show as visible with "edges only" power, for example the transponders on the reference `rx.uplink`.
- P2: the survey's extra receiver chains (streams without sinks) added noise lookahead and could reject a latency budget the run accepts. Noise lookahead now counts only streams with sinks.
- P2: decimated streams were charged a whole extra packet every block. Output counts are now exact per block (⌈bL/M⌉), averaged over one second.
- P2: IPv6 VITA-49 endpoints were budgeted with IPv4 packet sizes. The sender binds IPv4 only, so lint now rejects an IPv6 `udp://` endpoint or `bind` address, which was a run-time failure before.
- P2: needing exactly the usable rate was reported as over, through f64 rounding. The comparison now allows 10⁻⁹ relative.
- P2: partition sums were charged outbound with sink traffic. They are now inbound (device to host), and a partition over an undeclared resource is an unverified warning.
- P2 (partly): the headroom error has help, and `dry-run --json` prints a JSON object (`failed`, `error`) when loading fails.
- P3: the stop-band warning no longer claims "nothing records it" (it gives the minimum stopband attenuation); times print to the microsecond and the bin is capped at the run; `bin_ps = i64::MAX` no longer overflows; a 0 W power is checked for plausibility; front-end gain and noise-figure warnings point at the values (now spanned); a root listed twice no longer shadows itself; lint sorts its combined diagnostics; a controlled real-time run refuses an overload before it binds `--control`.

Still open from the review (P2 in part): lint errors from earlier prompts embed their fix in the message text rather than a `help:` line, and resolution failures (`RunError::Resolve`) carry no file location. Giving every one a structured help and location is a sweep across `validate.rs` and the resolver.

**Deviations**

- "Visible" means rendered above the lossless ¼ LSB cull threshold, the only visibility the renderer knows. It is far more sensitive than detection, so the SNR column is what says whether a link can be heard.
- Received power for pulses is the narrowband level ×|H(f_off)|, not the edge-table transient peak. The clip check assumes pulses of different emitters do not coincide; it is a warning, never fatal.
- Terrain coverage is a stub (`not_modeled`) until prompt 22.
- The examples keep their mountless emitters (minimal, reference transponders and others): adding mounts changes scenario bytes and the manifest goldens, and the warnings are correct. They show in the golden lint/dry-run text.
- The ZMQ preview is budgeted for one subscriber, because the publisher cannot know about more.

**Dependencies.** None added. `iqsim-cli` now uses `serde_json` as a normal dependency (already in the workspace) for `--json`. There are no new internal edges.

**Open questions**

- Should every earlier lint error get a structured `help:` line and every resolution error a location (open from the review)?
- Should the clip check model pulse coincidence (from the behavior schedule) instead of assuming none?
- Should plausibility ranges be configurable per scenario (for example `[lint] allow = ["…"]`) to silence deliberate test values?
- Should a receiver's `adc.full_scale` above its gain-referred thermal noise by too little (a starved ADC) be an advisory?
- TCP overhead assumes a 1500-byte path MTU and delayed ACKs every second segment. Jumbo frames or other ACK policies would need a resource-level MTU field.
