# Prompt 31c — User wiki (2026-12-31)

The user asked for a concise guide from installation through customizing a scenario, linked from the map editor.

## What changed

- **Wiki ↗** opens `/wiki` in a separate tab so the operator can follow along with the draft or run still visible. The two fixed GET routes serve embedded HTML and CSS through the existing host and origin checks. No network assets, scripts or filesystem access.
- The [page](../../crates/iqsim-cli/src/serve/wiki.html) also opens from a checkout with its adjacent stylesheet. The README points there for first-time users. The install choices collapse so a user already in the editor can skip to the Mode A/C example.
- The guide walks through an aircraft recording, a squawk change, a terminal run with replay and shifting a tone by 1 MHz. It shows where the samples go and which files to keep private.
- No new dependencies, graph edges, golden updates, contract or schema changes. The existing build fingerprint covers the new assets. No new open questions.

## Verification

- Installed the CPU binary into a temporary directory from the locked sources offline. The compiler cache and loopback tests required running outside the sandbox. Checked the RHEL 9 RPM instructions against the install guide without installing a system RPM.
- Ran the minimal, moving, radar and static GPS examples. Minimal replay matched both outputs. Changing only the emitter frequency gave +1.000 MHz in both dry-run rows. FFT peaks on both SigMF streams moved from 0 to 1,000,000 Hz.
- Firefox opened the wiki in a separate tab, loaded the stylesheet both from the editor and directly from the checkout, and showed no page overflow at 1080 and 450 px. The editor's dry run warned of possible clipping as well as three missing mounts, so the guide mentions both. The original and edited squawks each produced 96,000,000 bytes across two recordings in distinct revisions. Both replays matched.
- The new editor integration test checks the link, page, stylesheet and rejection of a foreign origin.
- `cargo xtask ci` passed with 1,096 tests passing and 9 ignored. After the final wording edits, the focused editor link test and Firefox checks passed again, including both expanded install sections. `git diff --check` passed.

## Follow-up: more examples, less text

The user found that the wiki lacked examples such as Mode A/C and GNSS-SDR, and asked for showing over telling.

- The page is now a series of commands, each with its real output. New: decoding and locating the Mode A/C aircraft with the `iqsim-testtools` examples, a GNSS-SDR fix from a recording and live on the map, a strict stream, GNU Radio, reading SigMF in Python, adding an aircraft to a template, and a table of the other examples.
- The Mode A/C figure is an inline SVG of one reply (squawk 4521 with SPI at 0.104377537 s) from the samples of `rx.downlink` in `examples/reference_modeac.toml`.
- Steps that need the source checkout are marked, because the RPM ships neither the decoder nor `tests/gnss-sdr/gnss_sdr.conf`.
- The editor test now also checks that every scenario the wiki names exists.
- No new dependencies, contract, golden or schema changes. No new open questions.

Verification, on the RHEL 9 machine with the pinned GNSS-SDR image:

- The lint, dry-run, run, replay, template, Mode A/C and Python commands were extracted from the page and run in a clean folder. The added aircraft (squawk 7700) was located at its authored position.
- 45 s of `gnss_static.toml` rendered in 70 s on the CPU and gave a fix 41 s into the signal, within 2 m of truth.
- The live setup was driven through the editor's HTTP API with a CUDA build, on a 60 s run instead of the starter's 300 s: first fix after 32 s, 317 fixes, no error.
- The framed stream delivered 20,000,000 samples with matching hashes on both sides.
- Not run: the GNU Radio commands (GNU Radio is not installed here; they come from docs/quickstart.md) and the RPM install.
- `cargo xtask ci` passed: 1,096 tests, 9 ignored. Firefox rendered the page from the checkout at 1000 and 450 px.
