<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 19 — Packaging for air-gapped RHEL 9 (2026-12-19)

**Built**

- **`cargo xtask package [--no-rpm]`** (`xtask/src/package.rs`, contracts §22.1):
  - Runs `cargo build --release --locked --offline -p iqsim-cli` and stages `target/package/iqsim-<ver>-<target>/` as an install prefix: `bin/sim`, `share/iqsim/{library,examples,schema,gnuradio,quickstart}`, `share/doc/iqsim` (README, install, quickstart, transport, contracts, `BUILD-INFO.txt`) and `share/licenses/iqsim`.
  - The licenses directory holds `THIRD-PARTY.md`, generated from `cargo tree` for the target plus the crates that bundle C sources. It also holds each crate's license files, libzmq's `COPYING*` and libzmq's SHA-1 BSD notice.
  - Before writing anything it checks the staged binary: the exact version string with no features, templates found beside it, every shipped example linting, and dynamic libraries with no CUDA/NVIDIA/UHD and, on Linux, only base-OS libraries.
  - Then it writes a deterministic tarball (`xtask/src/tar.rs`: sorted ustar with PAX for long names, root-owned, dated to `SOURCE_DATE_EPOCH` or the last commit, `gzip -9 -n`), the RPM on Linux (`packaging/rpm/iqsim.spec` repackages the checked tree with no strip, debuginfo or build-id links) and `SHA256SUMS`.
- **`cargo xtask vendor`** (`cargo vendor --locked --versioned-dirs`). `.cargo/vendored.toml` replaces crates.io with `vendor/` and sets `net.offline`; `.cargo/internal-registry.toml` is a template for a sparse internal mirror. `/vendor` is gitignored.
- **`packaging/verify-offline-build.sh`**:
  - Builds with an empty `CARGO_HOME`, the vendored config, `--locked --offline` and dead proxies, with networking taken away by `unshare -rn` (Linux), `sandbox-exec` (macOS) or the caller (`--isolation external`, for `podman --network=none`).
  - Bounded TCP probes to three public addresses must fail inside the sandbox first.
  - The built binary then runs `--version` and a lint.
- **`cargo xtask container-test [--base IMAGE] [--jobs N]`** (skips without podman). It builds a builder image from UBI 9, the only networked step. In a `--network=none` container it runs the offline verify script and `cargo xtask package` on the read-only source. It then installs the RPM on a fresh `--network=none` base container (`rpm -i`, `rpm -V`, the scripted quickstart) and checks that the unpacked tarball finds its own library.
- **Replay bundles** (`iqsim_runtime::bundle`, contracts §22.4):
  - `sim bundle <MANIFEST> --out <DIR>` copies the manifest, the event log, the scenario and every recorded asset under `files/`, keeping their layout below the deepest common directory. Library items go under `library/`, and `bundle.json` indexes every file.
  - `sim replay --bundle <DIR>` verifies the tree and the index against the layout the manifest determines. It then resolves the scenario inside the bundle (an input guard refuses any file that is not an indexed copy before it is opened) and compares it under the recorded paths (`ResolvedScenario::map_input_paths`). Then it re-renders and compares, as plain replay does.
  - `prepare_replay`/`render_replay` split the existing replay so the bundle path reuses every check.
- **CUDA behind a feature**: `iqsim-cli` has a `cuda` feature (optional `iqsim-render-cuda`), and `sim --version` prints `(features: cuda)` when it is on. `cargo xtask deps` now also requires that the default `sim` tree has no `iqsim-render-cuda` and the `cuda` tree has it.
- **GNU Radio**: `examples/gnuradio.toml` (a strict framed sink for the bridge and a raw preview) and `packaging/gnuradio/iqsim_rx.py` (strict PULL with tags, or preview SUB; headless JSON summary or `--gui`). The bridge now waits for its PULL peer before announcing itself to the simulator (review fix, below).
- **Docs**: `docs/install.md` covers:
  - artifacts and runtime prerequisites;
  - installing from the RPM or tarball;
  - air-gapped replay with bundles;
  - building packages;
  - native build prerequisites for vendored libzmq;
  - offline source builds, the internal registry and the container test.

  `docs/quickstart.md` covers the first scenario from a template, lint, dry run, offline run with verified replay, a bundle, the strict real-time stream into GNU Radio through the bridge, the optional SUB preview, a delivery-guarantees table and exit codes. README has an Install section. Contracts §22 is new.
- **`packaging/quickstart-check.sh`** runs every quickstart step and prints `quickstart: ok`. It uses GNU Radio when it is present and the reference consumer otherwise.

**Tests**

- Runtime `tests/bundle.rs` (8 tests):
  - Relocation of every input kind (pattern grid via `..`, airframe via `./`, geoid, IQ recording), replayed after the originals are deleted and after the bundle is moved.
  - Library items.
  - Tampering: changed bytes, a forged index, a link out, a substituted manifest, format and unknown fields.
  - Refusals at bundle time: non-empty output, a changed input, IQ data through a linked directory, absolute paths, `..` above the recorded root, a stray journal.
  - Crafted scenarios naming an absolute or `..` path out of the bundle, refused before opening.
  - Exact index inventory.
- Bundle unit tests in `bundle.rs` (normalize, common root, relocation, climbing, slash paths).
- CLI: `tests/control.rs` bundles and replays a controlled run (event log included) and rejects an edited journal. `tests/quickstart.rs` runs the scripted quickstart against the development build on three free ports, with GNU Radio if found (Homebrew 3.10 venv or `IQSIM_GNURADIO_PYTHON`).
- iqsim-io: `gr_bridge` unit test checks that the bridge fails clearly without a PULL peer and proceeds with one.
- xtask unit tests: library checks, license file names, C notice extraction, the known license gaps (zmq-sys, libzmq SHA-1), tar headers, prefix/PAX splitting, multibyte PAX names (read back by system tar), unsafe paths, and artifact selection from `SHA256SUMS`.
- By hand:
  - `cargo xtask package` on macOS: tarball only, the same SHA-256 on two runs, 208 members, the extracted tree finds its library, all examples lint.
  - `verify-offline-build.sh` on macOS (sandbox-exec), with the probe confirmed to reach the network outside the sandbox.
  - GNU Radio 3.10 strict and preview flowgraphs: 4,000,000 samples, the tone at +250.000 kHz, `rx_time`/`rx_rate`/`rx_freq` tags.
  - `cargo build -p iqsim-cli --features cuda`.
  - **`cargo xtask container-test --jobs 2` passed** (podman machine, UBI 9 aarch64):
    - the offline build check inside `--network=none`;
    - the package step, where the staged check listed `libstdc++.so.6, libgcc_s.so.1, libm.so.6, libc.so.6`, and RPM AutoReq required only glibc, libgcc and libstdc++ symbols;
    - `rpm -i` and `rpm -V` on a fresh UBI 9;
    - the full quickstart with the reference consumer;
    - the relocatable tarball.

    It passed again after the review fixes below. That run rebuilt the builder image under its new hashed tag, took its artifacts from `SHA256SUMS`, checked the dynamic libraries strictly and ran the quickstart with the preview check.
- No golden hash changed.

**Codex review.** A read-only Codex review found 3 P1, 9 P2 and 5 P3 issues. All are fixed, with regression tests where testable:

- P1: bundle relocation concatenated recorded suffixes, so a `..` climbing above the recorded root read the original file outside the bundle and still passed. Such paths are now refused at bundle time and on replay (`climbs_out`).
- P1: the index did not constrain what replay opened (an unlisted symlink, a removed entry, an unindexed `library/`). Now:
  - the tree may hold only plain files and directories;
  - the index must list exactly those files;
  - every entry must be exactly what the manifest's layout determines, scenario entry included.
- P1: absolute scenario inputs were read before being rejected (a FIFO could hang replay). An input guard in the resolver (`plan::with_input_guard`/`check_input`, called by the IQ, geoid, pattern-grid and airframe readers) now refuses anything but an indexed bundle file before opening. The scenario source and each asset digest go through the same check.
- P2: non-UTF-8 bundle paths went through `display()` lossily. They are now refused explicitly.
- P2: deduplicated recorded paths skipped verifying the second path. Every distinct recorded path is now read and checked.
- P2: bundling accepted a stray journal that plain replay rejects, and any `run/<file>` journal name. Both are now refused (`run/events.jsonl` only).
- P2: assets were read whole into memory. Copying and verifying now stream through SHA-256 with a 1 MiB buffer.
- P2: the libzmq SHA-1 BSD notice was not shipped and zmq-sys had no license text. `NESTED_NOTICES` and `LICENSE_FROM` cover them, and a crate with no license text now fails the package.
- P2: the dynamic-library check vanished if `readelf`/`otool` was missing. It now fails the package, runs with `LC_ALL=C`, and an empty list is an error.
- P2: container-test could reuse a builder from another base and install stale artifacts. The builder tag now hashes the base and the Containerfile, old artifacts are removed, and the RPM and tarball come from the fresh `SHA256SUMS` with verified checksums.
- P2: the docs' connected build lacked `cargo fetch --locked`, and the air-gapped `--config` one-liner did not reach `cargo xtask package`'s own cargo calls. Fixed in `install.md`.
- P2: the bridge sent READY before GNU Radio's PULL Source connected, so a slow flowgraph start could miss the real-time delivery deadline. The bridge now waits (up to `--timeout`) for the PULL handshake before connecting to the simulator (`transport.md`, `quickstart.md`).
- P3: the PAX fallback sliced UTF-8 at byte offsets and could panic. It now uses ASCII placeholder names with the full path in the PAX record.
- P3: the leaked-bundle-path check matched any prefix text. It now matches `<files root>/` only.
- P3: the external-isolation probe overstated its guarantee and misread an unusable `/dev/tcp`. It now uses three bounded targets, fails if it cannot probe, and is described as a sanity check.
- P3: the quickstart ignored the preview's exit status and chose ports from the PID. The preview must now succeed with some samples, and the test picks free ports and retries on a bind race (`IQSIM_QS_PORTS`).
- P3: `examples/gnuradio.toml` named nonexistent scripts. Fixed.

**Deviations**

- The CUDA feature only links the placeholder `iqsim-render-cuda`; loading the driver at runtime is prompt 20, as the prompt says. `build.features` in the manifest's build identity stays empty for now (contracts §22.2).
- The "transport reference clients" ship inside `sim` (`sim receive framed|vita49|preview`, `sim bridge gnuradio`) rather than as separate programs. The GNU Radio adapter is the bridge plus `iqsim_rx.py`. No `.grc` files are shipped: the quickstart gives the GRC block settings, because GRC files pin a GNU Radio version.
- The RPM is built only on a Linux host. On macOS `cargo xtask package` writes the tarball, and `container-test` builds the RPM for the podman machine's architecture (aarch64 here, not x86_64).
- Bundles are directories, not archives; carry them with `tar`.

**Dependencies.** None added. xtask now uses `serde_json`, `sha2` and `hex`, all already workspace dependencies and vendored (Cargo.lock gains edges only). New internal edge: `iqsim-cli → iqsim-render-cuda`, optional, behind the `cuda` feature only; `cargo xtask deps` enforces that it stays out of the default build.

**Open questions**

- ~~Should `build.features` record `cuda`?~~ Answered by the user (2026-12-19): yes. The manifest's build identity records the `cuda` feature; to be implemented with prompt 20.
- ~~libzmq licensing (open since prompt 15)~~ Answered by the user (2026-12-19): the LGPL-3.0 with the static-linking exception is acceptable.
- `container-test` should be rerun on an x86_64 host for the production RPM (only aarch64 was tested here).
- Should `sim bundle` write a tarball itself (`--tar`), and should bundles carry a detached signature for transfer across the air gap?
