# RFSIM

A real-time, deterministic simulator that turns RF scenarios into IQ at simulated receivers and outputs streams to software consumers or SDRs.

**New to iqsim?** Open the [user wiki](crates/iqsim-cli/src/serve/wiki.html) in a browser from your checkout, or click **Wiki ↗** in the editor. It has short, runnable examples: a first recording, Mode A/C, GPS with GNSS-SDR, streaming and your own scenario.

## Install

Packaged releases (RPM for RHEL 9, or a relocatable tarball) need no network, no CUDA and no system libzmq: see [docs/install.md](docs/install.md), then [docs/quickstart.md](docs/quickstart.md) for a first lint, dry run, verified replay and a strict real-time stream into GNU Radio.

```sh
cargo xtask package          # release build, staged-tree checks, tarball, RPM (Linux), SHA256SUMS in target/package
cargo xtask vendor           # vendor every locked crate for an air-gapped build (.cargo/vendored.toml)
packaging/verify-offline-build.sh   # prove the vendored build needs no network
cargo xtask container-test   # build the RPM offline in a RHEL 9-compatible container, install it, run the quickstart (podman)
```

## Test

```sh
cargo xtask ci        # fmt, clippy, all tests, rustdoc, dependency-graph check
cargo test            # tests only
```

## Run

The [offline scenario editor](docs/quickstart.md#offline-map-editor) opens with the Mode A/C reference scenario. From a checkout, run `cargo run --locked -p iqsim-cli -- serve` and open the printed address. For [GPU rendering](docs/quickstart.md#gpu-rendering-in-the-editor), use `cargo run --release --locked -p iqsim-cli --features cuda -- serve` or the installed `sim-cuda serve`.

Choose **GPS** to load the example navigation file and optionally set up [live IQ and position reports](docs/quickstart.md#live-positions-on-the-map). **Editor settings** lets you change all `serve` options except the web port between runs. Command-line values set the initial configuration.

```sh
cargo install --path crates/iqsim-cli       # puts `sim` on PATH

sim lint examples/minimal.toml                # errors, warnings and the output budget
sim dry-run examples/reference_modeac.toml    # link visibility and SNR, fit splits, render cost, budget (no IQ)
sim run --offline examples/minimal.toml --out out/minimal
sim replay out/minimal/run/manifest.json    # re-render and verify bit-identical output
sim bundle out/minimal/run/manifest.json --out minimal-bundle   # the run with every input it permits
sim replay --bundle minimal-bundle          # replay from the bundle alone (e.g. on an air-gapped machine)
```

To pace the reference scenario on the wall clock, use a release build and a fresh output directory.

```sh
cargo run --release --locked -p iqsim-cli -- run --realtime examples/reference_modeac.toml --threads 8 --out out/reference
```

Choose `--offline` or `--realtime` explicitly. The flag overrides the scenario's `run_mode`. Optional `[render]` settings include `block = "1 ms"`, `latency_budget = "100 ms"` and `delivery_timeout = "50 ms"`. Omitting the latency budget allows 100 ms of buffering plus one block and filter lookahead. Check `run/telemetry.json` for per-block margins. An underrun exits with code 3 and a required delivery timeout with code 4. Neither produces a success manifest.
