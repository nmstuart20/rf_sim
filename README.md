# RFSIM

A real-time, deterministic simulator that turns RF scenarios into IQ at simulated receivers and outputs streams to software consumers or SDRs.

## Test

```sh
cargo xtask ci        # fmt, clippy, all tests, rustdoc, dependency-graph check
cargo test            # tests only
```

## Run

```sh
cargo install --path crates/iqsim-cli       # puts `sim` on PATH

sim lint examples/minimal.toml
sim run --offline examples/minimal.toml --out out/minimal
sim replay out/minimal/run/manifest.json    # re-render and verify bit-identical output
```

IQ is written as SigMF under `out/minimal/consumer/`; the manifest and truth go under `out/minimal/run/`. Other scenarios are in `examples/`. Run `sim --help` for all options.
