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

To pace the reference scenario on the wall clock, use a release build and a fresh output directory.

```sh
cargo run --release --locked -p iqsim-cli -- run --realtime examples/reference_modeac.toml --threads 8 --out out/reference
```

Choose `--offline` or `--realtime` explicitly. The flag overrides the scenario's `run_mode`. Optional `[render]` settings include `block = "1 ms"`, `latency_budget = "100 ms"` and `delivery_timeout = "50 ms"`. Omitting the latency budget allows 100 ms of buffering plus one block and filter lookahead. Check `run/telemetry.json` for per-block margins. An underrun exits with code 3 and a required delivery timeout with code 4. Neither produces a success manifest.
