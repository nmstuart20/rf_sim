#!/usr/bin/env bash
# Runs inside the builder image with `--network=none` (`cargo xtask container-test`):
# the source tree is mounted read-only at /src with vendor/, the target directory at
# /target. Checks the offline build, then packages from the vendored crates.
set -euo pipefail

cd /src
# 1. The documented offline-build check (empty CARGO_HOME, vendored sources, network
#    probe). The container already has no network, hence --isolation external.
bash packaging/verify-offline-build.sh --isolation external

# 2. The package, with the vendored source replacement for every cargo command the
#    xtask runs (an absolute path, so it holds from any directory).
export CARGO_HOME="$(mktemp -d)"
cat > "$CARGO_HOME/config.toml" <<CONFIG
[source.crates-io]
replace-with = "vendored-sources"

[source.vendored-sources]
directory = "/src/vendor"

[net]
offline = true
CONFIG
# git refuses a repository owned by another user (the host user, mapped); the xtask
# only reads the commit id and time from it.
git config --global --add safe.directory /src 2>/dev/null || true
cargo xtask package
