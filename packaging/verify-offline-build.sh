#!/usr/bin/env bash
# Verifies that `sim` builds from the vendored crates with networking disabled
# (prompt 19, docs/install.md "Building from source").
#
#   packaging/verify-offline-build.sh [--isolation auto|unshare|sandbox-exec|external]
#                                     [--config FILE] [--keep]
#
# The build runs with an empty CARGO_HOME (no registry cache, no credentials, no
# global config), `--locked --offline`, the source replacement in FILE (default
# .cargo/vendored.toml) and unreachable proxies, inside a network-less sandbox:
#
#   unshare       Linux: a new user and network namespace (`unshare -rn`), so only a
#                 loopback interface exists.
#   sandbox-exec  macOS: a sandbox profile that denies all network access.
#   external      The caller already removed networking, e.g. `podman run
#                 --network=none` (used by `cargo xtask container-test`).
#   auto          (default) unshare if it works here, else sandbox-exec, else fail.
#
# Before building, a probe must fail to open a TCP connection to a public address
# inside the same sandbox; otherwise the check fails rather than pass unisolated.
# Afterwards the built binary must run `--version` and lint an example.
#
# Prerequisites: the pinned Rust toolchain (rust-toolchain.toml) already installed,
# a C and C++ compiler for the vendored libzmq (gcc, gcc-c++), and `vendor/` from
# `cargo xtask vendor`. Exit status 0 means the offline build passed.

set -euo pipefail

root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
isolation=auto
config="$root/.cargo/vendored.toml"
keep=0
while [ $# -gt 0 ]; do
    case "$1" in
        --isolation) isolation=${2:?--isolation needs a value}; shift 2 ;;
        --config) config=${2:?--config needs a file}; shift 2 ;;
        --keep) keep=1; shift ;;
        -h|--help) sed -n '2,26p' "$0"; exit 0 ;;
        *) echo "verify-offline-build: unknown argument $1" >&2; exit 2 ;;
    esac
done

die() { echo "verify-offline-build: error: $*" >&2; exit 1; }

[ -d "$root/vendor" ] || die "no $root/vendor: run \`cargo xtask vendor\` on a connected machine and copy vendor/ with the sources"
[ -f "$config" ] || die "no cargo config $config"
command -v cargo >/dev/null || die "cargo is not on PATH: install the pinned toolchain ($(grep channel "$root/rust-toolchain.toml"))"

case "$isolation" in
    auto)
        if command -v unshare >/dev/null && unshare -rn true 2>/dev/null; then
            isolation=unshare
        elif command -v sandbox-exec >/dev/null; then
            isolation=sandbox-exec
        else
            die "no way to disable networking here (unshare -rn failed, no sandbox-exec). Run inside a network-less container and pass --isolation external"
        fi ;;
    unshare|sandbox-exec|external) ;;
    *) die "unknown isolation $isolation" ;;
esac

isolated() {
    case "$isolation" in
        unshare) unshare -rn -- "$@" ;;
        sandbox-exec) sandbox-exec -p '(version 1)(allow default)(deny network*)' "$@" ;;
        external) "$@" ;;
    esac
}

work=$(mktemp -d "${TMPDIR:-/tmp}/iqsim-offline.XXXXXX")
cleanup() { if [ "$keep" = 1 ]; then echo "kept $work"; else rm -rf "$work"; fi; }
trap cleanup EXIT

# An empty CARGO_HOME: nothing cached can stand in for the vendored sources.
export CARGO_HOME="$work/cargo-home"
mkdir -p "$CARGO_HOME"
export CARGO_NET_OFFLINE=true
# Belt and braces: any HTTP(S) attempt goes to a closed local port.
export http_proxy=http://127.0.0.1:9 https_proxy=http://127.0.0.1:9
export HTTP_PROXY=$http_proxy HTTPS_PROXY=$https_proxy ALL_PROXY=$http_proxy
unset no_proxy NO_PROXY

# A sanity check, not the guarantee: unshare and sandbox-exec take networking away in
# the kernel; with --isolation external that is the caller's job (podman
# --network=none), and the probe only catches an obviously open network.
echo "== network probe ($isolation)"
bounded=()
if command -v timeout >/dev/null; then bounded=(timeout 5); fi
probe() {
    isolated ${bounded[@]+"${bounded[@]}"} bash -c "exec 3<>/dev/tcp/$1/$2" 2>&1
}
for target in "1.1.1.1 443" "8.8.8.8 53" "9.9.9.9 443"; do
    # shellcheck disable=SC2086
    if result=$(probe $target); then
        die "the sandbox can reach $target ($isolation); refusing to report an offline build"
    fi
    # bash without /dev/tcp support would fail every probe for the wrong reason.
    case "$result" in
        *"No such file"*|*"not supported"*|*"invalid"*)
            die "the network probe cannot run here (bash /dev/tcp unavailable: $result)" ;;
    esac
done
echo "network unreachable, as required"

echo "== cargo build --release --locked --offline -p iqsim-cli (CARGO_HOME empty, $config)"
cd "$root"
isolated cargo --config "$config" build --release --locked --offline -p iqsim-cli \
    --target-dir "$work/target"

sim="$work/target/release/sim"
[ -x "$sim" ] || die "no binary at $sim"
echo "== smoke test"
isolated "$sim" --version
isolated "$sim" lint "$root/examples/antennas.toml"
if command -v sha256sum >/dev/null; then sha256sum "$sim"; else shasum -a 256 "$sim"; fi
if [ "$isolation" = external ]; then
    how="network removed by the caller (external; probe passed)"
else
    how="network disabled by $isolation"
fi
echo "verify-offline-build: ok (vendored, --locked --offline, empty CARGO_HOME, $how)"
