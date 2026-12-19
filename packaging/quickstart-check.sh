#!/usr/bin/env bash
# Runs docs/quickstart.md as a script and fails on the first step that does not
# behave as documented (prompt 19). Installed as
# /usr/share/iqsim/quickstart/quickstart-check.sh; `cargo xtask container-test` runs
# it on a fresh RHEL 9-compatible container after installing the RPM, and the CLI
# test suite runs it against the development binary.
#
#   quickstart-check.sh            # uses `sim` from PATH and its ../share/iqsim
#
# Environment:
#   SIM                    the sim binary (default: sim on PATH)
#   IQSIM_SHARE            directory holding examples/ and library/ (default:
#                          <sim's directory>/../share/iqsim)
#   IQSIM_QS_PORTS         three loopback TCP ports, "strict push preview", for the
#                          strict sink, the bridge and the preview (default
#                          "5555 5600 5601", the example's own)
#   IQSIM_GNURADIO_PYTHON  a Python with GNU Radio 3.10 (default: python3 if it can
#                          import gnuradio); without one, step 6 uses the reference
#                          consumer `sim receive framed` instead of GNU Radio
#   IQSIM_QS_KEEP=1        keep the work directory

set -euo pipefail

sim=${SIM:-sim}
command -v "$sim" >/dev/null || { echo "quickstart: no sim binary ($sim)" >&2; exit 1; }
sim_path=$(command -v "$sim")
share=${IQSIM_SHARE:-$(cd "$(dirname "$sim_path")/../share/iqsim" 2>/dev/null && pwd || true)}
[ -n "$share" ] && [ -f "$share/examples/gnuradio.toml" ] || {
    echo "quickstart: no examples under IQSIM_SHARE=${share:-<unset>}" >&2; exit 1; }
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
rx_script=""
for candidate in "$share/gnuradio/iqsim_rx.py" "$here/gnuradio/iqsim_rx.py"; do
    [ -f "$candidate" ] && { rx_script=$candidate; break; }
done
read -r strict_port push_port preview_port <<< "${IQSIM_QS_PORTS:-5555 5600 5601}"
[ -n "$preview_port" ] || fail "IQSIM_QS_PORTS needs three ports"

work=$(mktemp -d "${TMPDIR:-/tmp}/iqsim-quickstart.XXXXXX")
pids=()
cleanup() {
    for p in ${pids[@]+"${pids[@]}"}; do kill "$p" 2>/dev/null || true; done
    if [ "${IQSIM_QS_KEEP:-0}" = 1 ]; then echo "kept $work"; else rm -rf "$work"; fi
}
trap cleanup EXIT
step() { printf '\n== %s\n' "$*"; }
fail() { echo "quickstart: step failed: $*" >&2; exit 1; }

step "0. version"
"$sim" --version

step "1. a first scenario from a template"
"$sim" new --list
"$sim" new --template terminal_area "$work/first"
scenario="$work/first/scenario.toml"

step "2. first lint"
"$sim" lint "$scenario"

step "3. first dry run"
"$sim" dry-run "$scenario" > "$work/dry-run.txt"
grep -q "^Links" "$work/dry-run.txt" || fail "dry run has no link table"
grep -q "0 errors" "$work/dry-run.txt" || fail "dry run reports errors"
"$sim" dry-run --json "$scenario" > "$work/dry-run.json"
grep -q '"schema": *"iqsim-dry-run/1"' "$work/dry-run.json" || fail "dry-run --json schema"

step "4. first offline run and verified replay"
"$sim" run --offline "$scenario" --out "$work/run1" --threads 4
manifest="$work/run1/run/manifest.json"
[ -f "$manifest" ] || fail "no manifest"
"$sim" replay "$manifest" --threads 4

step "5. a replay bundle for another machine"
"$sim" bundle "$manifest" --out "$work/bundle"
# The bundle alone is enough: hide the original scenario while replaying from it.
mv "$work/first" "$work/first.hidden"
"$sim" replay --bundle "$work/bundle" --threads 4
mv "$work/first.hidden" "$work/first"

step "6. a strict real-time stream into GNU Radio (or the reference consumer)"
stream="$work/gnuradio.toml"
sed -e 's/duration = "10 s"/duration = "2 s"/' \
    -e "s#tcp://127.0.0.1:5555#tcp://127.0.0.1:$strict_port#" \
    -e "s#tcp://127.0.0.1:5601#tcp://127.0.0.1:$preview_port#" \
    "$share/examples/gnuradio.toml" > "$stream"
"$sim" lint --realtime "$stream"
py=${IQSIM_GNURADIO_PYTHON:-}
if [ -z "$py" ] && command -v python3 >/dev/null && python3 -c 'import gnuradio.zeromq' 2>/dev/null; then
    py=python3
fi
if [ -n "$py" ] && [ -n "$rx_script" ]; then
    echo "GNU Radio: $py"
    "$sim" bridge gnuradio "tcp://127.0.0.1:$strict_port" --consumer gnuradio \
        --push "tcp://127.0.0.1:$push_port" --tags --timeout 60 > "$work/consumer.txt" 2>&1 &
    pids+=($!); consumer=$!
    "$py" "$rx_script" strict "tcp://127.0.0.1:$push_port" --idle 3 > "$work/gr-strict.txt" 2>&1 &
    pids+=($!); flowgraph=$!
    step "7. optional raw preview with a ZMQ SUB Source (best effort)"
    "$py" "$rx_script" preview "tcp://127.0.0.1:$preview_port" --idle 3 --rate 2e6 \
        > "$work/gr-preview.txt" 2>&1 &
    pids+=($!); preview=$!
else
    echo "GNU Radio not found: the reference consumer stands in for the flowgraph"
    "$sim" receive framed "tcp://127.0.0.1:$strict_port" --consumer gnuradio \
        --out "$work/iq" --timeout 60 > "$work/consumer.txt" 2>&1 &
    pids+=($!); consumer=$!
    flowgraph="" preview=""
fi
"$sim" run --realtime "$stream" --out "$work/stream" > "$work/stream.txt" \
    || { cat "$work/stream.txt" "$work/consumer.txt"; fail "real-time run"; }
wait "$consumer" || { cat "$work/consumer.txt"; fail "consumer"; }
cat "$work/consumer.txt"
grep -q "end of stream confirmed" "$work/consumer.txt" || fail "the end of stream was not confirmed"
# The consumer's hash is the one the manifest records for the strict stream.
sha=$(sed -n 's/^rx.ch0: .* sha256 \([0-9a-f]*\).*/\1/p' "$work/consumer.txt" | head -1)
[ -n "$sha" ] && grep -q "$sha" "$work/stream/run/manifest.json" || fail "consumer hash not in the manifest"
if [ -n "$flowgraph" ]; then
    wait "$flowgraph" || { cat "$work/gr-strict.txt"; fail "GNU Radio strict flowgraph"; }
    cat "$work/gr-strict.txt"
    grep -q '"samples": 4000000' "$work/gr-strict.txt" || fail "GNU Radio did not get every sample"
    grep -q "rx_time" "$work/gr-strict.txt" || fail "no rx_time tag"
    # Best effort: the preview may drop samples, but it must run and see some.
    wait "$preview" || { cat "$work/gr-preview.txt"; fail "GNU Radio preview flowgraph"; }
    tail -2 "$work/gr-preview.txt"
    grep -Eq '"samples": [1-9][0-9]*' "$work/gr-preview.txt" || fail "the preview received no samples"
fi
"$sim" replay "$work/stream/run/manifest.json"

printf '\nquickstart: ok\n'
