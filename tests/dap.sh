#!/bin/bash
# The debug server for Visual Studio Code: the example program of
# docs/debugging/Example.md, assembled as it says there, and a session with it
# as the editor would have one (tests/host/dap.py). With vcc-sdl too if it is
# there, without a real window.
set -euo pipefail
cd "$(dirname "$0")/.."
BIN="${1:-build/vcc-headless}"
W="${TMPDIR:-/tmp}/coco-run/dap"; mkdir -p "$W"
awk '/^```asm/ { on = 1; next } /^```/ { on = 0 } on' docs/debugging/Example.md > "$W/main.asm"
podman run --rm --user 0:0 -v "$W":/work localhost/cmoc:latest sh -c \
    'cd /work && lwasm --output=main.bin --list=main.lst --6809 --format=decb main.asm' >/dev/null
fail=0
pids=()
for bin in "$BIN" build/vcc-sdl; do
    [ -x "$bin" ] || continue
    for cpu in 0 1; do timeout 60 python3 tests/host/dap.py "$bin" "$W" $cpu & pids+=($!); done
done
for p in "${pids[@]}"; do wait "$p" || fail=1; done
[ $fail = 0 ] || exit 1
echo "dap: PASS"
