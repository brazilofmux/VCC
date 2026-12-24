#!/bin/bash
# Changes of the picture height and the frame rate at random moments must count
# from the line they are made on, however many lines are run at a time. See
# tests/guest/edgeplan.asm. 6809 only: compiled 6309 blocks can run past an
# edge, and their answer depends on where the blocks end.
set -euo pipefail
cd "$(dirname "$0")/.."
for tier in X=1 VCC_NO_BURST=1; do
    got="$(env COCO_CPU=0 "$tier" tools/coco-run --headless --frames 9000 \
           tests/guest/edgeplan.asm 2>&1 | grep -oE '^E[0-9]+' || true)"
    [ "$got" = "E42135" ] || { echo "  FAIL: $tier: got '$got', wanted E42135"; exit 1; }
    echo "  ok: $tier"
done
echo "edgeplan: PASS"
