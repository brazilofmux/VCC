#!/bin/bash
# The floppy controller's end-of-sector NMI must be taken before the next
# instruction, or a transfer loop stores a byte too many. NitrOS-9's floppy
# boot then overwrites its own return address. Runs tests/guest/fdcnmi.asm
# on both CPUs, with and without the JIT.
set -euo pipefail
cd "$(dirname "$0")/.."
for cpu in 0 1; do
    for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1; do
        got="$(env COCO_CPU=$cpu "$tier" tools/coco-run --headless --frames 2500 \
            tests/guest/fdcnmi.asm 2>&1 | grep -oE '^N *[0-9]+ +[0-9]+' || true)"
        [ "$(echo "$got" | tr -s ' ')" = "N256 256" ] || {
            echo "  FAIL: cpu $cpu $tier: '$got', want 'N256 256'"; exit 1; }
        echo "  ok: cpu $cpu $tier: 18 sectors of 256 bytes"
    done
done
echo "fdcnmi: PASS"
