#!/bin/bash
# Reads of GIME registers the chip does not drive give what was on the bus, on
# both CPUs and in every execution tier. See tests/guest/gimeread.asm.
set -euo pipefail
cd "$(dirname "$0")/.."
for cpu in 0 1; do
    for tier in X=1 VCC_NO_JIT=1 VCC_NO_TAKEN=1 VCC_NO_LINK=1 VCC_NO_BURST=1 VCC_NO_FASTMEM=1; do
        got="$(env COCO_CPU=$cpu "$tier" tools/coco-run --headless --frames 2400 \
               tests/guest/gimeread.asm 2>&1 | grep -E '^G[0-9]' | sed 's/ *$//' || true)"
        [ "$got" = "G0 0 0 0 0 0 0 0" ] ||
            { echo "  FAIL: cpu $cpu $tier: wrong answers per case: $got"; exit 1; }
    done
    echo "  ok: cpu $cpu, all tiers"
done
echo "gimeread: PASS"
