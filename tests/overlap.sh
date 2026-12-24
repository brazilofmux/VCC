#!/bin/bash
# Code that rewrites its own next instruction reads the new one, whichever way
# in it was entered by, on both CPUs and in every execution tier. See
# tests/guest/overlap.asm. The 6309 block cache got this wrong: BASIC could read
# a wrong character where its program crossed a page.
set -euo pipefail
cd "$(dirname "$0")/.."
for cpu in 0 1; do
    for tier in X=1 VCC_NO_JIT=1 VCC_NO_TAKEN=1 VCC_NO_LINK=1 VCC_NO_LAZY=1 VCC_NO_FASTMEM=1; do
        got="$(env COCO_CPU=$cpu "$tier" tools/coco-run --headless --frames 2400 \
               tests/guest/overlap.asm 2>&1 | grep -E '^O *[0-9]' | sed 's/ *$//' || true)"
        [ "$got" = "O0" ] || { echo "  FAIL: cpu $cpu $tier: wrong reads: $got"; exit 1; }
    done
    echo "  ok: cpu $cpu, all tiers"
done
echo "overlap: PASS"
