#!/bin/bash
# Reads of GIME registers the chip does not drive give what was on the bus, as
# Luc Dion measured on both chips ($FF80 with PEEK and with LDA extended), on
# both CPUs and in every execution tier. See tests/guest/gimeread.asm.
set -euo pipefail
cd "$(dirname "$0")/.."
for cpu in 0 1; do
    for rev in "0 0" "1 27"; do     # GIME revision and what is left on the bus
        read -r gime left <<< "$rev"
        for tier in X=1 VCC_NO_JIT=1 VCC_NO_TAKEN=1 VCC_NO_LINK=1 VCC_NO_BURST=1 VCC_NO_FASTMEM=1; do
            got="$(env COCO_CPU=$cpu COCO_CPU_KEYS="GimeRevision=$gime" "$tier" tools/coco-run --headless --frames 2400 \
                   tests/guest/gimeread.asm 2>&1 | grep -E '^G[0-9]' | sed 's/ *$//' || true)"
            [ "$got" = "G0 0 0 0 0 0 0 0 $left" ] ||
                { echo "  FAIL: cpu $cpu GIME $gime $tier: wrong answers per case, bus: $got"; exit 1; }
        done
    done
    echo "  ok: cpu $cpu, 1986 and 1987, all tiers"
done
echo "gimeread: PASS"
