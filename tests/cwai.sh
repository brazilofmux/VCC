#!/bin/bash
# CWAI regression: runs tests/guest/cwaitst.asm on both CPUs and every
# execution tier. CWAI must stack the entire state before waiting (FIRQ
# included), and only an unmasked interrupt may end it.
set -euo pipefail
cd "$(dirname "$0")/.."
for cpu in 0 1; do
    [ $cpu = 0 ] && name=6809 || name=6309
    want='F3 0 0 1|W12 1 1 1|I12 1 1 1|M12 1 1 1|'
    [ $cpu = 0 ] || want="${want}N14 1 1 1|"
    for tier in X=1 VCC_NO_JIT=1 VCC_NO_TAKEN=1 VCC_NO_LINK=1 VCC_NO_BURST=1 VCC_NO_FASTMEM=1; do
        got="$(env COCO_CPU=$cpu "$tier" tools/coco-run --headless --frames 2000 \
               tests/guest/cwaitst.asm 2>&1 | grep -E '^[FWIMN][0-9]' | sed 's/ *$//' | tr '\n' '|' || true)"
        [ "$got" = "$want" ] || { echo "  FAIL: $name $tier: got $got want $want"; exit 1; }
    done
    echo "  ok: $name, all tiers: $want"
done
# With an interrupt already pending neither SYNC nor CWAI may sleep.
want='S1|C1|P1|'
for cpu in 0 1; do
    for tier in X=1 VCC_NO_JIT=1 VCC_NO_TAKEN=1 VCC_NO_LINK=1 VCC_NO_BURST=1 VCC_NO_FASTMEM=1; do
        got="$(env COCO_CPU=$cpu "$tier" tools/coco-run --headless --frames 2000 \
               tests/guest/synctst.asm 2>&1 | grep -E '^[SCP][0-9]' | sed 's/ *$//' | tr '\n' '|' || true)"
        [ "$got" = "$want" ] || { echo "  FAIL: cpu $cpu $tier: got $got want $want"; exit 1; }
    done
    echo "  ok: cpu $cpu, all tiers: $want"
done
# One handler entry per interrupt.
for cpu in 0 1; do
    for tier in X=1 VCC_NO_JIT=1 VCC_NO_TAKEN=1 VCC_NO_LINK=1 VCC_NO_BURST=1 VCC_NO_FASTMEM=1; do
        got="$(env COCO_CPU=$cpu "$tier" tools/coco-run --headless --frames 2400 \
               tests/guest/oneint.asm 2>&1 | grep -E '^ *[0-9]+ *$' | tr -d ' ' || true)"
        [ -n "$got" ] && [ "$got" -ge 67 ] && [ "$got" -le 69 ] ||
            { echo "  FAIL: cpu $cpu $tier: handler entered '$got' times, want 68"; exit 1; }
    done
    echo "  ok: cpu $cpu, all tiers: one entry per interrupt"
done
echo "cwai: PASS"
