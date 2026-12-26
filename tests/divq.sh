#!/bin/bash
# DIVQ's flags and result in its four addressing modes, tests/guest/divq.asm.
# Wanted is what "The 6309 Book" says: V set on overflow, C set if the quotient is
# odd; and, as in the rest of VCC, that a quotient of 17 bits is stored and one
# beyond that leaves Q alone. N and Z after an overflow are VCC's choice: the
# book doesn't tell. Not checked on a real chip.
# Each case prints CC's N Z V C, then Q; a mode that differs from the first adds its own.
set -euo pipefail
cd "$(dirname "$0")/.."
want="0100034567+/0B00018001+/0800008000+/0A00008000+/0A0000C350+/0A00013CB0+/0800008000+/0B00007FFF+/0100007FFF+/0A00008000+/0B0000FFFF+/0200020000+/0A00000000+/02FFFDFFFE+/0280000000+/0280000000+/0400050000+/0000010002+/08FFFFFFFE+/080001FFFE+/0400000000+/0000020002+/0100000003+/0B0000FFFF+/0B0000FFFF+/"
for tier in X=1 VCC_NO_JIT=1 VCC_NO_TAKEN=1 VCC_NO_LINK=1 VCC_NO_BURST=1 VCC_NO_FASTMEM=1; do
    got="$(env COCO_CPU=1 "$tier" tools/coco-run --headless --frames 2000 \
           tests/guest/divq.asm 2>&1 | grep -E '^[0-9A-F/+]{8,32} *$' | tr -d ' \n' || true)"
    [ "$got" = "$want" ] || { echo "  FAIL: $tier"; diff <(tr '/' '\n' <<<"$want") <(tr '/' '\n' <<<"$got") || true; exit 1; }
done
echo "divq: PASS"
