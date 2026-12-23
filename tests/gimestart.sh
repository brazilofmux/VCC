#!/bin/bash
# GIME timer starts, stops, clock changes and interrupt flags: runs tests/guest/gimestrt.asm as a
# 1986 and a 1987 GIME, on both CPUs and every tier, and checks how many
# scanlines each kind of write to $FF94/$FF95 takes to the first and second
# interrupt, and that writing $FF90 does not bring back a flag already read.
# The line counts are Luc Dion's measurements of real chips (section 1 of
# github.com/Frozenbeefpie/gime-measurements), except G on the 1986, which
# follows from the gates of the die, as does the $FF90 case. H, a running
# timer, and M and N, changing $FF91 bit 5, follow from the measured rules.
set -euo pipefail
cd "$(dirname "$0")/.."
W="${TMPDIR:-/tmp}/gimestart"
run() {  # name revision cpu tier
    mkdir -p "$W/$1"
    env "$4" TMPDIR="$W/$1" COCO_CPU=$3 COCO_CPU_KEYS=GimeRevision=$2 tools/coco-run --headless --frames 3000 \
        tests/guest/gimestrt.asm 2>&1 | grep -E '^[A-N][0-9]' | tr '\n' ' ' > "$W/$1/got" || true
}
WANT0="A8/8 B8/8 C8/8 D7/8 E7/8 F8/8 G8/8 H11/8 I0/32 J32/32 K0/1 L1/999 M9/18 N1/0 "
WANT1="A7/7 B8/7 C8/7 D7/7 E7/7 F7/7 G4/7 H10/7 I0/32 J32/32 K32/999 L1/999 M9/18 N1/0 "
TIERS=("0 X=1" "0 VCC_NO_BURST=1" "1 X=1" "1 VCC_NO_JIT=1" "1 VCC_NO_BURST=1")
for rev in 0 1; do for i in "${!TIERS[@]}"; do
    read -r cpu tier <<< "${TIERS[$i]}"; run $rev$i $rev $cpu $tier &
done; done
wait
fail=0
for rev in 0 1; do
    want=WANT$rev
    for i in "${!TIERS[@]}"; do
        got="$(cat "$W/$rev$i/got")"
        [ "$got" = "${!want}" ] || { echo "  FAIL: $((1986+rev)) GIME, ${TIERS[$i]}: got $got"; echo "        want ${!want}"; fail=1; }
    done
done
[ $fail = 0 ] || exit 1
echo "  ok: timer starts, stops, clock changes and flags, 1986 and 1987 GIME (both CPUs, all tiers)"
echo "gimestart: PASS"
