#!/bin/bash
# GIME timer regression: runs tests/guest/gimetmr.asm (a DECB machine-code
# probe that polls the timer latch with interrupts masked) and checks
#  1. upstream VCC's timer semantics, against the line-period arithmetic:
#     the counter loads the value plus two; MSB write restarts; LSB-only
#     write changes the period WITHOUT restarting; value 0 stops it until
#     the next write of another value, LSB-only included (measured on real
#     chips; upstream waits for the MSB). tests/gimestart.sh has the starts
#  2. the JIT is exact: default (JIT + bursts) produces the SAME counts
#     as the interpreter with the same slicing
#  3. bursts agree with per-line slicing to within the dispatch budget
#     slack: a block may start up to kBudgetSlack (48) cycles past its
#     slice budget, i.e. <=3 polls, so where slice boundaries fall can move
#     which poll first sees a fire by that much - but never the totals.
# Counts are poll passes of 18 cycles, and a scanline is 57, so a timer
# value of N is (N+2)*57/18 passes.
set -euo pipefail
cd "$(dirname "$0")/.."
ok()  { echo "  ok: $1"; }
bad() { echo "  FAIL: $1"; exit 1; }

probe() {  # env... -> "A..|B..|C..|"
    env "$@" tools/coco-run --headless --frames 2500 tests/guest/gimetmr.asm 2>&1 \
        | grep -E "^A[0-9]|^B[0-9]|^C[0-9]" | tr '\n' '|'
}
REF="$(probe VCC_NO_JIT=1 VCC_NO_BURST=1)"
INT="$(probe VCC_NO_JIT=1)"
DEF="$(probe X=1)"
echo "  interpreter, per-line:  $REF"
echo "  interpreter, bursts:    $INT"
echo "  JIT, bursts (default):  $DEF"
[ -n "$REF" ] || bad "probe produced no output"

# Pull the numbers out of the reference run: A a1..a4 | B b1..b3 | C z c1 c2
read -r a1 a2 a3 a4 b1 b2 b3 z c1 c2 <<<"$(echo "$REF" | tr -c '0-9\n' ' ')"
near() { [ "$1" -ge $(($2-6)) ] && [ "$1" -le $(($2+6)) ]; }   # +-6 passes
# The first is one line shorter if a line ends between the two writes.
near "$a1" 1903 || bad "A: first 600-line period ($a1, want 1901 or 1904)"
for v in $a2 $a3 $a4; do near "$v" 1906 || bad "A: 600-line restart period ($v, want ~1906)"; done
ok "MSB write restarts: 602-line period"
near "$b1" 1902 || bad "B: LSB-only write restarted the timer ($b1, want ~1902)"
near "$b2" 2435 && near "$b3" 2435 || bad "B: new 767-line period ($b2 $b3, want ~2435)"
ok "LSB-only write: no restart, new period from the next reload"
[ "$z" = 0 ]  || bad "C: timer fired while its value was zero"
near "$c1" 208 || bad "C: first period after an LSB-only start ($c1, want ~208)"
near "$c2" 209 || bad "C: 64-line period after it ($c2, want ~209)"
ok "zero stops the timer, an LSB-only write starts it again"

[ "$DEF" = "$INT" ] || bad "JIT disagrees with the interpreter under the same slicing"
ok "JIT identical to interpreter"

nums() { echo "$1" | tr -c '0-9\n' ' '; }
read -r -a R <<<"$(nums "$REF")"; read -r -a B <<<"$(nums "$INT")"
[ "${#R[@]}" = "${#B[@]}" ] || bad "burst and per-line runs differ in shape"
sumr=0; sumb=0
for i in "${!R[@]}"; do
    d=$(( R[i] - B[i] )); [ $d -lt 0 ] && d=$(( -d ))
    [ $d -le 3 ] || bad "bursts moved interval $i by $d polls (slack bound is 3)"
    sumr=$(( sumr + R[i] )); sumb=$(( sumb + B[i] ))
done
d=$(( sumr - sumb )); [ $d -lt 0 ] && d=$(( -d ))
[ $d -le 3 ] || bad "bursts changed total elapsed time ($sumr vs $sumb polls)"
ok "bursts within budget slack of per-line slicing (totals $sumb vs $sumr)"
echo "gimetimer: PASS"
