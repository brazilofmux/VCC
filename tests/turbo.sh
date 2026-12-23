#!/bin/bash
# GIME-X turbo: runs tests/guest/turbo.asm on both CPUs and every tier, and
# checks how many 2 cycle NOPs fit in the rest of a line after changing to or
# from it. Turbo is 3 times the slow speed here (3.2 on a GIME-X), 171 cycles
# a line; see speedchg.sh for the overheads. With the GIME-X off the same
# program must run at plain fast.
#    A to turbo   ((57 - 7 - 5) * 3 - 17) / 2          = 59
#    B turbo      (171 - 7 - 22) / 2                   = 71
#    C to slow    (57 - (7 + 5) / 3 - 17) / 2          = 18
#    D to fast    (114 - (7 + 5) * 2 / 3 - 17) / 2     = 44.5
#    E from fast  ((114 - 7 - 5) * 3 / 2 - 17) / 2     = 68
set -euo pipefail
cd "$(dirname "$0")/.."
W="${TMPDIR:-/tmp}/turbo"
run() {  # name gimex cpu tier
    mkdir -p "$W/$1"
    env "$4" TMPDIR="$W/$1" COCO_CPU=$3 COCO_CPU_KEYS=GimeX=$2 tools/coco-run --headless --frames 2000 \
        tests/guest/turbo.asm > "$W/$1/out" 2>&1 || true
}
WANT1="A58/59 B71/71 C18/18 D44/45 E68/68"
WANT0="A36/37 B42/43 C17/17 D42/43 E42/43"
TIERS=(X=1 VCC_NO_JIT=1 VCC_NO_LINK=1 VCC_NO_BURST=1)
for x in 0 1; do for cpu in 0 1; do for tier in "${TIERS[@]}"; do run "$x$cpu$tier" $x $cpu "$tier" & done; done; wait; done
for x in 0 1; do
    want=WANT$x
    for cpu in 0 1; do for tier in "${TIERS[@]}"; do
        python3 - "$W/$x$cpu$tier/out" "GIME-X $x, cpu $cpu, $tier" "${!want}" <<'PY'
import re, sys
where, name, want = sys.argv[1:]
got = {m[0]: (int(m[1]), int(m[2])) for m in re.findall(r'^ *([A-E]) *(\d+) */ *(\d+)', open(where, encoding='utf-8').read(), re.M)}
for w in want.split():
    lo, hi = map(int, w[1:].split('/'))
    g = got.get(w[0])
    if not g or not lo <= g[0] <= g[1] <= hi:
        sys.exit(f"  FAIL: {name}: case {w[0]} fits {g} NOPs, want {lo} to {hi}")
PY
    done; done
    echo "  ok: GIME-X $([ $x = 1 ] && echo on || echo off), both CPUs, all tiers"
done
echo "turbo: PASS"
