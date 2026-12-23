#!/bin/bash
# CPU speed changes: runs tests/guest/speedchg.asm, on both CPUs and every
# tier, and checks
#  1. how many 2 cycle NOPs fit between a write to $FFD8 or $FFD9 and the
#     interrupt at the next right edge, over 100 lines. A line is 57 slow or
#     114 fast cycles. From one edge to the next, 7 of the slow cycles go by
#     before the two STAs (5 each), the ANDCC (3) and the LBSR (9), so:
#        A slow       (57 - 7 - 22) / 2                         = 14
#        B to fast    ((57 - 7 - 5) * 2 - 17) / 2               = 36.5
#        C fast       (114 - 7 - 22) / 2                        = 42.5
#        D to slow    (57 - (7 + 5) / 2 - 17) / 2               = 17
#        E and back   (57 - 7 - 5 - 5 / 2 - 12) / 2             = 15.25
#  2. border colors written around both changes: red for 5 slow and 5 fast
#     cycles (120 pixels), blue for 5 fast (40), red for 5 fast and 5 slow
#     (120). Borders are painted 16 pixels at a time.
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run tests/guest/speedchg.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/speedchg"
run() {  # name cpu tier
    mkdir -p "$W/$1"; cp "$W/speedchg.dsk" "$W/$1/"; rm -f "$W/$1"/{screen.txt,shot.bmp}
    cat > "$W/$1/run.ini" <<INI
[CPU]
CpuType=$2
[Memory]
RamSize=2
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$W/$1/speedchg.dsk
INI
    env "$3" VCC_INI="$W/$1/run.ini" VCC_SHOT_TEXT="$W/$1/screen.txt" build/vcc-headless \
        "$HOME/roms/coco3.rom" 2000 $'LOADM"SPEEDCHG"\n~~~~~~~~~~EXEC\n' >/dev/null 2>&1 || true
    env "$3" VCC_INI="$W/$1/run.ini" VCC_SHOT_FILE="$W/$1/shot.bmp" build/vcc-headless \
        "$HOME/roms/coco3.rom" 1500 $'LOADM"SPEEDCHG"\n~~~~~~~~~~EXEC12291\n' >/dev/null 2>&1 || true
}
TIERS=(X=1 VCC_NO_JIT=1 VCC_NO_LINK=1 VCC_NO_FASTMEM=1 VCC_NO_TAKEN=1 VCC_NO_BURST=1)
for cpu in 0 1; do for tier in "${TIERS[@]}"; do run "$cpu$tier" $cpu "$tier" & done; done
wait
WANT="A14/14 B36/37 C42/43 D17/17 E15/16"
for cpu in 0 1; do
    for tier in "${TIERS[@]}"; do
        python3 - "$W/$cpu$tier" "cpu $cpu, $tier" "$WANT" <<'PY'
import re, sys
where, name, want = sys.argv[1:]
text = open(where + '/screen.txt', encoding='utf-8').read()
got = {m[0]: (int(m[1]), int(m[2])) for m in re.findall(r'^ *([A-E]) *(\d+) */ *(\d+)', text, re.M)}
for w in want.split():
    lo, hi = map(int, w[1:].split('/'))
    g = got.get(w[0])
    if not g or not lo <= g[0] <= g[1] <= hi:
        sys.exit(f"  FAIL: {name}: case {w[0]} fits {g} NOPs, want {lo} to {hi}")
d = open(where + '/shot.bmp', 'rb').read()[54:]
for y in range(4, 48, 2):                       # visible top border
    r = [d[(y*640+x)*4:(y*640+x)*4+3] for x in range(640)]
    t = [x for x in range(1, 640) if r[x] != r[x-1]]
    # The first change may be left of the visible area.
    bands = [b - a for a, b in zip(t, t[1:])][-2:]
    if len(bands) != 2 or not 32 <= bands[0] <= 48 or not 112 <= bands[1] <= 128:
        sys.exit(f"  FAIL: {name}: row {y} bands {bands}, want 40 and 120")
PY
    done
    echo "  ok: cpu $cpu, all tiers"
done
echo "speedchg: PASS"
