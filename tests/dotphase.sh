#!/bin/bash
# The CPU samples its interrupt pins once in a cycle, as Q falls. Where in the
# cycle the GIME's horizontal border interrupt comes depends on the width of the
# picture's dots, so in some modes SYNC wakes a cycle later: tests/guest/dotphase.asm.
#
# Clocks after a cycle starts, for dots of 1, 2, 4 and 8, on both chips (from the
# simulated dies; Q falls at 12 of 16 and 6 of 8):
#     0.89 MHz    8.5   10.5   14.5   22.5      cycles later: 0 0 1 1
#     1.79 MHz    0.5    2.5    6.5   14.5                    0 0 1 2
# Daniel Spears measured the step from 2 to 4 at 1.79 MHz on a real 1987
# (GRASTER2, github.com/coco-workshop/gime-data). The rest isn't measured.
# A border change shows 2 dots further left for each dot of width. So against the
# band of width 2: +2, 0, 16 - 4, 16 - 12 dots, and +2, 0, 8 - 4, 16 - 12.
# Takes the program to run, build/vcc-headless if none is given.
set -euo pipefail
cd "$(dirname "$0")/.."
COCO_CPU=0 tools/coco-run --headless --frames 1 tests/guest/dotphase.asm >/dev/null
W="${TMPDIR:-/tmp}/coco-run/dotphase"; BIN="${1:-build/vcc-headless}"
run() {  # cpu, GIME revision, tier, $FF99, fast
    local d="$W/$1-$2-$3-$4-$5"; mkdir -p "$d"; cp "$W/dotphase.dsk" "$d/"; rm -f "$d/shot.bmp"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$1
GimeRevision=$2
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/dotphase.dsk
INI
    env "$3" VCC_INI="$d/run.ini" VCC_SHOT_FILE="$d/shot.bmp" "$BIN" "$HOME/roms/coco3.rom" 1500 \
        $'LOADM"DOTPHASE"\n~~~~~~~~'"POKE12291,$4:POKE12292,$5:EXEC"$'\n' >/dev/null 2>&1
}
for cpu in 0 1; do for rev in 0 1; do for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1; do
    for vres in 16 8 0 1; do for fast in 0 1; do run $cpu $rev $tier $vres $fast & done; done
    wait
done; done; done
python3 - "$W" <<'PY'
import os, sys
def band(path):
    d = open(path, 'rb').read()[54:]
    found = {}
    for y in range(4, 40):              # the border above the picture
        r = [d[(y*640+x)*4:(y*640+x)*4+3] for x in range(640)]
        t = tuple(x for x in range(1, 640) if r[x] != r[x-1])
        found[t] = found.get(t, 0) + 1
    return max(found, key=found.get)
bad = 0
for cpu in 0, 1:
    for rev in 0, 1:
        for tier in "X=1", "VCC_NO_JIT=1", "VCC_NO_BURST=1":
            for fast, want in (0, (2, 0, 12, 4)), (1, (2, 0, 4, 4)):
                at = [band(f"{sys.argv[1]}/{cpu}-{rev}-{tier}-{v}-{fast}/shot.bmp") for v in (16, 8, 0, 1)]
                got = tuple(t[0] - at[1][0] if len(t) == 2 else None for t in at) if len(at[1]) == 2 else at
                if os.environ.get("VERBOSE"): print(cpu, rev, tier, fast, at, got)
                if got != want:
                    bad = 1
                    print(f"  FAIL: cpu {cpu}, GIME {rev}, {tier}, {'1.79' if fast else '0.89'} MHz: {got}, want {want}")
sys.exit(bad)
PY
echo "  ok: both CPUs, 1986 and 1987, both speeds, all tiers"
echo "dotphase: PASS"
