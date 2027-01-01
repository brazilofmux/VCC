#!/bin/bash
# Where in a line the GIME decides that a row of the picture is over, by the
# lines per row in $FF98 at that moment: tests/guest/rowstep.asm. Sock Master's
# BOINK writes them in the blank part of a line and needs it right. The program
# writes $80 for 4 cycles, a cycle later on each line, and the lines wanted are
# those on which that moves the picture on by a row. The simulated 1986 and 1987,
# whose gates were read from the dies, step for the same writes; no real machine
# has run it. The line before the sweep steps as well. Rows of 20 bytes step by
# 16, so there some steps don't show.
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run --headless --frames 1 tests/guest/rowstep.asm >/dev/null
W="${TMPDIR:-/tmp}/coco-run/rowstep"
run() {  # cpu, GIME revision, tier, $FF99, bytes a row, fast
    local d="$W/$1-$2-$3-$4-$6"
    mkdir -p "$d"; cp "$W/rowstep.dsk" "$d/"; rm -f "$d/shot.bmp"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$1
GimeRevision=$2
[Memory]
RamSize=1
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/rowstep.dsk
INI
    env "$3" VCC_INI="$d/run.ini" VCC_SHOT_FILE="$d/shot.bmp" build/vcc-headless "$HOME/roms/coco3.rom" 1500 \
        $'LOADM"ROWSTEP"\n~~~~~~~~~~POKE12544,'"$4:POKE12545,$5:POKE12546,$6"$':EXEC\n~~' >/dev/null 2>&1 || true
}
TIERS=(X=1 VCC_NO_JIT=1 VCC_NO_BURST=1)
# $FF99, bytes a row, fast, the lines on a 1986 and on a 1987
MODES=("30 160 1 0,1,9,10,11,12 0,1,5,6,7,8"      # 640 wide, dots of 2
       "21 80 1 0,1,9,10,11,12 0,1,5,6,7,8"
       "4 20 1 0,1,8,10,11 0,1,4,6,7"             # dots of 4
       "26 128 1 0,1,17,18,19,20 0,1,5,6,7,8"     # 512 wide, dots of 2
       "0 16 1 0,1,16,17,18,19 0,1,4,5,6,7"       # dots of 4
       "1 16 1 0,1,15,16,17,18 0,2,3,4,5"         # dots of 8
       "30 160 0 0,1 0"                           # 0.89 MHz
       "26 128 0 0,2,3,4,5 0"
       "1 16 0 0,2,3,4 0")
for m in "${MODES[@]}"; do
    read -r vres pitch fast _ <<< "$m"
    for cpu in 0 1; do for rev in 0 1; do for tier in "${TIERS[@]}"; do run $cpu $rev $tier $vres $pitch $fast & done; done; done
    wait
done
for m in "${MODES[@]}"; do
    read -r vres _ fast want0 want1 <<< "$m"
    for cpu in 0 1; do for rev in 0 1; do for tier in "${TIERS[@]}"; do
        want=want$rev
        python3 - "$W/$cpu-$rev-$tier-$vres-$fast/shot.bmp" "${!want}" "cpu $cpu, GIME $rev, $tier, \$FF99=$vres, fast $fast" <<'PY'
import sys
d = open(sys.argv[1], "rb").read()[54:]
bar = [sum(d[(y*640 + x)*4] > 100 for x in range(640)) for y in range(0, 480, 2)]
up = [y for y in range(1, 240) if bar[y] > bar[y - 1]]
got = ",".join(str(y - up[0]) for y in up)
if got != sys.argv[2]:
    sys.exit(f"  FAIL: {sys.argv[3]}: steps on lines {got or 'none'}, want {sys.argv[2]}")
PY
    done; done; done
done
echo "  ok: both CPUs, 1986 and 1987, six modes, both speeds, all tiers"
echo "rowstep: PASS"
