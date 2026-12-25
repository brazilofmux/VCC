#!/bin/bash
# Which dot of a line a colour shows from, tests/guest/dots.asm, for the border's
# register and a palette register at both speeds, with dots of the picture that
# are 1, 2, 4 and 8 of 640 wide. The wider they are, the further left, since the
# chip delays horizontal sync by two of them. A palette register is looked up as
# a dot begins. The places are those of the chip read from the 1986
# die, simulated (github.com/brazilofmux/gime-die); the 1987's border is alike.
# Takes the program to run, build/vcc-headless if none is given.
set -euo pipefail
cd "$(dirname "$0")/.."
VCC=${1:-build/vcc-headless}
tools/coco-run --headless --frames 1 tests/guest/dots.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/dots"
run() {  # cpu env $FF98 $FF99 register speed place step width
    local d="$W/$1-$2-$3-$4-$5-$6"; mkdir -p "$d"; cp "$W/dots.dsk" "$d/"; rm -f "$d/shot.bmp"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$1
[Memory]
RamSize=1
[Video]
MonitorType=1
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/dots.dsk
INI
    env "$2" VCC_INI="$d/run.ini" VCC_SHOT_FILE="$d/shot.bmp" "$VCC" "$HOME/roms/coco3.rom" 2100 \
        $'LOADM"DOTS"\n~~~~~~~~~~POKE12544,'"$3:POKE12545,$4:POKE12546,$5:POKE12547,$6"$':EXEC\n~~' >"$d/out" 2>&1 || true
    python3 - "$d/shot.bmp" "$@" <<'PY'
import sys
d = open(sys.argv[1], "rb").read()[54:]
reg, place, step, width = int(sys.argv[6]), *(int(x) for x in sys.argv[8:11])
name = "cpu %s, %s, $FF98=%s, $FF99=%s, register %s, speed %s" % tuple(sys.argv[2:8])
seen = 0
for y in (range(4, 44, 2) if reg == 154 else range(100, 300, 2)):
    row = [d[(y * 640 + x) * 4:][:3] for x in range(640)]
    if row != [d[((y + 1) * 640 + x) * 4:][:3] for x in range(640)]:
        sys.exit(f"  FAIL: {name}: rows {y} and {y + 1} differ")
    at = [x for x in range(72, 568) if row[x] != row[x - 1]]
    if any(x % step != place for x in at) or any(b - a != width for a, b in zip(at, at[1:])):
        sys.exit(f"  FAIL: {name}: row {y} changes at {at[:6]}, want {place} more than multiples of {step}, {width} apart")
    seen += len(at)
if seen < 40: sys.exit(f"  FAIL: {name}: only {seen} changes")
PY
}
export -f run; export W VCC
{
    for cpu in "0 X=1" "0 VCC_NO_BURST=1" "1 X=1" "1 VCC_NO_JIT=1"; do
        echo "$cpu 128 21 154 216 13 16 64"; echo "$cpu 128 21 154 217 1 8 32"
        echo "$cpu 128 21 176 216 14 16 64"; echo "$cpu 128 21 176 217 2 8 32"
        echo "$cpu 128 0 176 216 12 16 64"; echo "$cpu 128 0 176 217 0 8 32"
        echo "$cpu 128 0 154 216 9 16 64"; echo "$cpu 128 0 154 217 5 8 32"
        echo "$cpu 128 5 154 216 1 16 64"; echo "$cpu 128 5 154 217 5 8 32"
        echo "$cpu 128 5 176 216 8 16 64"; echo "$cpu 128 5 176 217 0 8 32"
        echo "$cpu 128 20 154 216 15 16 64"; echo "$cpu 128 20 154 217 3 8 32"
        echo "$cpu 128 20 176 216 0 16 64"; echo "$cpu 128 20 176 217 4 8 32"
    done
} | xargs -P 8 -L 1 bash -c 'run "$@"' run || exit 1
echo "  ok: border and palette, both speeds, dots of 1, 2, 4 and 8, both CPUs"
echo "dots: PASS"
