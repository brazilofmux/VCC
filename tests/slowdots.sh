#!/bin/bash
# Two-colour graphics with 128 and 160 bytes a row, tests/guest/slowdots.asm:
# more pixels than the GIME can show. It draws bit 7 of every second byte, 8
# pixels wide (the dot rate gates of the 1986 die, and Daniel Spears' photo of
# a 1987, GNARROW2 step 8 in github.com/coco-workshop/gime-data). Drawing them
# all ran past the end of the screen.
# Takes the program to run, build/vcc-headless if none is given.
set -euo pipefail
cd "$(dirname "$0")/.."
VCC=${1:-build/vcc-headless}
tools/coco-run --headless --frames 1 tests/guest/slowdots.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/slowdots"
for mode in 120 124; do
    d="$W/$mode"; mkdir -p "$d"; cp "$W/slowdots.dsk" "$d/"; rm -f "$d/shot.bmp"
    cat > "$d/run.ini" <<INI
[Memory]
RamSize=1
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/slowdots.dsk
INI
    VCC_INI="$d/run.ini" VCC_SHOT_FILE="$d/shot.bmp" "$VCC" "$HOME/roms/coco3.rom" 1200 \
        $'LOADM"SLOWDOTS"\n~~~~~~~~~~POKE12544,'"$mode"$':EXEC\n~~' >"$d/out" 2>&1 ||
        { echo "  FAIL: \$FF99=$mode: the emulator stopped"; exit 1; }
python3 - "$d/shot.bmp" $mode <<'PY'
import sys
d = open(sys.argv[1], "rb").read()[54:]
mode = int(sys.argv[2])
left, right = (64, 576) if mode == 120 else (0, 640)
for y in range(480):
    row = d[y*2560:y*2560 + 2560]
    picture = 8*2 <= y < 233*2        # 225 lines
    for x in range(640):
        b, g, r = row[x*4:x*4 + 3]
        if picture and left <= x < right:
            ok = (b, g, r) == ((255,)*3 if (x - left)//8 % 2 == 0 else (0,)*3)
        else:
            ok = r > 0 and b == g == 0
        if not ok:
            sys.exit(f"  FAIL: $FF99={mode}: pixel {x},{y} is {r:02x}{g:02x}{b:02x}")
PY
done
echo "  ok: 128 and 160 bytes a row"
echo "slowdots: PASS"
