#!/bin/bash
# The horizontal offset written a CPU cycle later in each row of text,
# tests/guest/hoffset.asm. A real 1987 GIME shifts rows 0 to 11 in 40 columns
# and 0 to 19 in 32, every line of them (Daniel Spears' photos of GSCR6 and
# GSCR6D, github.com/coco-workshop/gime-data).
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run --headless --frames 1 tests/guest/hoffset.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/hoffset"
run() {  # cpu mode env
    local d="$W/$1-$2-$3"
    mkdir -p "$d"; cp "$W/hoffset.dsk" "$d/"; rm -f "$d/shot.bmp"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$1
GimeRevision=1
[Memory]
RamSize=1
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/hoffset.dsk
INI
    env "$3" VCC_INI="$d/run.ini" VCC_SHOT_FILE="$d/shot.bmp" build/vcc-headless "$HOME/roms/coco3.rom" 1500 \
        $'LOADM"HOFFSET"\n~~~~~~~~~~POKE12544,'"$2"$':EXEC\n~~' >/dev/null 2>&1 || true
}
TIERS=(X=1 VCC_NO_JIT=1 VCC_NO_BURST=1)
for cpu in 0 1; do for mode in 0 4; do for tier in "${TIERS[@]}"; do run $cpu $mode $tier & done; done; done
wait
for cpu in 0 1; do for mode in 0 4; do for tier in "${TIERS[@]}"; do
python3 - "$W/$cpu-$mode-$tier/shot.bmp" $mode "cpu $cpu, \$FF99=$mode, $tier" <<'PY'
import sys
d = open(sys.argv[1], "rb").read()[54:]
left, cols, shifted = (64, 32, 20) if sys.argv[2] == "0" else (0, 40, 12)
def line(row, l):
    y = (25 + row*8 + l)*2
    return [d[(y*640 + left + x)*4] > 100 for x in range(0, cols*16, 2)]
# The last row is not shifted; it has every letter.
font = {(23*cols + c) % 26: [line(23, l)[c*8:c*8 + 8] for l in range(8)] for c in range(26)}
if not any(any(l) for l in font[0]):
    sys.exit(f"  FAIL: {sys.argv[3]}: no text")
for row in range(24):
    by = 8 if row < shifted else 0
    for l in range(8):
        want = sum((font[(row*cols + by + c) % 26][l] for c in range(cols)), [])
        if line(row, l) != want:
            sys.exit(f"  FAIL: {sys.argv[3]}: row {row}, line {l} is not shifted by {by}")
PY
done; done; done
echo "  ok: both CPUs, 32 and 40 columns, all tiers"
echo "hoffset: PASS"
