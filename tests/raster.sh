#!/bin/bash
# Raster regression: runs tests/guest/raster.asm, which changes the border
# color back to back on every line, and checks the drawn picture:
#  1. each change lands 80 pixels after the last (5 cycles at 16 pixels)
#  2. the first lands within one polling loop's jitter (10 cycles) on
#     every line: the guest's hsync poll stays locked to the raster
#  3. tiers that slice alike draw the identical picture, so a store's
#     timestamp does not depend on how the CPU got there
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run tests/guest/raster.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/raster"
cat > "$W/run.ini" <<INI
[CPU]
CpuType=1
[Memory]
RamSize=2
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$W/raster.dsk
INI
ref=""
for tier in X=1 VCC_NO_JIT=1 VCC_NO_LINK=1 VCC_NO_FASTMEM=1 VCC_NO_TAKEN=1 VCC_NO_BURST=1; do
    env "$tier" VCC_INI="$W/run.ini" VCC_SHOT_FILE="$W/shot.bmp" build/vcc-headless \
        "$HOME/roms/coco3.rom" 1500 $'LOADM"RASTER"\n~~~~~~~~~~EXEC\n' >/dev/null 2>&1
    python3 - "$W/shot.bmp" "$tier" <<'PY'
import sys
d = open(sys.argv[1], 'rb').read()[54:]
first, widths = [], []
for y in range(4, 48, 2):                       # visible top border
    r = [d[(y*640+x)*4:(y*640+x)*4+3] for x in range(640)]
    t = [x for x in range(1, 640) if r[x] != r[x-1]]
    if not t: sys.exit(f"  FAIL: {sys.argv[2]}: row {y} has no color changes")
    first.append(t[0]); widths += [b - a for a, b in zip(t, t[1:])]
if set(widths) != {80}: sys.exit(f"  FAIL: {sys.argv[2]}: band widths {sorted(set(widths))}, want 80")
if max(first) - min(first) > 160: sys.exit(f"  FAIL: {sys.argv[2]}: first edge drifts {min(first)}..{max(first)}")
PY
    sum="$(cksum < "$W/shot.bmp")"
    case "$tier" in
        X=1) ref="$sum" ;;
        VCC_NO_JIT=1|VCC_NO_LINK=1|VCC_NO_FASTMEM=1)
            [ "$sum" = "$ref" ] || { echo "  FAIL: $tier draws a different picture"; exit 1; } ;;
    esac
    echo "  ok: $tier"
done
echo "raster: PASS"
