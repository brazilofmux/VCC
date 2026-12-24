#!/bin/bash
# GIME row addressing: runs tests/guest/rowtest.asm and compares each of its
# four screens with a picture that Craig Allsop checked against a real
# CoCo 3 on 2026-12-12 (numbers, row colors and spacing all matched):
#  1. row heights 9, 10, 11 and 2, changed where a row starts
#  2. the row height changed in the middle of a row
#  3. text to one-line graphics and back, in the middle of a row
#  4. the vertical scroll register changed part way down: no effect until
#     the next frame
# In screen 3 the switches in the middle of a line have come 8 dots sooner since
# 2026-12-24, on four rows of the picture: the CPU sees horizontal sync a cycle
# sooner at 1.79 MHz (GIMESCOR, tests/hbflag.sh). Craig's check did not cover
# where in the line they are, so that is not confirmed on real hardware.
# The check is a hash of the whole picture, so any change to these screens
# fails; one that is meant needs a new reading from real hardware.
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run tests/guest/rowtest.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/rowtest"
want=(9eafd90f7c6e856b3243bade9f393523707658928227413e3d24046ab0c7dd52
      00aeb580cce9ccd0ca7df0011c9542ed1999e6585b3847f8fe8adc29bc1e2b81
      4013efd0b0efd7bc7e9f9a48b958d139d334d14b36586e736c34293f9c7b6016
      2c4afad2f6a1322d7daa726aae7270ba2d10ee8838166feecc697da2d5736c7f)
for run in "0 X=1" "0 VCC_NO_BURST=1" "1 X=1" "1 VCC_NO_JIT=1" "1 VCC_NO_BURST=1"; do
    read -r cpu tier <<< "$run"
    cat > "$W/run.ini" <<INI
[CPU]
CpuType=$cpu
[Memory]
RamSize=2
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$W/rowtest.dsk
INI
    for screen in 1 2 3 4; do
        rm -f "$W/shot.bmp"
        env "$tier" VCC_INI="$W/run.ini" VCC_SHOT_FILE="$W/shot.bmp" build/vcc-headless \
            "$HOME/roms/coco3.rom" 3000 $'LOADM"ROWTEST"\n~~~~~~EXEC\n~~~~~~'$screen >/dev/null 2>&1
        got="$(shasum -a 256 "$W/shot.bmp" 2>/dev/null | cut -c1-64)"
        [ "$got" = "${want[$((screen - 1))]}" ] ||
            { echo "  FAIL: cpu $cpu $tier screen $screen differs from the confirmed picture"; exit 1; }
    done
    echo "  ok: cpu $cpu $tier"
done
echo "rowtest: PASS"
