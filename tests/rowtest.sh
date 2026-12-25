#!/bin/bash
# GIME row addressing: runs tests/guest/rowtest.asm and compares each of its
# four screens with a picture that Craig Allsop checked against a real
# CoCo 3 on 2026-12-12 (numbers, row colors and spacing all matched):
#  1. row heights 9, 10, 11 and 2, changed where a row starts
#  2. the row height changed in the middle of a row
#  3. text to one-line graphics and back, in the middle of a row
#  4. the vertical scroll register changed part way down: no effect until
#     the next frame
# Screen 3 is a row behind that check from the band down: 025 below it, its top
# cut off, and 043 the last whole number, with the top of 044 under it. Luc Dion
# read that from a 1986 and a 1987 on 2026-12-24, and the simulated 1986 agrees.
# In screen 3 the switches in the middle of a line have come 8 dots sooner since
# 2026-12-24, on four rows of the picture: the CPU sees horizontal sync a cycle
# sooner at 1.79 MHz (GIMESCOR, tests/hbflag.sh). Craig's check did not cover
# where in the line they are, so that is not confirmed on real hardware.
# Since then colours change at the exact dot, not at the next 16 (tests/dots.sh).
# That moves the ends of colours in a line by less than 16 dots, to where the
# simulated 1986 GIME has them. It is not confirmed on real hardware either.
# The check is a hash of the whole picture, so any change to these screens
# fails; one that is meant needs a new reading from real hardware.
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run tests/guest/rowtest.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/rowtest"
want=(f8f33c2956f4071a378d14aa251fddb74320d49c8dffb14c02e688a22438bade
      7e07fc643267075e108b32f48278d79216ed409797fe8cb6138eb50889b76f32
      70e442ba26fd2b0360c3320283f3e64e820141c9ac0d713644bc5cdd0ab35ddc
      6b7b3d1530a8a0ad890e2901d639259585c350f651fcd56eebd5ac6e85e3bdc4)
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
