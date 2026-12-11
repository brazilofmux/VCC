#!/bin/bash
# Mode changes part way down the picture: runs tests/guest/modesplt.asm and
# checks what Craig Allsop read off a real CoCo 3 (2026-12-10):
#  1. the text rows are numbered 141 to 147, so a row is 256 bytes
#  2. with 200 lines throughout (screens 1 and 3) the 147 is complete
#  3. with 192 in the text part (screens 2 and 4) the picture ends under the
#     bar of the 4 in 147, then a blank line, then one that changes color
#     part way along: in the 8th of the 10 numbers on screen 2
# Not from the hardware: that 141's first line is text only to the right of
# where the mode was written.
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run tests/guest/modesplt.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/modesplt"
for run in "0 X=1" "0 VCC_NO_JIT=1" "0 VCC_NO_BURST=1" "1 X=1" "1 VCC_NO_JIT=1"; do
    read -r cpu tier <<< "$run"
    for screen in 1 2 3 4; do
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
Disk#0=$W/modesplt.dsk
INI
        rm -f "$W/shot.bmp"
        env "$tier" VCC_INI="$W/run.ini" VCC_SHOT_FILE="$W/shot.bmp" build/vcc-headless \
            "$HOME/roms/coco3.rom" 3000 $'LOADM"MODESPLT"\n~~~~~~EXEC\n~~~~~~'$screen >/dev/null 2>&1
        python3 - "$W/shot.bmp" $screen "cpu $cpu $tier screen $screen" <<'PY'
import sys
d = open(sys.argv[1], 'rb').read()[54:]
screen, name = int(sys.argv[2]), sys.argv[3]
BLACK, PAPER, GREEN = b'\0\0\0', b'\xff\xff\xff', b'\0\xff\0'
def line(n):                                    # picture line, 640 pixels
    y = (n + 19) * 2
    return [d[(y*640+x)*4:(y*640+x)*4+3] for x in range(640)]
def fail(why): sys.exit(f"  FAIL: {name}: {why}")
def ink(n, x0=0, x1=640): return [c == BLACK for c in line(n)[x0:x1]]
# The font's digits, as the rows of each that tell 1 to 7 apart
FONT = {1: '10 30 10 10 10 10 38', 2: '38 44 04 38 40 40 7c', 3: '38 44 04 08 04 44 38',
        4: '08 18 28 48 7c 08 08', 5: '7c 40 78 04 04 44 38', 6: '38 40 40 78 44 44 38',
        7: '7c 04 08 10 20 40 40'}
def digit(n, row, col):                         # one line of a 40 column character
    v = ink(n, col * 16, col * 16 + 16)[::2]
    return sum(128 >> i for i in range(8) if v[i])
for r in range(7):
    for k, want in enumerate((1, 4, r + 1)):
        for row in range(1 if r == 0 else 0, 5):    # 141 line 0 is checked below
            got = digit(141 + r * 8 + row, row, k)
            if got != int(FONT[want].split()[row], 16):
                fail(f"text row {r} is not {141 + r} (digit {k}, line {row}: {got:02x})")
first = ink(141)
if any(first[640-64:]) is False: fail("no text at the right of the first line")
if screen in (1, 3):
    if digit(194, 5, 1) != 0x08 or digit(195, 6, 0) != 0x38: fail("147 is cut off")
else:
    if set(line(194)) != {PAPER}: fail("no blank line under the 4")
    last = line(195)
    if last[0] != PAPER or last[-1] != GREEN: fail("no color change on the line after")
    at = last.index(GREEN)
    if screen == 2 and at // 64 + 1 != 8: fail(f"color changes at pixel {at}, want the 8th number")
    if set(line(196)) != {GREEN}: fail("the picture came back")
PY
    done
    echo "  ok: cpu $cpu $tier"
done
echo "modesplt: PASS"
