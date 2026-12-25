#!/bin/bash
# The CoCo 1 and 2 modes as the GIME draws them, tests/guest/oldmodes.asm:
#   - the SAM's V bits set the bytes and lines of a row, and with $FF22 the
#     colours, for pairs that don't belong together too;
#   - $FF9C starts every row, which changes its height and which half of a
#     semigraphics block shows;
#   - $FF99 bit 4 gives rows of 64 characters, or four times the bytes;
#   - the text border is coloured with $FF22 bit 6 set and bit 5 clear.
#   - $FF9A, the border register, does nothing.
# What is wanted is from tables Luc Dion measured on a 1986 and a 1987, which
# were alike (github.com/Frozenbeefpie/gime-measurements, section 9). Only the
# semigraphics blocks of text are looked at, not the letters.
# Takes the program to run, build/vcc-headless if none is given.
set -euo pipefail
cd "$(dirname "$0")/.."
VCC=${1:-build/vcc-headless}
tools/coco-run --headless --frames 1 tests/guest/oldmodes.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/oldmodes"
run() {  # $FF22, V, $FF9C, $FF99
    local d="$W/$1-$2-$3-$4"; mkdir -p "$d"; cp "$W/oldmodes.dsk" "$d/"; rm -f "$d/shot.bmp"
    cat > "$d/run.ini" <<INI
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
Disk#0=$d/oldmodes.dsk
INI
    VCC_INI="$d/run.ini" VCC_SHOT_FILE="$d/shot.bmp" "$VCC" "$HOME/roms/coco3.rom" 1900 \
        $'LOADM"OLDMODES"\n~~~~~~~~~~POKE12544,'"$1:POKE12545,$2:POKE12546,$3:POKE12547,$4"$':EXEC\n~~' >"$d/out" 2>&1 || true
    python3 - "$d/shot.bmp" "$@" <<'PY'
import sys
d = open(sys.argv[1], "rb").read()[54:]
vdg, v, scroll, vres = (int(x) for x in sys.argv[2:])
graphics, gm, css, wide = vdg >> 7, vdg >> 4 & 7, vdg >> 3 & 1, vres >> 4 & 1
def rgb(p):
    r, g, b = ((p >> 5 - i & 1) * 2 + (p >> 2 - i & 1) for i in range(3))
    return bytes((b * 85, g * 85, r * 85))
def check(y, x, p, what):
    if d[((25 + y) * 2 * 640 + x) * 4:][:3] != rgb(p):
        sys.exit(f"  FAIL: $FF22={vdg:02X} V={v} $FF9C={scroll:02X} $FF99={vres:02X}: {what}, line {y} dot {x}")
border = (63 if css else 18) if graphics else (38 if css else 18) if vdg & 0x60 == 0x40 else 0
check(0, 10, border, "border"); check(-5, 300, border, "border"); check(100, 630, border, "border")
if graphics:
    height = {3: (2, 1, 1, 3), 2: (1, 2, 1, 2), 1: (1, 1, 1, 1)}[(3, 3, 3, 2, 2, 1, 1, 1)[v]][scroll & 3]
    size = (16 if v & 1 else 32) * (4 if wide else 1)
    halves = [0] * height
else:
    # lines that show the upper half, then the lower
    up, low = {15: (6, 6), 0: (0, 11), 1: (0, 10), 3: (0, 8), 7: (0, 4), 11: (2, 2), 12: (1, 2), 13: (0, 2), 14: (1, 0)}[scroll]
    halves, height, size = [0] * up + [1] * low, up + low, 64 if wide else 32
for y in range(192):
    want = []
    for a in range(y // height * size, (y // height + 1) * size):
        b = (a + 37 * (a >> 8 & 127)) & 255
        bits = [b >> i & 1 for i in range(7, -1, -1)]
        pairs = [b >> i & 3 for i in (6, 4, 2, 0)]
        if not graphics:
            on = bits[4:] if not halves[y % height] else bits[6:]
            dots = [(b >> 4 & 7) if i else 8 for i in on[:1 if wide else 2]] if b & 128 else [None]
        elif wide and size == 128:      # PMODE 4: only bit 7, and as a dot is 8 wide, of every other byte
            if a & 1: continue
            dots = [8 + 2 * css + bits[0]]
        elif gm == 7 or (v & 1 and gm & 1):
            dots = [8 + 2 * css + i for i in bits]
        elif gm & 1:
            dots = [8 + 2 * css + (i & 1) for i in pairs]
        elif v & 1 and gm:              # twice a bit and the one before it, seen a dot sooner
            dots = [4 * css + 2 * j + i for i, j in zip(bits, bits[1:] + [0])]
        else:
            dots = [4 * css + i for i in pairs]
        want += [p for p in dots for _ in range(512 // (size // (2 if wide and size == 128 else 1)) // len(dots))]
    assert len(want) == 512
    for x, p in enumerate(want):
        if p is not None:
            check(y, 64 + x, p, "picture")
PY
}
export -f run; export W VCC
{
    for gm in 0 1 2 3 4 5 6 7; do for v in 6 7; do echo $((128 + gm * 16 + 8 * (gm / 2 % 2))) $v 15 0; done; done
    for v in 0 1 2 3 4 5; do for scroll in 0 1 2 3; do echo 224 $v $scroll 0; done; echo 144 $v 15 0; done
    for scroll in 15 0 1 3 7 11 12 13 14; do echo 0 0 $scroll 0; done
    echo 0 0 15 16; echo 240 6 15 16; echo 64 0 15 0; echo 72 0 15 0; echo 96 0 15 0; echo 0 3 15 0
} | xargs -P 8 -L 1 bash -c 'run "$@"' run || exit 1
echo "  ok: colours, row sizes, \$FF9C, \$FF99 bit 4 and text borders"
echo "oldmodes: PASS"
