#!/bin/bash
# Graphics the GIME doesn't draw as documented, tests/guest/narrow.asm:
#   - rows of 20 bytes step by 16;
#   - rows of 40 lose a carry on the 1986, rows of 32 make one too many on the
#     1987, where the row before starts at address bits 3-7 = 11011;
#   - 16 colours in rows of 16 or 20 bytes fill the left half of each byte's
#     place, and the rest is palette 0;
#   - CRES = 3 is all palette 0.
# Measured on real chips by Luc Dion (github.com/Frozenbeefpie/gime-measurements)
# and the same in the logic read from the 1986 die (github.com/brazilofmux/gime-die).
# Also: the font for 32 columns is the one for 40 and 80, as the GIME has one ROM.
# Takes the program to run, build/vcc-headless if none is given.
set -euo pipefail
cd "$(dirname "$0")/.."
VCC=${1:-build/vcc-headless}
python3 - <<'PY'
import re, sys
def table(name):
    text = re.sub(r"/\*.*?\*/|//[^\n]*", "", open(name).read(), flags=re.S)
    rows = [int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]{2})\b", text[text.index("{"):])]
    return [rows[i:i + 12] for i in range(0, len(rows), 12)]
old, new = table("cc2font.h"), table("cc3font.h")
for c in list(range(64)) + list(range(80, 112)):
    k = c + 64 if c < 32 else c if c < 64 else c + 16
    if old[c][2:10] != new[k][:8] or any(old[c][:2] + old[c][10:]) or any(b & 0x83 for b in new[k]):
        sys.exit(f"  FAIL: character {k} differs between cc2font.h and cc3font.h")
print("  ok: one font")
PY
tools/coco-run --headless --frames 1 tests/guest/narrow.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/narrow"
run() {  # GIME revision, $FF99, $FF9E
    local d="$W/$1-$2-$3"; mkdir -p "$d"; cp "$W/narrow.dsk" "$d/"; rm -f "$d/shot.bmp"
    cat > "$d/run.ini" <<INI
[CPU]
GimeRevision=$1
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
Disk#0=$d/narrow.dsk
INI
    VCC_INI="$d/run.ini" VCC_SHOT_FILE="$d/shot.bmp" "$VCC" "$HOME/roms/coco3.rom" 1200 \
        $'LOADM"NARROW"\n~~~~~~~~~~POKE12544,'"$2:POKE12545,$3"$':EXEC\n~~' >"$d/out" 2>&1 || true
    python3 - "$d/shot.bmp" "$1" "$2" "$3" <<'PY'
import sys
d = open(sys.argv[1], "rb").read()[54:]
rev, vres, start = (int(x) for x in sys.argv[2:])
bytes_, bits = (16, 20, 32, 40, 64, 80, 128, 160)[vres >> 2 & 7], (1, 2, 4, 0)[vres & 3]
left = 0 if bytes_ % 5 == 0 else 64
addr = start * 8
for y in range(192):
    want = []
    for a in range(addr, addr + bytes_):
        b = (a + 37 * (a >> 8 & 127)) & 255
        pixels = [b >> s & (1 << bits) - 1 for s in range(8 - bits, -1, -bits)] if bits else [0]
        if bits == 4 and bytes_ <= 20:
            pixels += [0, 0]
        want += [p for p in pixels for _ in range((640 - 2 * left) // bytes_ // len(pixels))]
    row = d[(25 + y) * 2 * 2560:][:2560]
    for x, p in enumerate(want):
        r, g, b = ((p >> 5 - i & 1) * 2 + (p >> 2 - i & 1) for i in range(3))
        if row[(left + x) * 4:][:3] != bytes((b * 85, g * 85, r * 85)):
            sys.exit(f"  FAIL: GIME {rev}, $FF99={vres}, $FF9E={start}: line {y} dot {x}")
    carry = addr >> 3 & 31 == 27
    addr += 16 if bytes_ == 20 else bytes_
    if carry and bytes_ == 40 and rev == 0: addr -= 256
    if carry and bytes_ == 32 and rev == 1: addr += 256
PY
}
pids=()
for rev in 0 1; do for mode in 12 13 14 4 5 6 2 8 9 3 11 23 31; do
    run $rev $mode 0 & pids+=($!)
done; run $rev 8 3 & pids+=($!); run $rev 12 9 & pids+=($!); done
fail=0; for p in "${pids[@]}"; do wait $p || fail=1; done
[ $fail = 0 ] || exit 1
echo "  ok: rows of 16 to 40 bytes and CRES = 3, 1986 and 1987"
echo "narrow: PASS"
