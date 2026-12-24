#!/bin/bash
# GIME horizontal interrupt: runs tests/guest/hsint.asm and checks
#  1. one interrupt per line: 263 x 10 frames, give or take one
#  2. it fires at the right edge of the picture, 759 clocks after the
#     hsync fall for 512 wide modes and 825 for 640. The CPU sees it 16
#     clocks after the next cycle boundary (784, 848) and spends 2 cycles
#     waking from SYNC; a 27 cycle delay and a store follow (33 cycles of 16
#     clocks to the write), a line is 912 clocks, and drawing starts at clock
#     183 or 185. Borders are painted 16 at a time.
#        32 columns: 784 + 528 - 912 - 183 = 217, so 224
#        40 columns: 848 + 528 - 912 - 185 = 279, so 288
#     Upstream's own build (e5ca3c4) draws both at the same places.
#  3. a background change in 40 column text lands at that same place
#  4. a FIRQ handler's band, drawing and interrupt both 16 clocks on as
#     above: the instruction under way (0 to 3 cycles left), 10 to enter, the vector's LBRA and JMP (9) and 4 to the write
#     come to 57 to 105, so 64 to 112 on every line, as upstream draws it.
#     An interrupt that is delivered late, or a second time after its
#     handler returns, falls outside.
#  5. the same in every tier, on every visible line. A line is 56.9998
#     cycles by the clock constants in defines.h, so the CPU slides
#     against the raster by a pixel every 256 lines. Where the band
#     meets a 16 pixel step it may be drawn one step off for a few lines.
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run tests/guest/hsint.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/hsint"
for cpu in 0 1; do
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
Disk#0=$W/hsint.dsk
INI
for mode in 32:224 40:288 text:288 firq:64; do
    run=EXEC; [ "${mode%:*}" != text ] || run=EXEC12291    # start+3
    [ "${mode%:*}" != firq ] || run=EXEC12294                       # start+6
    setup=""; [ "${mode%:*}" = 32 ] || [ "${mode%:*}" = firq ] || setup=$'WIDTH40\n~~~~'
    for tier in X=1 VCC_NO_JIT=1 VCC_NO_LINK=1 VCC_NO_FASTMEM=1 VCC_NO_TAKEN=1 VCC_NO_BURST=1 VCC_FRAMESKIP=100; do
        name="cpu $cpu, mode ${mode%:*}, $tier"
        rm -f "$W/screen.txt"
        env "$tier" VCC_INI="$W/run.ini" VCC_SHOT_FILE="$W/shot.bmp" VCC_SHOT_TEXT="$W/screen.txt" \
            build/vcc-headless "$HOME/roms/coco3.rom" 2400 \
            "${setup}"$'LOADM"HSINT"\n~~~~~~~~~~'"$run"$'\n' >/dev/null 2>&1
        n="$(sed -n 's/^ *H *\([0-9][0-9]*\).*/\1/p' "$W/screen.txt")"
        [ -n "$n" ] && [ "$n" -ge 2629 ] && [ "$n" -le 2631 ] ||
            { echo "  FAIL: $name: counted '$n' interrupts, want 2630"; exit 1; }
        python3 - "$W/shot.bmp" "${mode#*:}" "$name" <<'PY'
import sys
d = open(sys.argv[1], 'rb').read()[54:]
at = int(sys.argv[2])
slips = 0
rows = range(200, 434) if "text" in sys.argv[3] else [*range(0, 50), *range(434, 480)]
for y in rows:
    r = [d[(y*640+x)*4:(y*640+x)*4+3] for x in range(640)]
    t = [x for x in range(1, 640) if r[x] != r[x-1]]
    if "firq" in sys.argv[3]:
        if len(t) != 2 or not at <= t[0] <= at + 48 or t[1] != t[0] + 80:
            sys.exit(f"  FAIL: {sys.argv[3]}: row {y} band at {t}, want it to start in {at}..{at + 48}")
        continue
    if len(t) == 2 and t != [at, at + 80] and all(abs(x - w) <= 16 for x, w in zip(t, [at, at + 80])):
        slips += 1
        if slips <= 8: continue                 # two rows to a line
    if t != [at, at + 80]: sys.exit(f"  FAIL: {sys.argv[3]}: row {y} band at {t}, want {[at, at + 80]}")
PY
    done
    echo "  ok: cpu $cpu, mode ${mode%:*}, all tiers"
done
done
echo "hsint: PASS"
