#!/bin/bash
# The GIME's borders, as upstream VCC (274a491) has them from Craig Allsop's
# hardware readings: runs tests/guest/border.asm and checks
#  1. enabling the vertical interrupt in the vertical border latches it at
#     once. A pass is 29 cycles and a line 57: 192 picture lines are 377
#     passes, the other 71 are 139 or 140. One more or less at each end.
#  2. so does the horizontal interrupt, for as long as there is no picture:
#        32 columns: (912 - 512) / 912 of 4000 = 1754 (55 of 114 cycles with
#        the 5 below: Luc Dion's GIMESCOR, see tests/hbflag.sh)
#        40 columns: (912 - 640) / 912 of 4000 = 1193
#     The interrupt itself can also come in the 5 cycles before the program
#     looks, which adds 351 at most. The emulator adds less: it delivers an
#     interrupt between instructions, not in the middle of one.
#  3. the horizontal offset is read just before the left edge: one written
#     in the left border (clock 128) moves that line. One written in the
#     picture (clock 464) does not, and is replaced before the next line reads it
# in every tier on both CPUs. The program also has a branch to the next
# instruction, which used to crash the arm64 JIT on macOS.
set -euo pipefail
cd "$(dirname "$0")/.."
BIN="${1:-build/vcc-headless}"
tools/coco-run tests/guest/border.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/border"
one() {
    cpu=$1; tier=$2; w="$W/$cpu-$tier"; mkdir -p "$w"; cp "$W/border.dsk" "$w/"
    cat > "$w/run.ini" <<INI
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
Disk#0=$w/border.dsk
INI
    run() {     # setup, EXEC address, name
        env "$tier" VCC_INI="$w/run.ini" VCC_SHOT_FILE="$w/$3.bmp" VCC_SHOT_TEXT="$w/$3.txt" \
            "$BIN" "$HOME/roms/coco3.rom" 2400 "$1"$'LOADM"BORDER"\n~~~~~~~~~~EXEC'"$2"$'\n' >/dev/null 2>&1
    }
    for cols in 32:1754 40:1193; do
        setup=""; [ "${cols%:*}" = 32 ] || setup=$'WIDTH40\n~~~~'
        run "$setup" 12288 "count${cols%:*}"
        set -- $(sed -n 's/^ *V *\([0-9]*\) *\([0-9]*\).*/\1 \2/p; s/^ *H *\([0-9]*\).*/\1/p' "$w/count${cols%:*}.txt") x x x
        python3 - "$cpu $tier ${cols%:*} columns" "${cols#*:}" "$1" "$2" "$3" <<'PY' || return 1
import sys
name, want, pic, bor, hor = sys.argv[1], int(sys.argv[2]), *sys.argv[3:6]
try: pic, bor, hor = int(pic), int(bor), int(hor)
except ValueError: sys.exit(f"  FAIL: {name}: no counts: {pic} {bor} {hor}")
if abs(pic - 377.4) > 2 or abs(bor - 139.6) > 2: sys.exit(f"  FAIL: {name}: picture {pic}, border {bor}, want 377, 140")
if not want - 20 <= hor <= want + 371: sys.exit(f"  FAIL: {name}: {hor} horizontal, want {want} to {want + 351}")
PY
    done
    run $'WIDTH40\n~~~~' 12291 both; run $'WIDTH40\n~~~~' 12294 two; run $'WIDTH40\n~~~~' 12297 ten
    python3 - "$cpu $tier" "$w" <<'PY' || return 1
import sys
def rows(n):                                    # not the last rows: the cursor
    d = open(f"{sys.argv[2]}/{n}.bmp", 'rb').read()[54:]
    return [d[y*2560:y*2560+2560] for y in range(480)][60:400]
a, two, ten = rows("both"), rows("two"), rows("ten")
if two == ten: sys.exit(f"  FAIL: {sys.argv[1]}: the offset does nothing")
bad = sum(x != y for x, y in zip(a, two))
if bad: sys.exit(f"  FAIL: {sys.argv[1]}: {bad} of {len(a)} rows not at the offset written in the border")
PY
    echo "  ok: cpu $cpu $tier"
}
pids=()
for cpu in 0 1; do
    for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1 VCC_NO_FASTMEM=1 VCC_NO_LINK=1; do
        one $cpu $tier & pids+=($!)
    done
done
fail=0; for p in "${pids[@]}"; do wait "$p" || fail=1; done
[ $fail = 0 ] || exit 1
echo "border: PASS"
