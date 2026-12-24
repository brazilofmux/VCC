#!/bin/bash
# How many cycles instructions take, tests/guest/cycles.asm. Wanted is what the
# instruction set PDF in docs/ and the table in The 6309 Book both say, except
# that [address] in native mode and DECF in emulation mode are only in the PDF. The lists have the
# cycles of one turn: four times the instruction (and what it needs) plus
# LEAX 1,X, LDA $FF03 and a long branch.
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run --headless --frames 1 tests/guest/cycles.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/cycles"; BIN="${1:-build/vcc-headless}"
# measured on real chips, see tests/undoc.sh
only09='NEG < ($01)|40
DEC > ($7B)|44
NEG ,U ($62)|40
$1B|24
ANDCC ($38)|32
STA #|24
STX #|28
$10 INCA|28
$10 $11 INCA|32
$10 $20 LBRA|40
$10 ADDD #|36
$11 ADDD ,U|44
$11 STX #|32'
both='LDY #|32
RTS|64
LBEQ taken|48
LBNE not|44
LBHS taken|48
LBNE loop|116
[address]|52'
only63='LDW #|32
ADDD ext|44
DECF|28
AIM ,U|44
OIM ,U|44
DIVD <|136
DIVD ext|140
DIVQ ,U|184
DIVQ ext|188'
native='LDY #|30
RTS|54
LBEQ taken|38
LBNE not|38
LBHS taken|38
LBNE loop|94
[address]|46
LDW #|30
ADDD ext|34
DECF|22
AIM ,U|42
OIM ,U|42
DIVD <|126
DIVD ext|130
DIVQ ,U|174
DIVQ ext|174'
run() {  # cpu, address, wanted, tier
    local d="$W/$1-$2-$4"; mkdir -p "$d"; cp "$W/cycles.dsk" "$d/"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$1
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/cycles.dsk
INI
    env "$4" VCC_INI="$d/run.ini" VCC_SHOT_TEXT="$d/screen.txt" "$BIN" "$HOME/roms/coco3.rom" 1800 \
        $'LOADM"CYCLES"\n~~~~~~~~~~EXEC '"$2"$'\n~~' >/dev/null 2>&1 || true
    python3 -I - "$d/screen.txt" "$3" "cpu $1 EXEC $2 $4" <<'PY'
import re, sys
# a number can run on over the end of a line
lines = open(sys.argv[1]).read().split("EXEC 1")[-1].split("\n")[1:]
got = re.findall(r"\d+", "".join(l.ljust(32) for l in lines))
want = [w.split("|") for w in sys.argv[2].split("\n")]
bad = 0
if len(got) != len(want): print(f"  FAIL: {sys.argv[3]}: {len(got)} counts, want {len(want)}"); sys.exit(1)
for g, (name, c) in zip(got, want):
    # a frame is 263 lines of 114 cycles; it starts a little into the first
    if not 263 * 114 / int(c) - 2.5 <= int(g) <= 263 * 114 / int(c) + 1:
        bad = 1; print(f"  FAIL: {sys.argv[3]}: {name}: {263 * 114 / int(g):.1f} cycles a turn, want {c}")
sys.exit(bad)
PY
}
fail=0
for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1; do
    run 0 12288 "$both" $tier || fail=1
    run 0 12297 "$only09" $tier || fail=1
    run 1 12288 "$both" $tier || fail=1
    run 1 12291 "$only63" $tier || fail=1
    run 1 12294 "$native" $tier || fail=1
done
[ $fail = 0 ] || exit 1
echo "  ok: 6809, 6309 emulation and native mode, all tiers"
echo "cycles: PASS"
