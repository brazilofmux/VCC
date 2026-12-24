#!/bin/bash
# The opcodes Motorola doesn't list for the 6809, tests/guest/undoc.asm: CC, A,
# B and a byte of memory after each, and the bytes behind the opcode. Wanted is
# what "Undocumented 6809 Behaviours" says, measured on real chips, in the wiki
# of github.com/hoglet67/6809Decoder. Cycles are in tests/cycles.sh. $3E without
# a prefix and the opcodes that halt the processor are not covered.
# Takes the program to run, build/vcc-headless if none is given.
set -euo pipefail
cd "$(dirname "$0")/.."
COCO_CPU=0 tools/coco-run --headless --frames 1 tests/guest/undoc.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/undoc"; BIN="${1:-build/vcc-headless}"
want='NEG <|591122FB407E30
NEG < ($02)|591122FB407E30
COM < ($02)|591122FA407E30
LSR <|51112202407E30
DEC < of 0|581122FF407E30
DEC < of $80|5311227F407E30
CLRA|55002205127E30
CLRB|54810005127E30
LSRB|55810005127E30
LSR >|5101010260407E
DEC >|5101010460407E
STA #|58112205777E30
STX #|5911220501CD7E
STU #|5911220501787E
STY #|581122058F0134
ANDCC|55112205F57E30
NOP|7F112205127E30
$18 NOP|24112205127E30
$18 INCA|001222054C127E
$10 INCA|501222054C7E30
$11 LDA #|5033220586337E
$10 $11 LDA #|50332205118633
$10 ADDD #|55FFFF05C30001
$11 ADDD #|55112205C30088
DAA $9A|57002205127E30
DAA $7F|5A852205127E30
$10 $3E|505002053E7E30
$11 $3E|505002053E7E30'
fail=0
for tier in X=1 VCC_NO_BURST=1; do
    d="$W/$tier"; mkdir -p "$d"; cp "$W/undoc.dsk" "$d/"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=0
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/undoc.dsk
INI
    env "$tier" VCC_INI="$d/run.ini" VCC_SHOT_TEXT="$d/screen.txt" "$BIN" "$HOME/roms/coco3.rom" 1200 \
        $'LOADM"UNDOC"\n~~~~~~~~EXEC\n~~' >/dev/null 2>&1 || true
    python3 -I - "$d/screen.txt" "$want" "$tier" <<'PY' || fail=1
import re, sys
# the results run on over the ends of the lines
text = re.sub(r"\s", "", open(sys.argv[1]).read().split("EXEC")[-1])
got = re.findall(r"[0-9A-F]{14}", text)
want = [w.split("|") for w in sys.argv[2].split("\n")]
if len(got) != len(want): print(f"  FAIL: {sys.argv[3]}: {len(got)} results, want {len(want)}"); sys.exit(1)
bad = [f"  FAIL: {sys.argv[3]}: {n}: {g}, want {w}" for g, (n, w) in zip(got, want) if g != w]
print("\n".join(bad), end="\n" if bad else ""); sys.exit(bool(bad))
PY
done
[ $fail = 0 ] || exit 1
echo "  ok: 28 cases, with and without bursts"
echo "undoc: PASS"
