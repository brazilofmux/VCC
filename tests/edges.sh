#!/bin/bash
# In which CPU cycle the GIME's horizontal border and sync are seen, by the
# width of the dots, right after a change of mode: tests/guest/edges.asm, which
# is also meant for real machines. The numbers wanted are from real ones with a
# 6809 (craig and Frozenbeeefpie, December 2026): three 1986 and one 1987. A
# second 1987 has 23 for SLOW HSYNC in dots of 2, where the PIA's delay decides.
# The 0 is an hsync too late for the read before it to clear its flag: the
# interrupt is there as soon as it is switched on. LATE makes that read five
# cycles later, by POKEs: the 1987 with the 23 then has 92 there and the same
# elsewhere. No 6309 has been measured, and no 1986 with LATE.
# Takes the program to run, build/vcc-headless if none is given.
set -euo pipefail
cd "$(dirname "$0")/.."
COCO_CPU=0 tools/coco-run --headless --frames 1 tests/guest/edges.asm >/dev/null
W="${TMPDIR:-/tmp}/coco-run/edges"; BIN="${1:-build/vcc-headless}"
# LDA $FF00, LDA $323F becomes LDA $323F, LDB $FF00
LATE='POKE&H312B,&H32:POKE&H312C,&H3F:POKE&H312D,&HF6:POKE&H312E,&HFF:POKE&H312F,0'
run() {  # cpu, GIME revision, tier, POKEs
    local d="$W/$1-$2-$3${4:+-late}"; mkdir -p "$d"; cp "$W/edges.dsk" "$d/"; rm -f "$d/o.txt"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$1
GimeRevision=$2
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/edges.dsk
INI
    env "$3" VCC_INI="$d/run.ini" VCC_SHOT_TEXT="$d/o.txt" "$BIN" "$HOME/roms/coco3.rom" 3600 \
        $'LOADM"EDGES"\n~~~~~~~~'"${4:-}"$'\n~~EXEC\n' >/dev/null 2>&1
}
WANT0="13 13 14 14 / 23 23 23 24 / 70 70 71 72 / 89 89 90 91"
WANT1="13 13 14 14 / 23 24 24 24 / 70 70 71 72 / 90 90 91 0"
LATE0="$WANT0"
LATE1="${WANT1% 0} 92"
TIERS=(X=1 VCC_NO_JIT=1 VCC_NO_BURST=1)
for cpu in 0 1; do for rev in 0 1; do for tier in "${TIERS[@]}"; do run $cpu $rev $tier & run $cpu $rev $tier "$LATE" & done; done; done; wait
bad=0
for cpu in 0 1; do for rev in 0 1; do for tier in "${TIERS[@]}"; do for late in "" -late; do
    got=$(sed -nE 's/^(SLOW|FAST) (BORDER|HSYNC) +([0-9* ]*[0-9*]) *$/\3/p' "$W/$cpu-$rev-$tier$late/o.txt" | tr -s ' ' | paste -sd/ - | sed 's,/, / ,g')
    want=WANT$rev; [ -z "$late" ] || want=LATE$rev
    [ "$got" = "${!want}" ] || { bad=1; echo "  FAIL: cpu $cpu, GIME $rev, $tier$late: $got, want ${!want}"; }
done; done; done; done
[ $bad = 0 ] || exit 1
echo "  ok: both CPUs, 1986 and 1987, all tiers, both places of the read"
echo "edges: PASS"
