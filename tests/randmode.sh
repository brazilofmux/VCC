#!/bin/bash
# Random changes of the video mode while a program watches the GIME's flags
# (tests/guest/randmode.asm) must come out the same with the JIT, without it,
# line by line, and with every frame drawn. A block of code that runs past the
# end of a line, or a write that only the renderer has yet, shows here.
# Takes the program to run, build/vcc-headless if none is given.
set -euo pipefail
cd "$(dirname "$0")/.."
COCO_CPU=0 tools/coco-run --headless --frames 1 tests/guest/randmode.asm >/dev/null
export W="${TMPDIR:-/tmp}/coco-run/randmode" BIN="${1:-build/vcc-headless}"
one() {  # cpu, GIME revision, mode, seed, tier
    local d="$W/$1-$2-$3-$4-$5" skip=100; mkdir -p "$d"; cp "$W/randmode.dsk" "$d/"; rm -f "$d/o.txt"
    [ "$5" = DRAWN=1 ] && skip=1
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
Disk#0=$d/randmode.dsk
INI
    env "$5" VCC_FRAMESKIP=$skip VCC_INI="$d/run.ini" VCC_SHOT_TEXT="$d/o.txt" "$BIN" "$HOME/roms/coco3.rom" 2600 \
        "LOADM\"RANDMODE\"
~~~~~~POKE12032,$(($4 / 256)):POKE12033,$(($4 % 256))
POKE12034,$3:POKE12035,5:POKE12036,220
EXEC
" >/dev/null 2>&1
}
export -f one
TIERS=(X=1 VCC_NO_JIT=1 VCC_NO_BURST=1 DRAWN=1)
# mode and seed; the first ones have failed before
CASES=("0 39293" "1 53663" "5 50626" "0 47830" "0 30775" "0 805" "6 1541" "7 41755"
       "2 12702" "3 20735" "4 734" "5 37170" "6 11554" "7 6130" "1 18220" "4 24589")
for cpu in 0 1; do for rev in 0 1; do for c in "${CASES[@]}"; do for tier in "${TIERS[@]}"; do
    echo "$cpu $rev $c $tier"; done; done; done; done | xargs -P 8 -n 5 bash -c 'one "$@"' _
bad=0
for cpu in 0 1; do for rev in 0 1; do for c in "${CASES[@]}"; do
    got=()
    for tier in "${TIERS[@]}"; do
        got+=("$(sed -nE 's/^E *([0-9]+) *$/\1/p' "$W/$cpu-$rev-${c/ /-}-$tier/o.txt")")
    done
    for g in "${got[@]}"; do
        if [ -z "$g" ] || [ "$g" != "${got[0]}" ]; then
            bad=1; echo "  FAIL: cpu $cpu, GIME $rev, mode and seed $c: ${got[*]-} (${TIERS[*]})"; break
        fi
    done
done; done; done
[ $bad = 0 ] || exit 1
echo "  ok: 16 random runs on both CPUs, 1986 and 1987, alike in all tiers and drawn"
echo "randmode: PASS"
