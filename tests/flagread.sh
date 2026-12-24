#!/bin/bash
# Reads of $FF02 around the field sync, tests/guest/flagread.asm: for how many
# cycles does one lose the interrupt, because it cleared the flag first? For
# LDA, TST and ROL, at 0.89 MHz, at 1.79 and at 0.89 after an odd number of
# fast cycles. Wanted on a 6809 is what Luc Dion's GIMESCOR has from a real
# CoCo 3. The 6309 has not been measured: there only the first and the last
# three must agree.
# Takes the program to run, build/vcc-headless if none is given.
set -euo pipefail
cd "$(dirname "$0")/.."
COCO_CPU=0 tools/coco-run --headless --frames 1 tests/guest/flagread.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/flagread"; BIN="${1:-build/vcc-headless}"
run() {  # cpu, GIME revision, tier
    local d="$W/$1-$2-$3"; mkdir -p "$d"; cp "$W/flagread.dsk" "$d/"; rm -f "$d/screen.txt"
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
Disk#0=$d/flagread.dsk
INI
    env "$3" VCC_INI="$d/run.ini" VCC_SHOT_TEXT="$d/screen.txt" "$BIN" "$HOME/roms/coco3.rom" 4000 \
        $'LOADM"FLAGREAD"\n~~~~~~~~~~EXEC\n' >/dev/null 2>&1 || true
    local got; got="$(grep -E '^ *[0-9]+( +[0-9]+){8} *$' "$d/screen.txt" | xargs)"
    if [ "$1" = 0 ]; then
        [ "$got" = "1 6 6 0 5 5 1 6 6" ] && return
    else
        set -- $1 $2 $3 $got
        [ $# = 12 ] && [ "$4 $5 $6" = "${10} ${11} ${12}" ] && return
    fi
    echo "  FAIL: cpu $1, GIME $2, $3: ${got:-nothing}"; return 1
}
pids=()
for cpu in 0 1; do for rev in 0 1; do for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1; do
    run $cpu $rev $tier & pids+=($!)
done; done; done
fail=0; for p in "${pids[@]}"; do wait $p || fail=1; done
[ $fail = 0 ] || exit 1
echo "  ok: both CPUs, 1986 and 1987, all tiers"
echo "flagread: PASS"
