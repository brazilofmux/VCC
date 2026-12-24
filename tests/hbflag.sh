#!/bin/bash
# The horizontal border's interrupt flag, sampled through a line at 1.79 MHz, and
# reads that clear the field sync flag: tests/guest/hbflag.asm. The flag shows for
# 55 of 114 cycles ($37), the first 50 ($32) waits after horizontal sync on a 1986
# GIME and 49 on a 1987. CLR $FF02 clears the flag, as it reads first, and so do
# loads of $FF06 and $FF0A, but not of $FF1E. All as Luc Dion's GIMESCOR has it
# from real CoCo 3s with a 6809. CLR has not been measured on a 6309 and is left
# out there.
# Takes the program to run, build/vcc-headless if none is given.
set -euo pipefail
cd "$(dirname "$0")/.."
COCO_CPU=0 tools/coco-run --headless --frames 1 tests/guest/hbflag.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/hbflag"; BIN="${1:-build/vcc-headless}"
run() {  # cpu, GIME revision, tier
    local d="$W/$1-$2-$3"; mkdir -p "$d"; cp "$W/hbflag.dsk" "$d/"; rm -f "$d/screen.txt"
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
Disk#0=$d/hbflag.dsk
INI
    env "$3" VCC_INI="$d/run.ini" VCC_SHOT_TEXT="$d/screen.txt" "$BIN" "$HOME/roms/coco3.rom" 2400 \
        $'LOADM"HBFLAG"\n~~~~~~~~EXEC\n~~' >/dev/null 2>&1 || true
    local got clear=00; got="$(grep -oE '^[0-9A-F]{14}' "$d/screen.txt" || true)"
    [ "$1" = 0 ] || clear="${got:4:2}"
    [ "$got" = "37$([ "$2" = 0 ] && echo 32 || echo 31)${clear}00000080" ] && return
    echo "  FAIL: cpu $1, GIME $2, $3: ${got:-nothing}"; return 1
}
pids=()
for cpu in 0 1; do for rev in 0 1; do for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1 VCC_FRAMESKIP=100; do
    run $cpu $rev $tier & pids+=($!)
done; done; done
fail=0; for p in "${pids[@]}"; do wait $p || fail=1; done
[ $fail = 0 ] || exit 1
echo "  ok: both CPUs, 1986 and 1987, all tiers"
echo "hbflag: PASS"
