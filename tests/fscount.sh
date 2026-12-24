#!/bin/bash
# How soon the CPU wakes from SYNC, tests/guest/fscount.asm. A real CoCo 3
# counts 1982 (Craig Allsop, running Luc Dion's GIMETST1); waking 16 clocks
# sooner makes it 1983.
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run --headless --frames 1 tests/guest/fscount.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/fscount"
for cpu in 0 1; do for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1; do
    d="$W/$cpu-$tier"; mkdir -p "$d"; cp "$W/fscount.dsk" "$d/"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$cpu
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/fscount.dsk
INI
    env "$tier" VCC_INI="$d/run.ini" VCC_SHOT_TEXT="$d/screen.txt" build/vcc-headless "$HOME/roms/coco3.rom" 1500 \
        $'LOADM"FSCOUNT"\n~~~~~~~~~~EXEC\n~~' >/dev/null 2>&1 || true
    n=$(grep -A1 'EXEC' "$d/screen.txt" | grep -oE '[0-9]+' | head -1 || true)
    [ "$n" = 1982 ] || { echo "  FAIL: cpu $cpu, $tier: counted '$n', want 1982"; exit 1; }
done; done
echo "  ok: both CPUs, all tiers"
echo "fscount: PASS"
