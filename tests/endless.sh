#!/bin/bash
# A text picture without an end, tests/guest/endless.asm, for long enough that
# the row address passes the end of the largest memory. It must be drawn from
# inside video memory; reading past it crashes, though not on every run.
# Takes the program to run, build/vcc-headless if none is given.
set -euo pipefail
cd "$(dirname "$0")/.."
VCC=${1:-build/vcc-headless}
tools/coco-run --headless --frames 1 tests/guest/endless.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/endless"
run() {  # cpu ramsize mode
    local d="$W/$1-$2-$3"
    mkdir -p "$d"; cp "$W/endless.dsk" "$d/"; rm -f "$d/shot.bmp"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$1
[Memory]
RamSize=$2
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/endless.dsk
INI
    local status=0
    VCC_INI="$d/run.ini" VCC_SHOT_FILE="$d/shot.bmp" "$VCC" "$HOME/roms/coco3.rom" 6000 \
        $'LOADM"ENDLESS"\n~~~~~~~~~~POKE12544,'"$3"$':EXEC\n~~' >"$d/out" 2>&1 || status=$?
    echo $status >"$d/status"
}
for cpu in 0 1; do
    for ram in 1 2; do for mode in 64 69 85; do run $cpu $ram $mode & done; done
    wait
done
for cpu in 0 1; do for ram in 1 2; do for mode in 64 69 85; do
python3 - "$W/$cpu-$ram-$mode" "cpu $cpu, RamSize $ram, \$FF99=$mode" <<'PY'
import sys
where, name = sys.argv[1:]
status = open(where + "/status").read().strip()
if status != "0":
    sys.exit(f"  FAIL: {name}: exit status {status}")
d = open(where + "/shot.bmp", "rb").read()[54:]
# The picture reaches the bottom of the window, so it had no end.
if len({d[y*2*2560 + x*4:y*2*2560 + x*4 + 3] for y in range(218, 240) for x in range(64, 576)}) < 2:
    sys.exit(f"  FAIL: {name}: the picture ended")
PY
done; done; done
echo "  ok: both CPUs, 512K and 2M, 32, 40 and 80 columns"
echo "endless: PASS"
