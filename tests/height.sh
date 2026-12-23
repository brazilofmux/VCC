#!/bin/bash
# Picture height: runs tests/guest/height.asm, on both CPUs, and checks that a
# picture has its marked lines on the right rows of the window, and that after
# changing only the height ($FF99) nothing of the old picture is left: the
# screen must be the one that height gives when it is set first.
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run --headless --frames 1 tests/guest/height.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/height"
run() {  # name cpu keys
    mkdir -p "$W/$1"; cp "$W/height.dsk" "$W/$1/"; rm -f "$W/$1/shot.bmp"
    cat > "$W/$1/run.ini" <<INI
[CPU]
CpuType=$2
[Memory]
RamSize=2
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$W/$1/height.dsk
INI
    VCC_INI="$W/$1/run.ini" VCC_SHOT_FILE="$W/$1/shot.bmp" build/vcc-headless "$HOME/roms/coco3.rom" 1800 \
        $'LOADM"HEIGHT"\n~~~~~~~~~~EXEC\n~~~~'"$3" >/dev/null 2>&1 || true
}
for cpu in 0 1; do
    for k in 1 2 4 41 42 21 24 12 14; do run $cpu-$k $cpu "${k:0:1}~~~~${k:1}" & done
    wait
done
python3 - "$W" <<'PY'
import sys
def shot(name):
    d = open(f"{sys.argv[1]}/{name}/shot.bmp", "rb").read()[54:]
    return [d[y*640*4:(y+1)*640*4] for y in range(0, 480, 2)]
for cpu in "01":
    fresh = {k: shot(f"{cpu}-{k}") for k in "124"}
    for k, top, height in ("1", 25, 192), ("2", 19, 199), ("4", 8, 225):
        s = fresh[k]
        rows = [y for y in range(240) if s[y] != s[0]]
        if not rows or (rows[0], rows[-1]) != (top, top + height - 1):
            sys.exit(f"  FAIL: cpu {cpu}, {height} lines: picture on rows {rows[:1]}..{rows[-1:]}, want {top}..{top + height - 1}")
    for k in "41", "42", "21", "24", "12", "14":
        got = shot(f"{cpu}-{k}")
        bad = [y for y in range(240) if got[y] != fresh[k[1]][y]]
        if bad:
            sys.exit(f"  FAIL: cpu {cpu}, height key {k[0]} then {k[1]}: {len(bad)} rows left over, from {bad[0]}")
    print(f"  ok: cpu {cpu}, 192, 199 and 225 lines, and changes between them")
PY
echo "height: PASS"
