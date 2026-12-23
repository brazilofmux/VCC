#!/bin/bash
# When the GIME takes the start address ($FF9D) and the vertical scroll
# ($FF9C): runs tests/guest/startadr.asm as a 1986 and a 1987 GIME and looks
# for the last cycle after field sync at which a write still counts for the
# frame. Luc Dion measured 2960 for both on the 1986, 452 and 2961 on the 1987
# (github.com/Frozenbeefpie/gime-measurements, section 4), at 1.79 MHz, from
# the end of a SYNC. A few cycles either way are allowed: how he counts the
# ends is not known to the cycle.
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run --headless --frames 1 tests/guest/startadr.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/startadr"
run() {  # revision cpu tier mode delay
    local d="$W/$1-$2-$3-$4-$5"
    mkdir -p "$d"; cp "$W/startadr.dsk" "$d/"; rm -f "$d/shot.bmp"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$2
GimeRevision=$1
[Memory]
RamSize=2
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/startadr.dsk
INI
    env "$3" VCC_INI="$d/run.ini" VCC_SHOT_FILE="$d/shot.bmp" build/vcc-headless "$HOME/roms/coco3.rom" 2100 \
        $'LOADM"STARTADR"\n~~~~~~~~~~POKE12291,'"$4:POKE12292,$(($5 / 256)):POKE12293,$(($5 % 256))"$':EXEC\n~~' >/dev/null 2>&1 || true
}
NEAR=(-60 -8 -6 -5 -4 -3 -2 -1 0 1 2 3 4 5 6 8 60)
TIERS=(X=1 VCC_NO_JIT=1 VCC_NO_BURST=1)
for tier in "${TIERS[@]}"; do for cpu in 0 1; do
    for what in 0:0:2960 1:0:452 0:1:2960 1:1:2961; do
        IFS=: read -r rev mode at <<< "$what"
        for n in "${NEAR[@]}"; do run $rev $cpu "$tier" $mode $((at + n)) & done
    done
    wait
done; done
python3 - "$W" "${NEAR[@]}" -- "${TIERS[@]}" <<'PY'
import sys
W = sys.argv[1]; i = sys.argv.index("--")
near = list(map(int, sys.argv[2:i])); failed = False
def taken(path, mode):
    d = open(path, "rb").read()[54:]
    col = [d[(y*640 + 320)*4:(y*640 + 320)*4 + 3] for y in range(0, 480, 2)][8:233]
    if mode == 0:                       # page of colour 1 (red) or 2 (green)?
        kinds = set(col)
        if len(kinds) != 1: return None
        return col[0][2] < col[0][1]
    first = next(n for n in range(1, 225) if col[n] != col[0])
    return {8: False, 4: True}.get(first)
for tier in sys.argv[i+1:]:
    for cpu in "01":
        for rev, mode, at in (0, 0, 2960), (1, 0, 452), (0, 1, 2960), (1, 1, 2961):
            got = [taken(f"{W}/{rev}-{cpu}-{tier}-{mode}-{at + n}/shot.bmp", mode) for n in near]
            name = f"{1986 + rev} GIME, cpu {cpu}, {tier}, {'$FF9C' if mode else '$FF9D'}"
            if None in got or got != sorted(got, reverse=True) or not got[0] or got[-1]:
                print(f"  FAIL: {name}: writes taken {got}"); failed = True; continue
            last = near[got.index(False) - 1]
            if abs(last) > 4:
                print(f"  FAIL: {name}: last write taken at {at + last}, want {at}"); failed = True
            elif tier == "X=1": print(f"  {name}: last write taken at {at + last}, measured {at}")
if failed: sys.exit(1)
print("  ok: both CPUs, all tiers")
PY
echo "startadr: PASS"
