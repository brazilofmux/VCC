#!/bin/bash
# Height settings changed inside the frame: runs tests/guest/heightmx.asm and
# checks which rows of the window show the picture, and in how many of 100
# frames the vertical border interrupt comes. Cases 0 to 6 are Luc Dion's
# measurements of a 1986 and a 1987 (github.com/Frozenbeefpie/
# gime-measurements, section 13); 7 and 8 follow from the same rule, that the
# picture starts and ends only on the very line that the setting names. The
# window begins 18 lines after field sync.
set -euo pipefail
cd "$(dirname "$0")/.."
tools/coco-run --headless --frames 1 tests/guest/heightmx.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/heightmx"
run() {  # name cpu env case frames exec
    mkdir -p "$W/$1"; cp "$W/heightmx.dsk" "$W/$1/"; rm -f "$W/$1"/{shot.bmp,screen.txt}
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
Disk#0=$W/$1/heightmx.dsk
INI
    env "$3" VCC_INI="$W/$1/run.ini" VCC_SHOT_FILE="$W/$1/shot.bmp" VCC_SHOT_TEXT="$W/$1/screen.txt" \
        build/vcc-headless "$HOME/roms/coco3.rom" $5 \
        $'LOADM"HEIGHTMX"\n~~~~~~~~~~POKE12544,'"$4"$':'"$6"$'\n~~' >/dev/null 2>&1 || true
}
TIERS=(X=1 VCC_NO_JIT=1 VCC_NO_BURST=1 VCC_FRAMESKIP=3)
for cpu in 0 1; do for tier in "${TIERS[@]}"; do
    for c in 0 1 2 3 4 5 6 7 8; do
        run "$cpu-$tier-$c-a" $cpu "$tier" $c 1803 EXEC &
        run "$cpu-$tier-$c-n" $cpu "$tier" $c 2103 EXEC12291 &
    done
    wait
done; done
for cpu in 0 1; do for tier in "${TIERS[@]}"; do
python3 - "$W/$cpu-$tier" "cpu $cpu, $tier" <<'PY'
import re, sys
where, name = sys.argv[1:]
#        first line, end line, interrupts in 100 frames
want = [(43, 235, 100), (26, 251, 100), (26, 235, 100), (43, 251, 100), (43, 251, 100),
        (18, 258, 0), (None, None, 0), (18, 258, 0), (None, None, 0)]
for c, (first, end, count) in enumerate(want):
    d = open(f"{where}-{c}-a/shot.bmp", "rb").read()[54:]
    px = lambda x, y: d[(y*640 + x)*4:(y*640 + x)*4 + 3]
    blue = b"\xff\x00\x00"
    rows = [y for y in range(240) if any(px(x, 2*y)[2] or px(x, 2*y)[1] for x in range(100, 540, 8))]
    got = (rows[0] + 18, rows[-1] + 19, len(rows)) if rows else (None, None, 0)
    if got != (first, end, end - first if first else 0):
        sys.exit(f"  FAIL: {name}, case {c}: picture on lines {got}, want {first} to {end}")
    text = open(f"{where}-{c}-n/screen.txt", encoding="utf-8").read()
    n = re.findall(r"EXEC12291\s+(\d+)", text)
    if n != [str(count)]:
        sys.exit(f"  FAIL: {name}, case {c}: {n} vertical border interrupts in 100 frames, want {count}")
PY
echo "  ok: cpu $cpu, $tier"
done; done
echo "heightmx: PASS"
