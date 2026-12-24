#!/bin/bash
# Craig Allsop's CT3, "GIME VIDEO & SYNC TESTS": 25 screens that paint over a
# checkerboard, timed from the PIA syncs, the GIME interrupts and the GIME
# timer. A screen passes if the orange covers the checkerboard exactly, as it
# does on a real CoCo 3 and in upstream VCC.
#
# His disk is not in this repository. Point VCC_CT3_DISK at it (default
# ~/coco/ct3/ctst.dsk); without it this test is skipped.
#
# Usage: ct3.sh [emulator]      env: CPUS="0 1", VCC_ROM, VCC_NO_JIT=1 etc.
set -euo pipefail
cd "$(dirname "$0")/.."
DISK="${VCC_CT3_DISK:-$HOME/coco/ct3/ctst.dsk}"
BIN="${1:-build/vcc-headless}"
ROM="${VCC_ROM:-$HOME/roms/coco3.rom}"
[ -f "$DISK" ] || { echo "ct3: SKIPPED (no $DISK)"; exit 0; }
W="$(mktemp -d)"; trap 'rm -rf "$W"' EXIT

shot() {  # cpu name keys: each run has its own disk and settings
    local d="$W/$1-$2"; mkdir -p "$d"; cp "$DISK" "$d/ct3.dsk"
    printf '[CPU]\nCpuType=%s\nGimeRevision=%s\n[Memory]\nRamSize=2\n[Misc]\nExternalBasicImage=%s\nCartAutoStart=0\n[Module]\nOnBoot=fd502.dll\n[FD-502]\nDiskRom=1\nDisk#0=%s\n' \
        "$1" "$REV" "$ROM" "$d/ct3.dsk" > "$d/run.ini"
    VCC_INI="$d/run.ini" VCC_SHOT_FILE="$W/$1-$2.bmp" \
        "$BIN" "$ROM" "${4:-5000}" "$3" >/dev/null 2>&1
}
# REV=1 runs it as a 1987 GIME. CT3 notices and changes its delays. Its second
# set is left out then: the longer handler no longer fits the 3 and 6 cycle
# loops it interrupts, so those pictures move from frame to frame.
REV="${REV:-0}"; SETS="1:7 2:9 3:9"; [ "$REV" = 0 ] || SETS="1:7 3:9"
for cpu in ${CPUS:-0 1}; do
    for s in $SETS; do
        keys=$'LOADM"CT3"\n~~~~~~~~~~EXEC\n~~~~~~'${s%:*}
        for n in $(seq "${s#*:}"); do
            shot $cpu "${s%:*}-$n" "$keys" &
            # 3.4 and 3.5 step through nine delays, 40 frames each: see them all
            case "$s$n" in 3:9[45])
                for f in 5040 5080 5120 5160 5200 5240 5280 5320; do
                    shot $cpu "${s%:*}-$n-$f" "$keys" $f &
                done ;;
            # Frames in which a sound sample comes just before the timer
            3:92)
                for f in 5035 5150; do
                    VCC_AUDIO=1 shot $cpu "${s%:*}-$n-$f-sound" "$keys" $f &
                done ;;
            esac
            keys="$keys~~~~ "
        done
        wait
    done
done

python3 - "$W" "$REV" <<'PY'
import glob, os, struct, sys
LEFT, TOP, COLS, ROWS = 64, 25, 32, 16      # the 32 x 16 text screen
def load(f):                                # one letter per pixel, every other row
    d = open(f, "rb").read()
    off, = struct.unpack_from("<I", d, 10); w, h = struct.unpack_from("<ii", d, 18)
    n = struct.unpack_from("<H", d, 28)[0] // 8; stride = (w * n + 3) & ~3
    rows = [d[off + y * stride:off + y * stride + w * n] for y in range(abs(h))]
    if h > 0: rows.reverse()
    def kind(b, g, r):
        return "K" if max(b, g, r) < 40 else "O" if r > 200 and g < 140 else "G"
    return [[kind(*r[x * n:x * n + 3]) for x in range(w)] for r in rows[::2]]
def check(im):
    # Solid black cells belong to a checkerboard, text never fills one.
    solid = [[c for c in range(COLS) if all(im[TOP + r * 12 + y][LEFT + c * 16 + x] == "K"
              for y in (1, 3, 5, 7, 9, 10) for x in (0, 1, 5, 8, 12, 15))] for r in range(ROWS)]
    boards = []                             # first row, last row, first col, last col
    for r, cells in enumerate(solid):
        if len(cells) < 3: continue
        wide = max(cells) - min(cells) > 20
        if boards and boards[-1][1] == r and boards[-1][4] == wide:
            b = boards[-1]
            b[1] = r + 1; b[2] = min(b[2], *cells); b[3] = max(b[3], max(cells) + 1)
        else: boards.append([r, r + 1, min(cells), max(cells) + 1, wide])
    if not boards: return "no checkerboard"
    if sum(b[1] - b[0] for b in boards) >= ROWS - 3:   # full height, partly under text
        boards = [[0, ROWS, min(b[2] for b in boards), max(b[3] for b in boards), False]]
    bare = outside = 0
    for y, row in enumerate(im):
        for x, p in enumerate(row):
            r, c = (y - TOP) // 12, (x - LEFT) // 16
            inside = any(b[0] <= r < b[1] and b[2] <= c < b[3] for b in boards)
            bare += inside and p == "G"
            outside += (not inside) and p == "O"
    return f"{bare} pixels not painted, {outside} outside" if bare or outside else ""
bad = 0; shots = sorted(glob.glob(os.path.join(sys.argv[1], "*.bmp")))
for f in shots:
    cpu, name = os.path.basename(f)[:-4].split("-", 1)
    why = check(load(f))
    if why: bad += 1; print(f"  FAIL: {['6809', '6309'][int(cpu)]} screen {name}: {why}")
print(f"  {len(shots) - bad} of {len(shots)} screens exact")
sys.exit(bad != 0 or len(shots) % (43 if sys.argv[2] == '0' else 34) != 0 or not shots)
PY
echo "ct3: PASS"
