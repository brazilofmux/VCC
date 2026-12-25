#!/bin/bash
# Changing the monitor (F6) must give the picture a start with that monitor
# gives, the border too. The border used to keep the old monitor's colours until
# a program wrote it again. (The artifact colours of PMODE 4 are only in the
# Windows program, so this does not test them.)
set -euo pipefail
cd "$(dirname "$0")/.."
BIN="${1:-build/vcc-headless}"
W="${TMPDIR:-/tmp}/coco-run/monitor"; mkdir -p "$W"
one() {     # name, program
    local w="$W/$1"; mkdir -p "$w"
    cat > "$w/run.ini" <<INI
[CPU]
CpuType=0
[Memory]
RamSize=1
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
INI
    run() {     # picture, frames at which to change the monitor
        env VCC_MONITOR_FRAMES="$2" VCC_INI="$w/run.ini" VCC_SHOT_FILE="$w/$1.bmp" \
            "$BIN" "$HOME/roms/coco3.rom" 1300 "$prog" >/dev/null 2>&1
    }
    prog="$2"$'\nRUN\n'
    run first -1; run second 0; run tosecond 1200; run tofirst 0,1200
    python3 - "$w" "$1" <<'PY'
import sys
w, name = sys.argv[1:]
read = lambda n: open(f"{w}/{n}.bmp", 'rb').read()[54:]
def bad(a, b): return sum(a[i:i+4] != b[i:i+4] for i in range(0, len(a), 4))
a, b = read("first"), read("second")
if a == b: sys.exit(f"  FAIL: {name}: the monitor makes no difference")
for m, want in (("first", a), ("second", b)):
    n = bad(read(f"to{m}"), want)
    if n: sys.exit(f"  FAIL: {name}: {n} dots differ after a change to the {m} monitor")
print(f"  ok: {name}")
PY
}
pids=()
one width40 '10 WIDTH40:CLS3:PRINT"HELLO"
20 GOTO20' & pids+=($!)
one width80 '10 WIDTH80:CLS3:PRINT"HELLO"
20 GOTO20' & pids+=($!)
one pmode3 '10 PMODE3,1:PCLS:SCREEN1,0:CIRCLE(128,96),50,3
20 GOTO20' & pids+=($!)
one pmode4 '10 PMODE4,1:PCLS1:SCREEN1,0:CIRCLE(128,96),50,0
20 GOTO20' & pids+=($!)
one hscreen2 '10 HSCREEN2:POKE&HFF9A,36:HCIRCLE(160,96),50,3
20 GOTO20' & pids+=($!)
one text64 '10 POKE&HFF22,64
20 GOTO20' & pids+=($!)
one text72 '10 POKE&HFF22,72
20 GOTO20' & pids+=($!)
fail=0; for p in "${pids[@]}"; do wait "$p" || fail=1; done
[ $fail = 0 ] || exit 1
echo "monitor: PASS"
