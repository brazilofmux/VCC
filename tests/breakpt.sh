#!/bin/bash
# A breakpoint stops the CPU inside a frame, and the frame must still end: VCC
# used to hang there. Stops at $3002 in a small loop, steps three times, goes
# on, and does it all again. VCC_BREAK is in headless/main.cpp.
set -euo pipefail
cd "$(dirname "$0")/.."
W="${TMPDIR:-/tmp}/vcc-breakpt"; mkdir -p "$W"
KEYS=$'10 FOR I=0 TO 6:READ A$:POKE &H3000+I,VAL("&H"+A$):NEXT:EXEC &H3000\n20 DATA 12,12,4C,12,12,20,F9\nRUN\n'
for cpu in 0 1; do
    cat > "$W/$cpu.ini" <<INI
[CPU]
CpuType=$cpu
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
INI
    for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1; do
        got="$(env "$tier" VCC_INI="$W/$cpu.ini" VCC_BREAK=3002 VCC_BREAK_FRAME=3000 VCC_FRAMESKIP=100 \
               timeout 60 build/vcc-headless "$HOME/roms/coco3.rom" 3200 "$KEYS" 2>/dev/null |
               grep '^BREAK' | cut -d' ' -f2 | xargs || true)"
        [ "$got" = "3002 3003 3004 3005 3002 3003 3004 3005" ] ||
            { echo "  FAIL: cpu $cpu $tier: ${got:-hung or never stopped}"; exit 1; }
    done
    echo "  ok: cpu $cpu, all tiers"
done
echo "breakpt: PASS"
