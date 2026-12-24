#!/bin/bash
# Blinking text follows the GIME timer: it changes with every second interrupt
# of the timer, whether they are enabled or not, and stands still without them
# (measured by Luc Dion on both chips, and read on the 1986 die).
set -euo pipefail
cd "$(dirname "$0")/.."
W="$(mktemp -d)"; trap 'rm -rf "$W"' EXIT
printf '[CPU]\nCpuType=1\n[Misc]\nExternalBasicImage=%s\nCartAutoStart=0\n' "$HOME/roms/coco3.rom" > "$W/run.ini"
shot() {  # name, frames, timer value: high and low byte
    VCC_INI="$W/run.ini" VCC_SHOT_FILE="$W/$1-$2.bmp" build/vcc-headless "$HOME/roms/coco3.rom" "$2" \
        $'10 WIDTH40:ATTR3,2,B:PRINT"BLINK"\n20 POKE65429,'"$4"$':POKE65428,'"$3"$'\n30 GOTO30\nRUN\n~~' >/dev/null 2>&1
}
# 1000 lines to a count of 998: two of them are 7.6 frames.
for f in $(seq 1200 1215); do shot stopped $f 0 0 & shot running $f 3 230 & [ $((f % 4)) = 3 ] && wait; done; wait
kinds() { md5sum "$W/$1"-*.bmp 2>/dev/null | cut -d' ' -f1 || md5 -q "$W/$1"-*.bmp; }
changes() { kinds "$1" | uniq | wc -l | tr -d ' '; }
s=$(changes stopped) r=$(changes running)
[ "$s" = 1 ] || { echo "  FAIL: blinks $((s-1)) times in 16 frames with the timer stopped"; exit 1; }
[ "$r" = 3 ] || [ "$r" = 2 ] || { echo "  FAIL: $((r-1)) changes in 16 frames, want 1 or 2"; exit 1; }
[ "$(kinds running | sort -u | wc -l | tr -d ' ')" = 2 ] || { echo "  FAIL: not two pictures"; exit 1; }
echo "blink: PASS"
