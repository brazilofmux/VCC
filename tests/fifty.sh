#!/bin/bash
# 50 Hz, $FF98 bit 3: the lines in a frame and where the picture is, also with
# the bit switched inside the frame, and that the window shows the same picture
# as at 60 Hz. The first three rows are measured on real chips (Luc Dion,
# Daniel Spears); the others follow from the gates of the 1986 die, which end
# a frame at the first count with all the bits of 261 or 312 in it.
set -euo pipefail
cd "$(dirname "$0")/.."
BIN="${1:-build/vcc-headless}"
tools/coco-run --headless --frames 1 tests/guest/fifty.asm >/dev/null 2>&1
W="${TMPDIR:-/tmp}/coco-run/fifty"
want="263 43 235 314 70 262 263 70 235 314 43 235 263 70 0 281 70 262 295 70 262 319 70 262"
run() {  # name, cpu, revision, tier, frames, keys
    local d="$W/$1"; mkdir -p "$d"; cp "$W/fifty.dsk" "$d/"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$2
GimeRevision=$3
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/fifty.dsk
INI
    env "$4" VCC_INI="$d/run.ini" VCC_SHOT_TEXT="$d/screen.txt" VCC_SHOT_FILE="$d/shot.bmp" \
        "$BIN" "$HOME/roms/coco3.rom" "$5" "$6" > "$d/log" 2>&1 || { echo "  FAIL: $1 crashed"; return 1; }
}
lines() {  # name, cpu, revision, tier, start: counts of a loop before EXEC
    run "$1" "$2" "$3" "$4" $((1200+${5:-0}*2)) $'LOADM"FIFTY"\n~~~~~~~~~~FORI=1TO'"${5:-0}"$':NEXT:EXEC\n~~' || return 1
    local got; got="$(sed -n '/:EXEC/,/^OK/p' "$W/$1/screen.txt" | sed '1d;$d' | tr -s ' \n' '  ' | sed 's/^ //;s/ $//')"
    [ "$got" = "$want" ] || { echo "  FAIL: $1: $got"; echo "        want $want"; return 1; }
}
fail=0; pids=()
for cpu in 0 1; do for rev in 0 1; do for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1; do
    lines "lines-$cpu-$rev-$tier" $cpu $rev $tier & pids+=($!)
done; done; for p in "${pids[@]}"; do wait $p || fail=1; done; pids=(); done
# A block can run past the end of the line that the bit is switched on, which
# depends on when the program starts.
for cpu in 0 1; do for start in 1 8 15 22 29 36 43 50 57 64 71 78 85 92 99 106; do
    lines "start-$cpu-$start" $cpu 0 X=1 $start & pids+=($!)
    [ ${#pids[@]} -lt 8 ] || { for p in "${pids[@]}"; do wait $p || fail=1; done; pids=(); }
done; done
# The picture: the same keys but for the bit, on a 32, 40 and 80 column screen.
# 80 columns has $FF98 = 3 and 192 lines, 40 the same: BASIC sets them itself.
i=0
for screen in "" "WIDTH40:" "WIDTH80:"; do i=$((i+1)); [ -z "$screen" ] && v="0 8" || v="3 11"
    for value in $v; do
        run "shot-$i-$value" 1 0 X=1 1500 $'10 '"$screen"$'CLS:PRINT"PICTURE"\n20 POKE65432,'"$value"$'\n30 GOTO30\nRUN\n~~' & pids+=($!)
    done
done
for p in "${pids[@]}"; do wait $p || fail=1; done
for i in 1 2 3; do
    [ $i = 1 ] && a=0 b=8 || { a=3; b=11; }
    cmp -s "$W/shot-$i-$a/shot.bmp" "$W/shot-$i-$b/shot.bmp" || { echo "  FAIL: screen $i differs at 50 Hz"; fail=1; }
    grep -q "PICTURE" "$W/shot-$i-$a/screen.txt" || { echo "  FAIL: screen $i shows no text"; fail=1; }
    grep -q "25.1s emulated" "$W/shot-$i-$a/log" || { echo "  FAIL: 60 Hz pace: $(grep emulated "$W/shot-$i-$a/log")"; fail=1; }
    grep -q "2[6-9]\.[0-9]s emulated" "$W/shot-$i-$b/log" || { echo "  FAIL: 50 Hz pace: $(grep emulated "$W/shot-$i-$b/log")"; fail=1; }
done
[ $fail = 0 ] || exit 1
echo "  ok: both CPUs, 1986 and 1987, all tiers, and the same picture at 50 Hz"
echo "fifty: PASS"
