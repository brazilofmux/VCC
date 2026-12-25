#!/bin/bash
# Writing 0 to $FF92 or $FF93 leaves the GIME's interrupt flags alone: only a
# read clears them, in the gates of both chips. CLR reads first on the 6809, so
# it does clear them. The 6309 core's CLR doesn't read (not measured), so there
# the write of 0 still clears them.
set -euo pipefail
cd "$(dirname "$0")/.."
BIN="${1:-build/vcc-headless}"
W="${TMPDIR:-/tmp}/coco-run/flagzero"; mkdir -p "$W"
one() {     # cpu, tier, wanted
    local w="$W/$1-$2"; mkdir -p "$w"
    printf '[CPU]\nCpuType=%s\n[Memory]\nRamSize=1\n[Misc]\nExternalBasicImage=%s\nCartAutoStart=0\n' "$1" "$HOME/roms/coco3.rom" > "$w/run.ini"
    # '~' waits: BASIC misses a key right after a long line. 14000: CLR $FF92, RTS; 14010: CLR $FF93, RTS
    env "$2" VCC_INI="$w/run.ini" VCC_SHOT_TEXT="$w/out.txt" "$BIN" "$HOME/roms/coco3.rom" 3000 \
'10 FORI=0TO3:READA:POKE14000+I,A:NEXT:FORI=0TO3:READA:POKE14010+I,A:NEXT
~20 DATA 127,255,146,57,127,255,147,57
~30 CLS:FORP=65426TO65427
~40 X=PEEK(P):POKEP,8:FORT=1TO50:NEXT:POKEP,0:A=PEEK(P):B=PEEK(P)
~50 X=PEEK(P):POKEP,8:FORT=1TO50:NEXT:EXEC14000+(P-65426)*10:C=PEEK(P)
~60 PRINT"R";A;B;C:NEXT
~RUN
' >/dev/null 2>&1
    local got; got="$(grep -o 'R  *[0-9]*  *[0-9]*  *[0-9]*' "$w/out.txt" | tr -s ' ' | tr '\n' ';')"
    [ "$got" = "$3;$3;" ] || { echo "  FAIL: cpu $1 $2: got '$got', want '$3' twice"; return 1; }
    echo "  ok: cpu $1 $2"
}
pids=()
for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1; do
    one 0 $tier "R 8 0 0" & pids+=($!)
    one 1 $tier "R 0 0 0" & pids+=($!)
done
fail=0; for p in "${pids[@]}"; do wait "$p" || fail=1; done
[ $fail = 0 ] || exit 1
echo "flagzero: PASS"
