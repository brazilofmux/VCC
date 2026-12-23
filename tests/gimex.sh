#!/bin/bash
# GIME-X ([CPU] GimeX=1): runs tests/guest/gimex.asm on both CPUs and every
# tier, and checks
#  1. the version register, the memory data port and its pointers
#  2. code patched through the data port runs patched, even once compiled
#  3. the 256 color, 320 byte wide screen: every line shows the same 256
#     colors in order, and every tier draws the same picture
#  4. with GimeX off none of the ports answer
# and that [CPU] GimeRevision=1 makes the timer one line shorter (1987 GIME).
# The expected values are upstream VCC's rules, not real hardware.
set -euo pipefail
cd "$(dirname "$0")/.."
bad() { echo "  FAIL: $1"; exit 1; }
W="${TMPDIR:-/tmp}/coco-run"
VCC=${VCC_BIN:-build/vcc-headless}
tools/coco-run tests/guest/gimex.asm >/dev/null 2>&1

run() {  # name cpu gimex tier
    local d="$W/gimex/$1"; mkdir -p "$d"; cp "$W/gimex/gimex.dsk" "$d/disk.dsk"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$2
GimeX=$3
[Memory]
RamSize=2
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/disk.dsk
INI
    env "$4" VCC_INI="$d/run.ini" VCC_SHOT_TEXT="$d/text.txt" $VCC "$HOME/roms/coco3.rom" 1500 \
        $'LOADM"GIMEX"\n~~~~~~EXEC\n' >/dev/null 2>&1
    [ "$3" = 0 ] || env "$4" VCC_INI="$d/run.ini" VCC_SHOT_FILE="$d/shot.bmp" $VCC "$HOME/roms/coco3.rom" 2500 \
        $'LOADM"GIMEX"\n~~~~~~EXEC\n~~~~~~X' >/dev/null 2>&1
}
text() { grep -E '^[VDPE][0-9]' "$W/gimex/$1/text.txt" | tr -d ' ' | tr '\n' ' '; }

run off 1 0 X=1 &
n=0
for t in "0 X=1" "0 VCC_NO_BURST=1" "1 X=1" "1 VCC_NO_JIT=1" "1 VCC_NO_BURST=1"; do
    read -r cpu tier <<< "$t"; run t$n $cpu 1 $tier & n=$((n+1))
done
wait
for i in 0 1 2 3 4; do
    [ "$(text t$i)" = "V67 D151 P3 P7 E4 " ] || bad "run $i: got $(text t$i)"
    cmp -s "$W/gimex/t0/shot.bmp" "$W/gimex/t$i/shot.bmp" || bad "run $i draws a different picture"
done
echo "  ok: version, data port, patched code (both CPUs, all tiers)"
[ "$(text off)" = "V0 D0 P3 P3 E$(text off | sed 's/.*E//')" ] || bad "GimeX off: got $(text off)"
echo "  ok: off by default"

python3 - "$W/gimex/t0/shot.bmp" <<'P'
import struct, sys
b = open(sys.argv[1], 'rb').read()
off, w, h, bpp = struct.unpack_from('<I', b, 10)[0], *struct.unpack_from('<ii', b, 18), struct.unpack_from('<H', b, 28)[0]
n = bpp // 8; stride = (w * n + 3) & ~3
row = lambda y: [b[off + (h - 1 - y if h > 0 else y) * stride + x * n:][:3] for x in range(w)]
H = abs(h); I = [0, 36, 73, 109, 146, 182, 219, 255]
def color(v):
    g = lambda i: v >> i & 1
    return bytes((I[g(5) * 4 + g(2) * 2], I[g(6) * 4 + g(3) * 2 + g(0)], I[g(7) * 4 + g(4) * 2 + g(1)]))
want = [color(x // 2 & 255) for x in range(640)]
good = sum(row(y) == want for y in range(H))
# lines step 320 bytes: 1.25 times through the colors, but each starts at 0
if good != 384: sys.exit(f"  FAIL: {good} of 384 screen lines show the 256 colors")
P
echo "  ok: 256 color screen"

period() { COCO_CPU_KEYS=GimeRevision=$1 tools/coco-run --headless --frames 2500 tests/guest/gimetmr.asm 2>&1 |
    grep '^A[0-9]' | tr -c '0-9\n' ' ' | awk '{print $2+$3+$4}'; }
a=$(period 0); b=$(period 1); d=$((a-b))   # three periods, 57/18 polls each
[ $d -ge 7 ] && [ $d -le 13 ] || bad "1987 GIME timer: $d polls shorter over three periods, want about 9"
echo "  ok: 1986 and 1987 timer"
echo "gimex: PASS"
