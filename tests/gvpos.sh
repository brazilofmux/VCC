#!/bin/bash
# The first and last line of the picture, counted from field sync through the
# border interrupts: Daniel Spears' GVPOS, on a disk from Craig Allsop. Wanted
# is what a real 1987 GIME shows. On every line it asks $FF93 for the vertical
# border, early (E) and late (L), so it also checks that the edge shows there
# at once. Then the lines in a frame, at 60 and 50 Hz.
set -euo pipefail
cd "$(dirname "$0")/.."
DISK="${VCC_GTIMING:-$HOME/Downloads/GTIMING.DSK}"
[ -f "$DISK" ] || { echo "gvpos: SKIPPED (no $DISK)"; exit 0; }
W="$(mktemp -d)"; trap 'rm -rf "$W"' EXIT
want="002C/00EB/0107 002B/00EB/0107 002A/00F0/0107 0029/00F0/0107 001B/00FB/0107 001A/00FB/0107 "
want+="0047/0106/013A 0046/0106/013A 0043/010B/013A 0042/010B/013A 0036/0116/013A 0035/0116/013A "
want+="0047/0106/013A 0046/0106/013A "
for cpu in 0 1; do for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1; do
    d="$W/$cpu-$tier"; mkdir "$d"; cp "$DISK" "$d/d.dsk"
    cat > "$d/run.ini" <<INI
[CPU]
CpuType=$cpu
GimeRevision=1
[Misc]
ExternalBasicImage=$HOME/roms/coco3.rom
CartAutoStart=0
[Module]
OnBoot=fd502.dll
[FD-502]
DiskRom=1
Disk#0=$d/d.dsk
INI
    env "$tier" VCC_INI="$d/run.ini" VCC_SHOT_TEXT="$d/screen.txt" build/vcc-headless "$HOME/roms/coco3.rom" 2400 \
        $'LOADM"GVPOS"\n~~~~~~~~~~EXEC\n~~' >/dev/null 2>&1 || true
    got="$(awk '/^S[1-7] / { printf "%s/%s/%s ", $5, $6, $7 }' "$d/screen.txt")"
    [ "$got" = "$want" ] || { echo "  FAIL: cpu $cpu, $tier: $got"; echo "        want $want"; exit 1; }
done; done
echo "  ok: both CPUs, all tiers"
echo "gvpos: PASS"
