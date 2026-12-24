#!/bin/bash
# The GIME timer against 754 cases that Luc Dion recorded on real 1986 and 1987
# chips, 180 samples each: github.com/Frozenbeefpie/gime-twins, a copy of which
# is wanted in ~/gime-twins or $GIME_TWINS. The cases go through the real event
# and slice code, see tests/host/gimetimes.cpp.
set -euo pipefail
cd "$(dirname "$0")/.."
CASES="${GIME_TWINS:-$HOME/gime-twins}/tests/cases"
[ -d "$CASES" ] || { echo "gimetimes: SKIPPED (no $CASES)"; exit 0; }
cmake --build build --target vcc-gimetimes >/dev/null
W="$(mktemp -d)"; trap 'rm -rf "$W"' EXIT
for rev in 0 1; do
    printf '[CPU]\nCpuType=0\nGimeRevision=%s\n[Misc]\nExternalBasicImage=%s\nCartAutoStart=0\n' $rev "$HOME/roms/coco3.rom" > "$W/$rev.ini"
done
fail=0
for rev in 0 1; do for speed in "F -1" "S 0"; do
    VCC_INI="$W/$rev.ini" build/vcc-gimetimes $((1986+rev)) $speed v "$CASES"/*.txt > "$W/out" 2>&1 || fail=1
    grep -E "^  19|^      |exact" "$W/out" | sed 's/^/  /' || true
done; done
[ $fail = 0 ] || { echo "  FAIL"; exit 1; }
echo "gimetimes: PASS"
