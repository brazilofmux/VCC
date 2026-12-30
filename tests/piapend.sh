#!/bin/bash
# A PIA interrupt that is switched on while its flag is already set comes at
# once, for horizontal ($FF01) and field sync ($FF03): the 6821 data sheet, and
# seen for $FF01 on two real 1987 CoCo 3s (tests/edges.sh).
set -euo pipefail
cd "$(dirname "$0")/.."
for cpu in 0 1; do for tier in X=1 VCC_NO_JIT=1 VCC_NO_BURST=1; do
    got=$(env "$tier" COCO_CPU=$cpu tools/coco-run --headless --frames 2000 tests/guest/piapend.asm 2>/dev/null | grep -E '^ *P[01]{2}' | tr -d ' ' || true)
    [ "$got" = P11 ] || { echo "  FAIL: cpu $cpu, $tier: ${got:-nothing}, want P11"; exit 1; }
done; done
echo "  ok: both CPUs, all tiers"
echo "piapend: PASS"
