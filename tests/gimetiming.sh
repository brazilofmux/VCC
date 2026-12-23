#!/bin/bash
# The GIME's frame in GimeTiming.h against the line counter of the 1986 die.
set -euo pipefail
cd "$(dirname "$0")/.."
W="$(mktemp -d)"; trap 'rm -rf "$W"' EXIT
"${CXX:-c++}" -std=c++17 -Wall -Wextra -o "$W/gimetiming" tests/host/gimetiming.cpp
"$W/gimetiming"
echo "gimetiming: PASS"
