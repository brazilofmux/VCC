#!/bin/bash
# The clock of the hard disk and SuperIDE cartridges: "read only" must keep a
# CoCo program from setting the host's clock. (It was the other way round.)
set -euo pipefail
cd "$(dirname "$0")/.."
W="$(mktemp -d)"; trap 'rm -rf "$W"' EXIT
"${CXX:-c++}" -std=c++17 -Ilibcommon -o "$W/rtc" tests/host/rtc.cpp
"$W/rtc"
echo "rtc: PASS"
