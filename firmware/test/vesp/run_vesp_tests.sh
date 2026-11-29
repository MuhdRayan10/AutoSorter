#!/usr/bin/env bash
# Builds the virtual ESP32 (real src/main.cpp on the desktop, serial = a pty)
# and runs the firmware stress test and the laptop end-to-end test against it.
# Needs: a C++17 compiler ($CXX, default g++), python3 with numpy, pillow, pyserial
# ($PYTHON, default python3). Takes a few minutes. Logic only: no real ESP32,
# USB, LEDC timing, servo or camera is involved.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
fw="$(cd "$here/../.." && pwd)"
out="${VESP_OUT:-$here/out}"
mkdir -p "$out"
"${CXX:-g++}" -std=c++17 -O1 -Wall -Wno-unused-parameter -I "$here/stub" -I "$fw/src" \
  -DESP_ARDUINO_VERSION_MAJOR=3 "-DFW_MAIN=\"$fw/src/main.cpp\"" \
  "$here/vesp_main.cpp" "$fw/src/motion.cpp" "$fw/src/protocol.cpp" -o "$out/vesp"
export VESP_OUT="$out"
cd "$here"
status=0
"${PYTHON:-python3}" stress_fw.py | tee "$out/stress_fw.log" | grep -E "^(FAIL|A:|[0-9]+ checks)" || status=1
"${PYTHON:-python3}" e2e.py | tee "$out/e2e.log" | grep -E "^(ok|FAIL|[0-9]+ checks)" || status=1
grep -q " 0 failed" "$out/stress_fw.log" && grep -q " 0 failed" "$out/e2e.log" || status=1
echo "logs and per-tick traces: $out"
exit $status
