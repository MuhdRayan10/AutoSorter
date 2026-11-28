#!/usr/bin/env bash
# Builds and runs the host-side state-machine simulation (test/sim).
# Logic only: real LEDC output, timing and servos are NOT exercised.
set -euo pipefail
cd "$(dirname "$0")/.."
out="${TMPDIR:-/tmp}/sorter_sim"
"${CXX:-g++}" -std=c++17 -Wall -Wextra -O1 -I test/arduino_stub \
  -DESP_ARDUINO_VERSION_MAJOR=3 test/sim/sim_main.cpp src/motion.cpp src/protocol.cpp -o "$out"
"$out"
