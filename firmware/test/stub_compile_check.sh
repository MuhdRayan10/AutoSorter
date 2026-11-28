#!/usr/bin/env bash
# Desktop syntax/type check of the Arduino-dependent sources against tiny
# stubs, for both LEDC API branches (core 2.x and 3.x).
# NOT a substitute for `pio run -e esp32s3`: it does not use the real ESP32
# headers, toolchain, or linker.
set -euo pipefail
cd "$(dirname "$0")/.."
CXX="${CXX:-g++}"
for major in 2 3; do
  "$CXX" -std=c++17 -Wall -Wextra -fsyntax-only -I test/arduino_stub \
    -DESP_ARDUINO_VERSION_MAJOR=$major src/main.cpp src/motion.cpp src/protocol.cpp
  echo "stub syntax check OK (ESP_ARDUINO_VERSION_MAJOR=$major)"
done
