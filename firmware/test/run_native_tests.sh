#!/usr/bin/env bash
# Builds and runs the native tests with plain g++ (no PlatformIO needed).
set -euo pipefail
cd "$(dirname "$0")/.."
out="${TMPDIR:-/tmp}/sorter_native_tests"
"${CXX:-g++}" -std=c++17 -Wall -Wextra -O1 -I test/shim \
  test/test_native/test_main.cpp src/protocol.cpp -o "$out"
"$out"
