// Host-only STUB of Arduino-ESP32 Preferences (see Arduino.h stub).
#pragma once
#include <cmath>
#include <cstddef>

class Preferences {
 public:
  bool begin(const char*, bool) { return true; }
  bool getBool(const char*, bool d) { return d; }
  double getDouble(const char*, double d) { return d; }
  size_t putBool(const char*, bool) { return 1; }
  size_t putDouble(const char*, double) { return 8; }
};
