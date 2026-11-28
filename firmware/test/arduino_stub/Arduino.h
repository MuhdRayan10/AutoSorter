// Host-only STUB of the few Arduino-ESP32 APIs the firmware uses.
// Purpose: syntax/type-check main.cpp and motion.cpp with a desktop compiler
// (test/stub_compile_check.sh). This is NOT an ESP32 build and proves nothing
// about LEDC behaviour, timing, or the real core headers.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#define OUTPUT 1
#define LOW 0
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
extern uint32_t g_stub_millis;
inline uint32_t millis() { return g_stub_millis; }

extern int g_stub_last_duty[64];
#if ESP_ARDUINO_VERSION_MAJOR >= 3
inline bool ledcAttach(uint8_t, uint32_t, uint8_t) { return true; }
inline bool ledcWrite(uint8_t pin, uint32_t d) { g_stub_last_duty[pin & 63] = (int)d; return true; }
inline bool ledcDetach(uint8_t) { return true; }
#else
inline uint32_t ledcSetup(uint8_t, uint32_t, uint8_t) { return 50; }
inline void ledcAttachPin(uint8_t, uint8_t) {}
inline void ledcWrite(uint8_t ch, uint32_t d) { g_stub_last_duty[ch & 63] = (int)d; }
inline void ledcDetachPin(uint8_t) {}
#endif

struct StubSerial {
  void begin(unsigned long) {}
  const char* in = "";  // scripted input (simulation harness)
  int available() { return *in ? 1 : 0; }
  int read() { return *in ? (unsigned char)*in++ : -1; }
  std::string out;  // everything the firmware printed
  size_t write(const uint8_t* b, size_t n) { out.append((const char*)b, n); return n; }
  size_t write(uint8_t c) { out.push_back((char)c); return 1; }
};
extern StubSerial Serial;
