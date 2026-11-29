// Virtual-ESP32 stub: Serial is a pseudo-terminal, millis() is wall time x speed.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unistd.h>
#define OUTPUT 1
#define LOW 0
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
uint32_t millis();
extern int g_duty[64];
inline bool ledcAttach(uint8_t, uint32_t, uint8_t) { return true; }
inline bool ledcWrite(uint8_t pin, uint32_t d) { g_duty[pin & 63] = (int)d; return true; }
inline bool ledcDetach(uint8_t) { return true; }
struct VSerial {
  int fd = -1;
  int peeked = -1;
  void begin(unsigned long) {}
  int available() {
    if (peeked >= 0) return 1;
    unsigned char c;
    ssize_t n = ::read(fd, &c, 1);
    if (n == 1) { peeked = c; return 1; }
    return 0;
  }
  int read() { if (!available()) return -1; int c = peeked; peeked = -1; return c; }
  size_t write(const uint8_t* b, size_t n);
  size_t write(uint8_t c) { return write(&c, 1); }
};
extern VSerial Serial;
