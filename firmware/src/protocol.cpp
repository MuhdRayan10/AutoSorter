// protocol.cpp -- see protocol.h. Pure C++ so it can be unit-tested natively.
#include "protocol.h"

#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace proto {

uint8_t xorChecksum(const char* s, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; ++i) c ^= static_cast<uint8_t>(s[i]);
  return c;
}

static int hexVal(char ch) {
  if (ch >= '0' && ch <= '9') return ch - '0';
  if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
  if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
  return -1;
}

Checksum stripChecksum(char* line) {
  char* star = std::strrchr(line, '*');
  if (!star) return Checksum::Absent;
  // Exactly two hex digits must follow (trailing spaces tolerated).
  char* p = star + 1;
  int h = hexVal(p[0]);
  int l = (h >= 0) ? hexVal(p[1]) : -1;
  if (h < 0 || l < 0) {
    *star = '\0';
    return Checksum::Bad;
  }
  for (char* q = p + 2; *q; ++q) {
    if (*q != ' ' && *q != '\t') {
      *star = '\0';
      return Checksum::Bad;
    }
  }
  const uint8_t want = static_cast<uint8_t>((h << 4) | l);
  const uint8_t got = xorChecksum(line, static_cast<size_t>(star - line));
  *star = '\0';
  return (want == got) ? Checksum::Ok : Checksum::Bad;
}

int tokenize(char* line, char* tokens[MAX_TOKENS]) {
  int n = 0;
  char* p = line;
  while (*p) {
    while (*p == ' ' || *p == '\t') *p++ = '\0';
    if (!*p) break;
    if (n == MAX_TOKENS) return -1;
    tokens[n++] = p;
    while (*p && *p != ' ' && *p != '\t') ++p;
  }
  return n;
}

bool parseLong(const char* s, long& out) {
  if (!s || !*s) return false;
  errno = 0;
  char* end = nullptr;
  long v = std::strtol(s, &end, 10);
  if (errno != 0 || end == s || *end != '\0') return false;
  out = v;
  return true;
}

bool parseDouble(const char* s, double& out) {
  if (!s || !*s) return false;
  errno = 0;
  char* end = nullptr;
  double v = std::strtod(s, &end);
  if (errno != 0 || end == s || *end != '\0' || !std::isfinite(v)) return false;
  out = v;
  return true;
}

bool ieq(const char* a, const char* b) {
  while (*a && *b) {
    if (std::toupper(static_cast<unsigned char>(*a)) !=
        std::toupper(static_cast<unsigned char>(*b)))
      return false;
    ++a;
    ++b;
  }
  return *a == *b;
}

bool withChecksum(const char* body, char* out, size_t outSize) {
  const size_t n = std::strlen(body);
  int w = std::snprintf(out, outSize, "%s*%02X", body, xorChecksum(body, n));
  return w > 0 && static_cast<size_t>(w) < outSize;
}

bool IdRing::contains(uint32_t id) const {
  for (int i = 0; i < count_; ++i)
    if (ids_[i] == id) return true;
  return false;
}

void IdRing::add(uint32_t id) {
  ids_[head_] = id;
  head_ = (head_ + 1) % N;
  if (count_ < N) ++count_;
  last_ = id;
}

void IdRing::clear() {
  count_ = 0;
  head_ = 0;
  last_ = 0;
}

}  // namespace proto
