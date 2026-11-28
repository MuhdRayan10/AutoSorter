// protocol.h -- line parsing / checksum helpers. Pure C++ (no Arduino).
// Wire format: ASCII, one message per line, '\n' terminated ('\r' ignored).
// Optional trailing "*HH": XOR of every byte before '*', two hex digits.
// If a checksum is present and wrong the line is rejected (ERR bad_checksum).
#pragma once

#include <cstddef>
#include <cstdint>

namespace proto {

constexpr size_t MAX_LINE = 96;
constexpr int MAX_TOKENS = 8;

enum class Checksum { Absent, Ok, Bad };

// XOR of bytes [s, s+n).
uint8_t xorChecksum(const char* s, size_t n);

// Inspects `line` (NUL terminated, no '\n'). If a "*HH" suffix exists it is
// verified and stripped in place (line is truncated at '*').
Checksum stripChecksum(char* line);

// Splits `line` in place on spaces/tabs. Returns token count (<= MAX_TOKENS);
// returns -1 if there are more tokens than MAX_TOKENS.
int tokenize(char* line, char* tokens[MAX_TOKENS]);

// Strict numeric parsers: whole token must be consumed, value finite.
bool parseLong(const char* s, long& out);
bool parseDouble(const char* s, double& out);

// Case-insensitive ASCII compare.
bool ieq(const char* a, const char* b);

// Appends "*HH" for `body` into out (size outSize). Returns false if too small.
bool withChecksum(const char* body, char* out, size_t outSize);

// Fixed-size ring of recently accepted job ids (duplicate rejection).
class IdRing {
 public:
  static constexpr int N = 16;
  bool contains(uint32_t id) const;
  void add(uint32_t id);
  void clear();
  uint32_t last() const { return last_; }

 private:
  uint32_t ids_[N] = {0};
  int count_ = 0;
  int head_ = 0;
  uint32_t last_ = 0;
};

}  // namespace proto
