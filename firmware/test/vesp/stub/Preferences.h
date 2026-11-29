// File-backed NVS stand-in so calibration survives a virtual reboot.
#pragma once
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
class Preferences {
  std::map<std::string, std::string> kv;
  std::string path() { const char* p = getenv("VESP_NVS"); return p ? p : "vesp_nvs.txt"; }
  void flush() { FILE* f = fopen(path().c_str(), "w"); for (auto& e : kv) fprintf(f, "%s %s\n", e.first.c_str(), e.second.c_str()); fclose(f); }
 public:
  bool begin(const char*, bool) {
    FILE* f = fopen(path().c_str(), "r"); if (!f) return true;
    char k[64], v[64]; while (fscanf(f, "%63s %63s", k, v) == 2) kv[k] = v; fclose(f); return true;
  }
  bool getBool(const char* k, bool d) { auto it = kv.find(k); return it == kv.end() ? d : it->second == "1"; }
  double getDouble(const char* k, double d) { auto it = kv.find(k); return it == kv.end() ? d : strtod(it->second.c_str(), nullptr); }
  size_t putBool(const char* k, bool v) { kv[k] = v ? "1" : "0"; flush(); return 1; }
  size_t putDouble(const char* k, double v) { char b[64]; snprintf(b, sizeof b, "%.17g", v); kv[k] = b; flush(); return 8; }
};
