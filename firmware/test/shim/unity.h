// Minimal Unity-compatible shim so the native tests also build with plain g++
// (firmware/test/run_native_tests.sh). Under `pio test -e native` the real
// Unity framework is used instead and this directory is not on the path.
#pragma once
#include <cmath>
#include <cstdio>
#include <cstring>

static int g_fail = 0, g_tests = 0, g_cur_fail = 0;

#define UNITY_BEGIN() (g_fail = 0, g_tests = 0, 0)
#define UNITY_END() (std::printf("\n%d tests, %d failed\n", g_tests, g_fail), g_fail)
#define RUN_TEST(fn)                                       \
  do {                                                     \
    g_cur_fail = 0;                                        \
    ++g_tests;                                             \
    fn();                                                  \
    std::printf("%s %s\n", g_cur_fail ? "FAIL" : "PASS", #fn); \
    if (g_cur_fail) ++g_fail;                              \
  } while (0)

#define SHIM_FAIL(msg)                                                        \
  do {                                                                        \
    std::printf("  %s:%d: %s\n", __FILE__, __LINE__, msg);                    \
    g_cur_fail = 1;                                                           \
  } while (0)

#define TEST_ASSERT_TRUE(c) do { if (!(c)) SHIM_FAIL("expected true: " #c); } while (0)
#define TEST_ASSERT_FALSE(c) do { if (c) SHIM_FAIL("expected false: " #c); } while (0)
#define TEST_ASSERT_EQUAL_INT(e, a)                                            \
  do { long _e = (long)(e), _a = (long)(a); if (_e != _a) {                    \
    char _b[160]; std::snprintf(_b, sizeof _b, "expected %ld got %ld (" #a ")", _e, _a); \
    SHIM_FAIL(_b); } } while (0)
#define TEST_ASSERT_EQUAL_STRING(e, a)                                         \
  do { if (std::strcmp((e), (a)) != 0) {                                       \
    char _b[200]; std::snprintf(_b, sizeof _b, "expected '%s' got '%s'", (e), (a)); \
    SHIM_FAIL(_b); } } while (0)
#define TEST_ASSERT_DOUBLE_WITHIN(tol, e, a)                                   \
  do { double _e = (e), _a = (a); if (!(std::fabs(_e - _a) <= (tol))) {        \
    char _b[200]; std::snprintf(_b, sizeof _b, "expected %.6f +/- %.6f got %.6f (" #a ")", _e, (double)(tol), _a); \
    SHIM_FAIL(_b); } } while (0)
