// Native (host PC) tests for the pure-C++ firmware modules.
//   pio test -e native                 (real Unity)
//   firmware/test/run_native_tests.sh  (plain g++ + shim, no PlatformIO)
#include <unity.h>

#include <cmath>
#include <cstring>

#include "../../src/kinematics.h"
#include "../../src/profile.h"
#include "../../src/protocol.h"

using namespace kin;

void setUp() {}
void tearDown() {}

// ---------------- kinematics ----------------

void test_back_retract() { TEST_ASSERT_DOUBLE_WITHIN(0.01, -35.05, forkBack(165.0)); }
void test_back_extend() { TEST_ASSERT_DOUBLE_WITHIN(0.01, 65.40, forkBack(15.0)); }
void test_capture_angle() { TEST_ASSERT_DOUBLE_WITHIN(0.01, 93.28, thetaForBack(0.0)); }

void test_ik_round_trip() {
  double worst = 0;
  for (double b = backMin(); b <= backMax(); b += 0.25) {
    const double e = std::fabs(forkBack(thetaForBack(b)) - b);
    if (e > worst) worst = e;
  }
  TEST_ASSERT_TRUE(worst < 0.05);
  // And the other direction over the commanded crank range.
  for (double t = THETA_EXTEND; t <= THETA_RETRACT; t += 0.5)
    TEST_ASSERT_DOUBLE_WITHIN(0.01, t, thetaForBack(forkBack(t)));
}

void test_ik_monotonic() {
  // Larger crank angle -> fork further back, across the whole range.
  for (double t = THETA_EXTEND; t < THETA_RETRACT; t += 0.5)
    TEST_ASSERT_TRUE(forkBack(t + 0.5) < forkBack(t));
}

void test_ik_clamps() {
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, THETA_RETRACT, thetaForBack(-200));
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, THETA_EXTEND, thetaForBack(500));
  TEST_ASSERT_TRUE(std::isnan(thetaForBack(NAN)));
}

void test_capture_theta_for_limits() {
  // Default R_MIN/R_MAX with GRAB_OFFSET 22 stay well inside the crank range.
  const double tMin = captureTheta(22.0, 22.0);  // b = 0
  const double tMax = captureTheta(38.0, 22.0);  // b = 16
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 93.28, tMin);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 76.33, tMax);
}

void test_retracted_fork_front() {
  // Retracted fork front (back + fork_length) ~ r=7; part half-length 15 -> R_MIN 22.
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 6.95, backMin() + FORK_LENGTH);
}

static const Limits LIM{22, 38, 10, 170};

void test_reach_ok() {
  TEST_ASSERT_TRUE(checkReach(0, 22, LIM) == Reach::Ok);
  TEST_ASSERT_TRUE(checkReach(0, 38, LIM) == Reach::Ok);
  TEST_ASSERT_TRUE(checkReach(20, 20, LIM) == Reach::Ok);   // r=28.3 phi=45
  TEST_ASSERT_TRUE(checkReach(-25, 10, LIM) == Reach::Ok);  // phi=158
}

void test_reach_reject() {
  TEST_ASSERT_TRUE(checkReach(0, -5, LIM) == Reach::OutsideHalfPlane);
  TEST_ASSERT_TRUE(checkReach(30, -0.01, LIM) == Reach::OutsideHalfPlane);
  TEST_ASSERT_TRUE(checkReach(0, 21.9, LIM) == Reach::TooCloseToAxis);
  TEST_ASSERT_TRUE(checkReach(0, 0, LIM) == Reach::TooCloseToAxis);
  TEST_ASSERT_TRUE(checkReach(0, 38.1, LIM) == Reach::OutOfReach);
  TEST_ASSERT_TRUE(checkReach(0, 54, LIM) == Reach::OutOfReach);
  TEST_ASSERT_TRUE(checkReach(30, 2, LIM) == Reach::OutOfReach);   // phi 3.8 < 10
  TEST_ASSERT_TRUE(checkReach(-30, 2, LIM) == Reach::OutOfReach);  // phi 176 > 170
  TEST_ASSERT_TRUE(checkReach(NAN, 30, LIM) == Reach::BadArgs);
  TEST_ASSERT_TRUE(checkReach(INFINITY, 30, LIM) == Reach::BadArgs);
}

void test_polar() {
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 90.0, phiDeg(0, 30));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 45.0, phiDeg(10, 10));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 135.0, phiDeg(-10, 10));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 50.0, radius(30, 40));
}

void test_bins_inside_yaw_limits() {
  for (double b : BIN_YAW) TEST_ASSERT_TRUE(b >= LIM.yawMin && b <= LIM.yawMax);
}

// ---------------- profile ----------------

void test_profile_trapezoid() {
  Trapezoid p;
  TEST_ASSERT_TRUE(p.plan(165, 93.28, 40, 80));
  // d=71.72, ta=0.5 s, accel dist 10 each side, cruise 51.72/40 = 1.293 s
  TEST_ASSERT_DOUBLE_WITHIN(1e-3, 2.293, p.T);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 165.0, p.pos(0));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 93.28, p.pos(p.T));
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 165.0 - 10.0, p.pos(0.5));
  // Monotonic, bounded, speed never above vMax (+small numeric slack).
  double prev = p.pos(0);
  for (double t = 0.02; t <= p.T + 0.04; t += 0.02) {
    double x = p.pos(t);
    TEST_ASSERT_TRUE(x <= prev + 1e-9);
    TEST_ASSERT_TRUE(std::fabs(x - prev) / 0.02 <= 40.0 + 1e-6);
    TEST_ASSERT_TRUE(x >= 93.28 - 1e-9 && x <= 165 + 1e-9);
    prev = x;
  }
}

void test_profile_triangle_and_zero() {
  Trapezoid p;
  TEST_ASSERT_TRUE(p.plan(90, 92, 40, 80));  // too short to reach 40 deg/s
  TEST_ASSERT_TRUE(p.vPeak < 40);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 92, p.pos(p.T));
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 91, p.pos(p.T / 2));
  TEST_ASSERT_TRUE(p.plan(90, 90, 40, 80));
  TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0, p.T);
  TEST_ASSERT_FALSE(p.plan(NAN, 90, 40, 80));
  TEST_ASSERT_FALSE(p.plan(90, 100, 0, 80));
  TEST_ASSERT_FALSE(p.plan(90, 100, 40, -1));
}

// ---------------- protocol ----------------

void test_checksum() {
  char a[] = "PING";
  TEST_ASSERT_TRUE(proto::stripChecksum(a) == proto::Checksum::Absent);
  char good[32];
  TEST_ASSERT_TRUE(proto::withChecksum("PICK 1 0 30 2", good, sizeof good));
  TEST_ASSERT_TRUE(proto::stripChecksum(good) == proto::Checksum::Ok);
  TEST_ASSERT_EQUAL_STRING("PICK 1 0 30 2", good);
  char bad[] = "PING*00";
  TEST_ASSERT_TRUE(proto::stripChecksum(bad) == proto::Checksum::Bad);
  char junk[] = "PING*Z1";
  TEST_ASSERT_TRUE(proto::stripChecksum(junk) == proto::Checksum::Bad);
  // "PING" XOR = 0x50^0x49^0x4E^0x47 = 0x10
  char ping[] = "PING*10";
  TEST_ASSERT_TRUE(proto::stripChecksum(ping) == proto::Checksum::Ok);
}

void test_tokenize_and_parse() {
  char line[] = "  PICK  12 -3.5\t30 2 ";
  char* t[proto::MAX_TOKENS];
  TEST_ASSERT_EQUAL_INT(5, proto::tokenize(line, t));
  TEST_ASSERT_EQUAL_STRING("PICK", t[0]);
  long id;
  double x;
  TEST_ASSERT_TRUE(proto::parseLong(t[1], id));
  TEST_ASSERT_EQUAL_INT(12, id);
  TEST_ASSERT_TRUE(proto::parseDouble(t[2], x));
  TEST_ASSERT_DOUBLE_WITHIN(1e-12, -3.5, x);
  TEST_ASSERT_FALSE(proto::parseLong("12abc", id));
  TEST_ASSERT_FALSE(proto::parseDouble("nan", x));
  TEST_ASSERT_FALSE(proto::parseDouble("", x));
  char many[] = "a b c d e f g h i";
  TEST_ASSERT_EQUAL_INT(-1, proto::tokenize(many, t));
  TEST_ASSERT_TRUE(proto::ieq("pick", "PICK"));
  TEST_ASSERT_FALSE(proto::ieq("pic", "PICK"));
}

void test_id_ring() {
  proto::IdRing r;
  for (uint32_t i = 1; i <= 16; ++i) r.add(i);
  TEST_ASSERT_TRUE(r.contains(1));
  TEST_ASSERT_TRUE(r.contains(16));
  r.add(17);  // evicts 1
  TEST_ASSERT_FALSE(r.contains(1));
  TEST_ASSERT_TRUE(r.contains(2));
  TEST_ASSERT_EQUAL_INT(17, r.last());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_back_retract);
  RUN_TEST(test_back_extend);
  RUN_TEST(test_capture_angle);
  RUN_TEST(test_ik_round_trip);
  RUN_TEST(test_ik_monotonic);
  RUN_TEST(test_ik_clamps);
  RUN_TEST(test_capture_theta_for_limits);
  RUN_TEST(test_retracted_fork_front);
  RUN_TEST(test_reach_ok);
  RUN_TEST(test_reach_reject);
  RUN_TEST(test_polar);
  RUN_TEST(test_bins_inside_yaw_limits);
  RUN_TEST(test_profile_trapezoid);
  RUN_TEST(test_profile_triangle_and_zero);
  RUN_TEST(test_checksum);
  RUN_TEST(test_tokenize_and_parse);
  RUN_TEST(test_id_ring);
  return UNITY_END();
}
