// kinematics.h -- pure C++ (no Arduino dependency). Unit-tested natively.
//
// Geometry copied from four_bin_sorter_v2.scad (the authoritative CAD for
// mechanism geometry). Each constant names the SCAD variable it came from.
// These are NOMINAL CAD values. Nothing here has been checked against the
// printed/assembled mechanism or the MG90S servos. Measure and update.
#pragma once

#include <cmath>

namespace kin {

// ---- Crank-slider extension drive (SCAD "Linear drive" section) ----------
constexpr double CRANK_R        = 52.0;   // crank_radius
constexpr double LINK_L         = 110.0;  // link_length
constexpr double CRANK_AXIS_X   = -128.0; // crank_axis_x (carrier frame)
constexpr double SLIDER_TO_FORK = 34.0;   // slider_to_fork
constexpr double THETA_RETRACT  = 165.0;  // retract_angle  (LOAD pose)
constexpr double THETA_EXTEND   = 15.0;   // extend_angle   (PUSH pose)

// ---- Yaw ------------------------------------------------------------------
constexpr double YAW_LOAD = 90.0;                                   // pose=="load" -> yaw 90
constexpr double BIN_YAW[4] = {22.5, 67.5, 112.5, 157.5};           // bin_angles

// ---- Table / fork ---------------------------------------------------------
constexpr double TABLE_RADIUS     = 55.0;  // table_radius
constexpr double FORK_INNER_WIDTH = 36.0;  // fork_inner_width
constexpr double FORK_LENGTH      = 42.0;  // fork_length (outer, from back face)
constexpr double FORK_WALL        = 3.0;   // fork_wall
constexpr double FORK_HEIGHT      = 12.0;  // fork_height
// Sample centre sits at load_radius (22) when the fork back is at
// capture_back_x (0): GRAB_OFFSET = load_radius - capture_back_x.
constexpr double GRAB_OFFSET_CAD  = 22.0;  // load_radius - capture_back_x

constexpr double DEG = 3.14159265358979323846 / 180.0;

// Fork back-face x (carrier frame, mm) for crank angle theta (deg).
// SCAD: slider_x(t) + slider_to_fork.
inline double forkBack(double thetaDeg) {
  const double t = thetaDeg * DEG;
  const double rs = CRANK_R * std::sin(t);
  return CRANK_AXIS_X + CRANK_R * std::cos(t) +
         std::sqrt(LINK_L * LINK_L - rs * rs) + SLIDER_TO_FORK;
}

inline double backMin() { return forkBack(THETA_RETRACT); }  // ~ -35.05 mm
inline double backMax() { return forkBack(THETA_EXTEND); }   // ~ +65.40 mm

// Crank angle (deg) for fork back b (mm). b is clamped to the travel the
// crank can reach between THETA_EXTEND and THETA_RETRACT, and the result is
// clamped to [THETA_EXTEND, THETA_RETRACT]. Returns NAN only on internal
// numeric failure (callers must treat NAN as a fault).
inline double thetaForBack(double b) {
  if (std::isnan(b)) return NAN;
  const double lo = backMin(), hi = backMax();
  if (b < lo) b = lo;
  if (b > hi) b = hi;
  const double s = b - SLIDER_TO_FORK - CRANK_AXIS_X;
  double c = (s * s + CRANK_R * CRANK_R - LINK_L * LINK_L) / (2.0 * s * CRANK_R);
  if (c > 1.0) c = 1.0;
  if (c < -1.0) c = -1.0;
  double th = std::acos(c) / DEG;
  if (th < THETA_EXTEND) th = THETA_EXTEND;
  if (th > THETA_RETRACT) th = THETA_RETRACT;
  return th;
}

// Polar conversion in the table frame: phi CCW from +x, deg in (-180,180].
inline double phiDeg(double x, double y) { return std::atan2(y, x) / DEG; }
inline double radius(double x, double y) { return std::hypot(x, y); }

struct Limits {
  double rMin;    // mm, part centre
  double rMax;    // mm, part centre
  double yawMin;  // deg
  double yawMax;  // deg
};

enum class Reach {
  Ok,
  BadArgs,           // NaN / inf
  OutsideHalfPlane,  // y < 0
  TooCloseToAxis,    // r < rMin
  OutOfReach,        // r > rMax, or phi outside [yawMin, yawMax]
};

inline const char* reachReason(Reach r) {
  switch (r) {
    case Reach::Ok: return "ok";
    case Reach::BadArgs: return "bad_args";
    case Reach::OutsideHalfPlane: return "outside_half_plane";
    case Reach::TooCloseToAxis: return "too_close_to_axis";
    case Reach::OutOfReach: return "out_of_reach";
  }
  return "bad_args";
}

inline Reach checkReach(double x, double y, const Limits& lim) {
  if (!std::isfinite(x) || !std::isfinite(y)) return Reach::BadArgs;
  if (y < 0.0) return Reach::OutsideHalfPlane;
  const double r = radius(x, y);
  if (r < lim.rMin) return Reach::TooCloseToAxis;
  if (r > lim.rMax) return Reach::OutOfReach;
  const double phi = phiDeg(x, y);
  if (phi < lim.yawMin || phi > lim.yawMax) return Reach::OutOfReach;
  return Reach::Ok;
}

// Crank angle used for the capture/rotate phases of a pick at radius r.
inline double captureTheta(double r, double grabOffset) {
  return thetaForBack(r - grabOffset);
}

}  // namespace kin
