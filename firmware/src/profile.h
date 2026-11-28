// profile.h -- pure C++ trapezoidal motion profile (no Arduino dependency).
// Units are whatever the caller uses (here: mechanism degrees and seconds).
#pragma once

#include <cmath>

struct Trapezoid {
  double p0 = 0, p1 = 0;   // start / end position
  double dir = 1;          // +1 or -1
  double a = 1;            // accel magnitude
  double vPeak = 0;        // peak speed actually reached
  double ta = 0;           // accel (and decel) time
  double tc = 0;           // cruise time
  double T = 0;            // total time

  // Returns false on non-finite input or non-positive v/a.
  bool plan(double from, double to, double vMax, double accel) {
    if (!std::isfinite(from) || !std::isfinite(to) || !(vMax > 0) || !(accel > 0) ||
        !std::isfinite(vMax) || !std::isfinite(accel))
      return false;
    p0 = from;
    p1 = to;
    const double d = std::fabs(to - from);
    dir = (to >= from) ? 1.0 : -1.0;
    a = accel;
    if (d <= 0) {
      vPeak = ta = tc = T = 0;
      return true;
    }
    if (d < vMax * vMax / accel) {  // triangular
      ta = std::sqrt(d / accel);
      vPeak = accel * ta;
      tc = 0;
    } else {
      vPeak = vMax;
      ta = vMax / accel;
      tc = (d - vMax * ta) / vMax;
    }
    T = 2 * ta + tc;
    return true;
  }

  double pos(double t) const {
    if (t <= 0) return p0;
    if (t >= T) return p1;
    double s;
    if (t < ta) {
      s = 0.5 * a * t * t;
    } else if (t < ta + tc) {
      s = 0.5 * a * ta * ta + vPeak * (t - ta);
    } else {
      const double td = T - t;
      const double d = std::fabs(p1 - p0);
      s = d - 0.5 * a * td * td;
    }
    return p0 + dir * s;
  }

  bool done(double t) const { return t >= T; }
};
