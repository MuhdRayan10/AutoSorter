// motion.h -- one servo axis: LEDC pulse output, two-point calibration,
// trapezoidal moves in MECHANISM degrees.
//
// OPEN LOOP: hobby servos report nothing. "Move finished" below means the
// commanded profile reached its end, NOT that the horn got there. A stalled
// or jammed servo looks exactly like a successful one to this code.
#pragma once

#include <stdint.h>

#include "profile.h"

struct Cal {
  double usA, degA, usB, degB;
  bool saved;  // true = loaded from / written to NVS by CAL; false = config.h default
};

class Axis {
 public:
  Axis(const char* name, int pin, int channel, int usMin, int usMax,
       double degMin, double degMax, const Cal& defaultCal);

  const char* name() const { return name_; }

  // --- output on/off ---
  void attach();   // start 50 Hz output (call write* right after)
  void detach();   // stop pulses, drive pin low
  bool attached() const { return attached_; }

  // --- calibration ---
  void setCal(const Cal& c);   // keeps current pulse; re-derives current angle
  const Cal& cal() const { return cal_; }
  const Cal& defaultCal() const { return defCal_; }
  double degToUs(double deg) const;
  double usToDeg(double us) const;
  int usMin() const { return usMin_; }
  int usMax() const { return usMax_; }
  double degMin() const { return degMin_; }
  double degMax() const { return degMax_; }

  // True if deg is finite, inside [degMin,degMax] and maps inside the us clamps.
  bool degAllowed(double deg) const;

  // --- immediate output (no profile) ---
  bool writeDeg(double deg);  // false (nothing written) if !degAllowed
  int writeUs(int us);        // clamps to [usMin,usMax]; returns value written

  // --- profiled moves ---
  bool startMove(double target, double vMax, double accel, uint32_t nowMs);
  // 0 = still moving, 1 = profile finished, -1 = fault (NaN / out of range)
  int update(uint32_t nowMs);
  void hold() { moving_ = false; }  // freeze at the last written pulse
  bool moving() const { return moving_; }
  double moveDuration() const { return prof_.T; }

  double deg() const { return deg_; }  // last commanded mechanism angle
  int us() const { return us_; }       // last written pulse

 private:
  void output(int us);

  const char* name_;
  int pin_, ch_, usMin_, usMax_;
  double degMin_, degMax_;
  Cal cal_, defCal_;
  bool attached_ = false;
  bool moving_ = false;
  double deg_ = 0;
  int us_ = 0;
  Trapezoid prof_;
  uint32_t t0_ = 0;
};
