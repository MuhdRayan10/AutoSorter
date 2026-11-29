// motion.cpp -- see motion.h.
#include "motion.h"

#include <Arduino.h>
#include <math.h>

#include "config.h"

// ---- Tiny LEDC layer: Arduino-ESP32 core 2.x and 3.x ------------------------
#if defined(__has_include)
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

static constexpr uint32_t PERIOD_US = 1000000UL / SERVO_HZ;          // 20000
static constexpr uint32_t DUTY_MAX = (1UL << SERVO_RES_BITS) - 1;    // 16383

static uint32_t usToDuty(int us) {
  // duty = us / period * 2^bits, rounded.
  return (uint32_t)(((uint64_t)us * (DUTY_MAX + 1) + PERIOD_US / 2) / PERIOD_US);
}

static void pwmAttach(int pin, int ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcAttach(pin, SERVO_HZ, SERVO_RES_BITS);
#else
  ledcSetup(ch, SERVO_HZ, SERVO_RES_BITS);
  ledcAttachPin(pin, ch);
#endif
}

static void pwmWrite(int pin, int ch, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

static void pwmDetach(int pin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(pin);
#else
  ledcDetachPin(pin);
#endif
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);  // no pulses -> MG90S should go limp (unverified)
}

// ---- Axis -------------------------------------------------------------------
Axis::Axis(const char* name, int pin, int channel, int usMin, int usMax,
           double degMin, double degMax, const Cal& defaultCal)
    : name_(name), pin_(pin), ch_(channel), usMin_(usMin), usMax_(usMax),
      degMin_(degMin), degMax_(degMax), cal_(defaultCal), defCal_(defaultCal) {}

void Axis::attach() {
  if (attached_) return;
  pwmAttach(pin_, ch_);
  attached_ = true;
}

void Axis::detach() {
  moving_ = false;
  if (!attached_) {
    pinMode(pin_, OUTPUT);
    digitalWrite(pin_, LOW);
    return;
  }
  pwmDetach(pin_);
  attached_ = false;
  pinMode(pin_, OUTPUT);  // a detached pin must not float: hold the servo input LOW
  digitalWrite(pin_, LOW);
}

double Axis::degToUs(double deg) const {
  return cal_.usA + (deg - cal_.degA) * (cal_.usB - cal_.usA) / (cal_.degB - cal_.degA);
}

double Axis::usToDeg(double us) const {
  return cal_.degA + (us - cal_.usA) * (cal_.degB - cal_.degA) / (cal_.usB - cal_.usA);
}

void Axis::setCal(const Cal& c) {
  cal_ = c;
  if (us_ > 0) deg_ = usToDeg(us_);  // no physical jump: same pulse, new meaning
}

bool Axis::degAllowed(double deg) const {
  if (!isfinite(deg)) return false;
  if (deg < degMin_ - 1e-6 || deg > degMax_ + 1e-6) return false;
  const double us = degToUs(deg);
  return isfinite(us) && us >= usMin_ - 0.5 && us <= usMax_ + 0.5;
}

void Axis::output(int us) {
  if (us < usMin_) us = usMin_;
  if (us > usMax_) us = usMax_;
  us_ = us;
  if (attached_) pwmWrite(pin_, ch_, usToDuty(us));
}

bool Axis::writeDeg(double deg) {
  if (!degAllowed(deg)) return false;
  deg_ = deg;
  output((int)lround(degToUs(deg)));
  return true;
}

int Axis::writeUs(int us) {
  output(us);
  deg_ = usToDeg(us_);
  return us_;
}

bool Axis::startMove(double target, double vMax, double accel, uint32_t nowMs) {
  if (!attached_ || !degAllowed(target) || !isfinite(deg_)) return false;
  if (!prof_.plan(deg_, target, vMax, accel)) return false;
  t0_ = nowMs;
  moving_ = true;
  return true;
}

int Axis::update(uint32_t nowMs) {
  if (!moving_) return 1;
  const double t = (double)(uint32_t)(nowMs - t0_) / 1000.0;
  const double p = prof_.pos(t);
  const double lo = fmin(prof_.p0, prof_.p1) - 1e-6;
  const double hi = fmax(prof_.p0, prof_.p1) + 1e-6;
  if (!isfinite(p) || p < lo || p > hi) {
    moving_ = false;
    return -1;
  }
  const double us = degToUs(p);
  if (!isfinite(us) || us < usMin_ - 0.5 || us > usMax_ + 0.5) {
    moving_ = false;
    return -1;
  }
  deg_ = p;
  output((int)lround(us));
  if (prof_.done(t)) {
    moving_ = false;
    return 1;
  }
  return 0;
}
