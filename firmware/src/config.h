// config.h -- compile-time configuration and tunable defaults.
//
// EVERYTHING HERE IS UNVALIDATED. Pins are placeholders, pulse limits are
// generic MG90S assumptions, speeds/accels are conservative guesses. None of
// it has been tested on the real board, servos or mechanism.
#pragma once

#define FW_VERSION "0.1.0"

// ---- Serial -----------------------------------------------------------------
// `Serial` on esp32-s3-devkitc-1 = UART0 via the USB-UART bridge ("UART" USB-C).
#define SERIAL_BAUD 115200

// ---- Pins: PLACEHOLDER ----------------------------------------------------------
// Confirm against the real board pinout before wiring. On ESP32-S3 avoid:
// 0/3/45/46 (strapping), 19/20 (native USB), 26-32 (flash), 33-37 (octal PSRAM).
#define PIN_YAW 4  // PLACEHOLDER
#define PIN_EXT 5  // PLACEHOLDER

// LEDC channels (only used on Arduino-ESP32 core 2.x).
#define LEDC_CH_YAW 0
#define LEDC_CH_EXT 1

#define SERVO_HZ 50
#define SERVO_RES_BITS 14

// ---- Hard pulse clamps per axis (us): UNVERIFIED MG90S assumptions -------------
// Every pulse ever written is clamped to this window. Narrow it once the real
// travel of your units is known. Do not widen it blindly.
#define YAW_US_MIN 500
#define YAW_US_MAX 2400
#define EXT_US_MIN 500
#define EXT_US_MAX 2400

// ---- Default (UNCALIBRATED) angle->pulse map --------------------------------
// Linear: us(deg) through (us_a,deg_a) and (us_b,deg_b). Replace with CAL.
// "deg" is the MECHANISM angle: yaw phi for yaw, crank theta for ext.
// Direction and offset depend on how the horn is fitted, so this default is
// almost certainly wrong for ext. PICK refuses to run until both are CAL'd.
#define YAW_CAL_DEFAULT_US_A 500
#define YAW_CAL_DEFAULT_DEG_A 0.0
#define YAW_CAL_DEFAULT_US_B 2400
#define YAW_CAL_DEFAULT_DEG_B 180.0
#define EXT_CAL_DEFAULT_US_A 500
#define EXT_CAL_DEFAULT_DEG_A 0.0
#define EXT_CAL_DEFAULT_US_B 2400
#define EXT_CAL_DEFAULT_DEG_B 180.0

// Mechanism angle windows any command may target (deg).
#define YAW_DEG_HARD_MIN 5.0
#define YAW_DEG_HARD_MAX 175.0
#define EXT_DEG_HARD_MIN 15.0   // = SCAD extend_angle  (PUSH)
#define EXT_DEG_HARD_MAX 165.0  // = SCAD retract_angle (LOAD)

// "Never rotate fully extended": no yaw motion starts unless the fork back is
// at or behind this x (mm). R_MAX hard cap 40 - GRAB_OFFSET min 15 = 25, so
// every legal capture stays below it; PUSH (65 mm) is far above it.
#define ROTATE_MAX_BACK_MM 25.0

// PULSE jumps at full servo speed, so each PULSE may change the pulse by at
// most this much from the last written value (~10 deg on a 500-2400 us servo).
#define PULSE_MAX_STEP_US 100

// PICK only starts from LOAD: yaw within this of 90 and ext within this of 165.
#define HOME_TOL_DEG 1.0

// ARM: delay between the first yaw pulse and the first ext pulse (>=200 ms).
#define ARM_STAGGER_MS 250

// Motion output update period.
#define MOTION_PERIOD_MS 20  // 50 Hz

// ---- Tunables: defaults (UNVALIDATED) and hard SET ranges ---------------------
// Speeds in mechanism deg/s, accels in deg/s^2. Defaults deliberately slow.
struct Tunables {
  double vAim = 30, aAim = 60;            // yaw 90 -> phi, ext retracted
  double vCapture = 20, aCapture = 40;    // ext 165 -> capture theta (slow approach)
  double vRotate = 20, aRotate = 40;      // yaw phi -> bin, part in fork (slow)
  double vPush = 40, aPush = 80;          // ext -> 15
  double vRetract = 45, aRetract = 90;    // ext -> 165
  double vReturn = 30, aReturn = 60;      // yaw bin -> 90
  double vJog = 15, aJog = 30;            // JOG
  double vHome = 15, aHome = 30;          // HOME / re-ARM from HALTED
  double settleMs = 400;                  // pause after capture
  double grabOffset = 22;                 // mm, part centre ahead of fork back
  double rMin = 22, rMax = 38;            // mm, accepted part-centre radius
  double yawMin = 10, yawMax = 170;       // deg, accepted part / bin yaw
};

struct TunableRange {
  const char* key;
  double lo, hi;
};

// Hard ranges SET may use. Keys match the SET command (case-insensitive).
#define SPEED_LO 1.0
#define SPEED_HI 90.0
#define ACCEL_LO 1.0
#define ACCEL_HI 360.0
#define SETTLE_LO 0.0
#define SETTLE_HI 5000.0
#define GRAB_LO 15.0
#define GRAB_HI 30.0
#define RMIN_LO 12.0
#define RMIN_HI 30.0
#define RMAX_LO 25.0
#define RMAX_HI 40.0   // table_radius 55 - part half-length 15
#define YAWMIN_LO 5.0
#define YAWMIN_HI 22.5   // must still reach bin 1
#define YAWMAX_LO 157.5  // must still reach bin 4
#define YAWMAX_HI 175.0
