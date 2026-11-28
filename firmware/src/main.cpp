// main.cpp -- AutoSorter ESP32-S3 executor.
//
// The LAPTOP decides everything (positions, classification, bin, order,
// collision avoidance, retries). This firmware runs ONE job at a time and
// reports. No queues, no vision, no multi-part logic.
//
// Servos are OPEN LOOP. "DONE <id>" means the planned motion finished; it does
// not prove the fork reached any position or that the part went anywhere.
//
// Everything is non-blocking: loop() reads serial and steps the motion state
// machine at 50 Hz, so STOP / DISARM are handled mid-move.
#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <stdarg.h>
#include <string.h>

#include "config.h"
#include "kinematics.h"
#include "motion.h"
#include "protocol.h"

// ---------------------------------------------------------------------------
static Axis yawAx("yaw", PIN_YAW, LEDC_CH_YAW, YAW_US_MIN, YAW_US_MAX, YAW_DEG_HARD_MIN,
                  YAW_DEG_HARD_MAX,
                  Cal{YAW_CAL_DEFAULT_US_A, YAW_CAL_DEFAULT_DEG_A, YAW_CAL_DEFAULT_US_B,
                      YAW_CAL_DEFAULT_DEG_B, false});
static Axis extAx("ext", PIN_EXT, LEDC_CH_EXT, EXT_US_MIN, EXT_US_MAX, EXT_DEG_HARD_MIN,
                  EXT_DEG_HARD_MAX,
                  Cal{EXT_CAL_DEFAULT_US_A, EXT_CAL_DEFAULT_DEG_A, EXT_CAL_DEFAULT_US_B,
                      EXT_CAL_DEFAULT_DEG_B, false});

static Tunables tun;
static proto::IdRing ids;
static Preferences prefs;

enum class St { Disarmed, Armed, Busy, Halted };
enum class Job { None, Arming, Pick, Home, Jog };
enum class Ph { Aim, Capture, Settle, Rotate, Push, Retract, Return };

static St state = St::Disarmed;
static Job job = Job::None;

static struct {
  uint32_t id;
  double x, y, r, phi, thetaCap, binYaw;
  int bin;
  Ph phase;
  uint32_t phaseT0;
} pick;

static uint32_t armT0 = 0;
static int homeStep = 0;
static bool homeThenArmed = false;  // ARM issued from HALTED -> slow home, then "OK ARMED"
static Axis* jogAx = nullptr;
static uint32_t lastTick = 0;

static char rx[proto::MAX_LINE + 1];
static size_t rxLen = 0;
static bool rxOverflow = false;

// ---------------------------------------------------------------------------
static void say(const char* fmt, ...) {
  char buf[200];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  Serial.write((const uint8_t*)buf, strlen(buf));
  Serial.write('\n');
}

static const char* stName(St s) {
  switch (s) {
    case St::Disarmed: return "DISARMED";
    case St::Armed: return "ARMED";
    case St::Busy: return "BUSY";
    case St::Halted: return "HALTED";
  }
  return "?";
}

static const char* phName(Ph p) {
  switch (p) {
    case Ph::Aim: return "aim";
    case Ph::Capture: return "capture";
    case Ph::Settle: return "settle";
    case Ph::Rotate: return "rotate";
    case Ph::Push: return "push";
    case Ph::Retract: return "retract";
    case Ph::Return: return "return";
  }
  return "?";
}

static const char* jobName(Job j) {
  switch (j) {
    case Job::None: return "none";
    case Job::Arming: return "arming";
    case Job::Pick: return "pick";
    case Job::Home: return "home";
    case Job::Jog: return "jog";
  }
  return "?";
}

static kin::Limits limits() { return kin::Limits{tun.rMin, tun.rMax, tun.yawMin, tun.yawMax}; }

// "Never rotate fully extended."
static bool yawMotionSafe() { return kin::forkBack(extAx.deg()) <= ROTATE_MAX_BACK_MM + 1e-6; }

static bool atLoad() {
  return fabs(yawAx.deg() - kin::YAW_LOAD) <= HOME_TOL_DEG &&
         fabs(extAx.deg() - kin::THETA_RETRACT) <= HOME_TOL_DEG;
}

// ---------------------------------------------------------------------------
// Calibration storage (NVS via Preferences)
static void loadCal(Axis& ax, const char* p) {
  char k[8];
  snprintf(k, sizeof k, "%s_ok", p);
  if (!prefs.getBool(k, false)) return;
  Cal c;
  snprintf(k, sizeof k, "%s_ua", p); c.usA = prefs.getDouble(k, NAN);
  snprintf(k, sizeof k, "%s_da", p); c.degA = prefs.getDouble(k, NAN);
  snprintf(k, sizeof k, "%s_ub", p); c.usB = prefs.getDouble(k, NAN);
  snprintf(k, sizeof k, "%s_db", p); c.degB = prefs.getDouble(k, NAN);
  c.saved = true;
  if (isfinite(c.usA) && isfinite(c.degA) && isfinite(c.usB) && isfinite(c.degB) &&
      c.degA != c.degB && c.usA != c.usB)
    ax.setCal(c);
}

static void saveCal(const Axis& ax, const char* p) {
  char k[8];
  const Cal& c = ax.cal();
  snprintf(k, sizeof k, "%s_ua", p); prefs.putDouble(k, c.usA);
  snprintf(k, sizeof k, "%s_da", p); prefs.putDouble(k, c.degA);
  snprintf(k, sizeof k, "%s_ub", p); prefs.putDouble(k, c.usB);
  snprintf(k, sizeof k, "%s_db", p); prefs.putDouble(k, c.degB);
  snprintf(k, sizeof k, "%s_ok", p); prefs.putBool(k, c.saved);
}

static void printCal(const Axis& ax) {
  const Cal& c = ax.cal();
  say("CAL %s %.0f %.2f %.0f %.2f %s", ax.name(), c.usA, c.degA, c.usB, c.degB,
      c.saved ? "saved" : "default");
}

// ---------------------------------------------------------------------------
// Job control
static void haltAll() {
  yawAx.hold();
  extAx.hold();
  job = Job::None;
  homeThenArmed = false;
  state = St::Halted;
}

static void pickFault(const char* reason) {
  say("FAULT %u %s", (unsigned)pick.id, reason);
  haltAll();
}

static void startPhase(Ph ph, uint32_t now) {
  pick.phase = ph;
  pick.phaseT0 = now;
  say("PHASE %u %s", (unsigned)pick.id, phName(ph));
  bool ok = true;
  switch (ph) {
    case Ph::Aim:
      ok = yawMotionSafe() && yawAx.startMove(pick.phi, tun.vAim, tun.aAim, now);
      break;
    case Ph::Capture:
      ok = extAx.startMove(pick.thetaCap, tun.vCapture, tun.aCapture, now);
      break;
    case Ph::Settle:
      break;
    case Ph::Rotate:
      ok = yawMotionSafe() && yawAx.startMove(pick.binYaw, tun.vRotate, tun.aRotate, now);
      break;
    case Ph::Push:
      ok = extAx.startMove(kin::THETA_EXTEND, tun.vPush, tun.aPush, now);
      break;
    case Ph::Retract:
      ok = extAx.startMove(kin::THETA_RETRACT, tun.vRetract, tun.aRetract, now);
      break;
    case Ph::Return:
      ok = yawMotionSafe() && yawAx.startMove(kin::YAW_LOAD, tun.vReturn, tun.aReturn, now);
      break;
  }
  if (!ok) pickFault("bad_target");
}

static void tickPick(uint32_t now) {
  int r = 1;
  if (pick.phase == Ph::Settle) {
    r = ((uint32_t)(now - pick.phaseT0) >= (uint32_t)tun.settleMs) ? 1 : 0;
  } else {
    Axis& ax = (pick.phase == Ph::Aim || pick.phase == Ph::Rotate || pick.phase == Ph::Return)
                   ? yawAx
                   : extAx;
    r = ax.update(now);
  }
  if (r < 0) {
    pickFault("bad_target");
    return;
  }
  if (r == 0) return;
  switch (pick.phase) {
    case Ph::Aim: startPhase(Ph::Capture, now); break;
    case Ph::Capture: startPhase(Ph::Settle, now); break;
    case Ph::Settle: startPhase(Ph::Rotate, now); break;
    case Ph::Rotate: startPhase(Ph::Push, now); break;
    case Ph::Push: startPhase(Ph::Retract, now); break;
    case Ph::Retract: startPhase(Ph::Return, now); break;
    case Ph::Return:
      job = Job::None;
      state = St::Armed;
      say("DONE %u", (unsigned)pick.id);  // planned motion finished (open loop)
      break;
  }
}

static bool startHome(uint32_t now, bool thenArmed) {
  homeStep = 0;
  homeThenArmed = thenArmed;
  if (!extAx.startMove(kin::THETA_RETRACT, tun.vHome, tun.aHome, now)) return false;
  job = Job::Home;
  state = St::Busy;
  return true;
}

static void tickHome(uint32_t now) {
  Axis& ax = (homeStep == 0) ? extAx : yawAx;
  int r = ax.update(now);
  if (r < 0) {
    say("FAULT 0 bad_target");
    haltAll();
    return;
  }
  if (r == 0) return;
  if (homeStep == 0) {
    homeStep = 1;
    if (!yawMotionSafe() || !yawAx.startMove(kin::YAW_LOAD, tun.vHome, tun.aHome, now)) {
      say("FAULT 0 bad_target");
      haltAll();
    }
    return;
  }
  job = Job::None;
  state = St::Armed;
  say(homeThenArmed ? "OK ARMED" : "OK HOME_DONE");
  homeThenArmed = false;
}

static void tickJog(uint32_t now) {
  int r = jogAx->update(now);
  if (r < 0) {
    say("FAULT 0 bad_target");
    haltAll();
    return;
  }
  if (r == 0) return;
  job = Job::None;
  state = St::Armed;
  say("OK JOG %s %.2f us=%d", jogAx->name(), jogAx->deg(), jogAx->us());
}

static void tickArming(uint32_t now) {
  if ((uint32_t)(now - armT0) < ARM_STAGGER_MS) return;
  extAx.attach();
  extAx.writeDeg(kin::THETA_RETRACT);  // validated in cmdArm
  job = Job::None;
  state = St::Armed;
  say("OK ARMED");
}

static void motionTick(uint32_t now) {
  switch (job) {
    case Job::None: break;
    case Job::Arming: tickArming(now); break;
    case Job::Pick: tickPick(now); break;
    case Job::Home: tickHome(now); break;
    case Job::Jog: tickJog(now); break;
  }
}

// ---------------------------------------------------------------------------
// Commands
static Axis* axisByName(const char* s) {
  if (proto::ieq(s, "yaw")) return &yawAx;
  if (proto::ieq(s, "ext")) return &extAx;
  return nullptr;
}

// Common gate for JOG / PULSE: ARMED and idle.
static bool requireArmedIdle() {
  if (state == St::Busy) { say("ERR busy"); return false; }
  if (state == St::Halted) { say("ERR halted"); return false; }
  if (state != St::Armed) { say("ERR not_armed"); return false; }
  return true;
}

static void cmdArm(uint32_t now) {
  switch (state) {
    case St::Armed: say("OK ARMED"); return;
    case St::Busy: say("ERR busy"); return;
    case St::Halted:
      // Pulses never stopped, so the commanded pose is known: home slowly.
      if (!startHome(now, true)) { say("ERR bad_target"); }
      return;
    case St::Disarmed: break;
  }
  // Mechanism is ASSUMED hand-placed at LOAD. First pulses go to LOAD.
  if (!yawAx.degAllowed(kin::YAW_LOAD) || !extAx.degAllowed(kin::THETA_RETRACT)) {
    say("ERR bad_cal");
    return;
  }
  yawAx.attach();
  yawAx.writeDeg(kin::YAW_LOAD);
  armT0 = now;
  job = Job::Arming;  // ext follows after ARM_STAGGER_MS; "OK ARMED" then
  state = St::Busy;
}

static void cmdDisarm() {
  if (job == Job::Pick) say("FAULT %u disarmed", (unsigned)pick.id);
  yawAx.detach();
  extAx.detach();
  job = Job::None;
  homeThenArmed = false;
  state = St::Disarmed;
  say("OK DISARMED");
}

static void cmdStop() {
  if (state == St::Disarmed) { say("OK DISARMED"); return; }
  if (job == Job::Arming) {  // ext not yet attached: fall back to fully disarmed
    yawAx.detach();
    extAx.detach();
    job = Job::None;
    state = St::Disarmed;
    say("# STOP during ARM -> disarmed");
    say("OK DISARMED");
    return;
  }
  if (job == Job::Pick) say("FAULT %u stopped", (unsigned)pick.id);
  haltAll();  // holds last pulses
  say("OK HALTED");
}

static void cmdHome(uint32_t now) {
  if (state == St::Disarmed) { say("ERR not_armed"); return; }
  if (state == St::Busy) { say("ERR busy"); return; }
  if (!startHome(now, false)) say("ERR bad_target");
}

static void cmdPick(char** t, int n, uint32_t now) {
  long idl = 0;
  if (n < 2 || !proto::parseLong(t[1], idl) || idl < 1 || idl > 65535) {
    say("ERR 0 bad_args");
    return;
  }
  const uint32_t id = (uint32_t)idl;
  if (state == St::Halted) { say("ERR %u halted", (unsigned)id); return; }
  if (state == St::Disarmed) { say("ERR %u not_armed", (unsigned)id); return; }
  if (state == St::Busy) { say("ERR %u busy", (unsigned)id); return; }
  double x, y;
  long bin;
  if (n != 5 || !proto::parseDouble(t[2], x) || !proto::parseDouble(t[3], y) ||
      !proto::parseLong(t[4], bin)) {
    say("ERR %u bad_args", (unsigned)id);
    return;
  }
  if (bin < 1 || bin > 4) { say("ERR %u bad_bin", (unsigned)id); return; }
  if (ids.contains(id)) { say("ERR %u duplicate_id", (unsigned)id); return; }
  if (!yawAx.cal().saved || !extAx.cal().saved) {
    say("ERR %u not_calibrated", (unsigned)id);
    return;
  }
  if (!atLoad()) { say("ERR %u not_home", (unsigned)id); return; }
  const kin::Reach rc = kin::checkReach(x, y, limits());
  if (rc != kin::Reach::Ok) { say("ERR %u %s", (unsigned)id, kin::reachReason(rc)); return; }

  const double binYaw = kin::BIN_YAW[bin - 1];
  if (binYaw < tun.yawMin || binYaw > tun.yawMax) { say("ERR %u bad_bin", (unsigned)id); return; }
  const double r = kin::radius(x, y), phi = kin::phiDeg(x, y);
  const double th = kin::captureTheta(r, tun.grabOffset);
  if (!isfinite(th) || kin::forkBack(th) > ROTATE_MAX_BACK_MM || !extAx.degAllowed(th) ||
      !yawAx.degAllowed(phi) || !yawAx.degAllowed(binYaw) ||
      !extAx.degAllowed(kin::THETA_EXTEND)) {
    say("ERR %u out_of_reach", (unsigned)id);
    return;
  }
  pick.id = id;
  pick.x = x;
  pick.y = y;
  pick.r = r;
  pick.phi = phi;
  pick.thetaCap = th;
  pick.bin = (int)bin;
  pick.binYaw = binYaw;
  ids.add(id);
  job = Job::Pick;
  state = St::Busy;
  say("ACK %u", (unsigned)id);
  say("# pick r=%.2f phi=%.2f theta_cap=%.2f back=%.2f bin_yaw=%.1f", r, phi, th,
      kin::forkBack(th), binYaw);
  startPhase(Ph::Aim, now);
}

static void cmdStatus() {
  const char* ph = (job == Job::Pick) ? phName(pick.phase) : "-";
  say("STATUS state=%s job=%s phase=%s yaw=%.2f ext=%.2f back=%.2f yaw_us=%d ext_us=%d "
      "last_id=%u at_load=%d cal_yaw=%s cal_ext=%s fw=%s",
      stName(state), jobName(job), ph, yawAx.deg(), extAx.deg(), kin::forkBack(extAx.deg()),
      yawAx.us(), extAx.us(), (unsigned)ids.last(), atLoad() ? 1 : 0,
      yawAx.cal().saved ? "saved" : "default", extAx.cal().saved ? "saved" : "default",
      FW_VERSION);
}

static void cmdJog(char** t, int n, uint32_t now) {
  if (!requireArmedIdle()) return;
  double deg;
  Axis* ax = (n == 3) ? axisByName(t[1]) : nullptr;
  if (!ax || !proto::parseDouble(t[2], deg)) { say("ERR bad_args"); return; }
  if (ax == &yawAx) {
    if (deg < tun.yawMin || deg > tun.yawMax) { say("ERR out_of_reach"); return; }
    if (!yawMotionSafe()) { say("ERR ext_extended"); return; }
  }
  if (!ax->degAllowed(deg)) { say("ERR out_of_reach"); return; }
  if (!ax->startMove(deg, tun.vJog, tun.aJog, now)) { say("ERR bad_args"); return; }
  jogAx = ax;
  job = Job::Jog;
  state = St::Busy;
}

static void cmdPulse(char** t, int n) {
  if (!requireArmedIdle()) return;
  long us;
  Axis* ax = (n == 3) ? axisByName(t[1]) : nullptr;
  if (!ax || !proto::parseLong(t[2], us)) { say("ERR bad_args"); return; }
  if (ax == &yawAx && !yawMotionSafe()) { say("ERR ext_extended"); return; }
  long clamped = us;
  if (clamped < ax->usMin()) clamped = ax->usMin();
  if (clamped > ax->usMax()) clamped = ax->usMax();
  if (labs(clamped - ax->us()) > PULSE_MAX_STEP_US) { say("ERR step_too_large"); return; }
  const int w = ax->writeUs((int)clamped);
  say("OK PULSE %s %d deg_est=%.2f%s", ax->name(), w, ax->deg(), (w != us) ? " clamped" : "");
}

static void cmdCal(char** t, int n) {
  if (state == St::Busy) { say("ERR busy"); return; }
  Axis* ax = (n >= 2) ? axisByName(t[1]) : nullptr;
  if (!ax) { say("ERR bad_args"); return; }
  const char* p = (ax == &yawAx) ? "y" : "e";
  if (n == 3 && proto::ieq(t[2], "clear")) {
    Cal c = ax->defaultCal();
    c.saved = false;
    ax->setCal(c);
    saveCal(*ax, p);
    printCal(*ax);
    return;
  }
  double ua, da, ub, db;
  if (n != 6 || !proto::parseDouble(t[2], ua) || !proto::parseDouble(t[3], da) ||
      !proto::parseDouble(t[4], ub) || !proto::parseDouble(t[5], db)) {
    say("ERR bad_args");
    return;
  }
  if (ua < ax->usMin() || ua > ax->usMax() || ub < ax->usMin() || ub > ax->usMax() ||
      fabs(ua - ub) < 100 || fabs(da - db) < 20 || da < 0 || da > 180 || db < 0 || db > 180) {
    say("ERR bad_args");
    return;
  }
  ax->setCal(Cal{ua, da, ub, db, true});
  saveCal(*ax, p);
  printCal(*ax);
}

// SET key table
struct SetKey {
  const char* key;
  double* v;
  double lo, hi;
};
static SetKey setKeys[] = {
    {"v_aim", &tun.vAim, SPEED_LO, SPEED_HI},       {"a_aim", &tun.aAim, ACCEL_LO, ACCEL_HI},
    {"v_capture", &tun.vCapture, SPEED_LO, SPEED_HI}, {"a_capture", &tun.aCapture, ACCEL_LO, ACCEL_HI},
    {"v_rotate", &tun.vRotate, SPEED_LO, SPEED_HI}, {"a_rotate", &tun.aRotate, ACCEL_LO, ACCEL_HI},
    {"v_push", &tun.vPush, SPEED_LO, SPEED_HI},     {"a_push", &tun.aPush, ACCEL_LO, ACCEL_HI},
    {"v_retract", &tun.vRetract, SPEED_LO, SPEED_HI}, {"a_retract", &tun.aRetract, ACCEL_LO, ACCEL_HI},
    {"v_return", &tun.vReturn, SPEED_LO, SPEED_HI}, {"a_return", &tun.aReturn, ACCEL_LO, ACCEL_HI},
    {"v_jog", &tun.vJog, SPEED_LO, SPEED_HI},       {"a_jog", &tun.aJog, ACCEL_LO, ACCEL_HI},
    {"v_home", &tun.vHome, SPEED_LO, SPEED_HI},     {"a_home", &tun.aHome, ACCEL_LO, ACCEL_HI},
    {"settle_ms", &tun.settleMs, SETTLE_LO, SETTLE_HI},
    {"grab_offset", &tun.grabOffset, GRAB_LO, GRAB_HI},
    {"r_min", &tun.rMin, RMIN_LO, RMIN_HI},         {"r_max", &tun.rMax, RMAX_LO, RMAX_HI},
    {"yaw_min", &tun.yawMin, YAWMIN_LO, YAWMIN_HI}, {"yaw_max", &tun.yawMax, YAWMAX_LO, YAWMAX_HI},
};

static void cmdSetQuery() {
  char buf[400];
  size_t o = snprintf(buf, sizeof buf, "SET");
  for (auto& k : setKeys)
    if (o < sizeof buf) o += snprintf(buf + o, sizeof buf - o, " %s=%g", k.key, *k.v);
  Serial.write((const uint8_t*)buf, strnlen(buf, sizeof buf));
  Serial.write('\n');
}

static void cmdSet(char** t, int n) {
  if (state == St::Busy) { say("ERR busy"); return; }
  double v;
  if (n != 3 || !proto::parseDouble(t[2], v)) { say("ERR bad_args"); return; }
  for (auto& k : setKeys) {
    if (!proto::ieq(t[1], k.key)) continue;
    if (v < k.lo || v > k.hi) { say("ERR out_of_range %g..%g", k.lo, k.hi); return; }
    const double old = *k.v;
    *k.v = v;
    if (tun.rMin + 2.0 > tun.rMax || tun.yawMin >= tun.yawMax) {
      *k.v = old;
      say("ERR out_of_range r_min<r_max-2, yaw_min<yaw_max");
      return;
    }
    say("OK SET %s %g", k.key, v);
    return;
  }
  say("ERR bad_args unknown_key");
}

static void handleLine(char* line, uint32_t now) {
  if (line[0] == '\0' || line[0] == '#') return;
  if (proto::stripChecksum(line) == proto::Checksum::Bad) {
    say("ERR bad_checksum");
    return;
  }
  char* t[proto::MAX_TOKENS];
  const int n = proto::tokenize(line, t);
  if (n == 0) return;
  if (n < 0) { say("ERR bad_args"); return; }
  const char* c = t[0];
  if (proto::ieq(c, "PING")) say("READY fw=%s state=%s", FW_VERSION, stName(state));
  else if (proto::ieq(c, "ARM")) cmdArm(now);
  else if (proto::ieq(c, "DISARM")) cmdDisarm();
  else if (proto::ieq(c, "STOP")) cmdStop();
  else if (proto::ieq(c, "HOME")) cmdHome(now);
  else if (proto::ieq(c, "PICK")) cmdPick(t, n, now);
  else if (proto::ieq(c, "STATUS")) cmdStatus();
  else if (proto::ieq(c, "JOG")) cmdJog(t, n, now);
  else if (proto::ieq(c, "PULSE")) cmdPulse(t, n);
  else if (proto::ieq(c, "CAL?")) { printCal(yawAx); printCal(extAx); }
  else if (proto::ieq(c, "CAL")) cmdCal(t, n);
  else if (proto::ieq(c, "SET?")) cmdSetQuery();
  else if (proto::ieq(c, "SET")) cmdSet(t, n);
  else say("ERR unknown_command");
}

static void pollSerial(uint32_t now) {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch < 0) break;
    if (ch == '\r') continue;
    if (ch == '\n') {
      rx[rxLen] = '\0';
      if (rxOverflow) say("ERR bad_args line_too_long");
      else handleLine(rx, now);
      rxLen = 0;
      rxOverflow = false;
      continue;
    }
    if (rxLen < proto::MAX_LINE) rx[rxLen++] = (char)ch;
    else rxOverflow = true;
  }
}

// ---------------------------------------------------------------------------
void setup() {
  // Outputs low, no pulses, before anything else. Starts DISARMED, always.
  yawAx.detach();
  extAx.detach();
  Serial.begin(SERIAL_BAUD);
  prefs.begin("sorter", false);
  loadCal(yawAx, "y");
  loadCal(extAx, "e");
  say("# autosorter fw=%s boot state=DISARMED (open loop; nothing validated)", FW_VERSION);
  say("# pins yaw=%d ext=%d are PLACEHOLDERS", PIN_YAW, PIN_EXT);
  lastTick = millis();
}

void loop() {
  const uint32_t now = millis();
  pollSerial(now);
  if ((uint32_t)(now - lastTick) >= MOTION_PERIOD_MS) {
    lastTick = ((uint32_t)(now - lastTick) > 5 * MOTION_PERIOD_MS) ? now : lastTick + MOTION_PERIOD_MS;
    motionTick(now);
  }
}
