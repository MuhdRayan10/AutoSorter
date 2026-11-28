// Host-side SIMULATION of the firmware state machine.
// Compiles the real src/main.cpp against test/arduino_stub, feeds scripted
// serial lines, advances a fake millis() clock and checks the replies and the
// commanded angles. It checks protocol/state-machine LOGIC only: no real LEDC,
// timing, servo, or mechanism is involved.
//   test/run_sim.sh
#include "../../src/main.cpp"  // same translation unit: statics are visible

#include <cstdio>
#include <string>
#include <vector>

uint32_t g_stub_millis = 0;
int g_stub_last_duty[64] = {0};
StubSerial Serial;

static int fails = 0, checks = 0;
static std::string inbuf;

#define CHECK(c)                                                    \
  do {                                                              \
    ++checks;                                                       \
    if (!(c)) {                                                     \
      ++fails;                                                      \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);      \
    }                                                               \
  } while (0)

static void step(uint32_t ms = 5) {
  g_stub_millis += ms;
  loop();
}

static void send(const std::string& line) {
  inbuf = line + "\n";
  Serial.in = inbuf.c_str();
  loop();
}

static void run(uint32_t ms) {
  for (uint32_t t = 0; t < ms; t += 5) step(5);
}

static bool has(const std::string& s) { return Serial.out.find(s) != std::string::npos; }
static void clr() { Serial.out.clear(); }

// Runs until `token` appears or `maxMs` elapses; returns elapsed ms or -1.
static int runUntil(const std::string& token, uint32_t maxMs) {
  for (uint32_t t = 0; t <= maxMs; t += 5) {
    if (has(token)) return (int)t;
    step(5);
  }
  return -1;
}

int main() {
  setup();
  CHECK(has("boot state=DISARMED"));
  CHECK(state == St::Disarmed);
  clr();

  send("PING");
  CHECK(has("READY fw=" FW_VERSION " state=DISARMED"));
  clr();
  send("PICK 1 0 30 2");
  CHECK(has("ERR 1 not_armed"));
  clr();
  send("JOG yaw 80");
  CHECK(has("ERR not_armed"));
  clr();
  send("FROB");
  CHECK(has("ERR unknown_command"));
  clr();

  // --- checksum ---
  send("PING*00");
  CHECK(has("ERR bad_checksum"));
  clr();
  send("PING*10");
  CHECK(has("READY"));
  clr();

  // --- ARM with stagger ---
  send("ARM");
  CHECK(!has("OK ARMED"));
  CHECK(yawAx.attached() && !extAx.attached());
  CHECK(fabs(yawAx.deg() - 90) < 1e-9);
  run(200);
  CHECK(!extAx.attached());  // still inside the >=200 ms stagger
  run(100);
  CHECK(has("OK ARMED"));
  CHECK(extAx.attached() && fabs(extAx.deg() - 165) < 1e-9);
  CHECK(state == St::Armed);
  clr();

  // --- PICK refused until calibrated ---
  send("PICK 1 0 30 2");
  CHECK(has("ERR 1 not_calibrated"));
  clr();
  send("CAL yaw 500 0 2400 180");
  CHECK(has("CAL yaw 500 0.00 2400 180.00 saved"));
  send("CAL ext 500 0 2400 180");
  CHECK(has("CAL ext 500 0.00 2400 180.00 saved"));
  send("CAL ext 500 0 520 180");  // too-close pulses
  CHECK(has("ERR bad_args"));
  clr();

  // --- argument / reach rejection ---
  send("PICK 0 0 30 1");      CHECK(has("ERR 0 bad_args")); clr();
  send("PICK 70000 0 30 1");  CHECK(has("ERR 0 bad_args")); clr();
  send("PICK 2 0 -5 1");      CHECK(has("ERR 2 outside_half_plane")); clr();
  send("PICK 3 0 10 1");      CHECK(has("ERR 3 too_close_to_axis")); clr();
  send("PICK 4 0 45 1");      CHECK(has("ERR 4 out_of_reach")); clr();
  send("PICK 5 30 2 1");      CHECK(has("ERR 5 out_of_reach")); clr();  // phi 3.8
  send("PICK 6 0 30 7");      CHECK(has("ERR 6 bad_bin")); clr();
  send("PICK 7 0 30");        CHECK(has("ERR 7 bad_args")); clr();
  send("PICK 8 abc 30 1");    CHECK(has("ERR 8 bad_args")); clr();

  // --- full PICK: phases in order, speed limits, rotate not extended ---
  const double x = 20, y = 20;  // r=28.28, phi=45
  const double thExpect = kin::thetaForBack(kin::radius(x, y) - 22);
  send("PICK 21 20 20 3");
  CHECK(has("ACK 21"));
  CHECK(has("PHASE 21 aim"));
  const char* order[] = {"aim", "capture", "settle", "rotate", "push", "retract", "return"};
  double prevYaw = yawAx.deg(), prevExt = extAx.deg();
  double maxYawRate = 0, maxExtRate = 0, maxBackWhileYaw = -1e9;
  bool sawRotateAtCapture = false;
  int t = 0;
  for (; t < 60000 && !has("DONE 21") && !has("FAULT"); t += 5) {
    step(5);
    const double dy = fabs(yawAx.deg() - prevYaw), de = fabs(extAx.deg() - prevExt);
    if (dy > 1e-9) {
      maxBackWhileYaw = fmax(maxBackWhileYaw, kin::forkBack(extAx.deg()));
      if (pick.phase == Ph::Rotate && fabs(extAx.deg() - thExpect) < 1e-6) sawRotateAtCapture = true;
    }
    // Outputs change once per 20 ms motion tick, so a change seen in one
    // 5 ms step is 20 ms worth of motion.
    maxYawRate = fmax(maxYawRate, dy / 0.020);
    maxExtRate = fmax(maxExtRate, de / 0.020);
    prevYaw = yawAx.deg();
    prevExt = extAx.deg();
  }
  CHECK(has("DONE 21"));
  CHECK(!has("FAULT"));
  size_t pos = 0;
  for (const char* ph : order) {
    const size_t p = Serial.out.find(std::string("PHASE 21 ") + ph, pos);
    CHECK(p != std::string::npos);
    if (p != std::string::npos) pos = p;
  }
  CHECK(maxYawRate <= fmax(tun.vAim, fmax(tun.vRotate, tun.vReturn)) + 1e-6);
  CHECK(maxExtRate <= fmax(tun.vCapture, fmax(tun.vPush, tun.vRetract)) + 1e-6);
  CHECK(maxYawRate > 0.9 * tun.vAim);  // profile really reached cruise
  std::printf("sim: peak yaw %.2f deg/s, peak ext %.2f deg/s\n", maxYawRate, maxExtRate);
  CHECK(maxBackWhileYaw <= ROTATE_MAX_BACK_MM);
  CHECK(sawRotateAtCapture);
  CHECK(fabs(yawAx.deg() - 90) < 1e-6 && fabs(extAx.deg() - 165) < 1e-6);
  CHECK(state == St::Armed);
  std::printf("sim: full PICK took %.2f s (simulated)\n", t / 1000.0);
  clr();

  // duplicate id
  send("PICK 21 20 20 3");
  CHECK(has("ERR 21 duplicate_id"));
  clr();

  // --- busy, STATUS mid-move, STOP, halted, HOME ---
  send("PICK 30 -20 25 1");
  CHECK(has("ACK 30"));
  run(3000);
  clr();
  send("PICK 31 0 30 2");
  CHECK(has("ERR 31 busy"));
  send("STATUS");
  CHECK(has("STATUS state=BUSY job=pick"));
  clr();
  const double yawAtStop = yawAx.deg();
  send("STOP");
  CHECK(has("FAULT 30 stopped"));
  CHECK(has("OK HALTED"));
  run(1000);
  CHECK(fabs(yawAx.deg() - yawAtStop) < 1e-9);  // holds
  clr();
  send("PICK 32 0 30 2");
  CHECK(has("ERR 32 halted"));
  send("JOG ext 100");
  CHECK(has("ERR halted"));
  clr();
  send("HOME");
  CHECK(runUntil("OK HOME_DONE", 30000) >= 0);
  CHECK(state == St::Armed);
  CHECK(fabs(yawAx.deg() - 90) < 1e-6 && fabs(extAx.deg() - 165) < 1e-6);
  clr();

  // --- JOG / PULSE guards ---
  send("JOG ext 15");
  CHECK(runUntil("OK JOG ext 15.00", 20000) >= 0);
  clr();
  send("JOG yaw 60");
  CHECK(has("ERR ext_extended"));
  clr();
  send("PULSE yaw 1500");
  CHECK(has("ERR ext_extended"));
  clr();
  send("PICK 40 0 30 2");
  CHECK(has("ERR 40 not_home"));
  clr();
  send("JOG ext 165");
  CHECK(runUntil("OK JOG ext 165.00", 20000) >= 0);
  clr();
  send("JOG yaw 200");
  CHECK(has("ERR out_of_reach"));
  clr();
  send("PULSE yaw 2400");
  CHECK(has("ERR step_too_large"));
  clr();
  const int yus = yawAx.us();
  send("PULSE yaw " + std::to_string(yus + 50));
  CHECK(has("OK PULSE yaw " + std::to_string(yus + 50)));
  clr();
  send("JOG yaw 90");
  CHECK(runUntil("OK JOG yaw 90.00", 20000) >= 0);
  clr();

  // --- SET ---
  send("SET r_max 50");
  CHECK(has("ERR out_of_range"));
  clr();
  send("SET r_max 36");
  CHECK(has("OK SET r_max 36"));
  send("SET r_min 35");
  CHECK(has("ERR out_of_range"));
  clr();
  send("SET?");
  CHECK(has("r_max=36") && has("grab_offset=22"));
  clr();
  send("PICK 41 0 37 2");
  CHECK(has("ERR 41 out_of_reach"));
  clr();
  send("SET bogus 1");
  CHECK(has("ERR bad_args"));
  clr();

  // --- DISARM mid-pick ---
  send("PICK 50 0 30 4");
  CHECK(has("ACK 50"));
  run(1500);
  send("DISARM");
  CHECK(has("FAULT 50 disarmed"));
  CHECK(has("OK DISARMED"));
  CHECK(!yawAx.attached() && !extAx.attached());
  clr();
  send("PING");
  CHECK(has("state=DISARMED"));
  clr();

  // --- re-ARM from HALTED homes slowly, then OK ARMED ---
  send("ARM");
  CHECK(runUntil("OK ARMED", 1000) >= 0);
  clr();
  send("PICK 60 0 30 1");
  run(4000);
  send("STOP");
  clr();
  send("ARM");
  CHECK(!has("OK ARMED"));
  CHECK(runUntil("OK ARMED", 30000) >= 0);
  CHECK(fabs(yawAx.deg() - 90) < 1e-6 && fabs(extAx.deg() - 165) < 1e-6);
  clr();

  // --- long line ---
  send(std::string(200, 'A'));
  CHECK(has("ERR bad_args line_too_long"));
  clr();

  std::printf("sim: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
