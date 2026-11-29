// Virtual ESP32: the REAL firmware/src/main.cpp behind a pseudo-terminal, so the
// laptop code (pyserial) can talk to it unmodified. Built by run_vesp_tests.sh.
// Logic only: no real LEDC, USB, timing or servo behaviour is exercised.
// Every 20 ms motion tick it checks safety invariants on the commanded angles
// and appends a trace row. Usage: vesp <tty-symlink> <trace.csv> [speed]
#include FW_MAIN
#include <chrono>
#include <csignal>
#include <fcntl.h>
#include <termios.h>
#if defined(__APPLE__)
#include <util.h>
#else
#include <pty.h>
#endif
#include <sys/stat.h>

int g_duty[64];
VSerial Serial;
static double g_speed = 1.0;
static double g_base_ms = 0.0;  // millis() at g_t0; rebased when the speed changes
static auto g_t0 = std::chrono::steady_clock::now();
static double nowMs() {
  double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - g_t0).count();
  return g_base_ms + s * 1000.0 * g_speed;
}
uint32_t millis() { return (uint32_t)nowMs(); }
// SIGUSR1: re-read the speed factor from $VESP_SPEED_FILE (used by the demo
// simulator's speed slider). millis() stays continuous across the change.
static volatile sig_atomic_t g_speedReq = 0;
static void onUsr1(int) { g_speedReq = 1; }
static void applySpeedRequest() {
  g_speedReq = 0;
  const char* f = getenv("VESP_SPEED_FILE");
  FILE* fp = f ? fopen(f, "r") : nullptr;
  if (!fp) return;
  double v = 0;
  if (fscanf(fp, "%lf", &v) == 1 && v >= 0.05 && v <= 50) {
    g_base_ms = nowMs();
    g_t0 = std::chrono::steady_clock::now();
    g_speed = v;
  }
  fclose(fp);
}
static FILE* g_trace = nullptr;
size_t VSerial::write(const uint8_t* b, size_t n) {
  size_t o = 0;
  while (o < n) { ssize_t w = ::write(fd, b + o, n - o); if (w > 0) o += w; else usleep(200); }
  if (g_trace) { fprintf(g_trace, "#TX %u ", millis()); fwrite(b, 1, n, g_trace); if (n == 1 && b[0] == '\n') fflush(g_trace); }
  return n;
}
static long g_viol = 0;
static void viol(const char* what, uint32_t t) {
  ++g_viol;
  fprintf(stderr, "VIOLATION t=%u %s yaw=%.3f ext=%.3f back=%.3f\n", t, what, yawAx.deg(), extAx.deg(),
          kin::forkBack(extAx.deg()));
  if (g_trace) fprintf(g_trace, "#VIOLATION %u %s\n", t, what);
}
static void onTerm(int) {
  fprintf(stderr, "vesp exit: %ld violations\n", g_viol);
  if (g_trace) { fprintf(g_trace, "#END violations=%ld\n", g_viol); fclose(g_trace); }
  _exit(g_viol ? 3 : 0);
}

int main(int argc, char** argv) {
  if (argc < 3) return 2;
  if (argc > 3) g_speed = atof(argv[3]);
  int master, slave; char name[128];
  if (openpty(&master, &slave, name, nullptr, nullptr) < 0) { perror("openpty"); return 1; }
  struct termios tio; tcgetattr(slave, &tio); cfmakeraw(&tio); tcsetattr(slave, TCSANOW, &tio);
  fcntl(master, F_SETFL, O_NONBLOCK);
  Serial.fd = master;
  unlink(argv[1]); symlink(name, argv[1]);
  g_trace = fopen(argv[2], "w");
  fprintf(g_trace, "t_ms,state,job,phase,yaw_deg,ext_deg,back_mm,yaw_us,ext_us\n");
  signal(SIGTERM, onTerm); signal(SIGINT, onTerm); signal(SIGUSR1, onUsr1);
  setup();
  fprintf(stderr, "vesp ready on %s (speed x%.1f)\n", name, g_speed);
  double prevYaw = yawAx.deg(), prevExt = extAx.deg();
  uint32_t prevT = millis(), lastTickSeen = lastTick;
  St prevState = state; int prevYawUs = 0, prevExtUs = 0;
  for (;;) {
    if (g_speedReq) applySpeedRequest();
    uint32_t tNow = millis();
    loop();
    if (lastTick != lastTickSeen) {  // a motion tick ran
      uint32_t t = tNow;  // the 'now' the firmware used for this tick (approx.)
      double y = yawAx.deg(), e = extAx.deg(), dt = (t - prevT) / 1000.0;
      bool moving = job != Job::None;
      if (moving || y != prevYaw || e != prevExt)
        fprintf(g_trace, "%u,%s,%s,%s,%.3f,%.3f,%.3f,%d,%d\n", t, stName(state), jobName(job),
                job == Job::Pick ? phName(pick.phase) : "-", y, e, kin::forkBack(e), yawAx.us(), extAx.us());
      // Invariants on commanded pose
      if (fabs(y - prevYaw) > 1e-6 && prevState != St::Disarmed && kin::forkBack(e) > ROTATE_MAX_BACK_MM + 1e-6 &&
          kin::forkBack(prevExt) > ROTATE_MAX_BACK_MM + 1e-6)
        viol("yaw_moved_while_extended", t);
      if (yawAx.us() != 0 && (y < YAW_DEG_HARD_MIN - 1e-6 || y > YAW_DEG_HARD_MAX + 1e-6)) viol("yaw_out_of_window", t);
      if (extAx.us() != 0 && (e < EXT_DEG_HARD_MIN - 1e-6 || e > EXT_DEG_HARD_MAX + 1e-6)) viol("ext_out_of_window", t);
      if (dt > 0 && dt < 0.2 && prevState == state && job != Job::Arming && prevYawUs != 0 && prevExtUs != 0) {
        // SET speed upper bound is 90 deg/s; millis() is whole ms and t is read just
        // before loop(), so allow 2 ms of timestamp slack per tick.
        const double maxStep = 90.0 * 1.02 * (dt + 0.002);
        if (fabs(y - prevYaw) > maxStep || fabs(e - prevExt) > maxStep) viol("speed_over_90dps", t);
      }
      if ((yawAx.us() != 0 && (yawAx.us() < YAW_US_MIN || yawAx.us() > YAW_US_MAX)) || (extAx.us() != 0 && (extAx.us() < EXT_US_MIN || extAx.us() > EXT_US_MAX))) viol("us_out_of_clamp", t);
      prevYawUs = yawAx.us(); prevExtUs = extAx.us(); prevYaw = y; prevExt = e; prevT = t; prevState = state; lastTickSeen = lastTick;
    }
    usleep(500);
  }
}
