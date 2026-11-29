# Virtual ESP32 test rig

Runs the **real** `firmware/src/main.cpp` on the laptop. Its serial port is a
pseudo-terminal, so `host/sorter_host.py` and `run_sorter.py` talk to it through
pyserial exactly as they would to the board. Calibration is kept in a file, the
same way the board keeps it in NVS, and `millis()` can run faster than real time.

```sh
CXX=g++-15 PYTHON=.venv/bin/python firmware/test/vesp/run_vesp_tests.sh
```

It needs a C++17 compiler and a Python with `numpy`, `pillow` and `pyserial`.
The full run takes about 10 minutes. Logs and per-tick traces are written to
`firmware/test/vesp/out/`, which is git-ignored.

On every 20 ms motion tick the virtual board checks that:

- yaw never moves while the fork back is more than 25 mm forward
- each powered axis stays inside its hard angle window and pulse clamp
- no commanded speed exceeds 90°/s

There are two test scripts:

- `stress_fw.py` covers:
  - a reach sweep at the boundaries, which must agree with the host's `check_reach`
  - pick timing against `plan_pick`
  - malformed and garbage input
  - busy rejections, duplicate IDs and ID wrap-around
  - STOP in each of the 7 phases, with ARM-from-HALTED recovery
  - DISARM in mid-push
  - extreme SET values, and reboot with calibration persistence
- `e2e.py` runs the real `run_sorter.run_live` loop. A simulated table stands in
  for the camera, YOLO and DINOv2. It covers:
  - pick ordering
  - a missed part
  - a FAULT followed by HOME recovery
  - an unknown blocking object
  - a reset during the session
  - plans too slow for the timeout
  - an uncalibrated board
  - random scenes

**Limits.** This checks logic only. It does not exercise real LEDC output, USB
CDC, auto-reset on port open, timing on the chip, servos, the mechanism or the
vision models.
