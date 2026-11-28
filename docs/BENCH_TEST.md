# Bench-test plan: firmware and mechanism bring-up

Do the stages **in order**. Do not move to the next stage until every check in the current one has been done by a person and written down.
**Nothing in this document has been performed or passed yet.** The firmware has only been tested off-target (see "What has been verified" at the end).

Keep one hand on the **motor-power switch** whenever motor power is on. `STOP` holds position and `DISARM` cuts the pulses. Neither one removes motor power. Do not raise the supply voltage to cure a stall.

Tools: `host/sorter_host.py` (`pip install pyserial`). Use `shell` mode so that one connection lasts the whole session. Opening the port may reset the board.

```
python3 host/sorter_host.py --port <PORT> -v shell
```

---

## Stage 0: Before any power

- [ ] Fill in the eight verification groups in `CONNECTIONS-UPDATED-CONTEXT.md`. Use "unknown" where you don't know.
- [ ] Identify the exact board and pinout. Confirm or change `PIN_YAW` / `PIN_EXT` in `firmware/src/config.h`. Avoid 0, 3, 19, 20, 26–37, 45, 46.
- [ ] Confirm which USB-C port is the USB-UART bridge. If you must use native USB, add `-DARDUINO_USB_CDC_ON_BOOT=1` in `platformio.ini`.
- [ ] Get the supplier's MG90S data: rated voltage range, pulse range, travel, stall current, and whether it accepts a 3.3 V signal.
- [ ] Choose the motor supply from that data, not from the old 6 V / 5 A recommendation.

## Stage 1: Board only, motors disconnected

- [ ] `cd firmware && pio run -e esp32s3 -t upload`. The firmware has **never been compiled for the ESP32**, so fix any build errors first.
- [ ] Optional: `pio test -e native` (or `test/run_native_tests.sh`).
- [ ] Open the monitor or shell. You should see the `# autosorter fw=0.1.0 boot state=DISARMED` banner.
- [ ] `PING` replies `READY fw=0.1.0 state=DISARMED`.
- [ ] `PING*00` replies `ERR bad_checksum`. `FOO` replies `ERR unknown_command`. `PICK 1 0 30 2` replies `ERR 1 not_armed`.
- [ ] Press reset or replug USB, then `PING`. The state is DISARMED again.
- [ ] With a scope or logic analyser, if you have one: no pulses on either pin while DISARMED. After `ARM`, both pins show 50 Hz pulses, and the ext output starts ≥ 200 ms after the yaw output. Record the measured widths: yaw ≈ 1450 µs and ext ≈ 2242 µs with the default map. After `DISARM`, both pins are low.

## Stage 2: Power and wiring (multimeter)

- [ ] Measure the motor supply voltage and polarity at the servo connector before plugging in any servo.
- [ ] Check the common ground: supply −, both servo grounds and ESP32 GND. Motor + goes only to the servos, through the switch, and never to ESP32 3V3/5V/USB.
- [ ] Check the servo connector colour and order against the **actual unit's** documentation.

## Stage 3: One servo at a time, horn and linkage DISCONNECTED

Do this for yaw first, then ext, then both together.

- [ ] Servo body clamped; no horn, or a bare horn with nothing attached.
- [ ] Motor power on, then `ARM`. Note what the servo does on the first pulse (it jumps to the default "LOAD" pulse).
- [ ] Small steps only: `PULSE yaw <us±50>`, repeated. Each step is limited to 100 µs. Note the direction of travel for increasing µs.
- [ ] Find the real end stops by **creeping** (≤ 50 µs steps). Stop as soon as you hear straining or buzzing, then back off by ≥ 50 µs. Record `us_min_real` and `us_max_real`. **Do not do blind endpoint sweeps.**
- [ ] Narrow `YAW_US_MIN/MAX` and `EXT_US_MIN/MAX` in `config.h` to just inside the real end stops, then re-flash.
- [ ] Check that the servo is cool after a minute of holding, and record the idle and moving current if you can measure it.
- [ ] `DISARM`: the servo goes limp (verify; behaviour without pulses is not guaranteed).

## Stage 4: Calibration (CAL), horn fitted, mechanism still free

The two-point map is `us = us_a + (deg − deg_a)·(us_b − us_a)/(deg_b − deg_a)`, where deg is the **mechanism** angle. Calibration is stored in NVS and survives reboot. `CAL?` shows it.

### Fit the horn at LOAD

1. With the horn off, `ARM` (the servo goes to the default LOAD pulse). Fit the horn and linkage so that the mechanism is as close as possible to **LOAD**: fork pointing +y (yaw 90°) and crank at 165° (fork retracted).
2. `DISARM`. Check the mechanism moves freely by hand, then return it to LOAD and `ARM` again.

### Yaw: 90° and one bin angle

1. `PULSE yaw …` in small steps until the fork points exactly along +y (the LOAD line). Use a printed protractor or the load marker. Record **us_90**.
2. `PULSE yaw …` in ≤ 100 µs steps toward bin 1 until the fork centre-line points at 22.5°. Bin 2 at 67.5° is fine if you prefer a smaller move. Record **us_bin**.
3. `CAL yaw <us_90> 90 <us_bin> 22.5`
4. Check: `JOG yaw 157.5`, `JOG yaw 112.5`, `JOG yaw 67.5`, `JOG yaw 90`. Measure the error at each. If the error is > 2°, the servo is non-linear or there is backlash; record it, and consider calibrating with the two angles you use most.
5. Check the direction: increasing yaw must turn the fork CCW seen from above. If not, the CAL points are swapped or wrong.

### Ext: crank 165° and 15°

Near 165° the fork barely moves per degree, so set that point by the **crank angle** and use fork position only as a cross-check:

| crank θ (°) | fork back x (mm) | fork front x (mm) |
|---|---|---|
| 165 | −35.05 | 6.95 |
| 150 | −32.15 | 9.85 |
| 135 | −27.10 | 14.90 |
| 120 | −19.64 | 22.36 |
| 105 | −9.60 | 32.40 |
| 93.28 | 0.00 | 42.00 |
| 75 | 17.32 | 59.32 |
| 60 | 32.36 | 74.36 |
| 45 | 46.44 | 88.44 |
| 30 | 57.92 | 99.92 |
| 15 | 65.40 | 107.40 |

(x is along the carrier from the yaw axis; nominal CAD values from `kinematics.h`.)

1. Yaw at 90, then `PULSE ext …` until the crank sits at 165°. Record **us_165**.
2. `PULSE ext …` in ≤ 100 µs steps toward extension until the crank is at 15° (fork back ≈ 65 mm from the axis). Watch the linkage for binding or toggle. Record **us_15**.
3. `CAL ext <us_165> 165 <us_15> 15`
4. Check: `JOG ext 93.28` should put the fork back face over the yaw axis (x = 0). Then `JOG ext 165`. Record the error in mm.
5. `HOME` should reply `OK HOME_DONE` with the mechanism at LOAD. `STATUS` should show `at_load=1 cal_yaw=saved cal_ext=saved`.

## Stage 5: Free mechanics (motors decoupled or carrier supported)

- [ ] Hand-cycle the carrier in yaw: the sleeve and collar carry the weight, not the servo output.
- [ ] Hand-slide the carriage over the full rod travel: no binding or racking.
- [ ] Fork floor gap above the table is ≈ 0.25 mm and it doesn't rub anywhere over the half annulus.
- [ ] The retracted fork walls don't touch parts placed in the pick zone at LOAD (see the warning in PROTOCOL.md).
- [ ] The cable loop to the rotating ext servo survives yaw 10 → 170 without snagging.

## Stage 6: Loaded axes, one at a time

- [ ] Yaw coupled, ext at LOAD: `JOG yaw` 90 → 67.5 → 112.5 → 22.5 → 157.5 → 90 at the default `v_jog`. Watch for stalls, heating and missed travel.
- [ ] Ext coupled: `JOG ext` 165 → 120 → 93 → 60 → 15 → 165.
- [ ] Raise speed only in small steps (`SET v_jog 20`, and so on). If an axis stalls, heats or doesn't complete its travel, **stop**: reduce friction or load, or revise the mechanism or motor. Do not raise the voltage.
- [ ] Try `STOP` mid-JOG: the reply is `OK HALTED` and the axis holds. `HOME` recovers.
- [ ] Try `DISARM` mid-JOG: the servos go limp. Re-place the mechanism at LOAD by hand, then `ARM`.

## Stage 7: Manual PICKs at known coordinates (no camera)

Mark these on the table with tape (a removable stencil is fine; remove it before running). Use `dry X Y BIN` first each time.

| # | x, y (mm) | r, φ | bin | purpose |
|---|---|---|---|---|
| 1 | 0, 30 | 30, 90° | 2 | straight out from LOAD |
| 2 | 0, 22 | 22, 90° | 3 | R_MIN |
| 3 | 0, 38 | 38, 90° | 1 | R_MAX: far edge 53 mm, check it stays on the table |
| 4 | 20, 20 | 28.3, 45° | 4 | longest rotate (45 → 157.5) |
| 5 | −25, 15 | 29.2, 149° | 1 | long rotate the other way |

For each, with **one part on the table**:

- [ ] Check the phases print in order and `DONE` arrives.
- [ ] Check **by eye** that the part was captured, did not tip over the 12 mm wall, went off the table edge and landed in the right chute. DONE does not prove any of this.
- [ ] Measure the actual part-centre offset from the fork back at capture. If it isn't about 22 mm, `SET grab_offset` and update `config.h`.
- [ ] Tune `v_capture`, `v_rotate` and `settle_ms` only after a pick works slowly.
- [ ] Out-of-zone requests are refused: `pick 0 45 1` gives `out_of_reach`, `pick 0 10 1` gives `too_close_to_axis`, `pick 0 -5 1` gives `outside_half_plane`.
- [ ] STOP mid-pick at each phase at least once, then `HOME`.
- [ ] Two parts: run `blocks X1,Y1,B1 X2,Y2,B2` and follow the safe order it prints. If it prints NONE, move a part.

## Stage 8: Attach the laptop classifier

Only after Stage 7 passes reliably:

- [ ] Calibrate the 4-point homography from camera pixels to the table frame (mm). Verify it on the taped marks to within ±2 mm.
- [ ] The classifier calls `Sorter.send_pick(x, y, bin)`. Unknown classes are **not** sent; they stay at LOAD for human review.
- [ ] After every DONE, check with the next image that the table is clear before placing the next part.

---

## Physical checks that are NOT done and must be done by you

1. The board model, pinout, USB port and placeholder GPIOs 4 and 5.
2. MG90S electrical data (voltage, stall current, pulse range, 3.3 V signal) and the real travel and end-stop pulses for both units.
3. Motor supply voltage, polarity and current capacity, the common ground, and the switch.
4. MG90S mounts and horn fit. The CAD is for standard-size servos, so these **do not fit as drawn**.
5. Whether 1:1 yaw torque and travel are enough to turn the carrier (yaw 10–170° needs ≈ 160° of servo travel).
6. Whether ext torque is enough to drive the crank-slider through the full 165 → 15 range under load.
7. Free running of the rods, carriage, sleeve and collar.
8. Fork floor gap, part tipping (15 mm part vs 12 mm walls), and parts catching on leads.
9. Real GRAB_OFFSET, the real pick zone, and the clearance of the retracted fork walls at LOAD.
10. Chute routing into each of the four bins.
11. Whether the devkit auto-resets when the port opens.

## What has been verified (off-target only)

* `firmware/test/run_native_tests.sh`: 17 native tests of the kinematics (SCAD values, IK round trip < 0.05 mm, clamps, reach checks), the trapezoid profile and the protocol parsing. All passing, built with Homebrew g++-15 on macOS.
* `firmware/test/run_sim.sh`: the real `main.cpp` compiled against host stubs with a fake clock. It exercises ARM stagger, CAL gating, every ERR path, the full 7-phase PICK (order, speed limits, no yaw while extended), STOP, HALTED, HOME, JOG/PULSE guards, SET ranges, DISARM mid-pick and re-ARM from HALTED: 83 checks passing. Logic only; no real LEDC or timing.
* `firmware/test/stub_compile_check.sh`: the core 2.x and 3.x LEDC branches compile against stubs. **This is not an ESP32 build.**
* `python3 -m unittest host/test_sorter_host.py`: 22 host tests (kinematics, timing, `arc_blocks`, `safe_order`, checksum, and the `send_pick` flow with a fake serial port).
* **Not verified:** `pio run` for the ESP32 (PlatformIO is not installed here), any real serial I/O, any servo, any mechanism.
