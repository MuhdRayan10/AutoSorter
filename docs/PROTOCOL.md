# AutoSorter serial protocol (laptop ⇄ ESP32-S3)

Firmware `fw=0.1.0`. Source: `firmware/src/`. Laptop client: `host/sorter_host.py`.

## Assumptions (read first: none of this is validated)

| # | Assumption | Status |
|---|---|---|
| A1 | Board is an **esp32-s3-devkitc-1** (or compatible). The laptop uses the **UART / USB-UART bridge** USB-C port, so `Serial` = UART0 and `ARDUINO_USB_CDC_ON_BOOT` is **not** set. | Board not identified |
| A2 | Servo pins: **PIN_YAW = GPIO4, PIN_EXT = GPIO5**. These are **PLACEHOLDERS** chosen to avoid 0/3/45/46 (strapping), 19/20 (USB), 26–37 (flash/PSRAM). | Confirm against the real pinout |
| A3 | Two MG90S, positional, 50 Hz. Hard pulse clamp **500–2400 µs** on both axes. Generic MG90S figures, not measured. **No supply voltage is assumed.** 3.3 V signal acceptance not verified. | Unverified |
| A4 | Geometry is nominal CAD from `four_bin_sorter_v2.scad`: crank R = 52, link L = 110, crank_axis_x = −128, slider_to_fork = 34, LOAD crank 165°, PUSH crank 15°, LOAD yaw 90°, bins 22.5/67.5/112.5/157.5°. | CAD only. MG90S mounts don't fit the CAD (see context file) |
| A5 | Yaw servo turns the carrier **1:1**, so a mechanism yaw of φ needs ≈160° of servo travel for φ ∈ [10, 170]. | Unverified that the MG90S travel covers this |
| A6 | Test parts are about **30 × 15 × 15 mm** (e.g. a microphone module), plus bolt/LED-sized parts, placed with the **long axis radial**. | Assumed |
| A7 | Part centre sits **GRAB_OFFSET = 22 mm** ahead of the fork back at capture (SCAD `load_radius − capture_back_x`). | CAD only |
| A8 | Speeds/accels/settle defaults are **UNVALIDATED** guesses chosen to be slow. | Tune on the bench |
| A9 | Opening the port may auto-reset the devkit (DTR/RTS). The firmware always boots DISARMED. | Board-dependent |

### What these limits imply

* Retracted fork back ≈ −35.05 mm, so the fork front is at r ≈ 7 mm. A 30 mm part placed radially has half-length 15, so **R_MIN = 22 mm**.
* Table radius 55, part half-length 15, so the far edge stays on the table only for r ≤ 40. Default **R_MAX = 38 mm** (2 mm margin).
* Yaw is kept off the servo end stops: **YAW_MIN = 10°, YAW_MAX = 170°**.
* **Usable pick zone: a half annulus, r ∈ [22, 38] mm, φ ∈ [10°, 170°] (y ≥ 0).**
* Capture crank angles over that zone run from 93.28° (r = 22, back = 0) to 76.33° (r = 38, back = 16).
* The part (15 mm tall) is **taller than the 12 mm fork walls**, so it can tip over the wall during rotate/push. This is noted, not fixed.
* The fork is an open-front U (inner 36 × ~39 mm). It can push outward but **cannot pull a part back**, so the part rotates to the bin at its captured radius. The firmware refuses any yaw motion while fork back > 25 mm ("never rotate fully extended").
* Even when retracted, the fork's side walls reach r ≈ 18–41 mm (the rear goes back to x = −35). Near φ ≈ 10–30° and 150–170° at small r, a part placed at LOAD may touch the side walls, and parts beside the pick ray can be hit during aim and return. `--dry-run` warns about the first case, and `arc_blocks` flags the second (`aim_sweep` / `return_sweep`).

## Table frame (the only coordinates the ESP32 sees)

```
                 +y  (LOAD direction, yaw 90°)
                  ^
     bin 3 112.5° |   bin 2 67.5°
                \ |  /
   bin 4 157.5° \ | /  bin 1 22.5°
          -------(O)-------> +x
               yaw axis
       (y < 0 is not a working area)
```

* Origin is on the yaw axis. +x is right, +y points toward LOAD. Units are millimetres.
* φ = atan2(y, x) in degrees, CCW from +x. r = hypot(x, y).
* The laptop maps camera pixels to this frame with a 4-point homography. **The ESP32 never sees pixels.**

## Framing

* ASCII, 115200 8N1, one message per line ending in `\n` (`\r` is ignored). Maximum 96 characters.
* An optional trailing `*HH` is the XOR of every byte before `*`, as two hex digits (for example `PING*10`). If it is present and wrong, the reply is `ERR bad_checksum`. `sorter_host.py` always sends a checksum. The firmware's replies carry none.
* Lines starting with `#` are debug output. Ignore them.
* Commands, axis names and SET keys are case-insensitive.

## Job id

`<id>` is a decimal integer, **1..65535**, chosen by the laptop. The firmware remembers the **last 16 ACKed ids** (in RAM, cleared on reset) and rejects repeats with `ERR <id> duplicate_id`. A PICK rejected with ERR is not remembered, so it can be retried with the same id. `sorter_host.py` starts at `STATUS last_id + 1` and auto-increments.

## States

`DISARMED` (no pulses) → `ARM` → `ARMED` (idle, holding) ⇄ `BUSY` (one job: arming, pick, home, jog) → `STOP` → `HALTED` (holding, nothing runs until `HOME` or `ARM`).
On reset or power-up the firmware is **always DISARMED** and never resumes motion.

## Commands

| Command | Reply | Notes |
|---|---|---|
| `PING` | `READY fw=<ver> state=<DISARMED\|ARMED\|BUSY\|HALTED>` | Any state |
| `ARM` | `OK ARMED` | From DISARMED: the mechanism is **assumed hand-placed at LOAD**. The yaw output starts with the yaw-90° pulse, and ≥ 250 ms later the ext output starts with the crank-165° pulse; `OK ARMED` follows. From HALTED: pulses never stopped, so it **homes slowly** (as HOME) and then says `OK ARMED`. From ARMED: no-op. |
| `DISARM` | `OK DISARMED` | Any state. Stops pulses on both pins (pins driven low). A running PICK gets `FAULT <id> disarmed`. |
| `STOP` | `OK HALTED` | Freezes the motion plan and holds the last pulses. A running PICK gets `FAULT <id> stopped`. In DISARMED it replies `OK DISARMED`. During the ARM stagger it disarms fully. |
| `HOME` | `OK HOME_DONE` (when finished) | ARMED or HALTED. Slowly ext → 165, then yaw → 90. Use HOME, not ARM, to recover after a STOP mid-pick. |
| `PICK <id> <x_mm> <y_mm> <bin>` | `ACK <id>` or `ERR <id> <reason>`; then `PHASE <id> <phase>` ×7; then `DONE <id>` or `FAULT <id> <reason>` | Needs ARMED, idle, both axes CAL'd, and the mechanism at LOAD (±1°). |
| `STATUS` | `STATUS state=… job=… phase=… yaw=… ext=… back=… yaw_us=… ext_us=… last_id=… at_load=0\|1 cal_yaw=saved\|default cal_ext=… fw=…` | Any state, including mid-move |
| `JOG <yaw\|ext> <deg>` | `OK JOG <axis> <deg> us=<us>` when finished | ARMED and idle. Absolute **mechanism** angle (yaw φ or crank θ), speed-limited by `v_jog`/`a_jog`. yaw must be in [yaw_min, yaw_max] and ext in [15, 165]. Yaw JOG is refused with `ERR ext_extended` while fork back > 25 mm. |
| `PULSE <yaw\|ext> <us>` | `OK PULSE <axis> <us> deg_est=<deg>[ clamped]` | ARMED and idle. Raw pulse, clamped to the axis µs window. **Each step may change the pulse by ≤ 100 µs** (`ERR step_too_large`), because the jump is at full servo speed. Yaw PULSE is refused while extended. |
| `CAL <yaw\|ext> <us_a> <deg_a> <us_b> <deg_b>` | `CAL <axis> … saved` | Not BUSY. Two-point linear map from mechanism angle to µs, saved to NVS (Preferences). Needs both µs inside the clamp, \|us_a−us_b\| ≥ 100 and \|deg_a−deg_b\| ≥ 20. The current pulse is kept and its angle reinterpreted (no jump). |
| `CAL <axis> clear` | `CAL <axis> … default` | Back to the uncalibrated default map. PICK is then refused. |
| `CAL?` | two `CAL …` lines | |
| `SET <key> <value>` | `OK SET <key> <value>` or `ERR out_of_range …` | Not BUSY. **RAM only**: resets to the `config.h` defaults on reboot. |
| `SET?` | `SET key=value …` | |
| anything else | `ERR unknown_command` | |

### SET keys (defaults are UNVALIDATED)

| key | default | hard range | |
|---|---|---|---|
| `v_aim` / `a_aim` | 30 / 60 | 1–90 / 1–360 | yaw 90 → φ |
| `v_capture` / `a_capture` | 20 / 40 | | ext 165 → capture (slow approach) |
| `v_rotate` / `a_rotate` | 20 / 40 | | yaw φ → bin with part (slow) |
| `v_push` / `a_push` | 40 / 80 | | ext → 15 |
| `v_retract` / `a_retract` | 45 / 90 | | ext → 165 |
| `v_return` / `a_return` | 30 / 60 | | yaw bin → 90 |
| `v_jog` / `a_jog`, `v_home` / `a_home` | 15 / 30 | | |
| `settle_ms` | 400 | 0–5000 | |
| `grab_offset` | 22 mm | 15–30 | |
| `r_min` / `r_max` | 22 / 38 mm | 12–30 / 25–40 | needs r_min + 2 ≤ r_max |
| `yaw_min` / `yaw_max` | 10 / 170° | 5–22.5 / 157.5–175 | every bin must stay reachable |

Speeds are in mechanism deg/s and accelerations in deg/s².

## PICK sequence

The firmware runs a non-blocking state machine with a trapezoidal profile per move and 50 Hz output. It never calls `delay()`, so STOP and DISARM work mid-move.

| # | PHASE | Motion |
|---|---|---|
| 1 | `aim` | ext stays 165; yaw 90 → φ |
| 2 | `capture` | ext 165 → θ(b = r − GRAB_OFFSET) (slow) |
| 3 | `settle` | wait `settle_ms` |
| 4 | `rotate` | yaw φ → bin angle at the captured ext (slow) |
| 5 | `push` | ext → 15 |
| 6 | `retract` | ext → 165 |
| 7 | `return` | yaw → 90 |

Crank inverse: s = b − 34 + 128, θ = acos((s² + 52² − 110²) / (2·s·52)). b is clamped to [back(165), back(15)] = [−35.05, 65.40] and θ to [15, 165].

**`DONE <id>` means the planned motion finished.** The servos are open loop: there is no position, jam or part-presence feedback, so a stalled servo or a part left behind still ends in `DONE`. The laptop or a human must confirm the result, for example with the next photo.

### ERR reasons

`not_armed`, `busy`, `duplicate_id`, `bad_args`, `bad_bin`, `out_of_reach`, `too_close_to_axis`, `outside_half_plane`, `bad_checksum`, `halted`. Added by this firmware:

* `not_calibrated`: PICK before both axes have a saved CAL.
* `not_home`: PICK when the mechanism is not at LOAD (after a JOG or PULSE). Send HOME.
* `ext_extended`: yaw JOG or PULSE while fork back > 25 mm.
* `step_too_large`: PULSE step > 100 µs.
* `out_of_range`: SET value outside its hard range.
* `bad_cal`: ARM when the calibration maps LOAD outside the µs clamps.
* `unknown_command`.

Check order for PICK: id → state (halted / not_armed / busy) → args → bin → duplicate → calibration → at LOAD → reach.

### FAULT reasons

`stopped` (STOP), `disarmed` (DISARM), `bad_target` (NaN or out-of-range setpoint, which goes to HALTED). `FAULT 0 bad_target` comes from HOME or JOG.

## Example session

```
>> PING*10
<< READY fw=0.1.0 state=DISARMED
>> ARM                      (mechanism hand-placed at LOAD, motor power ON)
<< OK ARMED
>> CAL?
<< CAL yaw 1450 90.00 920 22.50 saved
<< CAL ext 1290 165.00 2010 15.00 saved
>> PICK 1 20.00 20.00 3
<< ACK 1
<< # pick r=28.28 phi=45.00 theta_cap=86.37 back=6.28 bin_yaw=112.5
<< PHASE 1 aim
<< PHASE 1 capture
<< PHASE 1 settle
<< PHASE 1 rotate
<< PHASE 1 push
<< PHASE 1 retract
<< PHASE 1 return
<< DONE 1                   (planned motion finished; ~18 s at default speeds)
>> PICK 1 0 30 2
<< ERR 1 duplicate_id
>> PICK 2 0 45 2
<< ERR 2 out_of_reach
>> PICK 3 0 30 2
<< ACK 3
<< PHASE 3 aim
>> STOP
<< FAULT 3 stopped
<< OK HALTED
>> HOME
<< OK HOME_DONE
```

(The CAL numbers above are illustrative only.)

## Laptop helpers (`host/sorter_host.py`)

* `--dry-run pick X Y BIN` prints r, φ, capture back and θ, and every phase with an estimated duration. It needs no serial port.
* `shell` keeps one connection open: type raw commands, or `pick X Y BIN` / `dry X Y BIN`. Ctrl-C sends STOP.
* `Sorter.send_pick(x, y, bin, timeout=30)` picks the next id, waits for ACK and then for DONE/FAULT, and sends STOP on timeout.
* `arc_blocks(pick, other_parts)` is a conservative, point-based check. The fork envelope is the carrier-frame rectangle x ∈ [r−22−5, r+20+5], half-width 21+5. It flags any other part centre inside that envelope across the yaw sweep φ → bin (`rotate_arc`), in the extension lane along φ (`extend_lane`), or in the push/retract lane along the bin ray (`push_lane`). By default it also checks the retracted fork sweeping 90 → φ and bin → 90 (`aim_sweep`, `return_sweep`). `safe_order(parts)` tries every order and returns one where no pick is blocked, or `None`, in which case a human moves a part. `blocks X,Y,BIN X,Y,BIN …` on the CLI runs both.
