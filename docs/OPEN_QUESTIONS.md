# What is still unknown or unfinished

This lists everything needed to finish the sorter that is not yet known, measured or decided. Fill in the **Answer** column. Write "unknown" rather than guessing.
The **Goes into** column says where each answer changes the code or docs.

Status on 29 Nov 2026: the firmware and laptop client are written and pass off-target tests (PR MuhdRayan10/AutoSorter#3). They have **never been compiled for the ESP32 or run on hardware**.

---

## A. Board and electronics

| # | Question | Why it matters | Goes into | Answer |
|---|---|---|---|---|
| A1 | Exact ESP32-S3 board: maker, model, revision, and the module marking (e.g. ESP32-S3-WROOM-1-N8R8) | PlatformIO board id, reserved pins, flash and PSRAM type | `firmware/platformio.ini` `board =` | |
| A2 | Link to the official pinout of that board | Choosing safe GPIOs | `config.h` | |
| A3 | Which two GPIOs will drive the yaw and ext servos? (GPIO4 and GPIO5 are placeholders) | Wrong pin means no motion or a damaged strapping pin | `config.h` `PIN_YAW`, `PIN_EXT` | |
| A4 | Does the board have a separate "UART" USB-C port, or only native USB? Which port does the laptop use? | `Serial` routing. Native-only boards need `-DARDUINO_USB_CDC_ON_BOOT=1` | `platformio.ini` | |
| A5 | Does opening the serial port reset the board (DTR/RTS auto-reset)? | A reset disarms the sorter, so the laptop must keep one connection open | Laptop code, `BENCH_TEST.md` | |
| A6 | Motor supply: make and model, label voltage and current, measured voltage, connector, polarity | Must suit the actual MG90S. Never raise the voltage to fix a stall | `BENCH_TEST.md` Stage 2 | |
| A7 | Power switch rating, wire sizes, terminals | Safe common-ground wiring | Wiring schedule | |
| A8 | Are any other modules wired to the board (Hall sensor, LEDs)? Which GPIOs do they use? | Pin conflicts | `config.h` | |
| A9 | Do you have a USB data cable, a multimeter, and optionally a scope or logic analyser? | Bench-test stages 1–2 | | |

## B. Servos (2 × MG90S)

| # | Question | Why it matters | Goes into | Answer |
|---|---|---|---|---|
| B1 | Seller or brand, with a datasheet link | Real specs vs TowerPro specs | | |
| B2 | Are both positional (not continuous-rotation)? | Continuous servos can't be position-controlled | | |
| B3 | Rated voltage range and stall current for each | Supply sizing | A6 | |
| B4 | Documented pulse range, frequency and travel (degrees) | Pulse clamps; whether yaw can cover 10–170° (it needs ≈160° at 1:1) | `config.h` `*_US_MIN/MAX` | |
| B5 | Is a 3.3 V signal accepted (documented or tested)? | If not, a level shifter is needed | Wiring | |
| B6 | **Measured** end-stop pulses for each unit (creep test, Stage 3) | Hard clamps just inside the real stops | `config.h` | yaw: __–__ µs / ext: __–__ µs |
| B7 | Direction: does increasing µs turn the horn CW or CCW, for each servo? | Calibration sign | `CAL` | |
| B8 | Body L × W × H, mounting-hole spacing, ear thickness, and the output-shaft position | **The CAD mounts are for standard-size servos and do not fit MG90S** | New mount CAD | |
| B9 | Are the original horns and centre screws present? Horn type and hole spacing? | The crank and `horn_adapter` were drawn for a different horn | CAD | |
| B10 | Is the torque enough? Yaw carrier and ext crank, each under real load (Stage 6) | 1.8 kg·cm at 4.8 V is not validated for this mechanism | Go / no-go for the design | |
| B11 | Idle and moving current, and temperature after a minute of holding | Supply and heating | | |

## C. Mechanism, fabrication and fit

| # | Question | Why it matters | Goes into | Answer |
|---|---|---|---|---|
| C1 | Printed-part counts checked against the list in `CONNECTIONS-UPDATED-CONTEXT.md`? Anything missing or broken? | | | |
| C2 | Is group 5 (table/loading area) plywood, printed, or both? Which plywood groups (1–7) exist? | What can be assembled | | |
| C3 | Actual plywood thickness and any hand modifications | Heights and gaps | | |
| C4 | Rod material, measured diameter and straightness; usable lengths | Carriage sliding and yaw shaft | | |
| C5 | Does the carriage slide freely by hand over its full travel? | The ext servo has little torque | | |
| C6 | Does yaw rotate freely with the carrier supported by the sleeve and collar? | Same, for yaw | | |
| C7 | Mass of the moving carrier assembly | Torque estimate | | __ g |
| C8 | How will the MG90S be mounted (new adapter)? Does the crank still give R = 52 mm? | Kinematics constants | `kinematics.h` `CRANK_R` | |
| C9 | Cable loop to the rotating ext servo: does it survive yaw 10→170° without snagging? | | | |
| C10 | Chutes: how many are built, and do real parts slide down and land in the right bin? | | | |

## D. Geometry to measure on the real build

All of these are CAD numbers in `firmware/src/kinematics.h` and `host/sorter_host.py`. Update **both** files if a value changes.

| # | Quantity | CAD value | Measured |
|---|---|---|---|
| D1 | Crank radius (crank axis to crank pin) | 52 mm | |
| D2 | Link length (pin to pin) | 110 mm | |
| D3 | Crank axis x from the yaw axis (carrier frame) | −128 mm | |
| D4 | Slider pin to fork back face | 34 mm | |
| D5 | Fork: inner width / length / wall height / floor gap | 36 / ~39 / 12 / 0.25 mm | |
| D6 | Table radius, and where exactly the yaw axis is on it | 55 mm, centred | |
| D7 | **GRAB_OFFSET**: part centre ahead of the fork back at capture | 22 mm | |
| D8 | Usable pick zone after testing (r_min, r_max, yaw_min, yaw_max) | 22–38 mm, 10–170° | |
| D9 | Do the retracted fork walls clear parts placed near φ 10–30° and 150–170°? | Probably not at small r | |
| D10 | Real yaw angle of each bin chute centre | 22.5 / 67.5 / 112.5 / 157.5° | |
| D11 | Do 15 mm tall parts tip over the 12 mm fork wall during rotate or push? | Unknown | |

## E. Calibration values (from `BENCH_TEST.md` Stage 4)

These are saved in the ESP32's NVS. Record them here as a backup.

| Axis | Point A (µs @ deg) | Point B (µs @ deg) | Check error |
|---|---|---|---|
| yaw | __ µs @ 90° | __ µs @ 22.5° | at 67.5 / 112.5 / 157.5: __ |
| ext | __ µs @ 165° | __ µs @ 15° | at 93.28° (fork back over axis): __ mm |

Tuned speeds after Stage 6 and 7 (`SET` values are lost on reboot; copy the good ones into `config.h`):
`v_aim __  v_capture __  v_rotate __  v_push __  v_retract __  v_return __  settle_ms __`

## F. Camera and vision

| # | Question | Why it matters | Answer |
|---|---|---|---|
| F1 | Phone with case: width × length × thickness; where the rear lens is | Phone mount (`phone_jaw`) and lens over the table | |
| F2 | Is the camera fixed, looking straight down from about 280 mm above the table (phone_z 420 vs table 140)? | Homography and parallax | |
| F3 | **What does the camera actually see?** In the CAD it looks through a 66 × 42 mm window in the carrier plate. A rough estimate is a footprint of only about x ±32 mm, y −29…73 mm on the table, which may not cover the pick zone edges (x up to ±37 mm). | Parts outside the view can't be located | |
| F4 | Is the camera blocked while the carrier is away from LOAD? | Photos only possible at LOAD | |
| F5 | Lighting: fixed lamp? Glare on the table? | Detection reliability | |
| F6 | Table surface colour/contrast vs the parts | Segmentation | |
| F7 | Camlora app: resolution (test shot 1080 × 1920 portrait), the **"CAMLORA" watermark** in the bottom-right, autofocus/exposure lock, latency | The watermark may cover part of the table; focus drift breaks the homography | |
| F8 | 4 reference marks on the table for the homography: positions in mm | Pixel → mm conversion | |
| F9 | Required position accuracy | The fork is 36 mm wide inside and the part 15 mm wide, so ±5 mm is probably fine, but this is unverified | |

## G. Classification and the demo

| # | Question | Answer |
|---|---|---|
| G1 | Which part categories exist, with 2–3 example parts each? | |
| G2 | Which category goes to which bin (1 = 22.5°, 2 = 67.5°, 3 = 112.5°, 4 = 157.5°)? | |
| G3 | What happens to unknown or low-confidence parts? (Default: not sent; stays for a human.) | |
| G4 | Largest test part including leads, L × W × H and mass. Do any exceed 30 × 15 × 15 mm? | |
| G5 | Are parts always placed with the long axis radial? Who places them, and where? | |
| G6 | Demo flow: one part at a time, or two parts on the table at once (needs `safe_order`)? | |
| G7 | Classifier approach: classic CV, a small trained model, or a vision API? Offline required? | |
| G8 | How is success confirmed (next photo shows an empty table, or a human looks)? | |

Simulation result for G5/G6, using the CAD geometry and a 4 × 4 mm part:

- **One part** anywhere in the pick zone can be picked 90% of the time.
- **Two parts** can be picked only about 12% of the time, because the laptop's collision check is cautious.
- Parts at r < 29 mm near the sides (φ < 35° or > 145°) are refused with `parked_fork_occupied`.

So for the demo, place one part at a time, away from the low-r sides.

## H. Software decisions I made by default (change if you disagree)

| # | Default chosen | Alternative |
|---|---|---|
| H1 | PICK is refused until both axes are calibrated (`not_calibrated`) | Allow uncalibrated picks |
| H2 | PICK only starts from LOAD (`not_home`) | Start from anywhere |
| H3 | `SET` values are RAM only | Persist them to NVS |
| H4 | PULSE steps limited to 100 µs | A different limit |
| H5 | No yaw motion while fork back > 25 mm | A different threshold |
| H6 | ARM from HALTED homes slowly | Require DISARM, re-place by hand, ARM |
| H7 | `arc_blocks` also checks the retracted-fork sweeps (conservative) | Only the rotation arc and extension lane |
| H8 | PICK timeout 30 s on the laptop (default pick ≈ 17–20 s) | |
| H9 | Firmware replies carry no checksum | Add `*HH` to replies |

## I. Verification still to do

- [x] `pio run -e esp32s3` builds. Done on 29 Nov 2026 with platform espressif32 8.0.0 and Arduino core 3.3.12. There were no warnings in our files. It used 7% of RAM and 10% of flash. It has still never been uploaded to a board.
- [x] The firmware and laptop logic run together on a virtual ESP32 (`firmware/test/vesp/`).
- [ ] Upload and PING/READY on the real board.
- [ ] Every stage of `docs/BENCH_TEST.md`.
- [ ] Merge PR MuhdRayan10/AutoSorter#3.
- [ ] Decide what to do with the uncommitted `captures/part.jpg`.
