# AutoSorter: handoff for the laptop-side (computer) code

**Audience:** a teammate, and their Claude/AI assistant, building the vision, classification and control software that runs on the laptop. This file is meant to be complete on its own. Read it fully before writing code.

Repo: `MuhdRayan10/AutoSorter` (the firmware work is on branch `feature/esp32-sorter-firmware`, PR #3).

---

## 1. The project in one paragraph

This is a hackathon (What The Hack 2026) prototype that sorts small electronic parts into 4 bins.
- A phone mounted above a round table takes a photo.
- The **laptop** finds the part, works out where it is in millimetres, decides what it is and which bin it goes to, and sends one command over USB serial to an **ESP32-S3**.
- The ESP32 drives two hobby servos: **yaw** (rotates an arm around the table centre) and **ext** (a crank that slides an open "fork" outward).
- The fork pushes the part along the table to a bin and off the edge into a chute.

```
Phone (Camlora app, HTTP JPEG) ──► Laptop: capture → detect → pixel→mm → classify → choose bin/order
                                        │
                                        └─ USB serial, 115200, ASCII lines ──► ESP32-S3 ──► yaw servo + ext servo
```

## 2. Division of responsibility (decided by the team; please keep it)

**The laptop decides everything:** where parts are, what they are, which bin, the pick order, collision avoidance, retries, and what to do with unknown parts.
**The ESP32 only executes ONE `PICK` at a time and reports back.** It has no camera, no queue and no multi-part logic. It works in table millimetres and never sees pixels.

The servos are **open loop**. `DONE` from the ESP32 means "the planned motion finished", **not** "the part was sorted". A stalled servo or a missed part still ends in `DONE`. The laptop should confirm with the next photo, or ask a human.

## 3. What already exists (don't rewrite it)

| File | What it is |
|---|---|
| `camera_capture.py` | `capture_image(filename="part.jpg") -> Path`. It fetches one JPEG from the phone app **Camlora** over HTTP and saves it to `captures/`. The URL comes from `CALORA_ADDRESS` in a git-ignored `.env` file, and it must end in `/shot.jpg`. Needs `python-dotenv`. The test shot is 1080 × 1920 portrait JPEG, with a **"CAMLORA" watermark** in the bottom-right corner. |
| `host/sorter_host.py` | The serial client for the ESP32, plus geometry helpers. **Import this; don't re-implement the protocol.** See §6. Needs `pyserial` (`pip install -r host/requirements.txt`). |
| `host/test_sorter_host.py` | 22 unit tests. Run them with `python3 -m unittest host/test_sorter_host.py`. |
| `docs/PROTOCOL.md` | The full serial protocol and assumptions. |
| `docs/BENCH_TEST.md` | The hardware bring-up plan. The hardware has **not** been tested yet. |
| `docs/OPEN_QUESTIONS.md` | Everything still unknown (section F is camera/vision, section G is classification and the demo). |
| `firmware/` | ESP32 code. Treat it as a black box behind the protocol. |

**Your job:** build the pipeline that goes from photo to `send_pick(x_mm, y_mm, bin)`. Suggested new files are `vision/` (or `pipeline/`) and a `run_sorter.py` entry point. Keep `sorter_host.py`'s API stable; if you need a protocol change, coordinate with the firmware owner.

## 4. Coordinate contract (the most important part)

All positions sent to the ESP32 use the **table frame**:

- **Origin** is on the yaw axis (the centre of the round table, radius **55 mm**). **Units are millimetres.**
- **+y** points toward the **LOAD** direction: where the fork points when idle, yaw = 90°. **+x** is to the right when looking along +y from above.
- φ = `atan2(y, x)` in degrees, CCW from +x. r = `hypot(x, y)`.
- **Only the half with y ≥ 0 is used.** The ESP32 rejects y < 0.

```
                 +y  (LOAD, yaw 90°)
     bin 3 112.5° |   bin 2 67.5°
                \ |  /
   bin 4 157.5° \ | /  bin 1 22.5°
          -------(O)-------> +x
```

**Bins** are fixed directions: bin 1 at 22.5°, bin 2 at 67.5°, bin 3 at 112.5°, bin 4 at 157.5°.

**Pick zone (default firmware limits):** r ∈ [22, 38] mm **and** φ ∈ [10°, 170°]. In words, a half ring. Anything outside is rejected:
- `too_close_to_axis` if r < 22
- `out_of_reach` if r > 38 or φ is outside [10, 170]
- `outside_half_plane` if y < 0

Use `sorter_host.check_reach(x, y)` to test a point before sending it.

**Part assumptions:** parts are up to about **30 × 15 × 15 mm** (e.g. a microphone sensor module), plus bolt- and LED-sized parts. Parts are placed with their **long axis radial**, pointing away from the centre. The position to send is the **part's centre** on the table.

### Pixel → mm

The ESP32 never sees pixels; the laptop does this conversion.
1. Put **4 reference marks** at known table-frame positions (mm). They must be visible to the camera. Tape dots are fine; remove raised stencils before running.
2. Find their pixel coordinates. You can click them once in a small calibration script, or detect them.
3. `H = cv2.getPerspectiveTransform(px_pts, mm_pts)` (or `cv2.findHomography` with more than 4 points). Save `H` to a JSON or NPY file.
4. For each part, find the pixel centroid of its **footprint** (where it touches the table) and map it with `cv2.perspectiveTransform`.
5. Check the result on the marks and on a few known spots. Aim for about ±2 mm; the fork is 36 mm wide inside and the part 15 mm wide.

Caveats to handle or at least know about:
- **Parallax:** the camera is roughly 280 mm above the table (CAD). The top of a 15 mm tall part therefore appears shifted outward by roughly 15/280 × its distance from the optical axis, so about 1–2 mm. A top-face centroid is slightly biased outward.
- **Limited view:** in the CAD the camera looks through a **66 × 42 mm window** in the carrier plate, centred over the LOAD mark at (0, 22). A rough estimate of the visible table area is only x ≈ ±32 mm, y ≈ −29…73 mm. This is **unverified** (`OPEN_QUESTIONS.md` F3). Parts near the zone's left and right edges may be out of view or partly hidden. Reject or flag detections that touch the image or window edge.
- **Take photos only when the arm is at LOAD** (idle). The carrier probably blocks the view when it is rotated.
- The fork itself is visible at LOAD, near table y ≤ 7 mm. Don't detect it as a part. A background image of the empty table with the fork at LOAD helps.
- The Camlora watermark (bottom-right) must not be mistaken for a part. Lock focus and exposure if the app allows it, or `H` will drift.
- Phone orientation: the image is portrait. Don't assume image-up = +y; the homography handles orientation, as long as the 4 marks are labelled correctly.

## 5. Classification

Not built yet, and the approach is open (`OPEN_QUESTIONS.md` G1–G8). What's needed:
- A list of categories with a **category → bin (1–4)** mapping in a config file (e.g. `config/bins.json`), not hard-coded.
- A confidence threshold. **Unknown or low-confidence parts are NOT sent.** They stay on the table for a human, so print or log it and move on.
- Possible approaches, in any combination: classic CV features (size, colour, aspect ratio); a small trained model; or a vision-model API. Decide based on accuracy, speed, offline needs and the team's preference.

## 6. `host/sorter_host.py` API

```python
import sorter_host as sh   # add host/ to sys.path, or run from host/

# geometry (pure functions, no hardware)
r, phi = sh.polar(x, y)                       # mm, deg
why = sh.check_reach(x, y)                    # None if OK, else the ERR reason the ESP32 would give
plan = sh.plan_pick(x, y, bin_no)             # raises ValueError(reason) if not reachable
plan.total_s                                  # estimated motion time (≈17–20 s at default speeds)
sh.load_pose_overlap(x, y)                    # True if the part is suspiciously close to the parked fork

# collision / ordering when >1 part is on the table
blocks = sh.arc_blocks((x, y, bin_no), [(x2, y2), ...])  # list of Block(index, x, y, reason)
order = sh.safe_order([(x1, y1, b1), (x2, y2, b2)])      # list of indices, or None -> a human must move a part

# hardware
s = sh.Sorter.open("/dev/cu.usbserial-XXXX")  # opens the port; may RESET the ESP32 -> DISARMED
s.verbose = True                              # print every line sent and received
s.echo = my_logger_function                   # where phase and log lines go (default print)
print(s.ping())                               # "READY fw=0.1.0 state=DISARMED"
print(s.command("ARM"))                       # "OK ARMED" (a human first places the arm at LOAD by hand)
res = s.send_pick(x, y, bin_no, timeout=30.0) # blocks until DONE / FAULT / timeout
res.ok, res.id, res.reason, res.phases, res.elapsed_s
s.command("STOP"); s.command("HOME", timeout=30); s.command("STATUS")
```

`send_pick` details:
- It picks the job id itself (`STATUS last_id + 1`, then auto-increments) and retries once if the id is a duplicate.
- It returns `ok=False` with one of these reasons:
  - `no_ack`
  - an ERR reason: `busy`, `not_armed`, `halted`, `out_of_reach`, `too_close_to_axis`, `outside_half_plane`, `bad_bin`, `not_calibrated`, `not_home`, `bad_args`
  - a FAULT reason: `stopped`, `disarmed`, `bad_target`
  - `timeout` (in which case it has already sent `STOP`)

**Keep ONE `Sorter` open for the whole run.** Opening the port usually resets the ESP32, which then boots DISARMED and requires a manual `ARM`.

## 7. Serial protocol summary (details in `docs/PROTOCOL.md`)

- ASCII at 115200 baud, one line per message ending in `\n`. An optional `*HH` XOR checksum is added by `sorter_host`. Lines starting with `#` are debug output.
- `PING` → `READY fw=… state=DISARMED|ARMED|BUSY|HALTED`
- `ARM` → `OK ARMED`. `DISARM` → `OK DISARMED`. `STOP` → `OK HALTED`. `HOME` → `OK HOME_DONE`.
- `PICK <id> <x_mm> <y_mm> <bin>`. The reply is `ACK <id>` or `ERR <id> <reason>`. It is followed by 7 lines of `PHASE <id> aim|capture|settle|rotate|push|retract|return`, then `DONE <id>` or `FAULT <id> <reason>`.
- `STATUS`, `JOG`, `PULSE`, `CAL`, `SET` are for calibration and the bench; the pipeline normally doesn't need them.
- The ESP32 always boots **DISARMED** and never resumes motion after a reset.

## 8. Suggested main loop

```python
import time

s = sh.Sorter.open(PORT)
assert "state=" in (s.ping() or "")
input("Place the arm at LOAD by hand, motor power on, then press Enter")
assert s.command("ARM") == "OK ARMED"

while True:
    img = capture_image()                       # arm must be at LOAD (idle)
    parts = detect_parts(img)                   # -> [(px, py, footprint, ...)]
    items = []
    for p in parts:
        x, y = pixel_to_table_mm(p.centroid)    # homography
        label, conf = classify(img, p)
        if conf < THRESH or label not in BIN_OF:
            log("unknown part, leaving it for a human", x, y)
            continue
        if (why := sh.check_reach(x, y)):
            log("unreachable", why, x, y)
            continue
        items.append((x, y, BIN_OF[label]))
    if not items:
        input("Table clear / nothing sortable. Place the next part, press Enter")
        continue
    order = sh.safe_order(items) or None
    if order is None:
        input("Parts block each other: move one, press Enter")
        continue
    x, y, b = items[order[0]]                   # do ONE pick, then re-photograph
    res = s.send_pick(x, y, b)
    if not res.ok:
        log("pick failed", res.reason)
        if res.reason in ("timeout", "stopped", "bad_target", "halted"):
            s.command("HOME", timeout=30)       # recover to LOAD
        input("Check the table, press Enter")
    time.sleep(0.5)                             # then loop: the next photo verifies the result
```

After each pick, re-photograph instead of trusting the old positions, because the push may have nudged other parts. The team's demo plan is **2 parts, placed by hand, one at a time**.

## 9. Develop and test without hardware

- `python3 host/sorter_host.py --dry-run pick 20 20 3` prints r, φ, crank angle and the phases with timings.
- `python3 host/sorter_host.py blocks 10,28,2 -27,16,1` shows the collision check and a safe order.
- Use a fake serial port: `host/test_sorter_host.py` has a `FakeSerial` class that scripts firmware replies. Reuse it to test the pipeline end to end.
- Vision can be developed on saved JPEGs in `captures/`. Build a small labelled set of real parts on the real table under the real lighting as soon as the camera mount exists.

## 10. Rules and constraints

- Don't send pixels or any coordinate other than table-frame mm.
- Don't send a PICK while one is running (you'd get `ERR busy`). Wait for `DONE` or `FAULT`.
- Don't auto-retry failed picks in a loop. After a FAULT or timeout, `HOME` and let a human look.
- Don't add more bins, a dispensing servo, or position feedback claims; none of that exists.
- Never treat `DONE` as proof of sorting.
- Keep secrets (the Camlora URL in `.env`) out of git and logs.
- Everything mechanical is unvalidated: speeds, limits and geometry may change after bench tests. Read limits from `sorter_host`, don't copy the numbers.

## 11. Still open on your side

See `docs/OPEN_QUESTIONS.md`, section F (camera: real view area, mounting, lighting, reference-mark positions, watermark, focus lock) and section G (categories, bin mapping, unknown handling, demo flow, classifier choice).
