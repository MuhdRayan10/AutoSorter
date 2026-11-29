# Presentation simulator: laptop ↔ ESP32

A browser page that shows judges how the laptop and the ESP32 talk to each other and what each message makes the robot do.

- **Top bar:** the laptop on the left and the ESP32 on the right. The box between them shows every serial line exactly as sent, with its checksum and a plain-English meaning. The arrow lights up on whichever side is sending.
- **Left panel:** the photo with detected parts, the six pipeline steps (photo → detect → mm → classify → plan → send), and the decision.
- **Centre:** a 3D model of the sorter. Drag to orbit, scroll to zoom.
- **Right panel:** the ESP32's state, the 7 pick phases, and the commanded servo angles and PWM pulses.

## What is real and what is simulated

| Part | In the simulator |
|---|---|
| Vision pipeline, planner, collision checks | **Real**: `run_sorter.load_pipeline` / `vision/` |
| Serial protocol, checksums, job ids, timeouts | **Real**: `host/sorter_host.py` `Sorter` |
| Firmware logic (reach checks, phases, motion profiles, safety rules) | **Real**: `firmware/src/main.cpp`, compiled for the laptop as the virtual ESP32 from `firmware/test/vesp` |
| Servos, fork, table, chutes | Simulated: the 3D model follows the firmware's commanded angles every 20 ms. Parts move only when the fork touches them. |
| Camera | Real phone or saved photo (`--vision phone` / `image`), or a virtual top-down camera (`--vision virtual`) |

The 3D model is not scripted. If the firmware drove the fork wrong, the part would land in the wrong bin on screen too.

One step is skipped. On the real robot, after `DONE` the laptop photographs the table again to confirm the part is gone. In the simulator the physical part never moves, so that check is left out.

## Run it

You need the vision Python environment (`requirements-vision.txt`: numpy, Pillow and pyserial are what this needs) and a C++17 compiler. On macOS, Homebrew `g++-15` works when Apple's compiler is missing its C++ headers. Set `CXX` to choose a compiler.

```bash
# Virtual table: click the table to place coloured parts. No camera or models needed.
python demo/sim_server.py

# The real thing: phone photo -> your trained models -> virtual ESP32
python demo/sim_server.py --vision phone

# Same, from a saved photo (good fallback if the phone or Wi-Fi misbehaves)
python demo/sim_server.py --vision image --image captures/part.jpg
```

Open <http://localhost:8765>, press **ARM**, then **Take photo & sort**.

### If the photo step fails on stage

Switch **Parts from** (bottom bar) from **📷 Camera** to **🧪 Simulated**. Nothing restarts and the ESP32 stays armed. **🧪 Simulate part & sort** then assumes a part at a spot the planner always accepts (r = 34 mm, 85°) and runs the whole system: pipeline steps, PICK, all 7 phases, and the part landing in its bin. Each press takes the next category, so successive presses go to different bins. You can also click the table to place parts yourself first. Simulated parts use your own categories and bins from `config/bins.json` (one per bin).

If the camera pipeline can't even load (missing models or calibration), the server starts in Simulated on its own, prints why, and the Camera button stays greyed out with the reason as its tooltip. `phone` and `image` need the same files as `run_sorter.py run` (calibration, detector weights, taught examples, bins).

**Speed** changes the virtual ESP32's clock from 0.25x to 4x while it runs. **STOP** and **HOME** send the real commands.

### Placing parts so a pick succeeds

The fork only reaches 22 to 38 mm from the centre, in the front half (the green band on the table). One part inside the band almost always works. Two parts often block each other; the planner then holds and says why ("blocked_by …", "parked_fork_occupied"), which is also worth showing. These pairs sort cleanly:

- an LED at r = 34 mm, 85° and a resistor at r = 34 mm, 15°
- a capacitor at r = 26 mm, 55° and a resistor at r = 34 mm, 165°

Which bin a part goes to changes the sweep, so the same spots with other categories may not work.

## Offline replay (no server, no Wi-Fi)

`demo/web/replay.js` holds a recorded session (2 parts → bins 3 and 1). Open `demo/web/index.html` directly in a browser and it plays that recording. You can also press **▶ Replay** in the live page. Speed and pause work in replay.

To record your own: run a live session you like, then press **💾 Save**. That overwrites `demo/web/replay.js` with everything since the server started, so restart the server before the run you want to keep. A recording made with `--vision phone` contains your real photos.
