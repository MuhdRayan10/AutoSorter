# Vision Lab: standalone CV GUI

A local browser interface for demonstrating component detection, recognition and
live teaching. It uses the existing YOLO11n and frozen DINOv2 adapters directly.
No table calibration, firmware, serial port, pick planning or ESP32 is involved.

## Start on the Mac

From the repository folder, using the vision environment:

```sh
source .venv-vision/bin/activate
python -m pip install -r requirements-vision.txt
python run_cv_demo.py
```

The app opens at **http://127.0.0.1:8766**. No additional GUI framework or npm
installation is required. The page can open before model weights are loaded.
If you need to create the environment, follow the Python 3.11/3.12 setup in
[VISION.md](VISION.md). Stop the server with Ctrl-C.

Options:

```sh
python run_cv_demo.py --device cpu
python run_cv_demo.py --port 8770 --no-browser
```

Use one active browser tab. State is shared within one running demo server.

## Demo flow

1. **Upload image**, or use **Phone snapshot** with the existing Camlora
   `CALORA_ADDRESS` in `.env`. Images must be JPEG/PNG, at most 15 MB / 24 MP.
2. Choose **YOLO detection**, then **Analyse scene**. The GUI detects across the
   entire image, crops each component at original resolution, and matches its
   DINOv2 embedding to taught examples. Coordinates are source-image pixels;
   there is no physical table/reach filter.
3. Click an object box or result card. Enter a category, choose a demo bin, and
   click **Teach this example**. The existing embedding is added immediately;
   recognition results update without another model run or a model weight update.
4. Capture or upload a different view and analyse again. Repeat teaching across
   rotations, faces and physical specimens. Successful recognition of the exact
   training crop is not evidence of generalisation; show a fresh view to judges.
5. **Repeat snapshots** periodically captures and analyses a phone image. Calls
   run sequentially, with a 2.5-second pause after each completed cycle. It is a
   snapshot loop, not a video stream or a guaranteed frame rate. Selecting an
   object, teaching, changing settings, an error, or uploading pauses the loop.

Results show object crops, known/unknown labels, cosine similarity, detector
scores (when available), destination and analysis duration. The duration includes
model loading on first use. Similarity is not a calibrated probability.

## If the detector isn't trained yet

The app defaults to **Draw regions manually** when `models/component.pt` is
missing. Drag a box around each object, then **Analyse scene**. This runs real
DINOv2 recognition on manually selected regions. Click an analysed box to teach
it; drag on blank image space to add another region, or use Undo/Clear.

This is explicitly labelled as manual regions throughout the interface; it does
not claim YOLO found those objects. To demonstrate the complete automatic stack,
train the generic component detector using [VISION.md](VISION.md), place its
checkpoint at the configured `detector_weights` path, and select YOLO detection.
Standard COCO checkpoints are rejected by the shared component adapter.

## Models and memory

- **Recognition settings → Load models ahead of demo** preloads DINOv2, and also
  YOLO when YOLO detection is selected. First use needs internet for DINOv2 code
  and weights. The encoder and detector stay cached for the process lifetime.
- Device selection defaults to the existing config (`auto`, preferring MPS where
  available). Use `--device cpu` if your Mac encounters unsupported GPU operations.
- Similarity and winning-margin sliders apply on the next analysis. They are
  session settings and do not modify the sorter config. Validate thresholds
  against genuinely new examples and unfamiliar parts.
- Teaching is saved atomically in **data/cv_demo/session.json**. The GUI has
  separate memory from the sorter CLI's `data/memory.json` and `config/bins.json`.
  Demo destinations are labels only; the app never sends motion commands.
- The × beside a category forgets its demo examples after a confirmation.
- The server binds only to loopback and serves local assets. Image inference
  stays on the Mac; no images are sent to an external model API.

The server reuses shared model adapters but deliberately does not import the
sorter pipeline, controller or serial client. Your friend's `demo/` machine
simulation remains a separate application.

## Validation

```sh
python -m unittest tests.test_cv_demo -v
```

Tests cover manual and automatic-region workflows, teaching/reclassification,
cached model use, persistent/isolated memory, stale image rejection, invalid
inputs and the real HTTP upload/analyse/teach flow. Model outputs in these tests
are deterministic stand-ins; full YOLO/DINOv2 inference and Mac rendering still
need testing on the team's machine.
