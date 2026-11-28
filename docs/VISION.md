# Mac vision and teachable sorting

This adds the laptop side described in [LAPTOP_HANDOFF.md](LAPTOP_HANDOFF.md).
`camera_capture.py`, `host/sorter_host.py`, the serial protocol and firmware are
used as supplied. All commands below run from the AutoSorter repository folder.

## What is implemented

1. One-class **YOLO11n** detection: every physical part is a `component`.
2. Per-detection crops from the original-resolution photo, then frozen
   **DINOv2 ViT-S/14** embeddings. Recognition and teaching use identical
   square padding, RGB conversion, 224-pixel resize and ImageNet normalization.
3. Incremental category memory: teaching adds labelled embeddings, never
   updates model weights. Several categories can map to the same bin.
4. Measured pixel-to-table homography, with an explicitly marked visible area.
5. Collision-aware choice of **one next pick**, using the existing host geometry.
6. A persistent serial session, stable-scene checks, and re-observation after
   each `DONE`. Failed or visually unverified jobs stop without automatic retry.

There are **no trained component weights included**: we do not have labelled
project photos yet. The annotation/training tools below produce them. This is
an implementation, not a claim of measured vision accuracy or physical fit.

## 1. Install on the Mac

Use Python 3.11 or 3.12. A separate environment leaves the existing camera
environment alone; substitute your installed Python 3.11/3.12 command if needed.

```sh
python3.12 -m venv .venv-vision
source .venv-vision/bin/activate
python -m pip install -r requirements-vision.txt
python run_sorter.py --help
```

The existing `.env` must contain `CALORA_ADDRESS` for the Camlora `/shot.jpg`
endpoint. Saved-image commands do not require the phone URL. Do not commit it.

`config/vision.json` selects `device: "auto"`: Apple GPU via MPS if available,
otherwise CUDA on another supported machine or CPU. Set `device: "cpu"` if an
MPS operation is unsupported. Actual model inference and latency must be tested
on the team's Mac. GUI tools need the normal desktop OpenCV package, not
`opencv-python-headless`.

Paths inside the vision config are relative to the repository, even if a command
is launched from another directory. Pass a different config before the subcommand:
`python run_sorter.py --config config/my_vision.json inspect --image ...`.

## 2. Capture and box-label detector photos

Keep the real camera fixed, at the resolution/orientation intended for the demo,
with the arm at LOAD. Vary parts, rotation, location, and object combinations.
Include some empty-table photos so the fork, marks and background are negatives.
Only label real components, including their leads; never label the fork or text.

As an initial collection, try 40 varied training photos and 12 independently
staged validation photos. Those counts are not an accuracy guarantee. Do not
use neighbouring identical video frames as independent validation examples.

```sh
python -m vision.dataset capture --output data/raw/train --count 40
python -m vision.dataset capture --output data/raw/val --count 12
python -m vision.dataset label --images data/raw/train --split train
python -m vision.dataset label --images data/raw/val --split val
```

Draw a rectangle around **every** part. In the window, Enter/Space adds each
box; Esc finishes that photo. In the terminal, `s` saves, `n` skips, `q` quits.
For a photo with no boxes, `e` explicitly saves an empty-table label. Existing
labelled photos are skipped on the next invocation. To relabel, delete the
matching label and image under `data/components/`, then rerun the command.

All boxes have class ID `0` (`component`), regardless of their later category.
The tool writes YOLO-format `images/{train,val}`, `labels/{train,val}` and
`data.yaml` under `data/components/`. To use an existing YOLO dataset, provide
that structure and use the same single class. The training command regenerates
`data.yaml` for the local dataset path. Duplicate train/val files, missing labels,
invalid boxes and nonzero class IDs are rejected.

## 3. Train the generic detector before the demo

```sh
python -m vision.dataset train --epochs 75 --device auto
```

This starts with pretrained `yolo11n.pt`, fine-tunes one `component` class and
copies the best checkpoint to `models/component.pt`. The run, validation
metrics and predictions are under `runs/component*`. First use requires network
access to download the starting weights. Training is preparation, not teach mode.

Defaults use a 960-pixel detector input and batch size 4. If memory is tight,
lower `--batch`; if needed, benchmark `--imgsz 640`, remembering that small-part
recall may change. Inference resolution is separately configured in
`config/vision.json`. Evaluate missed objects and merged boxes on held-out scenes,
not just classification success on the boxes the detector happened to find.

The runtime refuses standard COCO weights or a model whose only class is not
`component`. A single generic class still does not guarantee detection of every
unfamiliar shape. Teach mode cannot recognise a part that YOLO never detects.

## 4. Calibrate pixels to the table

1. Put at least four visible, noncollinear marks at **measured** positions in
   the handoff's table frame: yaw axis is `(0,0)`, +y is LOAD, units are mm.
2. Create `config/calibration_points.json` with
   `{"table_points_mm": [[x1,y1], [x2,y2], [x3,y3], [x4,y4]]}`.
   `config/calibration_points.example.json` illustrates the format only; its
   coordinates are not measurements of your build.
3. Capture an empty-table image with the fork at LOAD using the existing camera
   script, then run:

```sh
python camera_capture.py
python run_sorter.py calibrate --image captures/part.jpg --points config/calibration_points.json
```

Click the reference marks in the JSON order. Enter accepts and Backspace undoes.
Then click the four corners of a convex, unobstructed table-view region in
boundary order. Keep this region inside the actual carrier window, away from
the fork and Camlora watermark. It defines the detector ROI and edge rejection.
Use the largest reliably visible area, not just the current component's box.

The calibration is saved to `config/calibration.json`, with original image size.
Resize/orientation changes are rejected. Moving the phone, changing lens/zoom,
or changing the mount requires recalibration even if image dimensions match.

Check **additional** independently measured positions, not just the fitted marks:

```sh
python run_sorter.py map --pixel 540 960
```

Substitute the real source-pixel position. Aim for <=2 mm error. The default
object position is the detected bounding-box centre, an approximation to the
footprint centre. If useful, capture a separate empty-table background and set
`background` in the config to its path: foreground subtraction then estimates
the changed object's centroid inside each box. Background and input resolution
must match, and the arm/lighting/camera must stay fixed. Neither method measures
depth or automatically corrects parallax on tall components.

Only detected objects in the calibrated view can be considered by the planner.
Clear unseen areas before motion. An object touching the visible-area boundary
holds the scene because its full geometry is unknown.

## 5. Teach categories without retraining

```sh
python run_sorter.py teach --label bolt --bin 1 --count 6
python run_sorter.py teach --label LED --bin 2 --count 6
python run_sorter.py classes
```

Before each shot, rotate/flip/reposition the part, remove your hand and press
Enter. Draw exactly one object's full box for each example. The same encoder
stays loaded throughout `--count`; its weights remain frozen. For category
generalisation, teach several physical specimens, not just one specimen's views.

Saved-image teaching is also supported:

```sh
python run_sorter.py teach --image captures/part.jpg --label bolt --bin 1 --box 420 600 500 760
```

Replace those example pixel bounds with the actual box. Teaching saves crops
and metadata to `data/taught/`, embeddings to `data/memory.json`, and the category
mapping to `config/bins.json`. The first teaching command downloads the official
DINOv2 code and weights via PyTorch Hub. Run this before the demo so they are
cached. Changing the encoder/preprocessing requires rebuilding the memory.

For each category, recognition averages cosine similarity to its best few
examples (`neighbours_per_class`, default 3). The winning category must exceed
`similarity_threshold` and lead the runner-up by `similarity_margin`.
With only one taught category there is no runner-up; the absolute threshold
still applies. These are match scores, **not calibrated probabilities**.
Defaults 0.8 / 0.05 are starting settings, not validated cutoffs. Tune them with
separate known and unknown test specimens; visually similar unknowns can still
be accepted incorrectly. More than four categories can share the four bins.

## 6. Inspect before connecting motion

```sh
python run_sorter.py inspect --image captures/part.jpg
python run_sorter.py run
```

`inspect` analyses one saved image. `run` without `--execute` takes two fresh
phone snapshots and reports a dry-run selection. Neither opens a serial port.
JSON and annotated JPEG reports are written to `data/reports/latest.*`.
The JSON includes detection index, pixel box, table mm, extent estimate,
classification scores, bin, selection and rejection reasons.

### Which part goes first?

The planner considers only recognised, mapped, reachable candidates. It checks
each proposed pick against **all** other detections, including unknown and
unreachable parts. It calls `sorter_host.arc_blocks()` for aim, extension,
rotation, push/retraction and return. Each obstacle's mapped box radius plus
`collision_margin_mm` inflates the fork envelopes. Parked-fork overlap or an
incomplete view holds the scene.

Among clear candidates, choose the shortest estimated complete motion using
`sorter_host.plan_pick().total_s`; break ties by recognition score then detection
index. This is a greedy next-pick rule, not a global minimum-time ordering.
It avoids factorial search and recalculates after every motion. If none is
clear, ask someone to reposition a part. Physical separation alone does not
ensure a clear swept path. The geometry checks are conservative planning aids,
not validated collision guarantees. Parts must still satisfy the handoff's size
and radial-orientation assumptions; bounding boxes do not validate those poses.

## 7. Live sorting and live teaching

Complete the existing bench calibration first. Then:

```sh
python run_sorter.py run --execute --port /dev/cu.usbserial-XXXX
```

Substitute the real port. The program keeps one `Sorter` connection, verifies
saved servo calibration, and asks for explicit session arming as required by
the handoff. It reads current motion/reach settings using `SET?`; no pixels
are sent. It calls the existing `send_pick(x_mm, y_mm, bin_no)` API, which owns
job IDs, checksums, ACK/DONE/FAULT handling and duplicate-ID recovery.

Before each pick, both photos must agree on every detected object's location,
approximate size and category within `stability_mm`. STATUS must say ARMED at
LOAD before imaging and again before dispatch. After DONE, two new photos must
show the target gone and the remaining detections stable. This is evidence of
removal, not proof of arrival in the correct bin. Otherwise it sends STOP and
asks for inspection. A fault, no ACK, timeout, reset/disarm or camera error also
ends the live run without automatically retrying the pick. HOME recovery is
offered after motion errors; it does not resume sorting automatically.

When holding on an unknown part, type **t** to enter a category and bin, draw
its box, and add an example using the already loaded encoder and the same
serial session. Repeat with varied views as needed, then press Enter to
re-observe. This is the live teach-mode demo path. A known object can still be
held for reach/collision reasons even after teaching.

Ctrl-C or quitting sends STOP and closes the port. Reopening requires session
arming again. The firmware has no position/jam feedback; follow the hardware
owner's calibrated operating workflow.

## Validation and limits

```sh
python -m unittest discover -s tests -v
python -m unittest host/test_sorter_host.py -v
```

Tests cover projective calibration, edge/resolution rejection, example teaching
and unknown rejection, single-class annotation validation, cropped-detector
coordinate offsets, blocker-aware next-pick selection, and synthetic image
observations through the real host protocol against scripted serial replies.
No model download or hardware is needed for these tests; NumPy and Pillow are
enough. They do not establish model accuracy, Mac/MPS compatibility, GUI
behaviour, camera calibration accuracy, or physical collision avoidance.

Upstream APIs: [Ultralytics prediction](https://docs.ultralytics.com/modes/predict/),
[training/MPS](https://docs.ultralytics.com/modes/train/), and
[DINOv2 model card](https://github.com/facebookresearch/dinov2/blob/main/MODEL_CARD.md).
