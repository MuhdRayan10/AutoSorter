# AutoSorter

## Standalone CV demo GUI

Run `python run_cv_demo.py` in the vision environment to open **Vision Lab**:
upload images or capture phone snapshots, inspect recognition, and teach new
categories. No ESP32 or table calibration is required. If the component detector
is not trained yet, draw regions manually to demonstrate DINOv2 classification.
Setup and demo flow: [docs/CV_DEMO.md](docs/CV_DEMO.md).

## Laptop vision and teach mode

Generic single-class YOLO component detection → per-object frozen DINOv2
embeddings → teachable example matching → table-mm calibration → collision-aware
next-pick selection → the existing ESP32 serial client.

**Start with [docs/VISION.md](docs/VISION.md)** for Mac setup, photo labelling,
detector training, calibration, teaching, dry runs and live sorting.
Detector weights and physical calibration must be supplied before live use.

Tests without models/hardware: `python -m unittest discover -s tests -v`

## Sorter firmware and laptop client

Phone photo → laptop recognition → USB serial → ESP32-S3 → 2 × MG90S (yaw, fork extension).
The laptop decides everything; the ESP32 runs one `PICK` at a time. Nothing is hardware-validated yet.

- `firmware/`: PlatformIO project (`pio run -e esp32s3`; tests: `test/run_native_tests.sh`, `test/run_sim.sh`)
- `host/sorter_host.py`: CLI and `send_pick()` (`pip install -r host/requirements.txt`; try `--dry-run pick 20 20 3`)
- `docs/PROTOCOL.md`: serial protocol, table frame and assumptions
- `docs/BENCH_TEST.md`: bring-up and calibration plan
