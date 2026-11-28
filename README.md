# AutoSorter

## Sorter firmware and laptop client

Phone photo → laptop recognition → USB serial → ESP32-S3 → 2 × MG90S (yaw, fork extension).
The laptop decides everything; the ESP32 runs one `PICK` at a time. Nothing is hardware-validated yet.

- `firmware/`: PlatformIO project (`pio run -e esp32s3`; tests: `test/run_native_tests.sh`, `test/run_sim.sh`)
- `host/sorter_host.py`: CLI and `send_pick()` (`pip install -r host/requirements.txt`; try `--dry-run pick 20 20 3`)
- `docs/PROTOCOL.md`: serial protocol, table frame and assumptions
- `docs/BENCH_TEST.md`: bring-up and calibration plan
