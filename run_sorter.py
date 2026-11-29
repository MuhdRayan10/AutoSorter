#!/usr/bin/env python3
"""Mac laptop vision: calibrate, teach categories, inspect, and sort.

Default run is a single dry run; serial motion requires `run --execute --port …`.
See docs/VISION.md for the full capture / label / train / calibrate workflow.
"""
from __future__ import annotations

import argparse
import json
from uuid import uuid4

from host import sorter_host as sh
from vision.calibration import Calibration
from vision.config import Config, project_path, read_bins, write_json
from vision.controller import Controller, MotionError, check_idle, tokens
from vision.dataset import capture_phone
from vision.memory import ExampleMemory
from vision.models import ENCODER_ID, ComponentDetector, DinoEncoder, crop_object, read_image
from vision.pipeline import Pipeline, draw_scene


def photo(image_path=None):
    return read_image(project_path(image_path) if image_path else capture_phone())


def load_pipeline(cfg):
    cal = Calibration.load(project_path(cfg.calibration))
    detector = ComponentDetector(project_path(cfg.detector_weights), cfg.device,
                                 cfg.detector_confidence, cfg.detector_image_size)
    encoder = DinoEncoder(cfg.device)
    print(f"Detector device: {detector.device}; encoder device: {encoder.device}")
    memory = ExampleMemory.load(project_path(cfg.memory), encoder.encoder_id)
    background = read_image(project_path(cfg.background)) if cfg.background else None
    return Pipeline(detector, encoder, memory, cal, read_bins(project_path(cfg.bins)), cfg, background)


def save_report(scene, image, output):
    import cv2

    path = project_path(output)
    path.parent.mkdir(parents=True, exist_ok=True)
    write_json(path.with_suffix(".json"), scene.report())
    if not cv2.imwrite(str(path.with_suffix(".jpg")), draw_scene(image, scene)):
        raise OSError("Could not save annotated scene")
    print(json.dumps(scene.report(), indent=2, allow_nan=False))
    print(f"Report: {path.with_suffix('.json')}; overlay: {path.with_suffix('.jpg')}")


def arm_session(sorter):
    ready = tokens(sorter.ping(), "READY")
    # HALTED is what every previous session leaves behind (it STOPs on exit);
    # the firmware's ARM-from-HALTED homes slowly, so it is a normal start state.
    if ready.get("state") not in ("DISARMED", "ARMED", "HALTED"):
        raise MotionError("ESP32 is not idle; inspect/recover with the existing host shell first")
    status = tokens(sorter.command("STATUS"), "STATUS")
    if status.get("cal_yaw") != "saved" or status.get("cal_ext") != "saved":
        raise MotionError("Calibrate both servo axes with the existing bench workflow before live sorting")
    instruction = {
        "DISARMED": "With motors disarmed, place the mechanism at LOAD. Check that the table and push paths are clear. ",
        "HALTED": "The ESP32 is HALTED. ARM first returns it slowly to LOAD (fork retracts, then yaw turns). "
                  "Check that the table and push paths are clear. ",
    }.get(ready["state"], "Check that the mechanism is at LOAD and the table and push paths are clear. ")
    if input(instruction + "Type ARM to start this session: ").strip() != "ARM":
        raise MotionError("Arming cancelled")
    if sorter.command("ARM", timeout=30) != "OK ARMED":
        raise MotionError("ESP32 did not acknowledge ARM")


def teach_example(cfg, encoder, memory, bins, image, label, bin_no, box=None):
    from PIL import Image

    label = label.strip()
    if not label or type(bin_no) is not int or bin_no not in (1, 2, 3, 4):
        raise ValueError("Teaching needs a category name and bin 1..4")
    if box is None:
        from vision.ui import select_boxes

        boxes = select_boxes(image, "Draw ONE object to teach")
        if len(boxes) != 1:
            raise ValueError("Draw exactly one full component box for each teaching example")
        box = boxes[0]
    x1, y1, x2, y2 = box
    if not (0 <= x1 < x2 <= image.shape[1] and 0 <= y1 < y2 <= image.shape[0]):
        raise ValueError("Teaching box is outside the image")
    crop = crop_object(image, box)
    vector = encoder.encode([crop])[0]
    example = project_path("data/taught") / (uuid4().hex + ".png")
    example.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(crop[:, :, ::-1]).save(example)
    write_json(example.with_suffix(".json"), {"label": label, "bin": bin_no, "encoder_id": encoder.encoder_id})
    memory.add(label, vector)
    bins[label] = bin_no
    memory.save(project_path(cfg.memory))
    write_json(project_path(cfg.bins), bins)
    print(f"Taught {label} -> bin {bin_no}; {sum(s['label'] == label for s in memory.samples)} examples of this category. Encoder weights unchanged.")


def run_live(pipeline, port, output):
    # All models are loaded before the serial connection opens. Reopening this
    # port inside the loop would reset the ESP32 and discard its armed state.
    sorter = sh.Sorter.open(port)
    controller = Controller(pipeline, lambda: photo(), sorter)
    try:
        arm_session(sorter)
        while True:
            before, after = controller.cycle()
            # After an actual pick the latest frame corresponds to `after`.
            save_report(after if after is not None else before, controller.last_image, output)
            if after is None:
                print(f"Holding: {before.decision.reason}")
                action = input("Enter: observe again; t: teach an object; q: quit: ").strip().lower()
                if action == "q":
                    return 0
                if action == "t":
                    check_idle(sorter)
                    label = input("Category name: ").strip()
                    bin_text = input("Destination bin (1..4): ").strip()
                    if not label or bin_text not in ("1", "2", "3", "4"):
                        print("Teaching cancelled: enter a category and a bin from 1 to 4")
                        continue
                    # Reuse the already loaded encoder and the same serial session.
                    teach_example(pipeline.config, pipeline.encoder, pipeline.memory, pipeline.bins,
                                  photo(), label, int(bin_text))
            else:
                print(f"Removal observed for #{before.decision.selected.index}; bin arrival is not verified. Re-observing before the next pick.")
    except MotionError as exc:
        sorter.send("STOP")
        print(str(exc))
        if input("Inspect the mechanism. Type HOME to return to LOAD, or Enter to leave it stopped: ").strip() == "HOME":
            # HOME sends no immediate reply, only "OK HOME_DONE" when finished;
            # wait for that so the STOP below cannot cut the homing short.
            sorter.drain()
            sorter.send("HOME")
            done = sorter.wait_for(lambda l: l == "OK HOME_DONE" or l.startswith(("ERR", "FAULT")), 30)
            print(done or "No HOME acknowledgement; inspect before restarting")
        return 1
    finally:
        try:
            sorter.send("STOP")
            sorter.ser.flush()
        finally:
            sorter.ser.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default="config/vision.json")
    sub = parser.add_subparsers(dest="command", required=True)
    cal = sub.add_parser("calibrate", help="click known table marks, then the visible aperture")
    cal.add_argument("--image", help="saved photo; otherwise capture from phone")
    cal.add_argument("--points", required=True, help="JSON with measured table_points_mm, in click order")
    mapper = sub.add_parser("map", help="verify a pixel coordinate against an independent measured table point")
    mapper.add_argument("--pixel", type=float, nargs=2, required=True, metavar=("U", "V"))
    teach = sub.add_parser("teach", help="add one labelled example without retraining")
    teach.add_argument("--image", help="saved photo; otherwise capture from phone")
    teach.add_argument("--label", required=True)
    teach.add_argument("--bin", type=int, choices=[1, 2, 3, 4], required=True)
    teach.add_argument("--count", type=int, default=1, help="capture several examples while keeping DINOv2 loaded")
    teach.add_argument("--box", type=float, nargs=4, metavar=("X1", "Y1", "X2", "Y2"), help="source-pixel box; otherwise draw one")
    sub.add_parser("classes", help="list taught categories, examples, and bin mappings")
    inspect = sub.add_parser("inspect", help="analyse a saved photo without opening a serial port")
    inspect.add_argument("--image", required=True)
    inspect.add_argument("--output", default="data/reports/latest")
    run = sub.add_parser("run", help="observe phone snapshots; defaults to one dry run")
    run.add_argument("--execute", action="store_true", help="enable serial motion with explicit session arming")
    run.add_argument("--port", help="ESP32 serial port, e.g. /dev/cu.usbserial-XXXX")
    run.add_argument("--output", default="data/reports/latest")
    args = parser.parse_args(argv)
    cfg = Config.load(args.config)
    if args.command == "classes":
        memory = ExampleMemory.load(project_path(cfg.memory), ENCODER_ID)
        bins = read_bins(project_path(cfg.bins))
        names = sorted({s["label"] for s in memory.samples} | bins.keys())
        for label in names:
            count = sum(s["label"] == label for s in memory.samples)
            print(f"{label}: {count} examples, bin {bins.get(label, 'unassigned')}")
        if not names:
            print("No categories taught yet")
        return 0
    if args.command == "calibrate":
        from vision.ui import click_points

        image = photo(args.image)
        data = json.loads(project_path(args.points).read_text())
        mm = data["table_points_mm"]
        print("Reference mark click order (TABLE mm):", mm)
        px = click_points(image, len(mm), "Known marks in listed order")
        print("Now mark the four corners of the unobstructed TABLE view in clockwise or counterclockwise order.")
        polygon = click_points(image, 4, "Visible table boundary in order")
        calibration = Calibration.fit(px, mm, (image.shape[1], image.shape[0]), polygon)
        calibration.save(project_path(cfg.calibration))
        print("Calibration saved. Four fit points are not an accuracy test: use `map --pixel U V` at additional independently measured spots. Aim for <=2 mm error.")
        return 0
    if args.command == "map":
        point = Calibration.load(project_path(cfg.calibration)).map([args.pixel])[0]
        print(f"x={point[0]:.3f} y={point[1]:.3f} mm; reach={sh.check_reach(*point) or 'reachable'} (host defaults)")
        return 0
    if args.command == "teach":
        if not args.label.strip():
            parser.error("--label cannot be blank")
        if args.count < 1 or (args.image and args.count != 1):
            parser.error("Use a positive --count; a saved --image supplies exactly one example")
        encoder = DinoEncoder(cfg.device)
        memory = ExampleMemory.load(project_path(cfg.memory), encoder.encoder_id)
        bins = read_bins(project_path(cfg.bins))
        for i in range(args.count):
            if args.count > 1:
                input(f"Example {i+1}/{args.count}: rotate/reposition the component, remove your hand, then press Enter: ")
            teach_example(cfg, encoder, memory, bins, photo(args.image), args.label, args.bin, args.box)
        return 0
    if args.command == "run" and args.execute and not args.port:
        parser.error("run --execute requires --port")
    pipeline = load_pipeline(cfg)
    if args.command == "inspect":
        image = photo(args.image)
        save_report(pipeline.analyse(image), image, args.output)
        return 0
    if args.execute:
        return run_live(pipeline, args.port, args.output)
    controller = Controller(pipeline, lambda: photo())
    scene, _ = controller.cycle()
    save_report(scene, controller.last_image, args.output)
    print("Dry run: no serial port opened and no motion sent")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit("Stopped")
    except (ValueError, OSError, RuntimeError, ImportError) as exc:
        raise SystemExit(str(exc))
