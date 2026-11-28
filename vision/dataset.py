"""Capture, box-label, and train the generic single-class component detector.

Run `python -m vision.dataset --help`. This never opens the serial port.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
from pathlib import Path
from uuid import uuid4

from .config import project_path
from .models import choose_device, read_image

IMAGE_EXTENSIONS = {".jpg", ".jpeg", ".png"}


def yolo_lines(boxes, width, height) -> str:
    lines = []
    for x1, y1, x2, y2 in boxes:
        if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
            raise ValueError("A component box is outside the image")
        lines.append(f"0 {(x1+x2)/2/width:.8f} {(y1+y2)/2/height:.8f} {(x2-x1)/width:.8f} {(y2-y1)/height:.8f}")
    return "\n".join(lines) + ("\n" if lines else "")


def write_dataset_config(root: Path) -> Path:
    root.mkdir(parents=True, exist_ok=True)
    # JSON is also valid YAML; Ultralytics accepts this .yaml file.
    path = root / "data.yaml"
    path.write_text(json.dumps({"path": str(root.resolve()), "train": "images/train",
                                "val": "images/val", "names": {"0": "component"}}, indent=2) + "\n")
    return path


def validate_dataset(root: Path):
    digests = set()
    counts = {}
    for split in ("train", "val"):
        images = sorted(p for p in (root / "images" / split).glob("*") if p.suffix.lower() in IMAGE_EXTENSIONS)
        if not images:
            raise ValueError(f"No {split} images; label separate capture sessions for train and val")
        objects = 0
        for image in images:
            digest = hashlib.sha256(image.read_bytes()).hexdigest()
            if split == "val" and digest in digests:
                raise ValueError("The same photo appears in train and val; use independent validation photos")
            if split == "train":
                digests.add(digest)
            label = root / "labels" / split / (image.stem + ".txt")
            if not label.exists():
                raise ValueError(f"Missing labels for {image.name}; save empty labels explicitly for a background-only photo")
            for line in label.read_text().splitlines():
                values = line.split()
                if len(values) != 5 or values[0] != "0":
                    raise ValueError(f"Expected only class 0 (component): {label}")
                cx, cy, w, h = map(float, values[1:])
                if not (0 < w <= 1 and 0 < h <= 1 and w/2 - 1e-7 <= cx <= 1 - w/2 + 1e-7
                        and h/2 - 1e-7 <= cy <= 1 - h/2 + 1e-7):
                    raise ValueError(f"Invalid normalized box in {label}")
                objects += 1
        if not objects:
            raise ValueError(f"{split} needs some component boxes as well as any empty-table photos")
        counts[split] = {"images": len(images), "objects": objects}
    return counts


def capture_phone():
    # Import lazily so offline commands do not require CALORA_ADDRESS.
    from camera_capture import capture_image

    try:
        return capture_image("vision_live.jpg")
    except Exception as exc:
        raise RuntimeError(f"Phone capture failed ({type(exc).__name__}); check CALORA_ADDRESS and the phone connection locally. URL omitted.") from None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    capture = sub.add_parser("capture", help="capture varied, manually staged phone snapshots")
    capture.add_argument("--output", default="data/raw/train")
    capture.add_argument("--count", type=int, default=1)
    label = sub.add_parser("label", help="draw component boxes with the mouse")
    label.add_argument("--images", required=True)
    label.add_argument("--dataset", default="data/components")
    label.add_argument("--split", choices=["train", "val"], required=True)
    train = sub.add_parser("train", help="fine-tune YOLO11n to one component class")
    train.add_argument("--dataset", default="data/components")
    train.add_argument("--epochs", type=int, default=75)
    train.add_argument("--imgsz", type=int, default=960)
    train.add_argument("--batch", type=int, default=4)
    train.add_argument("--device", choices=["auto", "cpu", "mps", "cuda:0"], default="auto")
    train.add_argument("--base", default="yolo11n.pt")
    args = parser.parse_args(argv)
    if args.command == "capture":
        if args.count < 1:
            parser.error("--count must be positive")
        folder = project_path(args.output)
        folder.mkdir(parents=True, exist_ok=True)
        for i in range(args.count):
            input(f"Stage photo {i+1}/{args.count}; remove your hand, then press Enter: ")
            target = folder / f"{uuid4().hex}.jpg"
            shutil.copyfile(capture_phone(), target)
            print(f"Saved {target}")
        return 0
    root = project_path(args.dataset)
    if args.command == "label":
        from .ui import select_boxes

        source = project_path(args.images)
        paths = sorted(p for p in source.iterdir() if p.suffix.lower() in IMAGE_EXTENSIONS)
        if not paths:
            parser.error("No JPG/PNG photos in --images")
        for path in paths:
            stem = path.stem + "_" + hashlib.sha256(path.read_bytes()).hexdigest()[:8]
            dest = root / "images" / args.split / (stem + path.suffix.lower())
            labels = root / "labels" / args.split / (stem + ".txt")
            if labels.exists():
                print(f"Already labelled: {path.name}")
                continue
            image = read_image(path)
            print(f"Photo: {path.name}")
            boxes = select_boxes(image)
            prompt = "s: save boxes, n: skip, q: quit: " if boxes else "e: save EMPTY-TABLE label, n: skip, q: quit: "
            action = input(prompt).strip().lower()
            if action == "q":
                break
            if action != ("s" if boxes else "e"):
                continue
            text = yolo_lines(boxes, image.shape[1], image.shape[0])
            dest.parent.mkdir(parents=True, exist_ok=True)
            labels.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(path, dest)
            labels.write_text(text)
            print(f"Saved {len(boxes)} boxes")
        write_dataset_config(root)
        return 0
    if min(args.epochs, args.batch, args.imgsz) < 1:
        parser.error("epochs, batch, and imgsz must be positive")
    print("Dataset:", validate_dataset(root))
    data = write_dataset_config(root)
    from ultralytics import YOLO

    model = YOLO(args.base)
    model.train(data=str(data), epochs=args.epochs, imgsz=args.imgsz, batch=args.batch,
                device=choose_device(args.device), project=str(project_path("runs")),
                name="component", workers=0, seed=42, deterministic=True)
    best = Path(model.trainer.best)
    if not best.is_file():
        raise RuntimeError("Training did not produce best.pt")
    destination = project_path("models/component.pt")
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(best, destination)
    print(f"Saved {destination}. Check detector recall on held-out photos before live sorting.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, OSError, RuntimeError) as exc:
        raise SystemExit(str(exc))
