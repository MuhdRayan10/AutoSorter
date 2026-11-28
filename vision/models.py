"""Small adapters around Ultralytics and frozen DINOv2 (loaded lazily)."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

ENCODER_ID = "dinov2_vits14:cls:rgb-square-bicubic224-imagenet:v1"


def choose_device(requested="auto") -> str:
    import torch

    if requested == "auto":
        if torch.backends.mps.is_available():
            return "mps"
        return "cuda:0" if torch.cuda.is_available() else "cpu"
    if requested == "mps" and not torch.backends.mps.is_available():
        raise ValueError("MPS unavailable on this Mac/PyTorch build; set device to cpu")
    if requested == "cuda:0" and not torch.cuda.is_available():
        raise ValueError("CUDA unavailable; set device to auto or cpu")
    return requested


def read_image(path: Path) -> np.ndarray:
    from PIL import Image

    # Calibration, annotation, and inference always use the same stored pixels.
    try:
        with Image.open(path) as image:
            return np.asarray(image.convert("RGB"))[:, :, ::-1].copy()
    except OSError as exc:
        raise ValueError(f"Cannot decode image: {path}") from exc


@dataclass(frozen=True)
class Detection:
    box: tuple[float, float, float, float]  # xyxy in the ORIGINAL image
    confidence: float


def crop_object(image: np.ndarray, box) -> np.ndarray:
    """Padded BGR crop, identical for teach and recognition."""
    x1, y1, x2, y2 = map(float, box)
    if not np.isfinite([x1, y1, x2, y2]).all() or x2 <= x1 or y2 <= y1:
        raise ValueError("Invalid object box")
    pad = 0.08 * max(x2 - x1, y2 - y1)
    h, w = image.shape[:2]
    xa, ya = max(0, int(np.floor(x1 - pad))), max(0, int(np.floor(y1 - pad)))
    xb, yb = min(w, int(np.ceil(x2 + pad))), min(h, int(np.ceil(y2 + pad)))
    if xa >= xb or ya >= yb:
        raise ValueError("Object crop is outside the image")
    return image[ya:yb, xa:xb].copy()


class ComponentDetector:
    def __init__(self, weights: Path, device="auto", confidence=0.25, image_size=960):
        if not weights.is_file():
            raise ValueError(f"Missing component detector: {weights}. Label photos and run python -m vision.dataset train first.")
        from ultralytics import YOLO

        self.model = YOLO(str(weights))
        names = self.model.names
        names = [names[i] for i in sorted(names)] if isinstance(names, dict) else list(names)
        if names != ["component"] or self.model.task != "detect":
            raise ValueError("Use a detection checkpoint trained with exactly one class named component; COCO weights are not a component detector")
        self.device = choose_device(device)
        self.confidence, self.image_size = confidence, image_size

    def detect(self, image: np.ndarray, calibration) -> list[Detection]:
        # Restrict the detector to the calibrated aperture, excluding the watermark.
        lo = np.floor(calibration.polygon.min(axis=0)).astype(int)
        hi = np.ceil(calibration.polygon.max(axis=0)).astype(int) + 1
        x0, y0 = lo
        x3, y3 = hi
        result = self.model.predict(source=image[y0:y3, x0:x3], conf=self.confidence,
                                    imgsz=self.image_size, device=self.device, verbose=False)[0]
        if result.boxes is None:
            return []
        boxes = result.boxes.xyxy.detach().cpu().numpy()
        scores = result.boxes.conf.detach().cpu().numpy()
        out = []
        for box, score in zip(boxes, scores):
            box = np.asarray(box, float) + [x0, y0, x0, y0]
            if not np.isfinite(box).all() or not np.isfinite(score) or box[2] <= box[0] or box[3] <= box[1]:
                raise ValueError("Detector returned an invalid box")
            # Ignore only boxes entirely outside the visible polygon. A partial
            # overlap is retained so the pipeline can HOLD on an occluded part.
            if calibration.intersects_box(box):
                out.append(Detection(tuple(map(float, box)), float(score)))
        return sorted(out, key=lambda d: d.box)


def preprocess_crop(crop: np.ndarray) -> np.ndarray:
    """Square-pad without cropping leads; convert BGR to normalized RGB CHW."""
    from PIL import Image

    rgb = Image.fromarray(crop[:, :, ::-1])
    side = max(rgb.size)
    square = Image.new("RGB", (side, side), (127, 127, 127))
    square.paste(rgb, ((side - rgb.width) // 2, (side - rgb.height) // 2))
    array = np.asarray(square.resize((224, 224), Image.Resampling.BICUBIC), dtype=np.float32) / 255
    array = (array - np.array([0.485, 0.456, 0.406], np.float32)) / np.array([0.229, 0.224, 0.225], np.float32)
    return array.transpose(2, 0, 1).copy()


class DinoEncoder:
    encoder_id = ENCODER_ID

    def __init__(self, device="auto"):
        import torch

        self.torch = torch
        self.device = choose_device(device)
        # Downloads the official backbone + weights on first use; cache before demo.
        self.model = torch.hub.load("facebookresearch/dinov2", "dinov2_vits14", pretrained=True, trust_repo=True)
        self.model.eval().requires_grad_(False).to(self.device)

    def encode(self, crops: list[np.ndarray]) -> np.ndarray:
        torch = self.torch
        batches = []
        for start in range(0, len(crops), 8):
            tensors = []
            for crop in crops[start:start + 8]:
                tensors.append(torch.from_numpy(preprocess_crop(crop)))
            with torch.inference_mode():
                features = self.model(torch.stack(tensors).to(self.device))
                features = torch.nn.functional.normalize(features, dim=1)
            batches.append(features.cpu().numpy())
        return np.concatenate(batches) if batches else np.empty((0, 384), np.float32)
