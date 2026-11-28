"""Photo -> detections -> table mm -> categories -> one next pick."""
from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np

from .models import crop_object
from .planner import Decision, Part, choose_next


@dataclass
class Scene:
    parts: list[Part]
    decision: Decision
    issues: list[str] = field(default_factory=list)

    def report(self):
        return {"parts": [asdict(p) for p in self.parts], "issues": self.issues,
                "selection": asdict(self.decision)}


def footprint_centre(image, background, box, threshold=30):
    """Optional centroid of the largest changed region INSIDE a detection.

    A flat-table background helps, but this is still a 2D appearance centroid,
    not a depth measurement or an automatic correction for parallax.
    """
    import cv2

    x1, y1, x2, y2 = map(int, box)
    diff = cv2.absdiff(image[y1:y2, x1:x2], background[y1:y2, x1:x2]).max(axis=2)
    mask = (diff > threshold).astype(np.uint8) * 255
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    moment = cv2.moments(contour)
    if moment["m00"] < 4:
        return None
    return x1 + moment["m10"] / moment["m00"], y1 + moment["m01"] / moment["m00"]


class Pipeline:
    def __init__(self, detector, encoder, memory, calibration, bins, config, background=None):
        self.detector, self.encoder, self.memory = detector, encoder, memory
        self.calibration, self.bins, self.config = calibration, bins, config
        self.background = background
        self.geometry = None  # live runs replace with the firmware's SET? values

    def analyse(self, image) -> Scene:
        cal, cfg = self.calibration, self.config
        cal.check_image(image)
        if self.background is not None:
            cal.check_image(self.background)
        detections = self.detector.detect(image, cal)
        parts, crops, issues = [], [], []
        for i, detection in enumerate(detections):
            box = detection.box
            x1, y1, x2, y2 = box
            h, w = image.shape[:2]
            if not (0 <= x1 < x2 <= w - 1 and 0 <= y1 < y2 <= h - 1) or not cal.box_inside(box, cfg.edge_margin_px):
                issues.append(f"Object {i} touches the visible-area edge; reposition it")
                continue
            centre = ((x1 + x2) / 2, (y1 + y2) / 2)
            method = "bbox_center"
            if self.background is not None:
                foreground = footprint_centre(image, self.background, box, cfg.background_threshold)
                if foreground is None:
                    issues.append(f"Object {i} has no reliable foreground centroid")
                    continue
                centre, method = foreground, "foreground_centroid"
            mapped = cal.map([centre, (x1, y1), (x2, y1), (x2, y2), (x1, y2)])
            x, y = mapped[0]
            radius = float(np.linalg.norm(mapped[1:] - mapped[0], axis=1).max())
            parts.append(Part(i, box, float(x), float(y), radius,
                              detection_score=detection.confidence, centre_method=method))
            crops.append(crop_object(image, box))
        features = self.encoder.encode(crops)
        if len(features) != len(parts):
            raise ValueError("Encoder returned the wrong number of embeddings")
        for part, feature in zip(parts, features):
            match = self.memory.match(feature, cfg.similarity_threshold, cfg.similarity_margin, cfg.neighbours_per_class)
            part.label, part.similarity, part.margin, part.reason = match.label, match.score, match.margin, match.reason
            part.bin_no = self.bins.get(match.label)
            if part.label and part.bin_no is None:
                part.reason = "no_bin"
        # Even an unclassified or unmappable partial detection can obstruct a
        # pick; never silently discard it and move the mechanism anyway.
        decision = Decision(None, "incomplete_view") if issues else choose_next(parts, cfg.collision_margin_mm, self.geometry)
        return Scene(parts, decision, issues)


def draw_scene(image, scene: Scene):
    import cv2

    result = image.copy()
    selected = scene.decision.selected
    for part in scene.parts:
        colour = (0, 200, 0) if selected is part else (0, 180, 255)
        x1, y1, x2, y2 = map(int, part.box)
        cv2.rectangle(result, (x1, y1), (x2, y2), colour, 2)
        text = f"#{part.index} {part.label or 'unknown'} ({part.x:.1f},{part.y:.1f})mm"
        cv2.putText(result, text, (x1, max(18, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1)
    cv2.putText(result, scene.decision.reason, (12, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 180, 255), 2)
    return result
