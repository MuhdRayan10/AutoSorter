"""Image pixels to the table plane. No image rotation/resizing is implicit."""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .config import write_json


@dataclass
class Calibration:
    matrix: np.ndarray
    image_size: tuple[int, int]  # width, height
    polygon: np.ndarray  # visible, unobstructed table region in source pixels

    def __post_init__(self):
        self.matrix = np.asarray(self.matrix, dtype=float)
        self.polygon = np.asarray(self.polygon, dtype=float)
        if self.matrix.shape != (3, 3) or not np.isfinite(self.matrix).all() or np.linalg.matrix_rank(self.matrix) != 3:
            raise ValueError("Invalid or singular homography")
        if len(self.image_size) != 2 or any(type(v) is not int or v <= 0 for v in self.image_size):
            raise ValueError("Invalid calibration image size")
        p = self.polygon
        if p.ndim != 2 or p.shape[1] != 2 or len(p) < 3 or not np.isfinite(p).all():
            raise ValueError("Visible polygon needs at least three finite pixel points")
        w, h = self.image_size
        if np.any(p < 0) or np.any(p[:, 0] > w - 1) or np.any(p[:, 1] > h - 1):
            raise ValueError("Visible polygon is outside the image")
        edges = np.roll(p, -1, axis=0) - p
        next_edges = np.roll(edges, -1, axis=0)
        turns = edges[:, 0] * next_edges[:, 1] - edges[:, 1] * next_edges[:, 0]
        if not (np.all(turns > 1e-6) or np.all(turns < -1e-6)):
            raise ValueError("Visible polygon must be convex, with vertices in boundary order")
        # A projective horizon inside the visible polygon makes positions undefined.
        den = np.c_[p, np.ones(len(p))] @ self.matrix[2]
        if not (np.all(den > 1e-9) or np.all(den < -1e-9)):
            raise ValueError("Homography horizon crosses the visible polygon")

    @classmethod
    def fit(cls, pixels, table_mm, image_size, polygon) -> "Calibration":
        px, mm = np.asarray(pixels, float), np.asarray(table_mm, float)
        if px.shape != mm.shape or px.ndim != 2 or px.shape[1] != 2 or len(px) < 4:
            raise ValueError("Need at least four corresponding pixel/mm points")
        if not np.isfinite(px).all() or not np.isfinite(mm).all():
            raise ValueError("Calibration points must be finite")
        if np.linalg.matrix_rank(np.c_[px, np.ones(len(px))]) < 3 or np.linalg.matrix_rank(np.c_[mm, np.ones(len(mm))]) < 3:
            raise ValueError("Calibration marks must not be collinear")
        # Normalized direct linear transform, also works without OpenCV installed.
        def normalize(points):
            centre = points.mean(axis=0)
            scale = np.sqrt(2) / np.linalg.norm(points - centre, axis=1).mean()
            T = np.array([[scale, 0, -scale * centre[0]], [0, scale, -scale * centre[1]], [0, 0, 1]])
            return (np.c_[points, np.ones(len(points))] @ T.T)[:, :2], T

        src, Tsrc = normalize(px)
        dst, Tdst = normalize(mm)
        rows = []
        for (x, y), (u, v) in zip(src, dst):
            rows.extend([[-x, -y, -1, 0, 0, 0, u*x, u*y, u],
                         [0, 0, 0, -x, -y, -1, v*x, v*y, v]])
        A = np.asarray(rows)
        if np.linalg.matrix_rank(A) < 8:
            raise ValueError("Degenerate calibration marks")
        _, _, vt = np.linalg.svd(A, full_matrices=True)
        H = np.linalg.inv(Tdst) @ vt[-1].reshape(3, 3) @ Tsrc
        H /= np.linalg.norm(H)
        cal = cls(H, tuple(image_size), polygon)
        errors = np.linalg.norm(cal.map(px) - mm, axis=1)
        if errors.max() > 2:
            raise ValueError("Calibration fit error exceeds 2 mm; check marks")
        return cal

    def map(self, points) -> np.ndarray:
        p = np.asarray(points, dtype=float).reshape(-1, 2)
        q = np.c_[p, np.ones(len(p))] @ self.matrix.T
        if not np.isfinite(q).all() or np.any(np.abs(q[:, 2]) < 1e-9):
            raise ValueError("Cannot map pixels onto the table")
        return q[:, :2] / q[:, 2:]

    def check_image(self, image) -> None:
        if (image.shape[1], image.shape[0]) != self.image_size:
            raise ValueError("Image dimensions changed: recalibrate, do not resize the image")

    def contains(self, point, margin=0.0) -> bool:
        edges = np.roll(self.polygon, -1, axis=0) - self.polygon
        delta = np.asarray(point, float) - self.polygon
        cross = edges[:, 0] * delta[:, 1] - edges[:, 1] * delta[:, 0]
        signed_distances = cross / np.linalg.norm(edges, axis=1)
        return bool(np.all(signed_distances >= margin - 1e-8) or np.all(signed_distances <= -margin + 1e-8))

    def intersects_box(self, box) -> bool:
        x1, y1, x2, y2 = box
        rectangle = np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]], float)
        edges = np.roll(self.polygon, -1, axis=0) - self.polygon
        axes = np.vstack([np.c_[-edges[:, 1], edges[:, 0]], [[1, 0], [0, 1]]])
        for axis in axes:
            p, q = self.polygon @ axis, rectangle @ axis
            if p.max() < q.min() or q.max() < p.min():
                return False
        return True

    def box_inside(self, box, margin=0.0) -> bool:
        x1, y1, x2, y2 = box
        return all(self.contains(p, margin) for p in ((x1, y1), (x2, y1), (x2, y2), (x1, y2)))

    def save(self, path: Path) -> None:
        write_json(path, {"version": 1, "matrix": self.matrix.tolist(),
                          "image_size": list(self.image_size), "visible_polygon_px": self.polygon.tolist()})

    @classmethod
    def load(cls, path: Path) -> "Calibration":
        data = json.loads(path.read_text())
        if data.get("version") != 1:
            raise ValueError("Unsupported calibration version")
        return cls(data["matrix"], tuple(data["image_size"]), data["visible_polygon_px"])
