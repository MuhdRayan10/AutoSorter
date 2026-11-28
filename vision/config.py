"""Configuration paths are relative to the repository, independent of cwd."""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, fields
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def project_path(value: str | Path) -> Path:
    p = Path(value).expanduser()
    return p if p.is_absolute() else ROOT / p


def write_json(path: Path, value) -> None:
    """Replace one file atomically, including when teaching is interrupted."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + f".{os.getpid()}.tmp")
    try:
        tmp.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)


@dataclass
class Config:
    detector_weights: str = "models/component.pt"
    calibration: str = "config/calibration.json"
    memory: str = "data/memory.json"
    bins: str = "config/bins.json"
    background: str | None = None
    device: str = "auto"
    detector_confidence: float = 0.25
    detector_image_size: int = 960
    similarity_threshold: float = 0.8
    similarity_margin: float = 0.05
    neighbours_per_class: int = 3
    edge_margin_px: float = 4
    collision_margin_mm: float = 3
    stability_mm: float = 2
    stability_interval_s: float = 0.5
    settle_s: float = 0.5
    pick_timeout_s: float = 30
    background_threshold: int = 30

    @classmethod
    def load(cls, path: str | Path) -> "Config":
        data = json.loads(project_path(path).read_text())
        unknown = set(data) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f"Unknown config keys: {sorted(unknown)}")
        c = cls(**data)
        for key in ("detector_weights", "calibration", "memory", "bins"):
            if not isinstance(getattr(c, key), str) or not getattr(c, key):
                raise ValueError(f"{key} must be a nonempty path")
        if c.background is not None and not isinstance(c.background, str):
            raise ValueError("background must be null or a path")
        if c.device not in ("auto", "cpu", "mps", "cuda:0"):
            raise ValueError("device must be auto, cpu, mps, or cuda:0")
        ranges = {
            "detector_confidence": (0.01, 1), "similarity_threshold": (-1, 1),
            "similarity_margin": (0, 2), "edge_margin_px": (0, 100),
            "collision_margin_mm": (0, 30), "stability_mm": (0.01, 10),
            "stability_interval_s": (0.05, 30), "settle_s": (0, 30),
            "pick_timeout_s": (1, 300), "background_threshold": (1, 254),
            "detector_image_size": (224, 2048), "neighbours_per_class": (1, 100),
        }
        for key, (lo, hi) in ranges.items():
            v = getattr(c, key)
            if isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v) or not lo <= v <= hi:
                raise ValueError(f"{key} must be finite and in [{lo}, {hi}]")
        for key in ("detector_image_size", "neighbours_per_class", "background_threshold"):
            if not isinstance(getattr(c, key), int):
                raise ValueError(f"{key} must be an integer")
        return c


def read_bins(path: Path) -> dict[str, int]:
    bins = json.loads(path.read_text()) if path.exists() else {}
    if not isinstance(bins, dict) or any(
        not isinstance(k, str) or not k.strip() or type(v) is not int or v not in (1, 2, 3, 4)
        for k, v in bins.items()
    ):
        raise ValueError("Bin map must be an object mapping category names to integers 1..4")
    return bins
