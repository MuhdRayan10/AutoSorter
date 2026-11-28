"""Incremental example memory: teaching never changes the encoder weights."""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .config import write_json


def unit(vector) -> np.ndarray:
    v = np.asarray(vector, dtype=np.float32)
    if v.ndim != 1 or not len(v) or not np.isfinite(v).all() or np.linalg.norm(v) < 1e-8:
        raise ValueError("Embedding must be a finite, nonzero vector")
    return v / np.linalg.norm(v)


@dataclass
class Match:
    label: str | None
    score: float = -1.0
    margin: float = 0.0
    reason: str = "untaught"


class ExampleMemory:
    def __init__(self, encoder_id: str, samples=None):
        self.encoder_id = encoder_id
        self.samples = []
        for sample in samples or []:
            self.add(sample["label"], sample["embedding"])

    def add(self, label: str, vector) -> None:
        label = label.strip()
        if not label:
            raise ValueError("Category name cannot be empty")
        v = unit(vector)
        if self.samples and len(v) != len(self.samples[0]["embedding"]):
            raise ValueError("Embedding size changed; rebuild the example memory")
        self.samples.append({"label": label, "embedding": v.tolist()})

    def match(self, vector, threshold=0.8, margin=0.05, k=3) -> Match:
        v = unit(vector)
        if not self.samples:
            return Match(None)
        if len(v) != len(self.samples[0]["embedding"]):
            raise ValueError("Embedding size does not match the saved memory")
        scores = {}
        for sample in self.samples:
            scores.setdefault(sample["label"], []).append(float(np.dot(v, sample["embedding"])))
        ranked = sorted(((float(np.mean(sorted(s, reverse=True)[:k])), label)
                         for label, s in scores.items()), reverse=True)
        score, label = ranked[0]
        gap = score - ranked[1][0] if len(ranked) > 1 else 2.0
        if score < threshold:
            return Match(None, score, gap, "low_similarity")
        if gap < margin:
            return Match(None, score, gap, "ambiguous")
        return Match(label, score, gap, "matched")

    def save(self, path: Path) -> None:
        write_json(path, {"version": 1, "encoder_id": self.encoder_id, "samples": self.samples})

    @classmethod
    def load(cls, path: Path, encoder_id: str) -> "ExampleMemory":
        if not path.exists():
            return cls(encoder_id)
        data = json.loads(path.read_text())
        if data.get("version") != 1 or data.get("encoder_id") != encoder_id:
            raise ValueError("Saved memory uses a different encoder/preprocessing; rebuild it")
        return cls(encoder_id, data["samples"])
