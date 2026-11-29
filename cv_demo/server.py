"""Loopback-only HTTP UI around the shared YOLO/DINOv2 adapters.

Models load on demand and remain cached. All mutable operations are serialized.
This module deliberately does not import the sorter pipeline or serial client.
"""
from __future__ import annotations

import argparse
import base64
import binascii
import io
import json
import math
import secrets
import threading
import time
import webbrowser
from collections import Counter
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

import numpy as np
from PIL import Image, UnidentifiedImageError

from vision.config import Config, project_path, write_json
from vision.memory import ExampleMemory
from vision.models import ENCODER_ID, ComponentDetector, DinoEncoder, crop_object

WEB = Path(__file__).parent / "web"
MAX_BODY = 22 * 1024 * 1024


def decode_image(data: bytes) -> np.ndarray:
    if len(data) > 15 * 1024 * 1024:
        raise ValueError("Use an image smaller than 15 MB")
    try:
        with Image.open(io.BytesIO(data)) as image:
            if image.format not in ("JPEG", "PNG"):
                raise ValueError("Choose a JPEG or PNG image")
            if image.width * image.height > 24_000_000 or min(image.size) < 8:
                raise ValueError("Use an image between 8 pixels per side and 24 megapixels")
            return np.asarray(image.convert("RGB"))[:, :, ::-1].copy()
    except (UnidentifiedImageError, OSError, Image.DecompressionBombError) as exc:
        raise ValueError("The file could not be read as a JPEG or PNG") from exc


def image_url(image: np.ndarray, max_side=None) -> str:
    rgb = Image.fromarray(image[:, :, ::-1])
    if max_side:
        rgb.thumbnail((max_side, max_side))
    stream = io.BytesIO()
    rgb.save(stream, format="JPEG", quality=90)
    return "data:image/jpeg;base64," + base64.b64encode(stream.getvalue()).decode("ascii")


class FullImage:
    """Use the full source image as the detector ROI, with pixel coordinates."""
    def __init__(self, image):
        h, w = image.shape[:2]
        self.polygon = np.array([[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]], float)

    def intersects_box(self, box):
        return True  # YOLO boxes are clipped to the image; validated below.


def validate_boxes(boxes, image):
    if not isinstance(boxes, list) or not 1 <= len(boxes) <= 50:
        raise ValueError("Draw between 1 and 50 object boxes")
    h, w = image.shape[:2]
    out = []
    for box in boxes:
        if not isinstance(box, (list, tuple)) or len(box) != 4:
            raise ValueError("An object box needs four pixel coordinates")
        if any(type(v) not in (float, int) or not math.isfinite(v) for v in box):
            raise ValueError("Object coordinates must be finite numbers")
        x1, y1, x2, y2 = box
        if not (0 <= x1 < x2 <= w and 0 <= y1 < y2 <= h and min(x2-x1, y2-y1) >= 2):
            raise ValueError("Draw the full object inside the image, at least 2 pixels wide/high")
        out.append(tuple(map(float, box)))
    return out


class DemoSession:
    def __init__(self, config, database, encoder_factory=DinoEncoder, detector_factory=ComponentDetector):
        self.config, self.database = config, Path(database)
        self.encoder_factory, self.detector_factory = encoder_factory, detector_factory
        self.encoder = self.detector = None
        self.image = None
        self.image_id = None
        self.last = None
        self.memory = ExampleMemory(ENCODER_ID)
        self.bins = {}
        if self.database.exists():
            data = json.loads(self.database.read_text())
            if data.get("version") != 1 or data.get("encoder_id") != ENCODER_ID:
                raise ValueError("Demo memory uses a different encoder or file format")
            self.memory = ExampleMemory(ENCODER_ID, data["samples"])
            self.bins = data["bins"]
            if not isinstance(self.bins, dict) or any(type(v) is not int or v not in (1, 2, 3, 4) for v in self.bins.values()):
                raise ValueError("Invalid demo bin mapping")

    def state(self):
        counts = Counter(s["label"] for s in self.memory.samples)
        return {"detector_available": project_path(self.config.detector_weights).is_file(),
                "detector_loaded": self.detector is not None,
                "encoder_loaded": self.encoder is not None,
                "device": getattr(self.encoder, "device", self.config.device),
                "classes": [{"label": label, "count": count, "bin": self.bins.get(label)}
                            for label, count in sorted(counts.items())],
                "examples": len(self.memory.samples)}

    def set_image(self, image):
        self.image, self.image_id, self.last = image, secrets.token_hex(12), None
        h, w = image.shape[:2]
        return {"image": {"id": self.image_id, "width": w, "height": h, "url": image_url(image)}, "state": self.state()}

    def check_image(self, image_id):
        if self.image is None or image_id != self.image_id:
            raise ValueError("The image changed. Analyse the current image again")

    def load_models(self, detector=False):
        if detector and self.detector is None:
            self.detector = self.detector_factory(project_path(self.config.detector_weights), self.config.device,
                                                   self.config.detector_confidence, self.config.detector_image_size)
        if self.encoder is None:
            self.encoder = self.encoder_factory(self.config.device)

    def settings(self, request):
        threshold = request.get("threshold", self.config.similarity_threshold)
        margin = request.get("margin", self.config.similarity_margin)
        for name, value, lo, hi in (("Match threshold", threshold, -1, 1), ("Winning margin", margin, 0, 2)):
            if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
                raise ValueError(f"{name} is out of range")
        return float(threshold), float(margin)

    def analyse(self, request):
        self.check_image(request.get("image_id"))
        threshold, margin = self.settings(request)
        mode = request.get("mode", "detector")
        if mode not in ("detector", "manual"):
            raise ValueError("Choose detector or drawn regions")
        start = time.perf_counter()
        if mode == "manual":
            boxes = validate_boxes(request.get("boxes"), self.image)
            confidences = [None] * len(boxes)
        else:
            if self.detector is None:
                self.detector = self.detector_factory(project_path(self.config.detector_weights), self.config.device,
                                                       self.config.detector_confidence, self.config.detector_image_size)
            detections = self.detector.detect(self.image, FullImage(self.image))
            if len(detections) > 50:
                raise ValueError("More than 50 detections; simplify the scene")
            boxes = validate_boxes([list(d.box) for d in detections], self.image) if detections else []
            confidences = [d.confidence for d in detections]
        detected = time.perf_counter()
        crops = [crop_object(self.image, box) for box in boxes]
        if crops:
            self.load_models()
            embeddings = self.encoder.encode(crops)
        else:
            embeddings = []
        if len(embeddings) != len(boxes):
            raise ValueError("Encoder returned the wrong number of objects")
        embedded = time.perf_counter()
        self.last = {"id": secrets.token_hex(12), "image_id": self.image_id, "mode": mode,
                     "threshold": threshold, "margin": margin, "boxes": boxes, "confidences": confidences,
                     "embeddings": embeddings, "thumbnails": [image_url(crop, 160) for crop in crops],
                     "detection_ms": round((detected-start)*1000), "embedding_ms": round((embedded-detected)*1000)}
        return {"analysis": self.results(), "state": self.state()}

    def results(self):
        if self.last is None:
            return None
        last, objects = self.last, []
        for i, (box, embedding) in enumerate(zip(last["boxes"], last["embeddings"])):
            match = self.memory.match(embedding, last["threshold"], last["margin"], self.config.neighbours_per_class)
            objects.append({"index": i, "box": list(box), "label": match.label, "reason": match.reason,
                            "similarity": match.score, "margin": match.margin, "bin": self.bins.get(match.label),
                            "detector_score": last["confidences"][i], "thumbnail": last["thumbnails"][i]})
        return {k: last[k] for k in ("id", "image_id", "mode", "detection_ms", "embedding_ms")} | {"objects": objects}

    def persist(self, memory, bins):
        write_json(self.database, {"version": 1, "encoder_id": ENCODER_ID, "samples": memory.samples, "bins": bins})
        self.memory, self.bins = memory, bins

    def teach(self, request):
        self.check_image(request.get("image_id"))
        if self.last is None or request.get("analysis_id") != self.last["id"]:
            raise ValueError("Analyse the current image before teaching an object")
        index, label, bin_no = request.get("index"), request.get("label"), request.get("bin")
        if type(index) is not int or not 0 <= index < len(self.last["boxes"]):
            raise ValueError("Select an object to teach")
        if not isinstance(label, str) or not label.strip() or len(label.strip()) > 60:
            raise ValueError("Use a category name between 1 and 60 characters")
        if type(bin_no) is not int or bin_no not in (1, 2, 3, 4):
            raise ValueError("Choose bin 1 to 4")
        memory = ExampleMemory(ENCODER_ID, self.memory.samples)
        memory.add(label, self.last["embeddings"][index])
        self.persist(memory, {**self.bins, label.strip(): bin_no})
        return {"analysis": self.results(), "state": self.state()}

    def forget(self, label):
        if not isinstance(label, str) or label not in self.bins:
            raise ValueError("Choose an existing category")
        memory = ExampleMemory(ENCODER_ID, [s for s in self.memory.samples if s["label"] != label])
        self.persist(memory, {k: v for k, v in self.bins.items() if k != label})
        return {"analysis": self.results(), "state": self.state()}

    def capture(self):
        try:
            from camera_capture import capture_image
            data = capture_image("cv_demo.jpg").read_bytes()
        except Exception:
            raise ValueError("Phone capture failed. Check CALORA_ADDRESS in .env and the phone connection") from None
        return self.set_image(decode_image(data))


class DemoServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address, session):
        self.session, self.lock = session, threading.Lock()
        self.token = secrets.token_urlsafe(32)
        super().__init__(address, Handler)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass  # Do not log uploads, camera addresses, or category data.

    def send_body(self, status, content, mime):
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; img-src 'self' data:; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(content)

    def json(self, status, payload):
        self.send_body(status, json.dumps(payload, allow_nan=False).encode(), "application/json")

    def trusted_host(self):
        return self.headers.get("Host") in (f"127.0.0.1:{self.server.server_port}", f"localhost:{self.server.server_port}")

    def do_GET(self):
        if not self.trusted_host():
            return self.json(403, {"error": "Open this demo using its local address"})
        path = urlsplit(self.path).path
        if path == "/api/state":
            with self.server.lock:
                return self.json(200, self.server.session.state())
        assets = {"/": ("index.html", "text/html; charset=utf-8"), "/app.js": ("app.js", "text/javascript"),
                  "/style.css": ("style.css", "text/css")}
        if path not in assets:
            return self.json(404, {"error": "Not found"})
        name, mime = assets[path]
        body = (WEB / name).read_bytes().replace(b"__SESSION_TOKEN__", self.server.token.encode())
        self.send_body(200, body, mime)

    def do_POST(self):
        origin = self.headers.get("Origin")
        allowed = {f"http://127.0.0.1:{self.server.server_port}", f"http://localhost:{self.server.server_port}"}
        if not self.trusted_host() or self.headers.get("X-Demo-Token") != self.server.token or (origin and origin not in allowed):
            return self.json(403, {"error": "Reload the local demo page and try again"})
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= MAX_BODY:
                return self.json(413, {"error": "Request is too large or empty"})
            request = json.loads(self.rfile.read(length))
            if not isinstance(request, dict):
                raise ValueError("Expected a JSON object")
            with self.server.lock:
                session = self.server.session
                if self.path == "/api/upload":
                    data = request.get("data")
                    if not isinstance(data, str):
                        raise ValueError("Choose a JPEG or PNG image")
                    result = session.set_image(decode_image(base64.b64decode(data, validate=True)))
                elif self.path == "/api/capture":
                    result = session.capture()
                elif self.path == "/api/analyse":
                    result = session.analyse(request)
                elif self.path == "/api/teach":
                    result = session.teach(request)
                elif self.path == "/api/forget":
                    result = session.forget(request.get("label"))
                elif self.path == "/api/load":
                    session.load_models(detector=request.get("detector") is True)
                    result = {"state": session.state()}
                else:
                    return self.json(404, {"error": "Not found"})
            self.json(200, result)
        except (ValueError, binascii.Error) as exc:
            self.json(400, {"error": str(exc)})
        except ImportError:
            self.json(400, {"error": "Model dependencies are missing. In the vision environment, run: python -m pip install -r requirements-vision.txt"})
        except Exception:
            self.json(500, {"error": "The operation failed. Check model weights and cached downloads; try --device cpu if GPU loading failed"})


def main(argv=None):
    parser = argparse.ArgumentParser(description="Standalone CV demo: no ESP32 or table calibration required")
    parser.add_argument("--config", default="config/vision.json")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--device", choices=["auto", "cpu", "mps", "cuda:0"])
    parser.add_argument("--memory", default="data/cv_demo/session.json", help="Separate demo memory; sorter teaching data is untouched")
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args(argv)
    cfg = Config.load(args.config)
    if args.device:
        cfg.device = args.device
    server = DemoServer(("127.0.0.1", args.port), DemoSession(cfg, project_path(args.memory)))
    url = f"http://127.0.0.1:{server.server_port}"
    print(f"CV demo: {url}\nPress Ctrl-C to stop. Models load on first use.", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
