"""Exercise the isolated demo and its real HTTP API without model downloads."""
import base64
import io
import json
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PIL import Image

from cv_demo.server import DemoServer, DemoSession, decode_image, validate_boxes
from vision.config import Config
from vision.models import Detection


class Encoder:
    device = "cpu"

    def __init__(self, device):
        self.calls = 0

    def encode(self, crops):
        self.calls += 1
        return np.asarray([[1., 0.] if c[:, :, 2].mean() > c[:, :, 1].mean() else [0., 1.] for c in crops])


class Detector:
    def __init__(self, *args): pass

    def detect(self, image, region):
        assert region.polygon[0].tolist() == [0, 0]
        return [Detection((5, 5, 25, 25), .95), Detection((45, 45, 70, 70), .88)]


def picture():
    image = np.zeros((100, 100, 3), np.uint8)
    image[0:35, 0:35, 2] = 240
    image[35:80, 35:80, 1] = 240
    return image


def png():
    buffer = io.BytesIO()
    Image.fromarray(picture()[:, :, ::-1]).save(buffer, "PNG")
    return buffer.getvalue()


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.path = Path(self.temp.name) / "session.json"
        self.session = DemoSession(Config(), self.path, Encoder, Detector)
        self.session.set_image(picture())

    def tearDown(self): self.temp.cleanup()

    def analyse(self, **extra):
        return self.session.analyse({"image_id": self.session.image_id, **extra})["analysis"]

    def teach(self, result, label="bolt", index=0, bin_no=1):
        return self.session.teach({"image_id": self.session.image_id, "analysis_id": result["id"],
                                   "index": index, "label": label, "bin": bin_no})

    def test_detection_teaching_and_unknown_rejection(self):
        result = self.analyse()
        self.assertEqual(len(result["objects"]), 2)
        self.assertTrue(all(o["label"] is None for o in result["objects"]))
        taught = self.teach(result)
        self.assertEqual(taught["analysis"]["objects"][0]["label"], "bolt")
        self.assertIsNone(taught["analysis"]["objects"][1]["label"])
        self.assertEqual(self.session.encoder.calls, 1)  # teaching reused cached embedding
        self.assertEqual(taught["state"]["examples"], 1)

    def test_manual_regions_work_without_detector_or_calibration(self):
        with patch.object(self.session, "detector_factory", side_effect=AssertionError("must not load detector")):
            result = self.analyse(mode="manual", boxes=[[5, 5, 25, 25]])
        self.assertEqual(result["mode"], "manual")
        self.assertIsNone(result["objects"][0]["detector_score"])

    def test_encoder_cached_across_frames(self):
        self.analyse()
        encoder = self.session.encoder
        self.session.set_image(picture())
        self.analyse()
        self.assertIs(encoder, self.session.encoder)
        self.assertEqual(encoder.calls, 2)

    def test_teaching_persists_and_forgetting_is_isolated(self):
        self.teach(self.analyse(), label="washer", bin_no=3)
        restored = DemoSession(Config(), self.path, Encoder, Detector)
        self.assertEqual(restored.state()["classes"], [{"label": "washer", "count": 1, "bin": 3}])
        restored.forget("washer")
        self.assertEqual(DemoSession(Config(), self.path).state()["examples"], 0)

    def test_stale_image_and_analysis_are_rejected(self):
        result = self.analyse()
        self.analyse()
        with self.assertRaisesRegex(ValueError, "Analyse the current"):
            self.teach(result)
        old_id = self.session.image_id
        self.session.set_image(picture())
        with self.assertRaisesRegex(ValueError, "image changed"):
            self.session.analyse({"image_id": old_id})

    def test_empty_detection_does_not_download_encoder(self):
        self.session.detector = type("Empty", (), {"detect": lambda *_: []})()
        self.session.encoder_factory = lambda *_: self.fail("must not load encoder")
        self.assertEqual(self.analyse()["objects"], [])

    def test_bad_boxes_settings_and_labels_rejected(self):
        for boxes in ([], [[0, 0, 200, 10]], [[0, 0, float("nan"), 20]], [[False, 0, 20, 20]]):
            with self.assertRaises(ValueError): validate_boxes(boxes, picture())
        with self.assertRaises(ValueError): self.analyse(threshold=4)
        with self.assertRaises(ValueError): self.analyse(margin=float("nan"))
        result = self.analyse()
        with self.assertRaises(ValueError): self.teach(result, label=" ")
        with self.assertRaises(ValueError): self.teach(result, bin_no=True)

    def test_failed_save_does_not_modify_in_memory_categories(self):
        result = self.analyse()
        with patch("cv_demo.server.write_json", side_effect=OSError("disk full")):
            with self.assertRaises(OSError): self.teach(result)
        self.assertEqual(self.session.state()["examples"], 0)

    def test_image_decode_preserves_source_pixel_coordinates(self):
        np.testing.assert_array_equal(decode_image(png()), picture())
        with self.assertRaises(ValueError): decode_image(b"not an image")


class HTTPTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.server = DemoServer(("127.0.0.1", 0), DemoSession(Config(), Path(cls.temp.name) / "session.json", Encoder, Detector))
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()
        cls.url = f"http://127.0.0.1:{cls.server.server_port}"

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join()
        cls.temp.cleanup()

    def request(self, path, body=None, token=True, extra=None):
        headers = dict(extra or {})
        if token: headers["X-Demo-Token"] = self.server.token
        if body is not None:
            headers["Content-Type"] = "application/json"
            body = json.dumps(body).encode()
        request = urllib.request.Request(self.url + path, data=body, headers=headers)
        try:
            with urllib.request.urlopen(request, timeout=5) as response:
                return response.status, response.headers, response.read()
        except urllib.error.HTTPError as error:
            return error.code, error.headers, error.read()

    def test_page_and_assets_load_without_ml_dependencies(self):
        status, headers, body = self.request("/")
        self.assertEqual(status, 200)
        self.assertIn(self.server.token.encode(), body)
        self.assertIn(b"Vision Lab", body)
        self.assertEqual(headers["Cache-Control"], "no-store")
        for path in ("/app.js", "/style.css", "/api/state"):
            self.assertEqual(self.request(path)[0], 200)

    def test_upload_analyse_and_teach_over_real_http(self):
        status, _, raw = self.request("/api/upload", {"data": base64.b64encode(png()).decode()})
        self.assertEqual(status, 200)
        image = json.loads(raw)["image"]
        status, _, raw = self.request("/api/analyse", {"image_id": image["id"]})
        self.assertEqual(status, 200)
        analysis = json.loads(raw)["analysis"]
        status, _, raw = self.request("/api/teach", {"image_id": image["id"], "analysis_id": analysis["id"],
                                                     "index": 0, "label": "HTTP bolt", "bin": 2})
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(raw)["analysis"]["objects"][0]["label"], "HTTP bolt")

    def test_requests_require_local_origin_host_and_session_token(self):
        self.assertEqual(self.request("/api/capture", {}, token=False)[0], 403)
        self.assertEqual(self.request("/api/capture", {}, extra={"Origin": "https://unrelated.example"})[0], 403)
        self.assertEqual(self.request("/", extra={"Host": "unrelated.example"})[0], 403)

    def test_invalid_upload_and_unknown_route(self):
        self.assertEqual(self.request("/api/upload", {"data": "!!!"})[0], 400)
        self.assertEqual(self.request("/api/motion", {})[0], 404)
        self.assertEqual(self.request("/../../.env")[0], 404)

    def test_missing_model_dependency_is_actionable(self):
        session = self.server.session
        original = session.encoder
        session.encoder = None
        try:
            with patch.object(session, "encoder_factory", side_effect=ImportError("no torch")):
                status, _, raw = self.request("/api/load", {})
            self.assertEqual(status, 400)
            self.assertIn("requirements-vision.txt", json.loads(raw)["error"])
        finally:
            session.encoder = original


if __name__ == "__main__":
    unittest.main()
