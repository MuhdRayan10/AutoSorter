"""Tests use actual geometry/memory/protocol with synthetic detections.

No downloaded model, phone, GPU, OpenCV desktop, or hardware is required.
"""
from __future__ import annotations

import json
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from PIL import Image

from host import sorter_host as sh
from host.test_sorter_host import FakeSerial
from vision.calibration import Calibration
from vision.config import Config, read_bins
from vision.controller import Controller, MotionError, check_idle, read_geometry
from vision.dataset import validate_dataset, write_dataset_config, yolo_lines
from vision.memory import ExampleMemory
from vision.models import ComponentDetector, Detection, crop_object, preprocess_crop, read_image
from vision.pipeline import Pipeline, Scene
from vision.planner import Decision, Part, choose_next, removal_observed, stable_scene


def calibration():
    return Calibration(np.array([[.25, 0, -37.5], [0, -.25, 62.5], [0, 0, 1]]),
                       (300, 300), np.array([[10, 10], [290, 10], [290, 290], [10, 290]]))


def part(x=20, y=20, bin_no=1, index=0, radius=1, label="bolt"):
    return Part(index, (226, 166, 234, 174), x, y, radius, label=label, bin_no=bin_no,
                similarity=.95, reason="matched" if label else "low_similarity")


class CalibrationTests(unittest.TestCase):
    def test_image_orientation_and_units(self):
        np.testing.assert_allclose(calibration().map([[150, 250], [230, 170]]), [[0, 0], [20, 20]])

    def test_fit_projective_transform_independent_point(self):
        px = np.array([[20, 30], [270, 15], [280, 260], [10, 250]], float)
        H = np.array([[.2, .03, -30], [.01, -.2, 50], [.0003, -.0002, 1]])
        q = np.c_[px, np.ones(4)] @ H.T
        fit = Calibration.fit(px, q[:, :2] / q[:, 2:], (300, 300), calibration().polygon)
        point = np.array([130, 147, 1.0]) @ H.T
        np.testing.assert_allclose(fit.map([[130, 147]])[0], point[:2] / point[2], atol=1e-7)

    def test_collinear_and_singular_rejected(self):
        with self.assertRaises(ValueError):
            Calibration.fit([[0, 0], [1, 1], [2, 2], [3, 3]], [[0, 0], [1, 1], [2, 2], [3, 3]], (300, 300), calibration().polygon)
        with self.assertRaises(ValueError):
            Calibration(np.zeros((3, 3)), (300, 300), calibration().polygon)

    def test_convex_visible_area_and_edge_margin(self):
        cal = calibration()
        self.assertTrue(cal.box_inside((20, 20, 100, 100), 4))
        self.assertFalse(cal.box_inside((11, 20, 100, 100), 4))
        self.assertFalse(cal.contains((0, 150)))
        self.assertTrue(cal.intersects_box((0, 0, 20, 20)))
        self.assertFalse(cal.intersects_box((0, 0, 9, 9)))
        reverse = Calibration(cal.matrix, cal.image_size, cal.polygon[::-1])
        self.assertTrue(reverse.box_inside((20, 20, 100, 100), 4))

    def test_bad_visible_polygon_and_horizon_rejected(self):
        with self.assertRaises(ValueError):
            Calibration(np.eye(3), (300, 300), [[1, 1], [100, 100], [1, 100], [100, 1]])
        H = np.eye(3)
        H[2] = [1, 0, -100]
        with self.assertRaises(ValueError):
            Calibration(H, (300, 300), calibration().polygon)

    def test_save_load_and_resolution_guard(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "cal.json"
            calibration().save(path)
            restored = Calibration.load(path)
            np.testing.assert_allclose(restored.map([[230, 170]]), [[20, 20]])
            with self.assertRaises(ValueError):
                restored.check_image(np.zeros((1920, 1080, 3)))


class MemoryTests(unittest.TestCase):
    def test_teach_immediately_adds_category(self):
        memory = ExampleMemory("test")
        self.assertEqual(memory.match([1, 0]).reason, "untaught")
        memory.add("bolt", [3, 0])
        self.assertEqual(memory.match([2, 0]).label, "bolt")
        memory.add("washer", [0, 2])
        self.assertEqual(memory.match([0, 1]).label, "washer")

    def test_low_similarity_and_ambiguous_are_unknown(self):
        memory = ExampleMemory("test")
        memory.add("A", [1, 0, 0])
        self.assertEqual(memory.match([0, 0, 1]).reason, "low_similarity")
        memory.add("B", [1, .01, 0])
        self.assertEqual(memory.match([1, 0, 0]).reason, "ambiguous")

    def test_per_category_top_k_and_model_identity(self):
        memory = ExampleMemory("test")
        for v in ([1, 0], [.99, .01], [-1, 0]):
            memory.add("bolt", v)
        self.assertEqual(memory.match([1, 0], k=2).label, "bolt")
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "memory.json"
            memory.save(path)
            self.assertEqual(ExampleMemory.load(path, "test").match([1, 0], k=2).label, "bolt")
            with self.assertRaises(ValueError):
                ExampleMemory.load(path, "other-model")

    def test_bad_vectors_and_mixed_dimensions_rejected(self):
        memory = ExampleMemory("test")
        for vector in ([0, 0], [float("nan"), 1], [[1, 2]]):
            with self.assertRaises(ValueError):
                memory.add("A", vector)
        memory.add("A", [1, 0])
        with self.assertRaises(ValueError):
            memory.add("B", [1, 0, 0])


class PlannerTests(unittest.TestCase):
    def test_dependency_order_uses_host_collision_geometry(self):
        A = part(30 * math.cos(math.radians(70)), 30 * math.sin(math.radians(70)), 2, index=1, radius=0)
        B = part(32 * math.cos(math.radians(150)), 32 * math.sin(math.radians(150)), 1, index=0, radius=0)
        self.assertIs(choose_next([B, A], margin_mm=5).selected, A)

    def test_unknown_and_unreachable_parts_still_block(self):
        target = part(0, 30, 2)
        unknown = part(0, 45, None, index=1, label=None)
        result = choose_next([target, unknown])
        self.assertIsNone(result.selected)
        self.assertIn("blocked_by", result.rejected[0])
        self.assertEqual(result.rejected[1], "out_of_reach")

    def test_extent_blocks_when_centre_alone_does_not(self):
        target = part(20, 20, 1)
        obstacle = part(-30, 17, None, index=1, radius=0, label=None)
        self.assertIs(choose_next([target, obstacle], margin_mm=0).selected, target)
        obstacle.radius = 30
        self.assertIsNone(choose_next([target, obstacle], margin_mm=0).selected)

    def test_fastest_clear_candidate_wins(self):
        # Isolate the cost criterion; collision behaviour has independent tests.
        A, B = part(20, 20, 1), part(-25, 17, 4, index=1)
        with patch("vision.planner.sh.arc_blocks", return_value=[]):
            expected = min([A, B], key=lambda p: sh.plan_pick(p.x, p.y, p.bin_no).total_s)
            self.assertIs(choose_next([A, B]).selected, expected)

    def test_unreachable_unknown_table_edge_and_parked_fork(self):
        self.assertEqual(choose_next([part(30, -30)]).rejected[0], "outside_half_plane")
        self.assertIsNone(choose_next([part(label=None, bin_no=None)]).selected)
        self.assertEqual(choose_next([part(0, 38, radius=16)]).rejected[0], "footprint_over_table_edge")
        self.assertEqual(choose_next([part(0, 5)]).reason, "parked_fork_occupied")

    def test_live_firmware_limits_override_defaults(self):
        self.assertIsNotNone(choose_next([part(0, 30)]).selected)
        limits = {**sh.DEFAULTS, "r_max": 25}
        self.assertEqual(choose_next([part(0, 30)], geometry=limits).rejected[0], "out_of_reach")

    def test_stability_requires_all_objects_and_unambiguous_matches(self):
        self.assertTrue(stable_scene([part()], [part(20.5, 20)]))
        self.assertFalse(stable_scene([part()], [part(25, 20)]))
        self.assertFalse(stable_scene([part()], []))
        self.assertFalse(stable_scene([part()], [part(label=None)]))
        self.assertFalse(stable_scene([part(), part(index=1)], [part(), part(index=1)]))

    def test_removal_not_assumed_from_done_or_moved_object(self):
        target, other = part(), part(-30, 17, 4, index=1)
        self.assertTrue(removal_observed([target, other], [other], target))
        self.assertFalse(removal_observed([target, other], [target, other], target))
        self.assertFalse(removal_observed([target, other], [part(23, 25), other], target))
        self.assertFalse(removal_observed([target, other], [part(-20, 25, 4, index=1)], target))


class StubEncoder:
    encoder_id = "stub"

    def encode(self, crops):
        return np.asarray([[1, 0] if crop[:, :, 2].mean() > crop[:, :, 1].mean() else [0, 1]
                           for crop in crops]).reshape(-1, 2)


class StubDetector:
    def __init__(self, detections):
        self.detections = detections

    def detect(self, image, cal):
        return self.detections if image[0, 0, 0] == 0 else []


def make_pipeline(detections=None):
    memory = ExampleMemory("stub")
    memory.add("bolt", [1, 0])
    return Pipeline(StubDetector(detections if detections is not None else [Detection((226, 166, 234, 174), .9)]),
                    StubEncoder(), memory, calibration(), {"bolt": 1}, Config())


def photo(empty=False):
    image = np.zeros((300, 300, 3), np.uint8)
    image[:, :, 2] = 220
    image[0, 0, 0] = int(empty)
    return image


class PipelineTests(unittest.TestCase):
    def test_image_to_mm_category_bin_and_next_pick(self):
        scene = make_pipeline().analyse(photo())
        selected = scene.decision.selected
        self.assertEqual((selected.x, selected.y, selected.label, selected.bin_no), (20, 20, "bolt", 1))

    def test_partial_detection_holds_entire_scene(self):
        pipeline = make_pipeline([Detection((226, 166, 234, 174), .9), Detection((8, 160, 20, 180), .9)])
        scene = pipeline.analyse(photo())
        self.assertIsNone(scene.decision.selected)
        self.assertEqual(scene.decision.reason, "incomplete_view")
        self.assertEqual(len(scene.parts), 1)

    def test_unknown_remains_in_scene_and_bins_are_required(self):
        pipeline = make_pipeline()
        pipeline.memory = ExampleMemory("stub")
        scene = pipeline.analyse(photo())
        self.assertEqual(len(scene.parts), 1)
        self.assertIsNone(scene.parts[0].label)
        pipeline = make_pipeline()
        pipeline.bins = {}
        self.assertEqual(pipeline.analyse(photo()).parts[0].reason, "no_bin")

    def test_empty_table_and_bad_resolution(self):
        self.assertEqual(make_pipeline([]).analyse(photo()).decision.reason, "empty")
        with self.assertRaises(ValueError):
            make_pipeline().analyse(np.zeros((100, 100, 3), np.uint8))


class ControllerTests(unittest.TestCase):
    def make_sorter(self, outcome="done", state="ARMED"):
        def firmware(line):
            if line == "STATUS":
                return [f"STATUS state={state} at_load=1 cal_yaw=saved cal_ext=saved last_id=10"]
            if line == "SET?":
                return ["SET " + " ".join(f"{k}={v}" for k, v in sh.DEFAULTS.items())]
            if line.startswith("PICK "):
                pid = line.split()[1]
                if outcome == "no_ack":
                    return []
                return [f"ACK {pid}", f"PHASE {pid} aim", f"DONE {pid}" if outcome == "done" else f"FAULT {pid} {outcome}"]
            return ["OK HALTED"]
        serial = FakeSerial(firmware)
        return sh.Sorter(serial, echo=lambda *_: None), serial

    def controller(self, images, sorter=None):
        sequence = iter(images)
        return Controller(make_pipeline(), lambda: next(sequence), sorter, sleep=lambda _: None)

    def test_photo_to_existing_serial_protocol_and_removal(self):
        sorter, serial = self.make_sorter()
        ctrl = self.controller([photo(), photo(), photo(True), photo(True)], sorter)
        before, after = ctrl.cycle()
        self.assertEqual([line for line in serial.sent if line.startswith("PICK ")], ["PICK 11 20.00 20.00 1"])
        self.assertEqual(before.decision.selected.label, "bolt")
        self.assertEqual(after.parts, [])

    def test_dry_run_never_needs_serial(self):
        before, after = self.controller([photo(), photo()]).cycle()
        self.assertIsNotNone(before.decision.selected)
        self.assertIsNone(after)

    def test_changed_scene_never_sends_pick(self):
        sorter, serial = self.make_sorter()
        scene, _ = self.controller([photo(), photo(True)], sorter).cycle()
        self.assertEqual(scene.decision.reason, "scene_moving_or_recognition_unstable")
        self.assertFalse(any(line.startswith("PICK ") for line in serial.sent))

    def test_done_without_removal_stops_and_does_not_retry(self):
        sorter, serial = self.make_sorter()
        with self.assertRaisesRegex(MotionError, "removal is unverified"):
            self.controller([photo()] * 4, sorter).cycle()
        self.assertEqual(serial.sent[-1], "STOP")
        self.assertEqual(sum(line.startswith("PICK ") for line in serial.sent), 1)

    def test_fault_stops_without_retry(self):
        sorter, serial = self.make_sorter("stopped")
        with self.assertRaisesRegex(MotionError, "no automatic retry"):
            self.controller([photo(), photo()], sorter).cycle()
        self.assertEqual(serial.sent[-1], "STOP")
        self.assertEqual(sum(line.startswith("PICK ") for line in serial.sent), 1)

    def test_no_ack_also_stops(self):
        sorter, _ = self.make_sorter()
        sorter.send_pick = lambda *a, **kw: sh.PickResult(11, False, "no_ack")
        with self.assertRaisesRegex(MotionError, "no_ack"):
            self.controller([photo(), photo()], sorter).cycle()
        self.assertEqual(sorter.ser.sent[-1], "STOP")

    def test_disarmed_or_incomplete_settings_fail_closed(self):
        sorter, serial = self.make_sorter(state="DISARMED")
        with self.assertRaises(MotionError):
            self.controller([], sorter).cycle()
        self.assertFalse(any(line.startswith("PICK ") for line in serial.sent))
        sorter = SimpleNamespace(command=lambda _: "SET r_min=22")
        with self.assertRaises(MotionError):
            read_geometry(sorter)

    def test_too_short_timeout_never_sends_pick(self):
        sorter, serial = self.make_sorter()
        ctrl = self.controller([photo(), photo()], sorter)
        ctrl.pipeline.config.pick_timeout_s = 1
        with self.assertRaisesRegex(MotionError, "timeout is too short"):
            ctrl.cycle()
        self.assertFalse(any(line.startswith("PICK ") for line in serial.sent))


class DatasetAndAdapterTests(unittest.TestCase):
    def test_normalized_single_class_annotations(self):
        self.assertEqual(yolo_lines([(10, 20, 30, 60)], 100, 100), "0 0.20000000 0.40000000 0.20000000 0.40000000\n")
        self.assertEqual(yolo_lines([], 100, 100), "")
        with self.assertRaises(ValueError):
            yolo_lines([(-1, 0, 3, 5)], 100, 100)

    def test_dataset_requires_independent_labelled_validation(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            for split, colour in (("train", "red"), ("val", "green")):
                folder = root / "images" / split
                labels = root / "labels" / split
                folder.mkdir(parents=True)
                labels.mkdir(parents=True)
                Image.new("RGB", (10, 10), colour).save(folder / "one.png")
                (labels / "one.txt").write_text("0 0.5 0.5 0.2 0.2\n")
            self.assertEqual(validate_dataset(root)["train"]["objects"], 1)
            self.assertEqual(json.loads(write_dataset_config(root).read_text())["names"], {"0": "component"})
            (root / "images/val/one.png").write_bytes((root / "images/train/one.png").read_bytes())
            with self.assertRaisesRegex(ValueError, "same photo"):
                validate_dataset(root)

    def test_crops_and_rgb_preprocessing_preserve_channels_and_shape(self):
        crop = crop_object(photo(), (226, 166, 234, 174))
        self.assertEqual(crop.shape, (10, 10, 3))
        data = preprocess_crop(crop)
        self.assertEqual(data.shape, (3, 224, 224))
        self.assertAlmostEqual(float(data[0, 100, 100]), (220/255 - .485) / .229, places=5)
        self.assertEqual(data.dtype, np.float32)

    def test_image_loader_uses_stored_orientation(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "test.png"
            Image.new("RGB", (12, 20), (10, 20, 30)).save(path)
            image = read_image(path)
            self.assertEqual(image.shape, (20, 12, 3))
            self.assertEqual(image[0, 0].tolist(), [30, 20, 10])

    def test_detector_rejects_coco_and_missing_weights(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "component.pt"
            with self.assertRaisesRegex(ValueError, "Missing component detector"):
                ComponentDetector(path)
            path.touch()
            fake = SimpleNamespace(names={0: "person", 1: "car"}, task="detect")
            with patch.dict("sys.modules", {"ultralytics": SimpleNamespace(YOLO=lambda _: fake)}):
                with self.assertRaisesRegex(ValueError, "COCO weights"):
                    ComponentDetector(path)

    def test_detector_translates_roi_boxes_back_to_original_pixels(self):
        class Tensor:
            def __init__(self, value): self.value = np.asarray(value)
            def detach(self): return self
            def cpu(self): return self
            def numpy(self): return self.value

        recorded = {}
        def predict(**kwargs):
            recorded.update(kwargs)
            return [SimpleNamespace(boxes=SimpleNamespace(xyxy=Tensor([[216, 156, 224, 164]]), conf=Tensor([.9])))]
        model = SimpleNamespace(names={0: "component"}, task="detect", predict=predict)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "component.pt"
            path.touch()
            with patch.dict("sys.modules", {"ultralytics": SimpleNamespace(YOLO=lambda _: model)}), patch("vision.models.choose_device", return_value="cpu"):
                detector = ComponentDetector(path)
            boxes = detector.detect(photo(), calibration())
            self.assertEqual(boxes[0].box, (226, 166, 234, 174))
            self.assertEqual(recorded["source"].shape, (281, 281, 3))

    def test_configuration_and_bins_reject_bad_values(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "config.json"
            path.write_text('{"similarity_threshold": 2}')
            with self.assertRaises(ValueError):
                Config.load(path)
            path.write_text('{"bolt": true}')
            with self.assertRaises(ValueError):
                read_bins(path)


class TeachingWorkflowTests(unittest.TestCase):
    def test_repeated_teaching_persists_examples_and_bin_mapping(self):
        from run_sorter import teach_example

        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            memory, bins = ExampleMemory("stub"), {}
            encoder = StubEncoder()
            with patch("run_sorter.project_path", side_effect=lambda p: root / p):
                for _ in range(2):
                    teach_example(Config(), encoder, memory, bins, photo(), "bolt", 2, (226, 166, 234, 174))
            restored = ExampleMemory.load(root / "data/memory.json", "stub")
            self.assertEqual(len(restored.samples), 2)
            self.assertEqual(restored.match([1, 0]).label, "bolt")
            self.assertEqual(read_bins(root / "config/bins.json"), {"bolt": 2})
            self.assertEqual(len(list((root / "data/taught").glob("*.png"))), 2)

    def test_live_teaching_reuses_encoder_and_one_serial_connection(self):
        import run_sorter

        pipeline = make_pipeline()
        pipeline.memory = ExampleMemory("stub")
        pipeline.bins = {}
        sorter, serial = ControllerTests().make_sorter()
        serial.flush = lambda: None
        serial.close = lambda: None
        hold = Scene([], Decision(None, "nothing_safe_to_pick"))
        fake_controller = SimpleNamespace(last_image=photo(), cycle=lambda: (hold, None))
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            with patch("run_sorter.sh.Sorter.open", return_value=sorter) as opened, \
                 patch("run_sorter.Controller", return_value=fake_controller), \
                 patch("run_sorter.arm_session"), patch("run_sorter.save_report"), \
                 patch("run_sorter.photo", return_value=photo()), \
                 patch("run_sorter.DinoEncoder") as new_encoder, \
                 patch("run_sorter.project_path", side_effect=lambda p: root / p), \
                 patch("vision.ui.select_boxes", return_value=[(226, 166, 234, 174)]), \
                 patch("builtins.input", side_effect=["t", "bolt", "2", "q"]):
                self.assertEqual(run_sorter.run_live(pipeline, "/dev/fake", "report"), 0)
            opened.assert_called_once_with("/dev/fake")
            new_encoder.assert_not_called()
            self.assertEqual(pipeline.memory.match([1, 0]).label, "bolt")
            self.assertEqual(pipeline.bins["bolt"], 2)
            self.assertEqual(serial.sent[-1], "STOP")

    def test_session_can_start_from_halted(self):
        # Every session STOPs on exit, so the next one starts from HALTED;
        # ARM from HALTED makes the firmware home slowly before "OK ARMED".
        import run_sorter

        def firmware(line):
            if line == "PING":
                return ["READY fw=0.1.0 state=HALTED"]
            if line == "STATUS":
                return ["STATUS state=HALTED at_load=0 cal_yaw=saved cal_ext=saved last_id=3"]
            return ["OK ARMED"] if line == "ARM" else []
        serial = FakeSerial(firmware)
        sorter = sh.Sorter(serial, echo=lambda *_: None)
        with patch("builtins.input", return_value="ARM") as asked:
            run_sorter.arm_session(sorter)
        self.assertIn("returns it slowly to LOAD", asked.call_args[0][0])
        self.assertEqual(serial.sent[-1], "ARM")


if __name__ == "__main__":
    unittest.main()
