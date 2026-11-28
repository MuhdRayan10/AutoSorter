"""One persistent serial session; fresh observations before and after each job."""
from __future__ import annotations

import math
import time

from host import sorter_host as sh

from .pipeline import Scene
from .planner import Decision, removal_observed, stable_scene


class MotionError(RuntimeError):
    pass


def tokens(line: str | None, prefix: str) -> dict[str, str]:
    if not line or not line.startswith(prefix + " "):
        raise MotionError(f"No valid {prefix} reply from ESP32")
    return dict(t.split("=", 1) for t in line.split()[1:] if "=" in t)


def check_idle(sorter) -> None:
    state = tokens(sorter.command("STATUS"), "STATUS")
    if state.get("state") != "ARMED" or state.get("at_load") != "1":
        raise MotionError("ESP32 must be ARMED and at LOAD before taking a photo")
    if state.get("cal_yaw") != "saved" or state.get("cal_ext") != "saved":
        raise MotionError("Both servo axes must have saved calibration before sorting")


def read_geometry(sorter) -> dict:
    values = tokens(sorter.command("SET?"), "SET")
    try:
        geometry = {k: float(values[k]) for k in sh.DEFAULTS}
    except (KeyError, ValueError) as exc:
        raise MotionError("Incomplete SET? reply; cannot match firmware geometry") from exc
    if not all(math.isfinite(v) for v in geometry.values()):
        raise MotionError("Non-finite firmware settings")
    if any(v <= 0 for k, v in geometry.items() if k.startswith(("v_", "a_"))):
        raise MotionError("Invalid firmware motion speeds")
    if not (0 < geometry["r_min"] < geometry["r_max"] < sh.TABLE_RADIUS
            and 0 <= geometry["yaw_min"] < geometry["yaw_max"] <= 180
            and geometry["grab_offset"] > 0 and geometry["settle_ms"] >= 0):
        raise MotionError("Invalid firmware geometry settings")
    return geometry


class Controller:
    def __init__(self, pipeline, capture, sorter=None, sleep=time.sleep):
        self.pipeline, self.capture, self.sorter, self.sleep = pipeline, capture, sorter, sleep
        self.last_image = None

    def observe(self) -> Scene:
        self.last_image = self.capture()
        return self.pipeline.analyse(self.last_image)

    def observe_stable(self) -> Scene:
        first = self.observe()
        self.sleep(self.pipeline.config.stability_interval_s)
        second = self.observe()
        if first.issues or second.issues:
            return Scene(second.parts, Decision(None, "incomplete_view"), first.issues + second.issues)
        if not stable_scene(first.parts, second.parts, self.pipeline.config.stability_mm):
            return Scene(second.parts, Decision(None, "scene_moving_or_recognition_unstable"))
        return second

    def cycle(self):
        """Return (before, after-or-None). Never retry a failed/uncertain job."""
        if self.sorter:
            check_idle(self.sorter)
            self.pipeline.geometry = read_geometry(self.sorter)
        before = self.observe_stable()
        selected = before.decision.selected
        if selected is None or self.sorter is None:
            return before, None
        cfg = self.pipeline.config
        if before.decision.estimated_s + 3 >= cfg.pick_timeout_s:
            raise MotionError("PICK timeout is too short for the current motion plan; increase pick_timeout_s")
        check_idle(self.sorter)  # reject reset/disarm between observation and dispatch
        result = self.sorter.send_pick(selected.x, selected.y, selected.bin_no, timeout=cfg.pick_timeout_s)
        if not result.ok:
            # Also STOP on no_ack: a lost ACK does not prove the job never ran.
            self.sorter.send("STOP")
            raise MotionError(f"PICK {result.id} failed: {result.reason}; no automatic retry")
        self.sleep(cfg.settle_s)
        check_idle(self.sorter)
        after = self.observe_stable()
        if after.issues or after.decision.reason == "scene_moving_or_recognition_unstable" or not removal_observed(
            before.parts, after.parts, selected, cfg.stability_mm
        ):
            self.sorter.send("STOP")
            raise MotionError("Motion finished but removal is unverified; inspect the table before continuing")
        return before, after
