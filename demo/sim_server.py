#!/usr/bin/env python3
"""Presentation simulator: the REAL laptop code talks to the REAL firmware
running as a virtual ESP32, and a browser page shows every serial message and
a 3D model that moves exactly as the firmware's servo outputs say.

    python demo/sim_server.py                 # virtual table: click to place parts
    python demo/sim_server.py --vision phone  # your phone camera + trained models
    python demo/sim_server.py --vision image --image captures/part.jpg

Then open http://localhost:8765 . See demo/README.md.

What is real here: run_sorter's pipeline (detect -> mm -> classify -> plan),
host/sorter_host.py (protocol, checksums, ids) and firmware/src/main.cpp (all
motion logic, compiled for the laptop). What is simulated: the servos/table
(drawn from the firmware's commanded angles) and, in `virtual` mode, the camera.
"""
from __future__ import annotations

import argparse
import base64
import io
import json
import math
import os
import queue
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
VESP_DIR = REPO / "firmware" / "test" / "vesp"
OUT = Path(os.environ.get("DEMO_OUT", HERE / "out"))
sys.path.insert(0, str(REPO))

import numpy as np  # noqa: E402

from host import sorter_host as sh  # noqa: E402

# Bench-style calibration for the virtual board (any sane values work: the
# virtual servos are perfect, so degrees -> microseconds only has to be valid).
CAL_COMMANDS = ("CAL yaw 1450 90 920 22.5", "CAL ext 1290 165 2010 15")

# Virtual-table categories: colour (BGR, as OpenCV images are) and bin.
# Colours match the bin colours in the page (BGR of #e5484d, #3e8ef7, #30a46c, #f5a524).
VIRTUAL_CLASSES = {
    "resistor": ((77, 72, 229), 1),
    "capacitor": ((247, 142, 62), 2),
    "led": ((108, 164, 48), 3),
    "ic": ((36, 165, 245), 4),
}
UNKNOWN_COLOUR = (230, 230, 230)


# ---------------------------------------------------------------------------
# Event bus: every event is broadcast to browsers and kept for the replay file.
class Bus:
    def __init__(self):
        self.lock = threading.Lock()
        self.clients: list[queue.Queue] = []
        self.history: list[dict] = []

    def emit(self, kind, **data):
        ev = {"t": round(time.time(), 4), "kind": kind, **data}
        with self.lock:
            self.history.append(ev)
            for q in self.clients:
                q.put(ev)
        return ev

    def subscribe(self):
        q = queue.Queue()
        with self.lock:
            self.clients.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)


BUS = Bus()


class Tap:
    """Wraps the pyserial port so every line in either direction is shown."""

    esp_state = "OFF"  # last state the firmware reported (for pages opened later)

    def __init__(self, ser):
        self.ser = ser

    def write(self, data):
        for line in data.decode("ascii", "replace").splitlines():
            if line.strip():
                BUS.emit("msg", dir="pc", line=line.strip())
        return self.ser.write(data)

    def readline(self):
        raw = self.ser.readline()
        if raw:
            line = raw.decode("ascii", "replace").strip()
            if line:
                BUS.emit("msg", dir="esp", line=line)
                m = re.search(r"state=(\w+)", line)
                if m or line in ("OK ARMED", "OK HALTED"):
                    Tap.esp_state = m.group(1) if m else line.split()[1]
        return raw

    def __getattr__(self, name):
        return getattr(self.ser, name)


# ---------------------------------------------------------------------------
# Virtual ESP32 process + trace tail
def build_vesp() -> Path:
    exe = OUT / "vesp"
    srcs = [VESP_DIR / "vesp_main.cpp", REPO / "firmware/src/main.cpp", REPO / "firmware/src/motion.cpp",
            REPO / "firmware/src/protocol.cpp"]
    srcs += list((REPO / "firmware/src").glob("*.h")) + list((VESP_DIR / "stub").glob("*.h"))
    if exe.exists() and exe.stat().st_mtime > max(s.stat().st_mtime for s in srcs):
        return exe
    # $CXX first; then Homebrew GCC (Apple's g++/clang++ can lack C++ headers
    # when the Command Line Tools are half-installed), then the system compilers.
    candidates = [os.environ.get("CXX")] + [f"g++-{v}" for v in range(16, 10, -1)] + ["g++", "clang++", "c++"]
    print("Building the virtual ESP32 from firmware/src ...", flush=True)
    errors = []
    for cxx in filter(None, candidates):
        if not shutil.which(cxx.split()[0]):
            continue
        r = subprocess.run(cxx.split() + ["-std=c++17", "-O1", "-w", "-I", str(VESP_DIR / "stub"), "-I",
                                          str(REPO / "firmware/src"), "-DESP_ARDUINO_VERSION_MAJOR=3",
                                          f'-DFW_MAIN="{REPO / "firmware/src/main.cpp"}"',
                                          str(srcs[0]), str(srcs[2]), str(srcs[3]), "-o", str(exe)],
                           capture_output=True, text=True)
        if r.returncode == 0:
            return exe
        errors.append(f"{cxx}: {r.stderr.strip().splitlines()[-1] if r.stderr.strip() else r.returncode}")
    raise RuntimeError("Could not compile the virtual ESP32 (set CXX to a working C++17 compiler): "
                       + "; ".join(errors))


class VirtualEsp:
    def __init__(self, speed):
        self.exe = build_vesp()
        self.tty = OUT / "tty_demo"
        self.trace = OUT / "trace_demo.csv"
        self.nvs = OUT / "nvs_demo.txt"
        self.speed_file = OUT / "speed_demo.txt"
        self.speed = speed
        self.p = None
        self.stop_tail = threading.Event()

    def start(self):
        for f in (self.nvs, self.tty):
            if os.path.lexists(f):
                os.remove(f)
        self.speed_file.write_text(str(self.speed))
        env = dict(os.environ, VESP_NVS=str(self.nvs), VESP_SPEED_FILE=str(self.speed_file))
        self.err = open(str(self.trace) + ".err", "w")
        self.p = subprocess.Popen([str(self.exe), str(self.tty), str(self.trace), str(self.speed)], env=env,
                                  stdout=subprocess.DEVNULL, stderr=self.err)
        end = time.monotonic() + 20
        while not os.path.islink(self.tty):
            if self.p.poll() is not None or time.monotonic() > end:
                raise RuntimeError(f"virtual ESP32 did not start; see {self.trace}.err")
            time.sleep(0.005)
        time.sleep(0.1)
        threading.Thread(target=self._tail, daemon=True).start()

    def set_speed(self, speed):
        self.speed = speed
        self.speed_file.write_text(str(speed))
        if self.p and self.p.poll() is None:
            self.p.send_signal(signal.SIGUSR1)

    def _tail(self):
        """Stream the firmware's per-20ms servo outputs as pose events."""
        with open(self.trace) as f:
            pending = ""
            while not self.stop_tail.is_set():
                chunk = f.read()
                if not chunk:
                    time.sleep(0.03)
                    continue
                pending += chunk
                lines = pending.split("\n")
                pending = lines.pop()
                rows = []
                for line in lines:
                    p = line.split(",")
                    if len(p) != 9 or not p[0].isdigit():
                        continue
                    try:
                        rows.append([int(p[0]), p[1], p[2], p[3], float(p[4]), float(p[5]), float(p[6]),
                                     int(p[7]), int(p[8])])
                    except ValueError:
                        continue
                if rows:
                    now, last = time.time(), rows[-1][0]
                    BUS.emit("pose", rows=[[round(now - (last - r[0]) / 1000.0 / self.speed, 4)] + r[1:]
                                           for r in rows])

    def stop(self):
        self.stop_tail.set()
        if self.p and self.p.poll() is None:
            self.p.terminate()
            try:
                self.p.wait(3)
            except subprocess.TimeoutExpired:
                self.p.kill()


# ---------------------------------------------------------------------------
# Vision: the project's Pipeline, with a camera chosen by --vision
def jpeg_data_uri(bgr, scene=None, width=560):
    from PIL import Image, ImageDraw

    img = Image.fromarray(np.ascontiguousarray(bgr[:, :, ::-1]))
    scale = width / img.width
    img = img.resize((width, max(1, round(img.height * scale))))
    if scene is not None:
        d = ImageDraw.Draw(img)
        sel = scene.decision.selected
        for part in scene.parts:
            x1, y1, x2, y2 = (v * scale for v in part.box)
            colour = (0, 210, 90) if part is sel else (255, 170, 0)
            d.rectangle([x1, y1, x2, y2], outline=colour, width=3)
            tag = f"#{part.index} {part.label or 'unknown'}"
            d.rectangle([x1, max(0, y1 - 16), x1 + 7 * len(tag) + 6, max(16, y1)], fill=colour)
            d.text((x1 + 3, max(0, y1 - 15)), tag, fill=(0, 0, 0))
    buf = io.BytesIO()
    img.convert("RGB").save(buf, "JPEG", quality=72)
    return "data:image/jpeg;base64," + base64.b64encode(buf.getvalue()).decode()


class VirtualTable:
    """A pretend camera above the table: parts placed by clicking in the page."""

    MM_PER_PX = 0.25
    W, H = 480, 320  # covers x -60..60, y -10..70 mm

    def __init__(self):
        from vision.calibration import Calibration

        self.parts: list[dict] = []
        self.next_id = 1
        self.lock = threading.Lock()
        H = np.array([[self.MM_PER_PX, 0, -60.0], [0, -self.MM_PER_PX, 70.0], [0, 0, 1]])
        self.cal = Calibration(H, (self.W, self.H), np.array([[2, 2], [self.W - 2, 2], [self.W - 2, self.H - 2],
                                                               [2, self.H - 2]]))

    def px(self, x, y):
        return (x + 60.0) / self.MM_PER_PX, (70.0 - y) / self.MM_PER_PX

    def add(self, x, y, label):
        with self.lock:
            part = {"id": self.next_id, "x": round(x, 2), "y": round(y, 2), "label": label, "half": 5.0}
            self.next_id += 1
            self.parts.append(part)
        return part

    def photo(self):
        img = np.full((self.H, self.W, 3), (120, 128, 132), np.uint8)
        yy, xx = np.mgrid[0:self.H, 0:self.W]
        mx, my = xx * self.MM_PER_PX - 60, 70 - yy * self.MM_PER_PX
        img[mx ** 2 + my ** 2 <= 55 ** 2] = (205, 210, 212)  # the round table
        with self.lock:
            parts = list(self.parts)
        for p in parts:
            u1, v1 = self.px(p["x"] - p["half"], p["y"] + p["half"])
            u2, v2 = self.px(p["x"] + p["half"], p["y"] - p["half"])
            colour = VIRTUAL_CLASSES.get(p["label"], (UNKNOWN_COLOUR, None))[0]
            img[max(0, int(v1)):int(v2) + 1, max(0, int(u1)):int(u2) + 1] = colour
        self._shown = parts
        return img

    def detect(self, image, cal):
        from vision.models import Detection

        out = []
        for p in self._shown:
            u1, v1 = self.px(p["x"] - p["half"], p["y"] + p["half"])
            u2, v2 = self.px(p["x"] + p["half"], p["y"] - p["half"])
            out.append(Detection((u1, v1, u2, v2), 0.93))
        return out

    def encode(self, crops):
        names = list(VIRTUAL_CLASSES)
        out = []
        for c in crops:
            centre = c[c.shape[0] // 2, c.shape[1] // 2].astype(float)
            dists = [np.abs(centre - np.array(VIRTUAL_CLASSES[n][0])).sum() for n in names]
            v = np.full(len(names), 0.5)
            if min(dists) < 60:
                v = np.eye(len(names))[int(np.argmin(dists))]
            out.append(v)
        return np.asarray(out, float).reshape(-1, len(names))

    def remove_near(self, x, y):
        with self.lock:
            best = min(self.parts, key=lambda p: math.hypot(p["x"] - x, p["y"] - y), default=None)
            if best and math.hypot(best["x"] - x, best["y"] - y) < 3:
                self.parts.remove(best)
                return best
        return None


BIN_BGR = {1: (77, 72, 229), 2: (247, 142, 62), 3: (108, 164, 48), 4: (36, 165, 245)}


def set_virtual_classes(real_bins):
    """Simulated parts use YOUR categories (one per bin, coloured like the bin)
    when bins are taught; otherwise four demo categories."""
    global VIRTUAL_CLASSES
    chosen = {}
    for label, b in sorted((real_bins or {}).items(), key=lambda kv: kv[1]):
        if b in BIN_BGR and b not in chosen.values():
            chosen[label] = b
    if chosen:
        VIRTUAL_CLASSES = {label: (BIN_BGR[b], b) for label, b in chosen.items()}


def make_virtual_pipeline(table):
    from vision.config import Config
    from vision.memory import ExampleMemory
    from vision.pipeline import Pipeline

    memory = ExampleMemory("virtual")
    for i, name in enumerate(VIRTUAL_CLASSES):
        memory.add(name, np.eye(len(VIRTUAL_CLASSES))[i])
    det = type("VirtualDetector", (), {"detect": lambda self, im, cal: table.detect(im, cal)})()
    enc = type("VirtualEncoder", (), {"encoder_id": "virtual", "encode": lambda self, c: table.encode(c)})()
    cfg = Config()
    cfg.stability_interval_s = 0.3
    bins = {n: b for n, (_, b) in VIRTUAL_CLASSES.items()}
    return Pipeline(det, enc, memory, table.cal, bins, cfg), table.photo


def make_camera_pipeline(args):
    import run_sorter
    from vision.config import Config

    pipeline = run_sorter.load_pipeline(Config.load(args.config))
    if args.vision == "image":
        return pipeline, lambda: run_sorter.photo(args.image)
    return pipeline, lambda: run_sorter.photo()


def instrument(pipeline):
    """Emit a 'stage' event as each step of the laptop pipeline runs."""
    det, enc = pipeline.detector, pipeline.encoder
    orig_detect, orig_encode = det.detect, enc.encode

    def detect(image, cal):
        BUS.emit("stage", name="detect", status="start")
        out = orig_detect(image, cal)
        BUS.emit("stage", name="detect", status="done", info=f"{len(out)} object(s) found")
        BUS.emit("stage", name="locate", status="done", info="pixel -> table mm (homography)")
        return out

    def encode(crops):
        BUS.emit("stage", name="classify", status="start")
        return orig_encode(crops)

    det.detect, enc.encode = detect, encode


def instrument_planner():
    import vision.pipeline as vp

    orig_choose = vp.choose_next

    def choose(parts, *a, **kw):
        labels = ", ".join(f"#{p.index} {p.label or 'unknown'}" for p in parts) or "nothing"
        BUS.emit("stage", name="classify", status="done", info=labels)
        BUS.emit("stage", name="plan", status="start")
        d = orig_choose(parts, *a, **kw)
        BUS.emit("stage", name="plan", status="done", info=d.reason)
        return d

    vp.choose_next = choose


# Where an assumed part is put when the simulated table is empty: a spot the
# planner accepts for every bin (r = 34 mm, 85 deg).
ASSUMED_SPOT = (3.0, 33.9)


# ---------------------------------------------------------------------------
# The laptop's session, one action at a time (same steps as Controller.cycle)
class Session:
    def __init__(self, args):
        self.args = args
        self.camera = None
        self.camera_error = None
        if args.vision != "virtual":
            try:
                self.camera = make_camera_pipeline(args)
                instrument(self.camera[0])
            except Exception as exc:  # missing models/calibration: still demo with simulated parts
                self.camera_error = f"{type(exc).__name__}: {exc}"
                print(f"Camera pipeline unavailable, starting with simulated parts ({self.camera_error})", flush=True)
        set_virtual_classes(self.camera[0].bins if self.camera else None)
        self.table = VirtualTable()
        self.virtual = make_virtual_pipeline(self.table)
        instrument(self.virtual[0])
        instrument_planner()
        self.source = "camera" if self.camera else "virtual"
        self.assumed = 0
        self.esp = None
        self.sorter = None
        self.jobs: queue.Queue = queue.Queue()
        self.busy = False
        threading.Thread(target=self._worker, daemon=True).start()

    @property
    def pipeline(self):
        return (self.camera if self.source == "camera" else self.virtual)[0]

    @property
    def capture(self):
        return (self.camera if self.source == "camera" else self.virtual)[1]

    def info(self):
        sim = self.source == "virtual"
        return {"vision": self.args.vision, "source": self.source, "camera_available": self.camera is not None,
                "camera_error": self.camera_error,
                "esp_state": Tap.esp_state if self.sorter else "OFF",
                "speed": self.esp.speed if self.esp else self.args.speed,
                "classes": {n: b for n, (_, b) in VIRTUAL_CLASSES.items()} if sim else dict(self.pipeline.bins),
                "connected": self.sorter is not None, "busy": self.busy,
                "table": self.table.parts if sim else None}

    def submit(self, name, payload):
        if name == "stop":  # never queued behind a running pick
            if self.sorter:
                self.sorter.send("STOP")
            return
        if name == "speed":
            v = min(4.0, max(0.25, float(payload.get("value", 1))))
            self.args.speed = v
            if self.esp:
                self.esp.set_speed(v)
            BUS.emit("note", text=f"Virtual ESP32 clock set to {v:g}x")
            return
        if name == "source":
            want = payload.get("value")
            if self.busy:
                BUS.emit("note", text="Busy: switch after the current action")
            elif want == "camera" and not self.camera:
                BUS.emit("error", text=f"Camera pipeline not available: {self.camera_error or 'started with --vision virtual'}")
            elif want in ("camera", "virtual") and want != self.source:
                self.source = want
                BUS.emit("info", **self.info())
                BUS.emit("table", parts=self.table.parts if want == "virtual" else [])
                BUS.emit("note", text="Parts now come from the phone camera" if want == "camera" else
                         "Simulated parts: click the table to place one, or just press sort and one is assumed")
            return
        if name == "place":
            if self.source != "virtual":
                return
            label = payload.get("label", "resistor")
            p = self.table.add(float(payload["x"]), float(payload["y"]), label)
            BUS.emit("table", parts=self.table.parts, added=p["id"])
            return
        if name == "clear":
            with self.table.lock:
                self.table.parts.clear()
            BUS.emit("table", parts=[])
            return
        if self.busy:
            BUS.emit("note", text="Busy: wait for the current action to finish")
            return
        self.busy = True
        self.jobs.put(name)

    def _worker(self):
        while True:
            name = self.jobs.get()
            try:
                BUS.emit("action", name=name, status="start")
                getattr(self, "do_" + name)()
            except Exception as exc:  # shown in the page, never kills the server
                traceback.print_exc()
                hint = " (switch 'Parts from' to Simulated to carry on without the camera)" \
                    if name == "sort" and self.source == "camera" else ""
                BUS.emit("error", text=f"{type(exc).__name__}: {exc}{hint}")
            finally:
                self.busy = False
                BUS.emit("action", name=name, status="end")

    # -- actions --
    def connect(self):
        if self.sorter:
            return
        BUS.emit("note", text="Booting the virtual ESP32 (real firmware/src/main.cpp)")
        self.esp = VirtualEsp(self.args.speed)
        self.esp.start()
        s = sh.Sorter.open(str(self.esp.tty), boot_wait=0.3)
        s.echo = lambda *a: None
        s.ser = Tap(s.ser)
        self.sorter = s
        BUS.emit("connected")
        s.ping()
        st = s.command("STATUS") or ""
        if "cal_yaw=saved" not in st or "cal_ext=saved" not in st:
            BUS.emit("note", text="Bench calibration (done once on the real robot)")
            for c in CAL_COMMANDS:
                s.command(c)

    def do_arm(self):
        from vision.controller import tokens

        self.connect()
        state = tokens(self.sorter.ping(), "READY").get("state")
        if state == "ARMED":
            BUS.emit("note", text="Already ARMED")
            return
        if self.sorter.command("ARM", timeout=40) != "OK ARMED":
            raise RuntimeError("ESP32 did not acknowledge ARM")

    def do_home(self):
        self.connect()
        self.sorter.drain()
        self.sorter.send("HOME")
        done = self.sorter.wait_for(lambda l: l == "OK HOME_DONE" or l.startswith(("ERR", "FAULT")), 60)
        BUS.emit("note", text=done or "No HOME acknowledgement")

    def do_sort(self):
        from vision.controller import Controller, check_idle, read_geometry

        self.connect()
        s = self.sorter
        if self.source == "virtual" and not self.table.parts:
            names = list(VIRTUAL_CLASSES)
            label = names[self.assumed % len(names)]
            self.assumed += 1
            self.table.add(*ASSUMED_SPOT, label)
            BUS.emit("table", parts=self.table.parts)
            BUS.emit("note", text=f"No photo: assuming a {label} at {ASSUMED_SPOT} mm")
        check_idle(s)  # same guards as vision.controller.Controller.cycle
        self.pipeline.geometry = read_geometry(s)
        shots = []

        def capture():
            BUS.emit("stage", name="capture", status="start")
            img = self.capture()
            shots.append(img)
            BUS.emit("stage", name="capture", status="done", info=("simulated photo" if self.source == "virtual" else "photo") + f" {len(shots)} of 2")
            return img

        controller = Controller(self.pipeline, capture, s)
        before = controller.observe_stable()
        sel = before.decision.selected
        BUS.emit("scene", photo=jpeg_data_uri(controller.last_image, before), reason=before.decision.reason,
                 issues=before.issues, selected=sel.index if sel else None,
                 estimated_s=before.decision.estimated_s,
                 parts=[{"index": p.index, "x": round(p.x, 2), "y": round(p.y, 2), "radius": round(p.radius, 2),
                         "label": p.label, "bin": p.bin_no, "similarity": round(float(p.similarity), 3),
                         "reason": before.decision.rejected.get(p.index, p.reason)} for p in before.parts])
        if sel is None:
            BUS.emit("decision", ok=False, text=f"No safe pick: {before.decision.reason}")
            return
        BUS.emit("decision", ok=True, index=sel.index, label=sel.label, bin=sel.bin_no,
                 text=f"#{sel.index} {sel.label} at ({sel.x:.1f}, {sel.y:.1f}) mm -> bin {sel.bin_no}")
        BUS.emit("stage", name="send", status="start")
        check_idle(s)
        result = s.send_pick(sel.x, sel.y, sel.bin_no, timeout=240)
        BUS.emit("stage", name="send", status="done", info=result.reason)
        BUS.emit("result", ok=result.ok, id=result.id, reason=result.reason, elapsed_s=round(result.elapsed_s, 2))
        if not result.ok:
            s.send("STOP")
            return
        if self.source == "virtual":
            self.table.remove_near(sel.x, sel.y)
            BUS.emit("table", parts=self.table.parts)
        # The real robot now re-photographs the table to confirm removal; the
        # simulated part never left the real table, so that check is skipped.

    def shutdown(self):
        try:
            if self.sorter:
                self.sorter.send("STOP")
                self.sorter.ser.close()
        finally:
            if self.esp:
                self.esp.stop()


# ---------------------------------------------------------------------------
def save_replay(path: Path, session):
    with BUS.lock:
        events = [e for e in BUS.history if e["kind"] not in ("hello",)]
    info = session.info()
    path.write_text("// Recorded by demo/sim_server.py; loaded by index.html for offline replay.\n"
                    "window.AUTOSORTER_REPLAY = " + json.dumps({"recorded": time.strftime("%Y-%m-%d %H:%M"),
                                                                "vision": "virtual" if info["source"] == "virtual" else info["vision"], "classes": info["classes"],
                                                                "events": events}) + ";\n")
    return len(events)


def make_handler(session):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                q = BUS.subscribe()
                try:
                    hello = {"t": time.time(), "kind": "hello", **session.info()}
                    self.wfile.write(f"data: {json.dumps(hello)}\n\n".encode())
                    self.wfile.flush()
                    while True:
                        try:
                            ev = q.get(timeout=10)
                            self.wfile.write(f"data: {json.dumps(ev)}\n\n".encode())
                        except queue.Empty:
                            self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    BUS.unsubscribe(q)
                return
            name = "index.html" if path in ("/", "") else path.lstrip("/")
            f = (HERE / "web" / name).resolve()
            if not str(f).startswith(str((HERE / "web").resolve())) or not f.is_file():
                return self._send(404, b"not found", "text/plain")
            ctype = {"html": "text/html", "js": "text/javascript", "css": "text/css",
                     "svg": "image/svg+xml"}.get(f.suffix.lstrip("."), "application/octet-stream")
            self._send(200, f.read_bytes(), ctype + "; charset=utf-8")

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                payload = json.loads(self.rfile.read(n) or b"{}")
            except json.JSONDecodeError:
                payload = {}
            name = self.path.strip("/").split("/")[-1]
            if name == "save_replay":
                count = save_replay(HERE / "web" / "replay.js", session)
                BUS.emit("note", text=f"Saved {count} events to demo/web/replay.js")
                return self._send(200, b"{}", "application/json")
            if name not in ("arm", "sort", "stop", "home", "speed", "place", "clear", "source"):
                return self._send(404, b"{}", "application/json")
            session.submit(name, payload)
            self._send(200, json.dumps(session.info()).encode(), "application/json")

    return Handler


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def server_bind(self):
        # HTTPServer.server_bind does a DNS lookup of this machine's name, which
        # can hang for a minute with no network (e.g. on stage). Skip it.
        import socketserver

        socketserver.TCPServer.server_bind(self)
        self.server_name, self.server_port = "localhost", self.server_address[1]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vision", choices=["virtual", "phone", "image"], default="virtual",
                    help="virtual: simulated parts only; phone: live phone photo + trained models; "
                         "image: a saved photo + trained models. With phone/image the page can still "
                         "switch to simulated parts at any time.")
    ap.add_argument("--image", help="photo for --vision image")
    ap.add_argument("--config", default="config/vision.json")
    ap.add_argument("--speed", type=float, default=1.0, help="virtual ESP32 clock (slider in the page)")
    ap.add_argument("--port", type=int, default=8765)
    args = ap.parse_args(argv)
    if args.vision == "image" and not args.image:
        ap.error("--vision image needs --image")
    OUT.mkdir(parents=True, exist_ok=True)
    # Ctrl+C and kill both shut the virtual ESP32 down with the server.
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    session = Session(args)
    server = Server(("127.0.0.1", args.port), make_handler(session))
    print(f"AutoSorter simulator (parts from {session.source}): open http://localhost:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        session.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
