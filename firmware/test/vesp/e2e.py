"""Part 3: friend's laptop code (run_sorter.run_live + Controller) driving the
virtual ESP32 running our real firmware. Camera + models are replaced by a
simulated table: detections come from a list of physical parts in mm, and an
idealised mechanism removes a part when the firmware reports DONE for it."""
import builtins, math, sys, time
import numpy as np
from vharness import Vesp, Raw, sh, REPO
sys.path.insert(0, REPO)
import run_sorter  # noqa: E402
from vision.calibration import Calibration  # noqa: E402
from vision.config import Config  # noqa: E402
from vision.memory import ExampleMemory  # noqa: E402
from vision.models import Detection  # noqa: E402
from vision.pipeline import Pipeline  # noqa: E402

SPEED = 10.0
LABELS = {"resistor": [1, 0, 0], "capacitor": [0, 1, 0], "ic": [0, 0, 1]}
BINS = {"resistor": 1, "capacitor": 2, "ic": 4}
CAL = Calibration(np.array([[.25, 0, -37.5], [0, -.25, 62.5], [0, 0, 1]]), (300, 300),
                  np.array([[10, 10], [290, 10], [290, 290], [10, 290]]))
results = []


def check(name, ok, detail=""):
    results.append((name, bool(ok)))
    print(("ok   " if ok else "FAIL ") + name + ("" if ok else f": {detail}"))


class Table:
    """Physical world: parts [x, y, label, half_size_mm]."""

    def __init__(self, parts, miss=()):
        self.parts = [list(p) for p in parts]
        self.miss = set(miss)  # labels the mechanism fails to move
        self.picks = []
        self.stash = []

    def mm_to_px(self, x, y):
        return (x + 37.5) / .25, (62.5 - y) / .25

    COLOURS = {"resistor": (0, 0, 255), "capacitor": (0, 255, 0), "ic": (255, 0, 0)}

    def photo(self):
        img = np.full((300, 300, 3), 128, np.uint8)
        for x, y, label, h in self.parts:
            u1, v1 = self.mm_to_px(x - h, y + h)
            u2, v2 = self.mm_to_px(x + h, y - h)
            img[max(0, int(v1)):int(v2) + 1, max(0, int(u1)):int(u2) + 1] = self.COLOURS.get(label, (200, 200, 200))
        return img

    def detect(self, image, cal):
        dets, self.stash = [], []
        for x, y, label, h in self.parts:
            u1, v1 = self.mm_to_px(x - h, y + h)
            u2, v2 = self.mm_to_px(x + h, y - h)
            dets.append(Detection((u1, v1, u2, v2), .9))
            self.stash.append(label)
        return dets

    def encode(self, crops):
        out = []
        for c in crops:
            d = c.reshape(-1, 3).astype(float).mean(0)
            if d.max() - d.min() < 20:
                out.append([.577, .577, .577])
            else:
                out.append(LABELS[("ic", "capacitor", "resistor")[int(d.argmax())]])
        return np.asarray(out, float).reshape(-1, 3)

    def on_done(self, x, y):
        self.picks.append((round(x, 2), round(y, 2)))
        best = min(self.parts, key=lambda p: math.hypot(p[0] - x, p[1] - y), default=None)
        if best and math.hypot(best[0] - x, best[1] - y) < 3 and best[2] not in self.miss:
            self.parts.remove(best)


def make_pipeline(table):
    memory = ExampleMemory("stub")
    for lab, v in LABELS.items():
        memory.add(lab, v)
    det = type("D", (), {"detect": lambda self, i, c: table.detect(i, c)})()
    enc = type("E", (), {"encoder_id": "stub", "encode": lambda self, c: table.encode(c)})()
    cfg = Config()
    cfg.stability_interval_s = 0.01
    cfg.settle_s = 0.05
    return Pipeline(det, enc, memory, CAL, dict(BINS), cfg)


def run_session(v, table, answers, open_wrap=None):
    """Run the REAL run_live with scripted terminal answers."""
    pipeline = make_pipeline(table)
    asked = []
    it = iter(answers)

    def fake_input(prompt=""):
        asked.append(prompt)
        try:
            a = next(it)
        except StopIteration:
            raise KeyboardInterrupt("script exhausted")
        print(f"   [input] {prompt.strip()[:70]!r} -> {a!r}")
        return a

    orig_open, orig_pick = sh.Sorter.open, sh.Sorter.send_pick

    def open_(port, **kw):
        s = orig_open(port, boot_wait=0.2)
        s.echo = lambda *a: None
        return open_wrap(s) if open_wrap else s

    def send_pick(self, x, y, b, timeout=30.0, ack_timeout=3.0):
        r = orig_pick(self, x, y, b, timeout=timeout, ack_timeout=ack_timeout)
        print(f"   PICK id={r.id} ({x:.2f},{y:.2f}) bin {b} -> {r.reason} phases={len(r.phases)}")
        if r.ok:
            table.on_done(x, y)
        return r

    builtins_input = builtins.input
    builtins.input = fake_input
    sh.Sorter.open = staticmethod(open_)
    sh.Sorter.send_pick = send_pick
    run_sorter.photo = lambda image_path=None: table.photo()
    run_sorter.save_report = lambda scene, image, out: print(
        f"   scene: {len(scene.parts)} parts, decision={scene.decision.reason}"
        + (f" -> #{scene.decision.selected.index} {scene.decision.selected.label}" if scene.decision.selected else ""))
    try:
        rc = run_sorter.run_live(pipeline, v.tty, "unused")
    except KeyboardInterrupt as e:
        rc = f"interrupted ({e})"
    finally:
        builtins.input = builtins_input
        sh.Sorter.open, sh.Sorter.send_pick = orig_open, orig_pick
    return rc, asked


def fw_status(v):
    s = sh.Sorter.open(v.tty, boot_wait=0.1)
    st = Raw(s).status()
    s.ser.close()
    return st


def calibrate(v):
    s = sh.Sorter.open(v.tty, boot_wait=0.1)
    r = Raw(s)
    r.ask("CAL yaw 1450 90 920 22.5")
    r.ask("CAL ext 1290 165 2010 15")
    s.ser.close()


def polar(r, phi):
    return r * math.cos(math.radians(phi)), r * math.sin(math.radians(phi))


# ---------------------------------------------------------------- scenario 1
print("\n== S1: two parts, ordering dependency (A must go before B), happy path")
v = Vesp("e2e1", SPEED)
calibrate(v)
A = (*polar(30, 70), "capacitor", 2)   # bin 2
B = (*polar(32, 150), "resistor", 2)   # bin 1: its rotation sweeps A -> A must go first
C = (*polar(28, 40), "resistor", 2)    # bin 1
table = Table([B, A])
rc, asked = run_session(v, table, ["ARM", "q"])
check("S1 returned 0", rc == 0, rc)
check("S1 table cleared", not table.parts, table.parts)
check("S1 2 picks", len(table.picks) == 2, table.picks)
order = [min(("A", A), ("B", B), ("C", C), key=lambda kv: math.hypot(kv[1][0] - p[0], kv[1][1] - p[1]))[0] for p in table.picks]
print("   pick order:", order)
check("S1 A picked before B", "A" in order and "B" in order and order.index("A") < order.index("B"), order)
st = fw_status(v)
print("   firmware state after quitting:", st["state"], "at_load", st["at_load"])
check("S1 no safety violations", not v.violations(), v.violations()[:3])

print("\n== S1b: start a SECOND session on the same board (what you'd do after quitting)")
table = Table([A])
rc, asked = run_session(v, table, ["ARM", "q"])
print("   rc:", rc)
check("S1b second session can start", rc == 0 and not table.parts, (rc, table.parts))
v.stop()

# ---------------------------------------------------------------- scenario 2
print("\n== S2: mechanism misses the part (DONE but part still there) -> stop, user types HOME")
v = Vesp("e2e2", SPEED)
calibrate(v)
table = Table([(0, 30, "ic", 2)], miss={"ic"})
rc, asked = run_session(v, table, ["ARM", "HOME"])
check("S2 returned 1", rc == 1, rc)
time.sleep(0.5)
st = fw_status(v)
print("   firmware after HOME recovery:", st["state"], "job", st["job"], "at_load", st["at_load"])
check("S2 HOME recovery reached LOAD", st["at_load"] == "1", st)
v.stop()

# ---------------------------------------------------------------- scenario 2b
print("\n== S2b: firmware FAULT mid-pick (STOP from another source) -> user types HOME")
v = Vesp("e2e2b", SPEED)
calibrate(v)
table = Table([(*polar(30, 150), "resistor", 2)])


def stopper(s):
    orig = s.send

    def send(body):
        orig(body)
        if body.startswith("PICK"):
            time.sleep(0.3)
            orig("STOP")  # e.g. someone hits the stop key / external fault
    s.send = send
    return s


rc, asked = run_session(v, table, ["ARM", "HOME"], open_wrap=stopper)
check("S2b returned 1", rc == 1, rc)
time.sleep(0.5)
st = fw_status(v)
print("   firmware after HOME recovery:", st["state"], "yaw", st["yaw"], "ext", st["ext"], "at_load", st["at_load"])
check("S2b HOME recovery reached LOAD", st["at_load"] == "1", st)
check("S2b no safety violations", not v.violations(), v.violations()[:3])
v.stop()

# ---------------------------------------------------------------- scenario 3
print("\n== S3: unknown object blocks the only pick -> holds, never sends PICK")
v = Vesp("e2e3", SPEED)
calibrate(v)
table = Table([(0, 30, "ic", 2), (0, 45, "mystery", 3)])
rc, asked = run_session(v, table, ["ARM", "", "q"])
check("S3 no PICK sent", not table.picks, table.picks)
check("S3 returned 0", rc == 0, rc)
v.stop()

# ---------------------------------------------------------------- scenario 4
print("\n== S4: ESP32 resets mid-session (brown-out / USB glitch) between picks")
v = Vesp("e2e4", SPEED)
calibrate(v)
table = Table([B, A])


def rebooter(s):
    orig = s.send_pick
    n = [0]

    def sp(*a, **k):
        r = orig(*a, **k)
        n[0] += 1
        if n[0] == 1:
            s.ser.close(); v.reboot(); time.sleep(0.2)
            import serial
            s.ser = serial.Serial(v.tty, 115200, timeout=0.1)
        return r
    s.send_pick = sp
    return s


rc, asked = run_session(v, table, ["ARM", ""], open_wrap=rebooter)
print("   rc:", rc, "remaining parts:", len(table.parts))
check("S4 stopped after reset (no blind PICK)", len(table.picks) == 1, table.picks)
v.stop()

# ---------------------------------------------------------------- scenario 5
print("\n== S5: slow tuned speeds -> plan longer than pick_timeout_s -> refused before PICK")
v = Vesp("e2e5", SPEED)
calibrate(v)
s = sh.Sorter.open(v.tty, boot_wait=0.1)
for k in ("v_aim", "v_capture", "v_rotate", "v_push", "v_retract", "v_return"):
    Raw(s).ask(f"SET {k} 5")
s.ser.close()
table = Table([(*polar(30, 150), "resistor", 2)])
rc, asked = run_session(v, table, ["ARM", ""])
check("S5 no PICK when too slow for timeout", not table.picks and rc == 1, (rc, table.picks))
v.stop()

# ---------------------------------------------------------------- scenario 6
print("\n== S6: uncalibrated board -> refused before ARM prompt")
v = Vesp("e2e6", SPEED)
table = Table([(0, 30, "ic", 2)])
try:
    rc, asked = run_session(v, table, ["ARM"])
except Exception as e:
    rc, asked = repr(e), []
print("   rc:", rc)
check("S6 refuses without calibration", not table.picks, table.picks)
v.stop()

# ---------------------------------------------------------------- scenario 7
print("\n== S7: 25 random scenes, 1-2 parts each, all categories, full loop")
import random
random.seed(7)
v = Vesp("e2e7", 25)
calibrate(v)
tot_picks = tot_held = 0
holds = []
sent_unsafe = []
for trial in range(25):
    parts = []
    for _ in range(random.randint(1, 2)):
        r_, ph = random.uniform(20, 40), random.uniform(5, 175)
        parts.append((*polar(r_, ph), random.choice(list(LABELS)), random.uniform(1.5, 4)))
    table = Table(parts)
    rc, asked = run_session(v, table, ["ARM", "q"])
    tot_picks += len(table.picks)
    holds.append(rc)
    # every PICK the laptop sent must be one the firmware geometry accepts
    for x, y in table.picks:
        if sh.check_reach(x, y):
            sent_unsafe.append((x, y))
    st = fw_status(v)
    if st["state"] == "HALTED":  # recover for the next trial, as a user would via shell
        s = sh.Sorter.open(v.tty, boot_wait=0.1); s.command("ARM", timeout=30); s.ser.close()
print(f"   {tot_picks} picks executed over 25 scenes")
check("S7 only reachable picks sent", not sent_unsafe, sent_unsafe)
check("S7 no safety violations", not v.violations(), v.violations()[:3])
v.stop()

bad = [r for r in results if not r[1]]
print(f"\n{len(results)} checks, {len(bad)} failed: {[b[0] for b in bad]}")
sys.exit(1 if bad else 0)
