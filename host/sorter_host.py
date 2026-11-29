#!/usr/bin/env python3
"""AutoSorter laptop-side client for the ESP32-S3 executor firmware.

The LAPTOP decides everything: part positions (table frame, mm), class, bin,
pick order, collision avoidance and retries. The ESP32 runs one PICK at a time.

Servos are open loop: DONE means "planned motion finished", not "part sorted".

Examples
  python3 sorter_host.py --dry-run pick 20 20 3
  python3 sorter_host.py --port /dev/cu.usbserial-0001 shell
  python3 sorter_host.py --port COM5 ping

NOTE: opening the serial port usually auto-resets an ESP32 devkit (DTR/RTS),
which returns it to DISARMED. Use `shell` to keep one connection for a whole
session (ARM, CAL, PICK, ...). Single-shot commands each re-open the port.
"""
from __future__ import annotations

import argparse
import itertools
import math
import sys
import time
from dataclasses import dataclass, field
from typing import Iterable, List, Optional, Sequence, Tuple

# ---------------------------------------------------------------------------
# Geometry -- mirrors firmware/src/kinematics.h (from four_bin_sorter_v2.scad).
CRANK_R = 52.0          # crank_radius
LINK_L = 110.0          # link_length
CRANK_AXIS_X = -128.0   # crank_axis_x
SLIDER_TO_FORK = 34.0   # slider_to_fork
THETA_RETRACT = 165.0   # retract_angle (LOAD)
THETA_EXTEND = 15.0     # extend_angle (PUSH)
YAW_LOAD = 90.0
BIN_YAW = (22.5, 67.5, 112.5, 157.5)  # bin_angles
TABLE_RADIUS = 55.0
FORK_LENGTH = 42.0      # fork_length
FORK_HALF_WIDTH = 21.0  # fork_inner_width/2 + fork_wall

# Firmware defaults (config.h). UNVALIDATED.
DEFAULTS = dict(
    v_aim=30, a_aim=60, v_capture=20, a_capture=40, v_rotate=20, a_rotate=40,
    v_push=40, a_push=80, v_retract=45, a_retract=90, v_return=30, a_return=60,
    settle_ms=400, grab_offset=22, r_min=22, r_max=38, yaw_min=10, yaw_max=170,
)


def fork_back(theta_deg: float) -> float:
    t = math.radians(theta_deg)
    rs = CRANK_R * math.sin(t)
    return CRANK_AXIS_X + CRANK_R * math.cos(t) + math.sqrt(LINK_L ** 2 - rs ** 2) + SLIDER_TO_FORK


BACK_MIN = fork_back(THETA_RETRACT)  # ~ -35.05
BACK_MAX = fork_back(THETA_EXTEND)   # ~ +65.40


def theta_for_back(b: float) -> float:
    b = min(max(b, BACK_MIN), BACK_MAX)
    s = b - SLIDER_TO_FORK - CRANK_AXIS_X
    c = (s * s + CRANK_R ** 2 - LINK_L ** 2) / (2 * s * CRANK_R)
    th = math.degrees(math.acos(max(-1.0, min(1.0, c))))
    return min(max(th, THETA_EXTEND), THETA_RETRACT)


def polar(x: float, y: float) -> Tuple[float, float]:
    """Returns (r_mm, phi_deg) in the table frame."""
    return math.hypot(x, y), math.degrees(math.atan2(y, x))


def check_reach(x: float, y: float, p: dict = DEFAULTS) -> Optional[str]:
    """Same rules as the firmware. None if OK, else the ERR reason."""
    if not (math.isfinite(x) and math.isfinite(y)):
        return "bad_args"
    if y < 0:
        return "outside_half_plane"
    r, phi = polar(x, y)
    if r < p["r_min"]:
        return "too_close_to_axis"
    if r > p["r_max"]:
        return "out_of_reach"
    if phi < p["yaw_min"] or phi > p["yaw_max"]:
        return "out_of_reach"
    return None


def trapezoid_time(d: float, v: float, a: float) -> float:
    d = abs(d)
    if d <= 0:
        return 0.0
    if d < v * v / a:
        return 2 * math.sqrt(d / a)
    return 2 * v / a + (d - v * v / a) / v


@dataclass
class PickPlan:
    x: float
    y: float
    bin: int
    r: float
    phi: float
    back: float
    theta_cap: float
    bin_yaw: float
    phases: List[Tuple[str, str, float]]  # (phase, description, seconds)

    @property
    def total_s(self) -> float:
        return sum(p[2] for p in self.phases)


def plan_pick(x: float, y: float, bin_no: int, p: dict = DEFAULTS) -> PickPlan:
    if bin_no not in (1, 2, 3, 4):
        raise ValueError("bad_bin")
    why = check_reach(x, y, p)
    if why:
        raise ValueError(why)
    r, phi = polar(x, y)
    back = r - p["grab_offset"]
    th = theta_for_back(back)
    by = BIN_YAW[bin_no - 1]
    ph = [
        ("aim", f"yaw {YAW_LOAD:.1f} -> {phi:.2f}, ext stays {THETA_RETRACT:.0f}",
         trapezoid_time(phi - YAW_LOAD, p["v_aim"], p["a_aim"])),
        ("capture", f"ext {THETA_RETRACT:.0f} -> {th:.2f} (fork back {back:.2f} mm)",
         trapezoid_time(th - THETA_RETRACT, p["v_capture"], p["a_capture"])),
        ("settle", f"wait {p['settle_ms']:.0f} ms", p["settle_ms"] / 1000.0),
        ("rotate", f"yaw {phi:.2f} -> {by:.1f} at ext {th:.2f}",
         trapezoid_time(by - phi, p["v_rotate"], p["a_rotate"])),
        ("push", f"ext {th:.2f} -> {THETA_EXTEND:.0f} (back {BACK_MAX:.2f} mm)",
         trapezoid_time(THETA_EXTEND - th, p["v_push"], p["a_push"])),
        ("retract", f"ext {THETA_EXTEND:.0f} -> {THETA_RETRACT:.0f}",
         trapezoid_time(THETA_RETRACT - THETA_EXTEND, p["v_retract"], p["a_retract"])),
        ("return", f"yaw {by:.1f} -> {YAW_LOAD:.1f}",
         trapezoid_time(YAW_LOAD - by, p["v_return"], p["a_return"])),
    ]
    return PickPlan(x, y, bin_no, r, phi, back, th, by, ph)


# ---------------------------------------------------------------------------
# Conservative collision helper for the laptop's pick-order planning.
@dataclass
class Block:
    index: int
    x: float
    y: float
    reason: str  # rotate_arc | extend_lane | push_lane | aim_sweep | return_sweep


def _in_fork_rect(px, py, yaw_deg, x0, x1, half_w) -> bool:
    """Is table point (px,py) inside the carrier-frame rect [x0,x1]x[-hw,hw] at yaw?"""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    lx = c * px + s * py
    ly = -s * px + c * py
    return x0 <= lx <= x1 and abs(ly) <= half_w


def _arc(a: float, b: float, step: float = 0.25) -> Iterable[float]:
    n = max(1, int(math.ceil(abs(b - a) / step)))
    for i in range(n + 1):
        yield a + (b - a) * i / n


def arc_blocks(pick: Sequence[float], other_parts: Sequence[Sequence[float]], *,
               grab_offset: float = DEFAULTS["grab_offset"], pad: float = 5.0,
               include_retracted_sweeps: bool = True) -> List[Block]:
    """Flags other parts the fork could hit while executing `pick`.

    pick = (x, y, bin). other_parts = [(x, y), ...] part CENTRES (table frame).
    Envelopes (carrier frame, padded by `pad`, half-width FORK_HALF_WIDTH+pad):
      rotate_arc   fork at capture, x in [r-22-pad, r+20+pad], yaw phi -> bin
      extend_lane  yaw phi, fork travelling LOAD -> capture
      push_lane    yaw bin, fork travelling capture -> PUSH -> LOAD
      aim_sweep    retracted fork, yaw 90 -> phi         (if include_retracted_sweeps)
      return_sweep retracted fork, yaw bin -> 90         (if include_retracted_sweeps)
    Point-based and conservative; it is a planning aid, not a guarantee.
    """
    x, y, bin_no = pick
    r, phi = polar(x, y)
    by = BIN_YAW[int(bin_no) - 1]
    b = r - grab_offset
    hw = FORK_HALF_WIDTH + pad
    envelopes = [
        ("rotate_arc", list(_arc(phi, by)), b - pad, b + FORK_LENGTH + pad),
        ("extend_lane", [phi], BACK_MIN - pad, b + FORK_LENGTH + pad),
        ("push_lane", [by], BACK_MIN - pad, BACK_MAX + FORK_LENGTH + pad),
    ]
    if include_retracted_sweeps:
        envelopes += [
            ("aim_sweep", list(_arc(YAW_LOAD, phi)), BACK_MIN - pad, BACK_MIN + FORK_LENGTH + pad),
            ("return_sweep", list(_arc(by, YAW_LOAD)), BACK_MIN - pad, BACK_MIN + FORK_LENGTH + pad),
        ]
    out: List[Block] = []
    for i, part in enumerate(other_parts):
        px, py = float(part[0]), float(part[1])
        for name, yaws, x0, x1 in envelopes:
            if any(_in_fork_rect(px, py, yw, x0, x1, hw) for yw in yaws):
                out.append(Block(i, px, py, name))
    return out


def safe_order(parts: Sequence[Sequence[float]], **kw) -> Optional[List[int]]:
    """parts = [(x, y, bin), ...]. Returns an index order where no pick is
    blocked by a part still on the table, or None if no such order exists
    (then a human should move a part)."""
    n = len(parts)
    for order in itertools.permutations(range(n)):
        ok = True
        for k, i in enumerate(order):
            remaining = [parts[j][:2] for j in order[k + 1:]]
            if arc_blocks(parts[i], remaining, **kw):
                ok = False
                break
        if ok:
            return list(order)
    return None


def load_pose_overlap(x: float, y: float, pad: float = 5.0) -> bool:
    """True if a part centre is within `pad` of the retracted fork at LOAD,
    i.e. it probably cannot even be placed there without touching the fork."""
    return _in_fork_rect(x, y, YAW_LOAD, BACK_MIN - pad, BACK_MIN + FORK_LENGTH + pad,
                         FORK_HALF_WIDTH + pad)


# ---------------------------------------------------------------------------
# Wire protocol
def checksum(body: str) -> str:
    c = 0
    for ch in body.encode("ascii"):
        c ^= ch
    return f"{c:02X}"


def frame(body: str) -> str:
    return f"{body}*{checksum(body)}\n"


def verify_line(line: str) -> Optional[str]:
    """Strips/validates an optional *HH suffix. None if the checksum is bad."""
    if "*" not in line:
        return line
    body, _, hh = line.rpartition("*")
    hh = hh.strip()
    if len(hh) != 2 or checksum(body).upper() != hh.upper():
        return None
    return body


@dataclass
class PickResult:
    id: int
    ok: bool
    reason: str = ""
    phases: List[str] = field(default_factory=list)
    elapsed_s: float = 0.0


class Sorter:
    """One serial connection to the firmware. `ser` may be any object with
    write(bytes) and readline() -> bytes (timeout-based), e.g. pyserial."""

    def __init__(self, ser, verbose: bool = False, echo=print):
        self.ser = ser
        self.verbose = verbose
        self.echo = echo
        self.next_id: Optional[int] = None

    @classmethod
    def open(cls, port: str, baud: int = 115200, verbose: bool = False, boot_wait: float = 2.0):
        try:
            import serial  # pyserial
        except ImportError:
            sys.exit("pyserial is required: pip install pyserial")
        ser = serial.Serial()
        ser.port, ser.baudrate, ser.timeout = port, baud, 0.1
        ser.dtr = False  # may or may not prevent auto-reset on your board
        ser.rts = False
        ser.open()
        time.sleep(boot_wait)  # allow for an auto-reset + boot banner
        ser.reset_input_buffer()
        return cls(ser, verbose=verbose)

    # -- low level --
    def send(self, body: str) -> None:
        if self.verbose:
            self.echo(f">> {body}")
        self.ser.write(frame(body).encode("ascii"))

    def readline(self) -> Optional[str]:
        raw = self.ser.readline()
        if not raw:
            return None
        line = raw.decode("ascii", "replace").strip()
        if not line:
            return None
        if line.startswith("#"):
            if self.verbose:
                self.echo(line)
            return None
        v = verify_line(line)
        if v is None:
            self.echo(f"!! dropped line with bad checksum: {line}")
            return None
        if self.verbose:
            self.echo(f"<< {v}")
        return v

    def wait_for(self, pred, timeout: float) -> Optional[str]:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            line = self.readline()
            if line is not None and pred(line):
                return line
        return None

    def drain(self) -> List[str]:
        """Read and return replies already waiting, e.g. the 'OK HALTED' of a
        STOP nobody read, so command() cannot mistake them for its own reply."""
        stale = []
        while getattr(self.ser, "in_waiting", 0):
            line = self.readline()
            if line is not None:
                stale.append(line)
        return stale

    def command(self, body: str, timeout: float = 3.0) -> Optional[str]:
        """Send a non-PICK command and return its first OK/ERR/READY/STATUS/CAL/SET line."""
        self.drain()
        self.send(body)
        starts = ("OK", "ERR", "READY", "STATUS", "CAL ", "SET ", "SET", "FAULT")
        return self.wait_for(lambda l: l.startswith(starts), timeout)

    # -- high level --
    def ping(self) -> Optional[str]:
        return self.command("PING")

    def _init_ids(self) -> None:
        st = self.command("STATUS") or ""
        last = 0
        for tok in st.split():
            if tok.startswith("last_id="):
                try:
                    last = int(tok.split("=", 1)[1])
                except ValueError:
                    pass
        self.next_id = (last % 65535) + 1

    def _take_id(self) -> int:
        if self.next_id is None:
            self._init_ids()
        i = self.next_id
        self.next_id = (i % 65535) + 1
        return i

    def send_pick(self, x: float, y: float, bin_no: int, timeout: float = 30.0,
                  ack_timeout: float = 3.0) -> PickResult:
        for _attempt in range(2):
            pid = self._take_id()
            t0 = time.monotonic()
            self.send(f"PICK {pid} {x:.2f} {y:.2f} {int(bin_no)}")

            def is_reply(l: str) -> bool:
                p = l.split()
                if len(p) >= 2 and p[0] in ("ACK", "ERR") and p[1] == str(pid):
                    return True
                return l in ("ERR bad_checksum", "ERR bad_args line_too_long") or l.startswith("ERR 0 ")

            rep = self.wait_for(is_reply, ack_timeout)
            if rep is None:
                return PickResult(pid, False, "no_ack")
            if rep.startswith("ERR"):
                reason = rep.split()[-1]
                if reason == "duplicate_id":
                    continue  # bump id once and retry
                return PickResult(pid, False, reason)
            phases: List[str] = []
            end = t0 + timeout
            while time.monotonic() < end:
                line = self.readline()
                if line is None:
                    continue
                p = line.split()
                if len(p) >= 3 and p[0] == "PHASE" and p[1] == str(pid):
                    phases.append(p[2])
                    if not self.verbose:
                        self.echo(f"   phase {p[2]}")
                elif len(p) >= 2 and p[0] == "DONE" and p[1] == str(pid):
                    return PickResult(pid, True, "done", phases, time.monotonic() - t0)
                elif len(p) >= 3 and p[0] == "FAULT" and p[1] == str(pid):
                    return PickResult(pid, False, p[2], phases, time.monotonic() - t0)
            self.send("STOP")  # do not leave a runaway job behind
            return PickResult(pid, False, "timeout", phases, time.monotonic() - t0)
        return PickResult(pid, False, "duplicate_id")


# ---------------------------------------------------------------------------
# CLI
def print_plan(x: float, y: float, bin_no: int, timeout: float) -> int:
    try:
        pl = plan_pick(x, y, bin_no)
    except ValueError as e:
        print(f"REJECT ({e}) -- firmware would answer ERR <id> {e}")
        return 2
    print(f"part x={x:.2f} y={y:.2f} mm -> r={pl.r:.2f} mm phi={pl.phi:.2f} deg, bin {bin_no} "
          f"(yaw {pl.bin_yaw})")
    print(f"capture: fork back {pl.back:.2f} mm, crank theta {pl.theta_cap:.2f} deg")
    for name, desc, s in pl.phases:
        print(f"  PHASE {name:<8} {desc:<44} ~{s:5.2f} s")
    print(f"estimated planned motion {pl.total_s:.1f} s (timeout {timeout:.0f} s), "
          "default UNVALIDATED speeds")
    if pl.total_s > 0.8 * timeout:
        print("WARNING: estimate is close to the timeout; raise --timeout")
    if load_pose_overlap(x, y):
        print("WARNING: centre is within 5 mm of the retracted fork at LOAD; the part may "
              "touch the fork walls where it is placed")
    return 0


def shell(s: Sorter, timeout: float) -> None:
    print("type raw protocol commands (PING, ARM, JOG yaw 80, CAL?, ...),\n"
          "  'pick X Y BIN' (auto id, waits for DONE/FAULT), 'dry X Y BIN', 'quit'.")
    while True:
        try:
            line = input("sorter> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            s.send("STOP")
            break
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()
        if cmd in ("quit", "exit"):
            break
        if cmd in ("pick", "dry") and len(parts) == 4:
            try:
                x, y, b = float(parts[1]), float(parts[2]), int(parts[3])
            except ValueError:
                print("usage: pick X Y BIN")
                continue
            if cmd == "dry":
                print_plan(x, y, b, timeout)
                continue
            try:
                res = s.send_pick(x, y, b, timeout=timeout)
            except KeyboardInterrupt:
                s.send("STOP")
                print("STOP sent")
                continue
            print(f"PICK {res.id}: {'DONE' if res.ok else 'FAILED'} {res.reason} "
                  f"({res.elapsed_s:.1f} s) -- open loop: check the part by eye")
            continue
        s.send(line.upper() if cmd not in ("set",) else line)
        # print everything that arrives for a moment (JOG/HOME replies come later)
        end = time.monotonic() + (1.0 if cmd not in ("jog", "home", "arm") else 20.0)
        while time.monotonic() < end:
            l = s.readline()
            if l is None:
                continue
            if not s.verbose:
                print(l)
            if l.startswith(("OK", "ERR", "READY", "STATUS", "FAULT")) and cmd not in ("cal?",):
                break


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. /dev/cu.usbserial-0001 or COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=30.0, help="PICK DONE/FAULT timeout (s)")
    ap.add_argument("--dry-run", action="store_true", help="no serial port; print phi, r, theta, phases")
    ap.add_argument("-v", "--verbose", action="store_true")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for c in ("ping", "arm", "disarm", "stop", "home", "status", "shell"):
        sub.add_parser(c)
    sp = sub.add_parser("pick"); sp.add_argument("x", type=float); sp.add_argument("y", type=float)
    sp.add_argument("bin", type=int)
    sj = sub.add_parser("jog"); sj.add_argument("axis", choices=["yaw", "ext"]); sj.add_argument("deg", type=float)
    su = sub.add_parser("pulse"); su.add_argument("axis", choices=["yaw", "ext"]); su.add_argument("us", type=int)
    sc = sub.add_parser("cal", help="cal AXIS US_A DEG_A US_B DEG_B, or 'cal ?' to read")
    sc.add_argument("args", nargs="+")
    ss = sub.add_parser("set"); ss.add_argument("key"); ss.add_argument("value")
    sb = sub.add_parser("blocks", help="check pick-order safety: blocks X,Y,BIN X,Y,BIN ...")
    sb.add_argument("parts", nargs="+")
    a = ap.parse_args(argv)

    if a.cmd == "blocks":
        parts = [tuple(float(v) for v in p.split(",")) for p in a.parts]
        parts = [(p[0], p[1], int(p[2])) for p in parts]
        for i, p in enumerate(parts):
            others = [q[:2] for j, q in enumerate(parts) if j != i]
            bl = arc_blocks(p, others)
            idx = [j for j in range(len(parts)) if j != i]
            print(f"pick #{i} {p}: " + (", ".join(f"blocked by #{idx[b.index]} ({b.reason})" for b in bl) or "clear"))
        order = safe_order(parts)
        print("safe order:", order if order is not None else "NONE -- move a part by hand")
        return 0

    if a.dry_run:
        if a.cmd != "pick":
            print("--dry-run only applies to 'pick'")
            return 2
        return print_plan(a.x, a.y, a.bin, a.timeout)

    if not a.port:
        ap.error("--port is required (or use --dry-run)")
    s = Sorter.open(a.port, a.baud, verbose=a.verbose)
    if a.cmd == "shell":
        shell(s, a.timeout)
        return 0
    if a.cmd == "pick":
        if print_plan(a.x, a.y, a.bin, a.timeout) != 0:
            return 2
        res = s.send_pick(a.x, a.y, a.bin, timeout=a.timeout)
        print(f"PICK {res.id}: {'DONE' if res.ok else 'FAILED'} {res.reason} ({res.elapsed_s:.1f} s)")
        return 0 if res.ok else 1
    body = {
        "ping": "PING", "arm": "ARM", "disarm": "DISARM", "stop": "STOP", "home": "HOME",
        "status": "STATUS",
    }.get(a.cmd)
    if a.cmd == "jog":
        body = f"JOG {a.axis} {a.deg:g}"
    elif a.cmd == "pulse":
        body = f"PULSE {a.axis} {a.us}"
    elif a.cmd == "cal":
        body = "CAL?" if a.args == ["?"] else "CAL " + " ".join(a.args)
    elif a.cmd == "set":
        body = f"SET {a.key} {a.value}"
    wait = 30.0 if a.cmd in ("home", "jog") else 3.0
    rep = s.command(body, timeout=wait)
    print(rep if rep else "(no reply)")
    if body == "CAL?":
        extra = s.wait_for(lambda l: l.startswith("CAL "), 1.0)
        if extra:
            print(extra)
    return 0 if rep and not rep.startswith(("ERR", "FAULT")) else 1


if __name__ == "__main__":
    sys.exit(main())
