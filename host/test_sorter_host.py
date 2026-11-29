"""Unit tests for sorter_host.py (no serial port needed).
Run: python3 -m unittest -v host/test_sorter_host.py
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sorter_host as h  # noqa: E402


class Kinematics(unittest.TestCase):
    def test_scad_values(self):
        self.assertAlmostEqual(h.fork_back(165), -35.05, delta=0.01)
        self.assertAlmostEqual(h.fork_back(15), 65.40, delta=0.01)
        self.assertAlmostEqual(h.theta_for_back(0), 93.28, delta=0.01)

    def test_round_trip(self):
        b = h.BACK_MIN
        worst = 0.0
        while b <= h.BACK_MAX:
            worst = max(worst, abs(h.fork_back(h.theta_for_back(b)) - b))
            b += 0.1
        self.assertLess(worst, 0.05)

    def test_clamp(self):
        self.assertAlmostEqual(h.theta_for_back(-999), 165, places=9)
        self.assertAlmostEqual(h.theta_for_back(999), 15, places=9)

    def test_reach(self):
        self.assertIsNone(h.check_reach(0, 22))
        self.assertIsNone(h.check_reach(0, 38))
        self.assertEqual(h.check_reach(0, -1), "outside_half_plane")
        self.assertEqual(h.check_reach(0, 21), "too_close_to_axis")
        self.assertEqual(h.check_reach(0, 39), "out_of_reach")
        self.assertEqual(h.check_reach(30, 1), "out_of_reach")    # phi < 10
        self.assertEqual(h.check_reach(-30, 1), "out_of_reach")   # phi > 170
        self.assertEqual(h.check_reach(float("nan"), 30), "bad_args")

    def test_plan(self):
        pl = h.plan_pick(20, 20, 3)
        self.assertAlmostEqual(pl.phi, 45.0, places=6)
        self.assertAlmostEqual(pl.r, math.hypot(20, 20), places=6)
        self.assertEqual([p[0] for p in pl.phases],
                         ["aim", "capture", "settle", "rotate", "push", "retract", "return"])
        self.assertLess(pl.total_s, 30)
        with self.assertRaises(ValueError):
            h.plan_pick(0, 30, 5)

    def test_worst_case_time_under_default_timeout(self):
        worst = max(h.plan_pick(r * math.cos(math.radians(p)), r * math.sin(math.radians(p)), b).total_s
                    for r in (22.01, 37.99) for p in (10.5, 90, 169.5) for b in (1, 2, 3, 4))
        self.assertLess(worst, 30.0)

    def test_trapezoid(self):
        self.assertAlmostEqual(h.trapezoid_time(71.72, 40, 80), 2.293, places=3)
        self.assertAlmostEqual(h.trapezoid_time(2, 40, 80), 2 * math.sqrt(2 / 80), places=9)
        self.assertEqual(h.trapezoid_time(0, 40, 80), 0.0)


class ArcBlocks(unittest.TestCase):
    def reasons(self, pick, others, **kw):
        return {b.reason for b in h.arc_blocks(pick, others, **kw)}

    def test_far_part_is_clear(self):
        # pick at phi=45 to bin 1 (22.5): a part at phi=150 is nowhere near.
        self.assertEqual(h.arc_blocks((20, 20, 1), [(-30, 17)]), [])

    def test_part_in_rotation_arc(self):
        # pick at phi 120, r 30 -> bin 1 (22.5). Part at phi 70, r 30 is swept.
        other = (30 * math.cos(math.radians(70)), 30 * math.sin(math.radians(70)))
        self.assertIn("rotate_arc", self.reasons((30 * math.cos(math.radians(120)),
                                                 30 * math.sin(math.radians(120)), 1), [other],
                                                include_retracted_sweeps=False))

    def test_rotation_envelope_radial_bounds(self):
        # spec: rotation envelope spans radius [r-27, r+25] along the fork axis,
        # half-width 26 (pad 5). Use phi == bin yaw so the arc has zero length.
        r, yaw = 30.0, h.BIN_YAW[1]
        u = (math.cos(math.radians(yaw)), math.sin(math.radians(yaw)))
        pick = (r * u[0], r * u[1], 2)
        at = lambda rad, lat=0.0: (rad * u[0] - lat * u[1], rad * u[1] + lat * u[0])
        f = lambda pt: "rotate_arc" in self.reasons(pick, [pt], include_retracted_sweeps=False)
        self.assertTrue(f(at(r + 24.9)))
        self.assertFalse(f(at(r + 25.5)))
        self.assertTrue(f(at(r - 26.9)))
        self.assertFalse(f(at(r - 27.5)))
        self.assertTrue(f(at(r, 25.9)))
        self.assertFalse(f(at(r, 26.5)))

    def test_rotation_sweep_is_conservative(self):
        # During a sweep the padded rectangle's corners reach beyond r+25, so a
        # point at r+25.5 inside the arc is still flagged (conservative).
        pick = (30 * math.cos(math.radians(120)), 30 * math.sin(math.radians(120)), 2)
        self.assertIn("rotate_arc", self.reasons(pick, [(0, 55.5)], include_retracted_sweeps=False))

    def test_extension_lane(self):
        # Part right behind the target on the same ray is in the extension lane.
        self.assertIn("extend_lane", self.reasons((0, 35, 2), [(0, 12)], include_retracted_sweeps=False))

    def test_push_lane(self):
        # A part sitting further out along the bin ray would be shoved too.
        by = math.radians(h.BIN_YAW[1])
        self.assertIn("push_lane", self.reasons((0, 30, 2), [(50 * math.cos(by), 50 * math.sin(by))],
                                                include_retracted_sweeps=False))

    def test_retracted_sweeps_optional(self):
        # Yawing 90 -> 160 with the fork retracted, its -y side wall (which
        # reaches back to x=-35) sweeps a part sitting ~100 deg off the pick ray.
        pick = (-28, 10, 4)  # phi ~160
        other = (12, 22)     # r 25, phi ~61; clear of the fork at LOAD
        self.assertFalse(h.load_pose_overlap(*other))
        self.assertIn("aim_sweep", self.reasons(pick, [other]))
        self.assertNotIn("aim_sweep", self.reasons(pick, [other], include_retracted_sweeps=False))

    def test_safe_order(self):
        # B's rotation 150 -> 22.5 sweeps A; A's moves stay clear of B -> A first.
        A = (30 * math.cos(math.radians(70)), 30 * math.sin(math.radians(70)), 2)
        B = (32 * math.cos(math.radians(150)), 32 * math.sin(math.radians(150)), 1)
        self.assertIn("rotate_arc", self.reasons(B, [A[:2]]))
        self.assertEqual(h.arc_blocks(A, [B[:2]]), [])
        self.assertEqual(h.safe_order([B, A]), [1, 0])

    def test_safe_order_none(self):
        # Two parts on the same ray, each in the other's lanes either way.
        self.assertIsNone(h.safe_order([(0, 24, 2), (0, 36, 2)]))


class Protocol(unittest.TestCase):
    def test_checksum(self):
        self.assertEqual(h.checksum("PING"), "10")
        self.assertEqual(h.frame("PING"), "PING*10\n")
        self.assertEqual(h.verify_line("DONE 3"), "DONE 3")
        self.assertEqual(h.verify_line("PING*10"), "PING")
        self.assertIsNone(h.verify_line("PING*11"))


class FakeSerial:
    """Scripted firmware: replies to PICK/STATUS like the real protocol."""

    def __init__(self, script):
        self.script = script  # function(line) -> list of reply lines
        self.rx = []
        self.sent = []

    def write(self, data):
        line = data.decode().strip()
        body = h.verify_line(line)
        self.sent.append(body)
        self.rx.extend(self.script(body))

    def readline(self):
        return (self.rx.pop(0) + "\n").encode() if self.rx else b""


class StaleReplies(unittest.TestCase):
    def test_command_discards_unread_replies(self):
        # A STOP whose "OK HALTED" nobody read must not answer the next command.
        class Waiting(FakeSerial):
            @property
            def in_waiting(self):
                return len(self.rx)
        ser = Waiting(lambda l: ["STATUS state=HALTED"] if l == "STATUS" else ["OK HALTED"])
        s = h.Sorter(ser, echo=lambda *_: None)
        s.send("STOP")
        self.assertEqual(s.command("STATUS"), "STATUS state=HALTED")


class SendPick(unittest.TestCase):
    def test_done(self):
        def fw(line):
            if line == "STATUS":
                return ["STATUS state=ARMED last_id=7"]
            p = line.split()
            i = p[1]
            return ["ACK " + i, "# dbg"] + [f"PHASE {i} {ph}" for ph in
                                            ("aim", "capture", "settle", "rotate", "push", "retract", "return")] + ["DONE " + i]
        s = h.Sorter(FakeSerial(fw), echo=lambda *_: None)
        r = s.send_pick(0, 30, 2, timeout=2)
        self.assertTrue(r.ok)
        self.assertEqual(r.id, 8)  # last_id + 1
        self.assertEqual(len(r.phases), 7)
        self.assertEqual(s.send_pick(0, 30, 2, timeout=2).id, 9)

    def test_err_and_duplicate_retry(self):
        calls = []

        def fw(line):
            if line == "STATUS":
                return ["STATUS state=ARMED last_id=0"]
            i = line.split()[1]
            calls.append(i)
            if len(calls) == 1:
                return [f"ERR {i} duplicate_id"]
            return [f"ERR {i} out_of_reach"]
        s = h.Sorter(FakeSerial(fw), echo=lambda *_: None)
        r = s.send_pick(0, 50, 2, timeout=1)
        self.assertFalse(r.ok)
        self.assertEqual(r.reason, "out_of_reach")
        self.assertEqual(calls, ["1", "2"])

    def test_fault(self):
        def fw(line):
            if line == "STATUS":
                return ["STATUS last_id=0"]
            i = line.split()[1]
            return [f"ACK {i}", f"PHASE {i} aim", f"FAULT {i} stopped"]
        r = h.Sorter(FakeSerial(fw), echo=lambda *_: None).send_pick(0, 30, 1, timeout=1)
        self.assertFalse(r.ok)
        self.assertEqual(r.reason, "stopped")

    def test_timeout_sends_stop(self):
        ser = FakeSerial(lambda l: ["STATUS last_id=0"] if l == "STATUS" else
                         ([f"ACK {l.split()[1]}"] if l.startswith("PICK") else []))
        r = h.Sorter(ser, echo=lambda *_: None).send_pick(0, 30, 1, timeout=0.3)
        self.assertEqual(r.reason, "timeout")
        self.assertEqual(ser.sent[-1], "STOP")

    def test_pick_line_has_checksum(self):
        ser = FakeSerial(lambda l: ["STATUS last_id=0"] if l == "STATUS" else [f"ERR {l.split()[1]} busy"])
        s = h.Sorter(ser, echo=lambda *_: None)
        s.send_pick(1.5, 30, 2, timeout=0.2)
        self.assertEqual(ser.sent[-1], "PICK 1 1.50 30.00 2")


if __name__ == "__main__":
    unittest.main()
