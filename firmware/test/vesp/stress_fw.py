"""Stress the firmware (real main.cpp) through the virtual ESP32: reach sweep
vs host geometry, malformed input, STOP/DISARM in every phase, SET extremes,
reboot. The virtual ESP32 also checks motion invariants on every tick."""
import math, sys, time
from vharness import Vesp, Raw, sh

SPEED = 20.0
results = []  # (name, ok, detail)


def check(name, ok, detail=""):
    results.append((name, bool(ok), detail))
    if not ok:
        print(f"FAIL {name}: {detail}")


def setup(v, cal=True):
    s = v.sorter()
    r = Raw(s)
    r.drain()
    if cal:
        # Illustrative: yaw normal direction, ext inverted (more us = lower deg).
        r.ask("CAL yaw 1450 90 920 22.5")
        r.ask("CAL ext 1290 165 2010 15")
    return s, r


def arm(r):
    out = r.ask("ARM", timeout=2)
    return out[-1] if out else None


def run_pick(r, pid, x, y, b, timeout=60):
    t0 = time.monotonic()
    r.tx(f"PICK {pid} {x:.2f} {y:.2f} {b}")
    first = r.rx_until(lambda l: l.split()[:2] in (["ACK", str(pid)], ["ERR", str(pid)]) or l.startswith("ERR 0") or l == "ERR bad_checksum", 2)
    if not first or not first[-1].startswith("ACK"):
        return ("ERR", first[-1] if first else None, [], 0)
    lines = r.rx_until(lambda l: l.split()[:2] in (["DONE", str(pid)], ["FAULT", str(pid)]), timeout)
    phases = [l.split()[2] for l in lines if l.startswith(f"PHASE {pid} ")]
    return (lines[-1].split()[0] if lines else "TIMEOUT", lines[-1] if lines else None, phases, (time.monotonic() - t0) * SPEED)


# ------------------------------------------------------------------ A. sweep
v = Vesp("sweep", SPEED)
s, r = setup(v)
check("A arm", arm(r) == "OK ARMED")
pid = 0
PH = ["aim", "capture", "settle", "rotate", "push", "retract", "return"]
mism, done_n, rej_n, time_err = [], 0, 0, []
radii = [21.99, 22.0, 22.01, 26, 30, 34, 37.99, 38.0, 38.01]
phis = [9.99, 10.0, 10.01, 22.5, 45, 89.9, 90, 90.1, 135, 157.5, 169.99, 170.0, 170.01, -5, 185]
for rad in radii:
    for phi in phis:
        for b in ((1, 2, 3, 4) if rad in (22.01, 30, 37.99) and phi in (10.01, 90, 169.99) else ((pid % 4) + 1,)):
            pid += 1
            x, y = rad * math.cos(math.radians(phi)), rad * math.sin(math.radians(phi))
            # what the firmware actually receives is the 2-dp rounded value
            xr, yr = round(x, 2), round(y, 2)
            host = sh.check_reach(xr, yr)
            kind, last, phases, sim_s = run_pick(r, pid, x, y, b)
            fw_ok = kind == "DONE"
            if host is None:
                plan = sh.plan_pick(xr, yr, b)
                if not fw_ok or phases != PH:
                    mism.append((rad, phi, b, "host ok, fw:", last))
                else:
                    done_n += 1
                    time_err.append(sim_s - plan.total_s)
                st = r.status()
                if st.get("at_load") != "1" or st.get("state") != "ARMED":
                    mism.append((rad, phi, b, "not back at LOAD/ARMED", st))
            else:
                rej_n += 1
                reason = last.split()[-1] if last else None
                if fw_ok or reason != host:
                    mism.append((rad, phi, b, f"host {host}, fw:", last))
check("A host/firmware reach agree", not mism, mism[:8])
print(f"A: {done_n} picks DONE, {rej_n} rejected as host predicted, mismatches={len(mism)}")
if time_err:
    print(f"A: firmware time - host plan time: min {min(time_err):+.2f}s max {max(time_err):+.2f}s (sim seconds; includes serial latency x{SPEED})")
    check("A timing matches plan", max(abs(e) for e in time_err) < 1.0, (min(time_err), max(time_err)))
rc = v.stop()
check("A no safety violations", rc == 0 and not v.violations(), v.violations()[:3])

# ------------------------------------------------ B. malformed / edge input
v = Vesp("edge", SPEED)
s, r = setup(v)
arm(r)
cases = [
    ("PICK 1 nan 30 2", "ERR 1 bad_args"), ("PICK 2 inf 30 2", "ERR 2 bad_args"),
    ("PICK 3 0 30 5", "ERR 3 bad_bin"), ("PICK 4 0 30 0", "ERR 4 bad_bin"),
    ("PICK 5 0 30", "ERR 5 bad_args"), ("PICK 6 0 30 2 9", "ERR 6 bad_args"),
    ("PICK 0 0 30 2", "ERR 0 bad_args"), ("PICK 65536 0 30 2", "ERR 0 bad_args"),
    ("PICK -1 0 30 2", "ERR 0 bad_args"), ("PICK abc 0 30 2", "ERR 0 bad_args"),
    ("PICK 8 1e1 3e1 2.0", "ERR 8 bad_args"),
    ("PICK 9 0 1e400 2", "ERR 9 bad_args"), ("PICK 10 0 -30 2", "ERR 10 outside_half_plane"),
    ("PICK 11 0 0 2", None), ("ping", "READY"), ("Status", "STATUS"), ("", None),
    ("X" * 200, "ERR bad_args line_too_long"), ("A B C D E F G H I J", "ERR bad_args"),
    ("SET v_aim 0", "ERR out_of_range"), ("SET v_aim 91", "ERR out_of_range"), ("SET nope 3", "ERR bad_args unknown_key"),
    ("SET r_min 30", None), ("SET r_max 25", None), ("JOG yaw 200", "ERR out_of_reach"),
    ("JOG ext 10", "ERR out_of_reach"), ("PULSE yaw 3000", None), ("CAL yaw 1450 90 1449 22.5", "ERR bad_args"),
    ("CAL zzz clear", "ERR bad_args"),
]
for body, want in cases:
    out = r.ask(body, timeout=0.8)
    last = next((l for l in reversed(out) if not l.startswith("#")), None)
    ok = (want is None) or (last is not None and last.startswith(want))
    print(f"B {body[:40]!r:44} -> {last!r}")
    if want:
        check(f"B {body[:30]}", ok, f"want {want!r} got {last!r}")
r.rx_until(lambda l: l.startswith("DONE"), 30)
out = r.ask("PICK 70 0x10 30 2"); print("B hex coordinate ->", out[-1]); r.rx_until(lambda l: l.startswith(("DONE", "ERR")), 30)
# bad checksum / no checksum / garbage bytes
out = r.ask("PING*00", checksum=False); check("B bad checksum", out and out[-1] == "ERR bad_checksum", out)
out = r.ask("PING", checksum=False); check("B no checksum accepted", out and out[-1].startswith("READY"), out)
s.ser.write(bytes(range(1, 32)) + b"\xff\xfe\x00\n"); out = r.drain(0.3); print("B garbage ->", out)
out = r.ask("PING"); check("B alive after garbage", out and out[-1].startswith("READY"), out)
s.ser.write(b"PI"); time.sleep(0.2); s.ser.write(b"NG\r\n"); out = r.drain(0.3)
check("B split line + CRLF", any(l.startswith("READY") for l in out), out)
# r_min 30 should have been refused? r_max default 38 -> r_min<r_max-2 ok; then r_max 25 < r_min -> refuse
print("B SET? after:", r.ask("SET?")[-1])
r.ask("SET r_min 22"); r.ask("SET r_max 38")
# duplicate id and busy
r.tx("PICK 100 0 30 2"); a = r.rx_until(lambda l: l.startswith(("ACK", "ERR")), 2)
out = r.ask("PICK 101 0 30 2"); check("B busy pick", out[-1] == "ERR 101 busy", out)
for c, w in (("JOG yaw 50", "ERR busy"), ("SET v_aim 30", "ERR busy"), ("CAL yaw clear", "ERR busy"), ("HOME", "ERR busy"), ("ARM", "ERR busy")):
    out = r.ask(c); check(f"B {c} while busy", out[-1] == w, out)
st = r.status(); check("B STATUS while busy", st.get("state") == "BUSY" and st.get("job") == "pick", st)
r.rx_until(lambda l: l.startswith("DONE 100"), 60)
out = r.ask("PICK 100 0 30 2"); check("B duplicate id", out[-1] == "ERR 100 duplicate_id", out)
# id wrap
for i in (65534, 65535, 1):
    kind, last, *_ = run_pick(r, i, 0, 30, 2)
    check(f"B id {i}", kind == "DONE", last)
st = r.status(); check("B last_id after wrap", st.get("last_id") == "1", st)
# host id generator after wrap from last_id=65535
s2 = sh.Sorter(s.ser, echo=lambda *_: None); s2.next_id = None
rc = v.stop(); check("B no safety violations", rc == 0 and not v.violations(), v.violations()[:3])

# --------------------------------------------- C. STOP / DISARM in every phase
v = Vesp("stop", SPEED)
s, r = setup(v)
arm(r)
pid = 200
for ph in PH:
    for target, b in (((-25, 25), 1), ((25, 25), 4)):  # long rotations both ways
        pid += 1
        r.tx(f"PICK {pid} {target[0]} {target[1]} {b}")
        r.rx_until(lambda l: l == f"PHASE {pid} {ph}", 40)
        time.sleep(0.02)
        r.tx("STOP"); out = r.rx_until(lambda l: l.startswith("OK"), 2)
        joined = " | ".join(out)
        check(f"C STOP in {ph}", f"FAULT {pid} stopped" in joined and out[-1] in ("OK HALTED",) or "OK HALTED" in joined, joined)
        st = r.status(); check(f"C halted after {ph}", st["state"] == "HALTED", st)
        out = r.ask(f"PICK {pid+500} 0 30 2"); check("C pick refused when halted", out[-1] == f"ERR {pid+500} halted", out)
        out = r.ask("JOG yaw 80"); check("C jog refused when halted", out[-1] == "ERR halted", out)
        # recovery: ARM from HALTED homes slowly (ext first, then yaw)
        r.tx("ARM"); out = r.rx_until(lambda l: l.startswith(("OK ARMED", "ERR", "FAULT")), 60)
        check(f"C ARM-from-HALTED after {ph}", out and out[-1] == "OK ARMED", out)
        st = r.status(); check(f"C at LOAD after recovery {ph}", st["at_load"] == "1" and st["state"] == "ARMED", st)
# DISARM mid-push, then re-ARM (hand-placed at LOAD assumption)
pid += 1
r.tx(f"PICK {pid} 0 30 2"); r.rx_until(lambda l: l == f"PHASE {pid} push", 40)
r.tx("DISARM"); out = r.rx_until(lambda l: l.startswith("OK"), 2); check("C DISARM mid push", f"FAULT {pid} disarmed" in " ".join(out) and out[-1] == "OK DISARMED", out)
st = r.status(); check("C disarmed", st["state"] == "DISARMED", st)  # yaw_us/ext_us show the LAST pulse, not live output
# STOP during ARM stagger -> fully disarmed
r.tx("ARM"); time.sleep(0.003); out = r.ask("STOP"); print("C STOP during arm stagger ->", out)
check("C STOP during arming", out[-1] in ("OK DISARMED", "OK HALTED"), out)
r.drain(0.3)
rc = v.stop(); check("C no safety violations", rc == 0 and not v.violations(), v.violations()[:3])

# ------------------------------------------ D. speed / accel / geometry SET extremes
v = Vesp("set", SPEED)
s, r = setup(v)
for key in ("v_aim", "v_capture", "v_rotate", "v_push", "v_retract", "v_return", "v_home", "v_jog"):
    r.ask(f"SET {key} 90")
for key in ("a_aim", "a_capture", "a_rotate", "a_push", "a_retract", "a_return", "a_home", "a_jog"):
    r.ask(f"SET {key} 360")
r.ask("SET settle_ms 0")
arm(r)
for gr in (15, 30):
    r.ask(f"SET grab_offset {gr}")
    geo = dict(sh.DEFAULTS, grab_offset=gr)
    for rad in (22, 30, 38):
        for phi in (10, 90, 170):
            pid += 1
            x, y = round(rad * math.cos(math.radians(phi)), 2), round(rad * math.sin(math.radians(phi)), 2)
            host = sh.check_reach(x, y, geo)
            kind, last, phases, _ = run_pick(r, pid, x, y, 1 + pid % 4)
            print(f"D grab {gr} r {rad} phi {phi}: host={host or 'ok'} fw={last}")
            check(f"D grab {gr} r {rad} phi {phi}", (kind == "DONE") == (host is None), (host, last))
# narrowed limits and SET? -> host geometry equivalence
for c in ("SET r_min 25", "SET r_max 35", "SET yaw_min 20", "SET yaw_max 160", "SET grab_offset 22"):
    r.ask(c)
vals = dict(t.split("=") for t in r.ask("SET?")[-1].split()[1:])
geo = {k: float(vals[k]) for k in sh.DEFAULTS}
mism = []
for rad in (24.99, 25.01, 34.99, 35.01):
    for phi in (19.99, 20.01, 90, 159.99, 160.01):
        pid += 1
        x, y = round(rad * math.cos(math.radians(phi)), 2), round(rad * math.sin(math.radians(phi)), 2)
        host = sh.check_reach(x, y, geo)
        kind, last, *_ = run_pick(r, pid, x, y, 2)
        if (kind == "DONE") != (host is None):
            mism.append((rad, phi, host, last))
check("D narrowed limits agree", not mism, mism)
out = r.ask("SET yaw_min 25"); check("D yaw_min cannot exclude bin 1", out[-1].startswith("ERR out_of_range"), out)
rc = v.stop(); check("D no safety violations (incl. 90 deg/s)", rc == 0 and not v.violations(), v.violations()[:3])

# ------------------------------------------- E. reboot behaviour
v = Vesp("reboot", SPEED)
s, r = setup(v)
arm(r)
run_pick(r, 7, 0, 30, 2)
s.ser.close(); v.reboot(); s, r = setup(v, cal=False)
st = r.status()
check("E boots DISARMED", st["state"] == "DISARMED", st)
check("E calibration persisted in NVS", st["cal_yaw"] == "saved" and st["cal_ext"] == "saved", st)
print("E after reboot last_id =", st["last_id"], "(RAM only; host restarts ids from last_id+1)")
out = r.ask("CAL yaw clear"); st = r.status(); check("E CAL clear", st["cal_yaw"] == "default", st)
arm(r); out = r.ask("PICK 1 0 30 2"); check("E not_calibrated", out[-1] == "ERR 1 not_calibrated", out)
v.stop()

bad = [x for x in results if not x[1]]
print(f"\n{len(results)} checks, {len(bad)} failed")
sys.exit(1 if bad else 0)
