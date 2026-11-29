"""Launch the virtual ESP32 and talk to it with the project's own Sorter class."""
import atexit, os, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
OUT = os.environ.get("VESP_OUT", os.path.join(HERE, "out"))
sys.path.insert(0, REPO)
from host import sorter_host as sh  # noqa: E402


_live = []


@atexit.register
def _kill_all():
    # never leave a virtual board running (it would hold ports and pipes open)
    for p in _live:
        if p.poll() is None:
            p.kill()


class Vesp:
    def __init__(self, name, speed=20.0, fresh_nvs=True):
        self.tty = os.path.join(OUT, f"tty_{name}")
        self.trace = os.path.join(OUT, f"trace_{name}.csv")
        self.nvs = os.path.join(OUT, f"nvs_{name}.txt")
        self.speed = speed
        if fresh_nvs and os.path.exists(self.nvs):
            os.remove(self.nvs)
        self.start()

    def start(self):
        env = dict(os.environ, VESP_NVS=self.nvs)
        self.err = open(self.trace + ".err", "w")
        if os.path.lexists(self.tty):
            os.remove(self.tty)
        self.p = subprocess.Popen([os.path.join(OUT, "vesp"), self.tty, self.trace, str(self.speed)],
                                  env=env, stdout=subprocess.DEVNULL, stderr=self.err)
        _live.append(self.p)
        # A freshly built binary can take seconds to start the first time (macOS scans it).
        end = time.monotonic() + 15
        while not os.path.islink(self.tty):
            if self.p.poll() is not None or time.monotonic() > end:
                self.p.kill()
                raise RuntimeError(f"virtual ESP32 did not start; see {self.trace}.err")
            time.sleep(0.02)
        time.sleep(0.1)

    def reboot(self):
        """Simulate a board reset: RAM state lost, NVS kept."""
        self.stop()
        self.start()

    def stop(self):
        self.p.terminate()
        rc = self.p.wait(5)
        self.err.close()
        return rc  # 3 => safety violations were logged

    def violations(self):
        return [l for l in open(self.trace) if l.startswith("#VIOLATION")]

    def sorter(self, **kw):
        return sh.Sorter.open(self.tty, boot_wait=0.2, **kw)


class Raw:
    """Line-level access that keeps every reply (incl. '#' debug lines)."""

    def __init__(self, sorter):
        self.s = sorter

    def tx(self, body, checksum=True):
        self.s.ser.write(((sh.frame(body)) if checksum else body + "\n").encode("latin-1"))

    def rx_until(self, pred, timeout):
        end, got = time.monotonic() + timeout, []
        while time.monotonic() < end:
            raw = self.s.ser.readline()
            if not raw:
                continue
            l = raw.decode("ascii", "replace").strip()
            got.append(l)
            if pred(l):
                return got
        return got

    def ask(self, body, timeout=1.0, checksum=True):
        self.tx(body, checksum)
        return self.rx_until(lambda l: not l.startswith("#") and (l.startswith(("OK", "ERR", "READY", "STATUS", "CAL", "SET", "ACK", "FAULT"))), timeout)

    def drain(self, t=0.15):
        return self.rx_until(lambda l: False, t)

    def status(self):
        line = self.ask("STATUS")[-1]
        return dict(t.split("=", 1) for t in line.split()[1:] if "=" in t)
