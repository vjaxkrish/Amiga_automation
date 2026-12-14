"""
dallas_common.py - the shared plumbing for the Dallas test scripts.

Every numbered script in this folder imports this file and nothing from
amiga-phase0, so the folder can be copied to the Pi on its own and run.

What it does:

  Amiga       streams AmigaRpdo1 (0x20E) at 20 Hz from a background thread
              and decodes AmigaTpdo1 (0x18E) from another. Same frame layout,
              same signs, same state machine as amiga_rpdo1.py / amiga_nav.py.
  Gps         reads /dev/shm/rover_state.json, written by rtcm-forward.service.
              That service must be running: it is the only thing that opens
              the receiver and the radio.
  Results     every test saves what it measured to ~/logs/dallas/results.json,
              one section per test, so tests can be run on different days.
              18_write_profile.py turns that into ~/amiga_vehicle.json.
  Run log     every test also writes a CSV of everything it saw.

Conventions (all verified on the wire at College Station):
  positive linear  = forward, mm/s
  positive angular = turn LEFT (counter-clockwise from above), mrad/s
  heading          = degrees from north, clockwise
  true heading     = receiver heading + HEADING_OFFSET (180 on the CS mast)

ARM AUTO ON THE DASHBOARD TOUCHSCREEN TAB before any motion test.
Keep the pendant in hand. X on the pendant is the real stop. Ctrl-C here
commands zero, waits for the wheels to stop and hands back AUTO_READY.
"""

import csv
import json
import math
import os
import socket
import struct
import sys
import threading
import time
from datetime import datetime, timezone

# ============================================================================
#  Settings
# ============================================================================

CAN_IFACE = os.environ.get("AMIGA_CAN_IFACE", "can0")
STATE_PATH = "/dev/shm/rover_state.json"
LOG_DIR = os.path.expanduser(os.environ.get("DALLAS_LOGS", "~/logs/dallas"))
RESULTS_PATH = os.path.join(LOG_DIR, "results.json")

COBID_RPDO1 = 0x20E      # Pi -> Dashboard: requested state + velocity
COBID_TPDO1 = 0x18E      # Dashboard -> bus: state, measured speed, SoC
COBID_HB_DASH = 0x70E    # Dashboard NMT heartbeat, 0x05 = OPERATIONAL

RATE_HZ = 20.0           # Dashboard watchdog drops out of auto ~550 ms after the last frame
HARD_MAX_SPEED = 1500    # mm/s, absolute ceiling for any script here
HARD_MAX_ANGULAR = 1000  # mrad/s

STATE_NAMES = {0: "BOOT", 1: "MANUAL_READY", 2: "MANUAL_ACTIVE",
               3: "CC_ACTIVE", 4: "AUTO_READY", 5: "AUTO_ACTIVE",
               6: "ESTOPPED"}
FIX_NAMES = {"0": "none", "1": "standalone", "2": "dgps/sbas",
             "4": "rtk_fixed", "5": "rtk_float"}

DEFAULT_HEADING_OFFSET = 180.0   # College Station mast; re-measured by 12_
EARTH_R = 6371000.0

CAN_FRAME = struct.Struct("<IB3x8s")


def now_iso():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def say(msg=""):
    print(msg, flush=True)


# ============================================================================
#  CAN: the Amiga
# ============================================================================

class BusDead(Exception):
    pass


class NotEngaged(Exception):
    pass


class Amiga:
    """Owns the CAN socket. A TX thread streams the current command at 20 Hz;
    an RX thread keeps the latest 0x18E decode.

        with Amiga(max_speed=500) as a:
            a.engage()                 # AUTO_ACTIVE or raise
            a.set(200, 0)              # mm/s, mrad/s - held until changed
            ...
        # leaving the block: zero, wait for standstill, AUTO_READY, stop.
    """

    def __init__(self, max_speed=500, max_angular=600, iface=CAN_IFACE):
        self.iface = iface
        self.max_speed = min(int(max_speed), HARD_MAX_SPEED)
        self.max_angular = min(int(max_angular), HARD_MAX_ANGULAR)
        self.req_state = 4
        self.cmd_v = 0
        self.cmd_w = 0
        self.lock = threading.Lock()
        self.state = None
        self.meas_v = 0
        self.meas_w = 0
        self.soc = None
        self.tpdo_dlc = None
        self.last_rx = 0.0
        self.hb_dash = None
        self.bus_dead = False
        self.streaming = True        # False = go silent (watchdog test)
        self._stop = threading.Event()
        self.sock = None

    # --- lifecycle --------------------------------------------------------

    def open(self):
        try:
            s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            s.bind((self.iface,))
        except OSError as e:
            raise SystemExit(
                f"cannot open {self.iface}: {e}\n"
                f"  bring it up:  sudo ./00_can_up.sh")
        s.settimeout(0.1)
        self.sock = s
        self._rx = threading.Thread(target=self._rx_loop, daemon=True)
        self._tx = threading.Thread(target=self._tx_loop, daemon=True)
        self._rx.start()
        self._tx.start()
        return self

    def close(self):
        try:
            if not self.bus_dead:
                self.stop_and_release()
        finally:
            self._stop.set()
            time.sleep(0.15)
            if self.sock:
                self.sock.close()

    def __enter__(self):
        return self.open()

    def __exit__(self, *exc):
        self.close()
        return False

    # --- threads ----------------------------------------------------------

    def _rx_loop(self):
        while not self._stop.is_set():
            try:
                raw = self.sock.recv(16)
            except socket.timeout:
                continue
            except OSError:
                if self._stop.is_set():
                    return
                continue
            can_id, dlc, data = CAN_FRAME.unpack(raw)
            can_id &= 0x1FFFFFFF
            data = data[:dlc]
            if can_id == COBID_TPDO1 and dlc >= 5:
                st, v, w = struct.unpack_from("<Bhh", data)
                with self.lock:
                    self.state, self.meas_v, self.meas_w = st, v, w
                    self.soc = data[7] if dlc >= 8 else None
                    self.tpdo_dlc = dlc
                    self.last_rx = time.monotonic()
            elif can_id == COBID_HB_DASH and dlc >= 1:
                self.hb_dash = data[0]

    def _tx_loop(self):
        period = 1.0 / RATE_HZ
        nxt = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= nxt:
                if self.streaming:
                    with self.lock:
                        st, v, w = self.req_state, self.cmd_v, self.cmd_w
                    frame = CAN_FRAME.pack(
                        COBID_RPDO1, 8, struct.pack("<Bhh3x", st, v, w))
                    try:
                        self.sock.send(frame)
                    except OSError as e:
                        # ENOBUFS = nobody ACKing = e-stop took the bus down
                        self.bus_dead = True
                        say(f"\n!! CAN send failed ({e}). E-stop? Bus is down.")
                        return
                nxt += period
                if nxt < now:
                    nxt = now + period
            time.sleep(0.002)

    # --- commands ---------------------------------------------------------

    def set(self, v_mm_s=0, w_mrad_s=0):
        if self.bus_dead:
            raise BusDead("CAN bus is down")
        v = max(-self.max_speed, min(self.max_speed, int(round(v_mm_s))))
        w = max(-self.max_angular, min(self.max_angular, int(round(w_mrad_s))))
        with self.lock:
            self.cmd_v, self.cmd_w = v, w

    def snapshot(self):
        with self.lock:
            return {"state": self.state, "meas_v": self.meas_v,
                    "meas_w": self.meas_w, "soc": self.soc,
                    "cmd_v": self.cmd_v, "cmd_w": self.cmd_w,
                    "rx_age": time.monotonic() - self.last_rx
                    if self.last_rx else 99.0}

    def wait_operational(self, timeout=10.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if self.hb_dash == 0x05 and self.state is not None:
                return True
            time.sleep(0.05)
        raise NotEngaged(
            "no Dashboard heartbeat 0x05 / no 0x18E. Amiga on? CAN up? "
            "(./01_can_live.py shows what the bus is doing)")

    def engage(self, timeout=3.0):
        """Request AUTO_ACTIVE at zero speed. Raise unless it gets there."""
        self.wait_operational()
        if self.tpdo_dlc is not None and self.tpdo_dlc != 8:
            raise NotEngaged(f"0x18E is {self.tpdo_dlc} bytes, expected 8 - "
                             "different firmware. Stop and run 02_can_compare.py")
        if self.state == 2:
            raise NotEngaged("Dashboard is in MANUAL_ACTIVE (pendant/start "
                             "button latched it). Get it back to MANUAL_READY.")
        self.set(0, 0)
        with self.lock:
            self.req_state = 5
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if self.state == 5:
                return True
            time.sleep(0.05)
        with self.lock:
            self.req_state = 4
        raise NotEngaged(
            f"state stayed {self.state} {STATE_NAMES.get(self.state, '?')}. "
            "Arm auto on the Dashboard TAB (not the start button), then rerun.")

    def check_active(self):
        if self.bus_dead:
            raise BusDead("CAN bus is down (e-stop?)")
        if self.state != 5:
            raise NotEngaged(f"dropped out of auto: state {self.state} "
                             f"{STATE_NAMES.get(self.state, '?')}")

    def wait_still(self, timeout=6.0, tol=5, hold_s=0.4):
        """Wait until measured speed and turn rate sit near zero."""
        t_end = time.monotonic() + timeout
        still_since = None
        while time.monotonic() < t_end:
            s = self.snapshot()
            if abs(s["meas_v"]) <= tol and abs(s["meas_w"]) <= 20:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since >= hold_s:
                    return True
            else:
                still_since = None
            time.sleep(0.02)
        return False

    def stop_and_release(self):
        """Zero, wait for standstill, then AUTO_READY. Safe to call twice."""
        try:
            self.set(0, 0)
        except BusDead:
            return
        self.wait_still(timeout=4.0)
        with self.lock:
            self.req_state = 4
        time.sleep(0.5)


# ============================================================================
#  GPS: read the state file rtcm-forward publishes
# ============================================================================

class GpsError(Exception):
    pass


class Gps:
    def __init__(self, heading_offset=None):
        if heading_offset is None:
            heading_offset = Results().get("heading", "heading_offset_deg",
                                           DEFAULT_HEADING_OFFSET)
        self.heading_offset = float(heading_offset)
        self.origin = None

    def read(self):
        try:
            with open(STATE_PATH) as f:
                st = json.load(f)
        except (OSError, ValueError):
            raise GpsError(f"no {STATE_PATH}. Is rtcm-forward.service running? "
                           "systemctl status rtcm-forward")
        st["age"] = time.time() - st.get("t_wall", 0)
        st["fix"] = FIX_NAMES.get(st.get("fix_q"), st.get("fix_q"))
        raw = st.get("heading_deg")
        st["raw_heading"] = raw
        st["heading"] = None if raw is None else \
            (raw + self.heading_offset) % 360.0
        if self.origin is None and st.get("lat") is not None:
            self.origin = (st["lat"], st["lon"])
        if st.get("lat") is not None:
            st["x"], st["y"] = self.to_xy(st["lat"], st["lon"])
        else:
            st["x"] = st["y"] = None
        try:
            st["corr_age"] = float(st.get("corr_age_s") or 99)
        except ValueError:
            st["corr_age"] = 99.0
        return st

    def to_xy(self, lat, lon):
        """Local metres, east (x) and north (y) of the first fix."""
        la0, lo0 = self.origin
        k = math.cos(math.radians(la0))
        return (math.radians(lon - lo0) * EARTH_R * k,
                math.radians(lat - la0) * EARTH_R)

    def good(self, st, need_heading=True):
        if st["age"] > 0.5:
            return f"GPS data {st['age']:.1f} s old"
        if st.get("fix_q") != "4":
            return f"fix is {st['fix']}, need rtk_fixed"
        if st["corr_age"] > 5.0:
            return f"corrections {st['corr_age']:.1f} s old"
        if need_heading and st["heading"] is None:
            return "no heading (PQTMTAR) - check the mast cabling"
        return None

    def wait_good(self, timeout=60.0, need_heading=True):
        t_end = time.monotonic() + timeout
        last = None
        while time.monotonic() < t_end:
            st = self.read()
            why = self.good(st, need_heading)
            if why is None:
                return st
            if why != last:
                say(f"  waiting for GPS: {why}")
                last = why
            time.sleep(0.2)
        raise GpsError(f"GPS not good after {timeout:.0f} s: {last}")

    def average(self, seconds=3.0):
        """Mean position (x, y) and circular-mean heading over a still period."""
        xs, ys, hs = [], [], []
        seen = set()
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            st = self.read()
            if self.good(st) is None and st.get("gga_n") not in seen:
                seen.add(st.get("gga_n"))
                xs.append(st["x"])
                ys.append(st["y"])
                hs.append(st["heading"])
            time.sleep(0.05)
        if not xs:
            raise GpsError("no good GPS readings while averaging")
        h, _ = circ_mean(hs)
        return sum(xs) / len(xs), sum(ys) / len(ys), h


# ============================================================================
#  Maths
# ============================================================================

def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def circ_mean(deg_list):
    v = [d for d in deg_list if d is not None]
    if not v:
        return None, None
    s = sum(math.sin(math.radians(d)) for d in v) / len(v)
    c = sum(math.cos(math.radians(d)) for d in v) / len(v)
    R = min(1.0, math.hypot(s, c))
    sd = math.degrees(math.sqrt(-2 * math.log(R))) if R > 0 else 180.0
    return math.degrees(math.atan2(s, c)) % 360.0, sd


def fit_circle(xs, ys):
    """Least-squares (Kasa) circle fit. Returns cx, cy, r, rms residual."""
    n = len(xs)
    if n < 5:
        return None
    mx, my = sum(xs) / n, sum(ys) / n
    u = [x - mx for x in xs]
    v = [y - my for y in ys]
    suu = sum(a * a for a in u)
    svv = sum(b * b for b in v)
    suv = sum(a * b for a, b in zip(u, v))
    suuu = sum(a ** 3 for a in u)
    svvv = sum(b ** 3 for b in v)
    suvv = sum(a * b * b for a, b in zip(u, v))
    svuu = sum(b * a * a for a, b in zip(u, v))
    det = suu * svv - suv * suv
    if abs(det) < 1e-12:
        return None
    rhs1 = 0.5 * (suuu + suvv)
    rhs2 = 0.5 * (svvv + svuu)
    uc = (rhs1 * svv - rhs2 * suv) / det
    vc = (suu * rhs2 - suv * rhs1) / det
    r = math.sqrt(uc * uc + vc * vc + (suu + svv) / n)
    cx, cy = uc + mx, vc + my
    res = [math.hypot(x - cx, y - cy) - r for x, y in zip(xs, ys)]
    rms = math.sqrt(sum(e * e for e in res) / n)
    return cx, cy, r, rms


def median(v):
    v = sorted(v)
    if not v:
        return None
    m = len(v) // 2
    return v[m] if len(v) % 2 else 0.5 * (v[m - 1] + v[m])


def ceil_to(x, step):
    return int(math.ceil(x / step) * step)


# ============================================================================
#  Results and logs
# ============================================================================

class Results:
    def __init__(self, path=RESULTS_PATH):
        self.path = path
        try:
            with open(path) as f:
                self.data = json.load(f)
        except (OSError, ValueError):
            self.data = {}

    def get(self, section, key, default=None):
        return self.data.get(section, {}).get(key, default)

    def save(self, section, values):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        values = dict(values)
        values["measured"] = now_iso()
        self.data[section] = values
        tmp = self.path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(self.data, f, indent=2)
        os.replace(tmp, self.path)
        say(f"\nsaved [{section}] to {self.path}")


class RunLog:
    """CSV of every sample a test takes: ~/logs/dallas/<test>_<time>.csv"""
    FIELDS = ["t", "phase", "cmd_v", "cmd_w", "state", "meas_v", "meas_w",
              "fix", "x", "y", "heading", "raw_heading", "corr_age", "note"]

    def __init__(self, name):
        os.makedirs(LOG_DIR, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = os.path.join(LOG_DIR, f"{name}_{stamp}.csv")
        self.fh = open(self.path, "w", newline="")
        self.w = csv.DictWriter(self.fh, fieldnames=self.FIELDS,
                                extrasaction="ignore")
        self.w.writeheader()
        self.t0 = time.monotonic()

    def row(self, phase, amiga_snap=None, gps=None, note=""):
        r = {"t": round(time.monotonic() - self.t0, 3), "phase": phase,
             "note": note}
        if amiga_snap:
            r.update({k: amiga_snap.get(k) for k in
                      ("cmd_v", "cmd_w", "state", "meas_v", "meas_w")})
        if gps:
            r.update({"fix": gps.get("fix"), "x": _r(gps.get("x")),
                      "y": _r(gps.get("y")), "heading": _r(gps.get("heading")),
                      "raw_heading": _r(gps.get("raw_heading")),
                      "corr_age": gps.get("corr_age")})
        self.w.writerow(r)

    def close(self):
        self.fh.close()
        say(f"run log: {self.path}")


def _r(v, n=4):
    return None if v is None else round(v, n)


def tick(amiga, gps, log, phase, need_heading=True, period=0.05):
    """One control-loop step for a test: sleep, check auto + GPS, log.
    Any problem raises, and leaving the `with Amiga()` block stops the
    machine. Returns (gps_state, amiga_snapshot)."""
    time.sleep(period)
    amiga.check_active()
    st = gps.read()
    snap = amiga.snapshot()
    why = gps.good(st, need_heading)
    log.row(phase, snap, st, why or "")
    if why:
        raise GpsError(why)
    return st, snap


def hold(amiga, gps, log, phase, seconds, v=0, w=0):
    """Command (v, w) for a fixed time, logging. Returns the samples."""
    amiga.set(v, w)
    out = []
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        out.append(tick(amiga, gps, log, phase))
    return out


def settle(amiga, gps, log, phase="settle", seconds=1.0):
    amiga.set(0, 0)
    amiga.wait_still(timeout=6.0)
    hold(amiga, gps, log, phase, seconds)


# ============================================================================
#  Operator prompts
# ============================================================================

def banner(title, clear_ground):
    say("=" * 72)
    say(f"  {title}")
    say("=" * 72)
    say(f"  Needs: {clear_ground}")
    say("  OPEN GROUND, NOT ON PLOTS. Pendant in hand - X is the real stop.")
    say("  Ctrl-C here: zero speed, wait for standstill, AUTO_READY.")
    say("  Auto must be ARMED ON THE DASHBOARD TAB before you go on.")
    say("=" * 72)


def confirm(prompt="Clear? Enter to go, q to quit: "):
    try:
        ans = input(prompt).strip().lower()
    except EOFError:
        ans = "q"
    if ans.startswith("q"):
        say("quit.")
        sys.exit(0)


def run_test(fn):
    """Wrap a test main so every failure ends with the machine stopped and
    a one-line reason instead of a traceback."""
    try:
        sys.exit(fn() or 0)
    except KeyboardInterrupt:
        say("\nCtrl-C - stopped.")
        sys.exit(130)
    except (NotEngaged, GpsError, BusDead) as e:
        say(f"\nSTOPPED: {e}")
        sys.exit(1)
