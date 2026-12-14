#!/usr/bin/env python3
"""
sim_check.py - run every motion test against a simulated Amiga, on a laptop.

No CAN, no GPS, no robot. Virtual clock, so the whole set takes seconds.
It checks the scripts run end to end and recover the numbers the simulated
machine was built with:

    heading offset 90 deg (a left-right mast), antenna 0.70 m ahead and
    0.10 m left, rolls from 35 mm/s, rotates from 160 mrad/s, 30% of a
    rolling turn becomes rotation.

    python3 sim_check.py            all tests
    python3 sim_check.py 11         one test

Results go to a temporary folder, never to ~/logs/dallas.
"""

import builtins
import importlib.util
import math
import os
import random
import sys
import tempfile
import time as _time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.environ["DALLAS_LOGS"] = tempfile.mkdtemp(prefix="dallas_sim_")
os.environ["AMIGA_PROFILE"] = os.path.join(os.environ["DALLAS_LOGS"], "profile.json")

import dallas_common as dc  # noqa: E402

TRUE = {"heading_offset": 90.0, "L": 0.70, "S": 0.10, "lin_break": 35,
        "rot_break": 160, "eff": 0.30, "accel": 800.0, "decel": 1500.0}

# ---------------------------------------------------------------- clock
CLOCK = [1000.0]
DT = 0.01


def _mono():
    return CLOCK[0]


def _sleep(s):
    n = max(1, int(round(s / DT)))
    for _ in range(n):
        CLOCK[0] += DT
        SIM.step(DT)


_time.monotonic = _mono
_time.sleep = _sleep
_time.time = lambda: CLOCK[0]


# ---------------------------------------------------------------- machine
class Machine:
    def __init__(self):
        self.cx = self.cy = 0.0
        self.h = 30.0            # true heading
        self.v = 0.0
        self.w = 0.0
        self.cmd_v = self.cmd_w = 0
        self.state = 1
        self.streaming = True
        self.last_frame = 0.0
        self.gga = 0
        self.next_gga = 0.0

    def step(self, dt):
        if self.state == 5 and not self.streaming and \
                CLOCK[0] - self.last_frame > 0.55:
            self.state = 4
        tv = self.cmd_v if self.state == 5 else 0
        tw = self.cmd_w if self.state == 5 else 0
        rate = TRUE["accel"] if abs(tv) > abs(self.v) else TRUE["decel"]
        dv = max(-rate * dt, min(rate * dt, tv - self.v))
        self.v += dv
        moving_v = self.v if abs(self.v) >= TRUE["lin_break"] or abs(tv) >= TRUE["lin_break"] else 0.0
        if abs(tv) > 100:
            rot = tw * TRUE["eff"] if abs(tw) > 60 else 0.0
        else:
            rot = tw if abs(tw) >= TRUE["rot_break"] else 0.0
        self.w = tw
        th = math.radians(self.h)
        self.cx += moving_v / 1000 * math.sin(th) * dt
        self.cy += moving_v / 1000 * math.cos(th) * dt
        self.h = (self.h - math.degrees(rot / 1000 * dt)) % 360   # left = ccw
        if CLOCK[0] >= self.next_gga:
            self.next_gga = CLOCK[0] + 0.1
            self.gga += 1

    def antenna(self):
        th = math.radians(self.h)
        L, S = TRUE["L"], TRUE["S"]
        return (self.cx + L * math.sin(th) - S * math.cos(th),
                self.cy + L * math.cos(th) + S * math.sin(th))


SIM = Machine()


class SimAmiga(dc.Amiga):
    def open(self):
        self.hb_dash = 0x05
        self.tpdo_dlc = 8
        return self

    def close(self):
        self.stop_and_release()

    def set(self, v=0, w=0):
        super().set(v, w)
        SIM.cmd_v, SIM.cmd_w = self.cmd_v, self.cmd_w

    def snapshot(self):
        SIM.streaming = self.streaming
        if self.streaming:
            SIM.last_frame = CLOCK[0]
            if self.req_state == 5 and SIM.state in (1, 4) and getattr(self, "_armed", True):
                SIM.state = 5
            if self.req_state == 4 and SIM.state == 5:
                SIM.state = 4
        self.state = SIM.state
        self.meas_v = int(SIM.v)
        self.meas_w = int(SIM.w)
        return super().snapshot() | {"state": SIM.state}

    def engage(self, timeout=3.0):
        self.req_state = 5
        self.snapshot()
        if SIM.state != 5:
            raise dc.NotEngaged("sim would not engage")

    def check_active(self):
        self.snapshot()
        super().check_active()

    def wait_still(self, timeout=6.0, tol=5, hold_s=0.4):
        t_end = CLOCK[0] + timeout
        while CLOCK[0] < t_end:
            self.snapshot()
            if abs(SIM.v) < tol:
                _sleep(hold_s)
                return True
            _sleep(0.02)
        return False

    def stop_and_release(self):
        self.set(0, 0)
        self.wait_still()
        self.req_state = 4
        self.snapshot()


class SimGps(dc.Gps):
    def read(self):
        ax, ay = SIM.antenna()
        n = random.gauss
        lat0, lon0 = 32.9, -96.8
        lat = lat0 + math.degrees((ay + n(0, 0.004)) / dc.EARTH_R)
        lon = lon0 + math.degrees((ax + n(0, 0.004)) / (dc.EARTH_R * math.cos(math.radians(lat0))))
        raw = (SIM.h - TRUE["heading_offset"] + n(0, 0.15)) % 360
        st = {"t_wall": CLOCK[0], "lat": lat, "lon": lon, "fix_q": "4",
              "nsat": "28", "corr_age_s": "1.0", "heading_deg": raw,
              "baseline_m": 1.346, "gga_n": SIM.gga, "age": 0.0,
              "fix": "rtk_fixed", "raw_heading": raw, "corr_age": 1.0}
        st["heading"] = (raw + self.heading_offset) % 360
        if self.origin is None:
            self.origin = (lat, lon)
        st["x"], st["y"] = self.to_xy(lat, lon)
        _sleep(0.0)
        return st


dc.Amiga = SimAmiga
dc.Gps = SimGps
builtins.input = lambda *a: ""

TESTS = [("10", "10_heading_offset.py", []), ("11", "11_breakaway.py", []),
         ("12", "12_rotation_centre.py", []), ("13", "13_rolling_turn.py", []),
         ("14", "14_stopping.py", []), ("14w", "14_stopping.py", ["--watchdog", "--speeds", "500"]),
         ("15", "15_arc_radius.py", []), ("16", "16_write_profile.py", [])]


def run(tag, fname, args):
    print(f"\n######## {fname} {' '.join(args)}")
    spec = importlib.util.spec_from_file_location("t" + tag, os.path.join(HERE, fname))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    sys.argv = [fname] + args
    try:
        rc = mod.main()
    except SystemExit as e:
        rc = e.code
    return rc


def main():
    want = sys.argv[1] if len(sys.argv) > 1 else None
    bad = []
    for tag, f, args in TESTS:
        if want and not tag.startswith(want):
            continue
        rc = run(tag, f, args)
        if rc not in (0, None):
            bad.append((f, rc))
    r = dc.Results().data
    print("\n" + "=" * 60 + "\nsimulated truth vs measured")
    print(f"  heading offset  {TRUE['heading_offset']:>6}  "
          f"{r.get('heading', {}).get('heading_offset_deg')}")
    print(f"  antenna ahead   {TRUE['L']:>6}  {r.get('centre', {}).get('ANTENNA_OFFSET_M')}")
    print(f"  antenna left    {TRUE['S']:>6}  {r.get('centre', {}).get('ANTENNA_LATERAL_M')}")
    print(f"  rolls from      {TRUE['lin_break']:>6}  "
          f"{r.get('breakaway', {}).get('linear_breakaway_mm_s')}")
    print(f"  rotates from    {TRUE['rot_break']:>6}  "
          f"{r.get('breakaway', {}).get('spin_breakaway_mrad_s')}")
    print(f"  yaw efficiency  {TRUE['eff']:>6}  {r.get('rolling', {}).get('ARC_YAW_EFFICIENCY')}")
    print(f"\nlogs: {os.environ['DALLAS_LOGS']}")
    for f, rc in bad:
        print(f"FAILED {f}: exit {rc}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
