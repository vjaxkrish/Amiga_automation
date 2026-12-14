#!/usr/bin/env python3
"""
12_rotation_centre.py - where the machine turns about, and where the GPS
antenna sits relative to that point.

Turning in place swings the antenna round a circle whose centre is the
machine's centre of rotation. Fitting that circle gives:

  ANTENNA_OFFSET_M    antenna distance AHEAD of the rotation centre
  ANTENNA_LATERAL_M   antenna distance LEFT of it (0 for a centred
                      front-back mast; not 0 for a left-right mast)
  walk                how far the centre itself moves while pivoting
                      (CS on turf: ~0.28 m backward per radian)

All control runs on the rotation centre, so a wrong offset puts every plot
stop off by up to twice this number after a turn. CS was 0.80 m ahead.

Turns ~300 deg left, then ~300 deg right, at --rate (default: the
TURN_IN_PLACE rate 11_breakaway.py found, else 350 mrad/s). Run 10_ first:
the forward/sideways split needs the true heading.

    python3 12_rotation_centre.py
    python3 12_rotation_centre.py --repeat 3        average three runs

Needs: a 3 m circle. Pivots scuff turf - gravel or spare headland.
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dallas_common import (Amiga, Gps, Results, RunLog, banner, confirm,  # noqa: E402
                           fit_circle, median, run_test, say, settle, tick,
                           wrap180)


def spin(amiga, gps, log, rate, degrees, phase):
    """Turn in place `degrees` (sign = direction, + = left) and return the
    antenna samples (x, y, true heading) after the first 20 deg."""
    amiga.set(0, rate if degrees > 0 else -rate)
    turned, last_h = 0.0, None
    samples = []
    t_end = time.monotonic() + 90
    stall_t, stall_ref = time.monotonic(), 0.0
    while time.monotonic() < t_end:
        st, _ = tick(amiga, gps, log, phase)
        h = st["heading"]
        if last_h is not None:
            turned += wrap180(h - last_h)
        last_h = h
        if abs(turned) > 20:
            samples.append((st["x"], st["y"], h))
        if abs(turned) >= abs(degrees):
            break
        if abs(turned - stall_ref) > 5:
            stall_t, stall_ref = time.monotonic(), turned
        elif time.monotonic() - stall_t > 8:
            say(f"  stalled at {turned:.0f} deg - rate too low for this surface?")
            break
    amiga.set(0, 0)
    return samples, turned


def analyse(samples, label):
    if len(samples) < 20:
        say(f"  {label}: too few samples ({len(samples)})")
        return None
    fit = fit_circle([s[0] for s in samples], [s[1] for s in samples])
    if fit is None:
        return None
    cx, cy, r, rms = fit
    fwd, left = [], []
    for x, y, h in samples:
        dx, dy = x - cx, y - cy
        th = math.radians(h)
        fwd.append(dx * math.sin(th) + dy * math.cos(th))
        left.append(-dx * math.cos(th) + dy * math.sin(th))
    f, l = median(fwd), median(left)
    say(f"  {label:<6} radius {r:.3f} m  fit rms {rms * 100:.1f} cm  ->  "
        f"antenna {f:+.3f} m ahead, {l:+.3f} m left")
    return {"cx": cx, "cy": cy, "r": r, "rms": rms, "fwd": f, "left": l}


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--rate", type=int, default=None)
    p.add_argument("--deg", type=float, default=300.0)
    p.add_argument("--repeat", type=int, default=1)
    a = p.parse_args()

    res = Results()
    if res.get("heading", "heading_offset_deg") is None:
        say("WARNING: no heading offset measured yet (10_heading_offset.py). "
            "Using 180. The ahead/left split will be wrong if that is wrong.")
    rate = a.rate or res.get("breakaway", "TURN_IN_PLACE_MRAD_S", 350)

    banner(f"ROTATION CENTRE - {a.deg:.0f} deg left then right at {rate} mrad/s",
           "a 3 m circle. Pivots scuff turf.")
    gps = Gps()
    gps.wait_good()
    confirm()

    log = RunLog("centre")
    fits, walks = [], []
    with Amiga(max_speed=100, max_angular=max(rate, 300)) as amiga:
        amiga.engage()
        for k in range(a.repeat):
            say(f"\nrun {k + 1}/{a.repeat}")
            settle(amiga, gps, log)
            sl, tl = spin(amiga, gps, log, rate, +a.deg, "left")
            settle(amiga, gps, log)
            sr, tr = spin(amiga, gps, log, rate, -a.deg, "right")
            settle(amiga, gps, log)
            fl = analyse(sl, "left")
            fr = analyse(sr, "right")
            for f in (fl, fr):
                if f:
                    fits.append(f)
            if fl and fr:
                d = math.hypot(fl["cx"] - fr["cx"], fl["cy"] - fr["cy"])
                rad = math.radians(abs(tl) + abs(tr)) / 2
                walks.append(d)
                say(f"  centre moved {d * 100:.0f} cm between the two spins "
                    f"(~{d / max(rad, 1e-3) * 100:.0f} cm per radian)")
    log.close()

    if not fits:
        say("no usable fit. Check the run log; was RTK fixed throughout?")
        return 1
    fwd = median([f["fwd"] for f in fits])
    left = median([f["left"] for f in fits])
    spread = max(f["fwd"] for f in fits) - min(f["fwd"] for f in fits)
    say("\n" + "=" * 60)
    say(f"ANTENNA_OFFSET_M  = {fwd:.3f}   (ahead of the rotation centre; CS 0.80)")
    say(f"ANTENNA_LATERAL_M = {left:+.3f}  (left of it; ~0 for a centred mast)")
    say(f"spread between fits {spread * 100:.1f} cm" +
        ("  - over 5 cm, run --repeat 3" if spread > 0.05 else ""))
    if fwd < 0:
        say("NEGATIVE: the antenna is behind the centre, or the heading offset is "
            "180 deg out. Re-check 10_heading_offset.py before trusting this.")
    Results().save("centre", {"ANTENNA_OFFSET_M": round(fwd, 3),
                              "ANTENNA_LATERAL_M": round(left, 3),
                              "fits": [{k: round(v, 4) for k, v in f.items()}
                                       for f in fits],
                              "walk_m": [round(w, 3) for w in walks],
                              "rate_mrad_s": rate})
    return 0


if __name__ == "__main__":
    run_test(main)
