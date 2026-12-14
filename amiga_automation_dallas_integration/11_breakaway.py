#!/usr/bin/env python3
"""
11_breakaway.py - the slowest commands that actually move this machine.

The Dallas Amiga is much heavier than the College Station one, so it may
need more to start rolling and more to start turning. A command below the
breakaway is not a gentle move, it is no move, and the controller has to
know that.

    python3 11_breakaway.py              both tests
    python3 11_breakaway.py linear       forward only: slowest speed that rolls
    python3 11_breakaway.py spin         in place only: slowest turn rate that rotates

linear  steps up --speeds (default 10..80 mm/s), 3 s each, stopping after
        two speeds in a row move it. "Moved" = RTK position changed > 3 cm.
        Needs ~1.5 m clear ahead.
spin    steps up --rates (default 100..400 mrad/s), 2.5 s left then 2.5 s
        right at each, until both directions rotate > 2 deg. Pivots scuff
        turf: do it on gravel, a path, or headland you don't care about.
        Needs a 2.5 m circle.

College Station, on turf: rolls from ~40 mm/s, rotates from ~150-200 mrad/s.
Run on the SAME SURFACE the plots are on - wheels on grass behave differently
from wheels on concrete, and stands are useless for this.
"""

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dallas_common import (Amiga, Gps, Results, RunLog, banner, ceil_to,  # noqa: E402
                           confirm, hold, run_test, say, settle, wrap180)

MOVE_M = 0.03
TURN_DEG = 2.0


def linear(amiga, gps, log, speeds, secs):
    say("\n-- linear breakaway --")
    rows, first, streak = [], None, 0
    for v in speeds:
        settle(amiga, gps, log, "settle", 0.8)
        x0, y0, _ = gps.average(1.0)
        samples = hold(amiga, gps, log, f"lin{v}", secs, v, 0)
        amiga.set(0, 0)
        amiga.wait_still()
        x1, y1, _ = gps.average(1.0)
        d = math.hypot(x1 - x0, y1 - y0)
        wheel = sum(s[1]["meas_v"] for s in samples) / max(len(samples), 1)
        moved = d > MOVE_M
        rows.append({"cmd_mm_s": v, "moved_cm": round(d * 100, 1),
                     "wheel_mm_s": round(wheel), "moved": moved})
        say(f"  {v:4d} mm/s  moved {d * 100:5.1f} cm  wheels read {wheel:5.0f} mm/s"
            f"   {'MOVES' if moved else '-'}")
        if moved:
            first = first if first is not None else v
            streak += 1
            if streak >= 2:
                break
        else:
            first, streak = None, 0
    return first, rows


def spin(amiga, gps, log, rates, secs):
    say("\n-- in-place turn breakaway --")
    rows, floor = [], None
    for w in rates:
        res = {}
        for side, sign in (("left", +1), ("right", -1)):
            settle(amiga, gps, log, "settle", 0.8)
            _, _, h0 = gps.average(1.0)
            hold(amiga, gps, log, f"spin{side}{w}", secs, 0, sign * w)
            amiga.set(0, 0)
            amiga.wait_still()
            _, _, h1 = gps.average(1.0)
            res[side] = abs(wrap180(h1 - h0))
        both = res["left"] > TURN_DEG and res["right"] > TURN_DEG
        rows.append({"cmd_mrad_s": w, "left_deg": round(res["left"], 1),
                     "right_deg": round(res["right"], 1), "moved": both})
        say(f"  {w:4d} mrad/s  left {res['left']:5.1f} deg  right {res['right']:5.1f} deg"
            f"   {'ROTATES' if both else '-'}")
        if both:
            floor = w
            break
    return floor, rows


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("which", nargs="?", default="both",
                   choices=("both", "linear", "spin"))
    p.add_argument("--speeds", default="10,15,20,25,30,35,40,50,60,80")
    p.add_argument("--rates", default="100,125,150,175,200,225,250,300,350,400")
    p.add_argument("--secs", type=float, default=3.0)
    a = p.parse_args()
    speeds = [int(s) for s in a.speeds.split(",")]
    rates = [int(r) for r in a.rates.split(",")]

    banner("BREAKAWAY - slowest speed and turn rate that move it",
           "~1.5 m clear ahead (linear); a 2.5 m circle (spin). Plot surface, not stands.")
    gps = Gps()
    gps.wait_good()
    confirm()

    log = RunLog("breakaway")
    out = Results().data.get("breakaway", {})
    with Amiga(max_speed=max(speeds), max_angular=max(rates)) as amiga:
        amiga.engage()
        if a.which in ("both", "linear"):
            first, rows = linear(amiga, gps, log, speeds, a.secs)
            out["linear_steps"] = rows
            out["linear_breakaway_mm_s"] = first
            if first is None:
                say("  never moved reliably - raise --speeds")
            else:
                out["CREEP_SPEED_MM_S"] = ceil_to(first * 1.25, 5)
                say(f"  rolls from {first} mm/s -> CREEP_SPEED_MM_S = "
                    f"{out['CREEP_SPEED_MM_S']} (25% margin; CS was 40)")
        if a.which in ("both", "spin"):
            if a.which == "both":
                say("\nnext: turns IN PLACE. Move off the plots / onto gravel if needed.")
                amiga.stop_and_release()
                confirm()
                amiga.engage()
            floor, rows = spin(amiga, gps, log, rates, a.secs * 0.85)
            out["spin_steps"] = rows
            out["spin_breakaway_mrad_s"] = floor
            if floor is None:
                say("  never rotated both ways - raise --rates")
            else:
                out["ANGULAR_MIN_MRAD_S"] = ceil_to(floor, 10)
                out["TURN_SLOW_MRAD_S"] = ceil_to(floor * 1.2, 10)
                out["TURN_IN_PLACE_MRAD_S"] = max(300, ceil_to(floor * 1.6, 10))
                say(f"  rotates from {floor} mrad/s -> ANGULAR_MIN_MRAD_S "
                    f"{out['ANGULAR_MIN_MRAD_S']}, TURN_SLOW_MRAD_S "
                    f"{out['TURN_SLOW_MRAD_S']}, TURN_IN_PLACE_MRAD_S "
                    f"{out['TURN_IN_PLACE_MRAD_S']}  (CS: 220 / 260 / 350)")
    log.close()
    Results().save("breakaway", out)
    return 0


if __name__ == "__main__":
    run_test(main)
