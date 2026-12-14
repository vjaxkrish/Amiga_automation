#!/usr/bin/env python3
"""
13_rolling_turn.py - the smallest turn command that works while rolling,
and how much of a commanded turn actually becomes rotation.

On turf a skid-steer scrubs: at College Station only ~10-25% of a turn
commanded while rolling became rotation, and small commands did nothing.
The headland curves need both numbers.

At --speed (default 300 mm/s), for each rate in --rates: 1 s straight,
--secs (2 s) turning, 1 s straight. Alternates left/right so the track
stays roughly straight overall.

  ANGULAR_MIN_ROLLING_MRAD_S   smallest rate that turned it > 3 deg
  ARC_YAW_EFFICIENCY           median (rotation achieved / commanded)
                               for the rates that worked

    python3 13_rolling_turn.py
    python3 13_rolling_turn.py --rates 40,80,120,160,220,300 --speed 300

Needs: about 1.2 m of travel per rate (~9 m with the defaults) and 2 m
either side. On the plot surface, but off the plots.
"""

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dallas_common import (Amiga, Gps, Results, RunLog, banner, ceil_to,  # noqa: E402
                           confirm, hold, median, run_test, say, settle,
                           wrap180)

TURNED_DEG = 3.0


def heading_change(samples):
    turned, last = 0.0, None
    for st, _ in samples:
        if last is not None:
            turned += wrap180(st["heading"] - last)
        last = st["heading"]
    return turned


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--speed", type=int, default=300)
    p.add_argument("--rates", default="40,80,120,160,220,300,400")
    p.add_argument("--secs", type=float, default=2.0)
    a = p.parse_args()
    rates = [int(r) for r in a.rates.split(",")]
    dist = len(rates) * (2 + a.secs) * a.speed / 1000.0

    banner(f"ROLLING TURN at {a.speed} mm/s",
           f"~{dist:.0f} m straight ahead, 2 m either side, plot surface")
    gps = Gps()
    gps.wait_good()
    confirm()

    log = RunLog("rolling")
    rows = []
    with Amiga(max_speed=a.speed, max_angular=max(rates)) as amiga:
        amiga.engage()
        settle(amiga, gps, log)
        for i, w in enumerate(rates):
            sign = +1 if i % 2 == 0 else -1
            hold(amiga, gps, log, f"straight{w}", 1.0, a.speed, 0)
            turn = hold(amiga, gps, log, f"turn{w}", a.secs, a.speed, sign * w)
            after = hold(amiga, gps, log, f"after{w}", 1.0, a.speed, 0)
            got = heading_change(turn + after[:10])
            cmd_deg = math.degrees(w / 1000.0 * a.secs)
            eff = abs(got) / cmd_deg if cmd_deg else 0
            wheel = median([abs(s[1]["meas_w"]) for s in turn[10:]]) or 0
            # left (+ command) DECREASES heading: heading is clockwise from north
            ok = abs(got) > TURNED_DEG and got * sign < 0
            rows.append({"cmd_mrad_s": w, "dir": "left" if sign > 0 else "right",
                         "turned_deg": round(got, 1),
                         "commanded_deg": round(cmd_deg, 1),
                         "efficiency": round(eff, 3), "wheel_mrad_s": wheel,
                         "works": ok})
            say(f"  {w:4d} mrad/s {'L' if sign > 0 else 'R'}  turned {got:+6.1f} of "
                f"{cmd_deg:5.1f} deg  ({eff * 100:4.0f}%)  wheels {wheel:4.0f} mrad/s"
                f"   {'ok' if ok else '-'}")
        settle(amiga, gps, log)
    log.close()

    working = [r for r in rows if r["works"]]
    out = {"speed_mm_s": a.speed, "steps": rows}
    say("\n" + "=" * 60)
    if not working:
        say("no rate turned it while rolling. Raise --rates.")
    else:
        floor = min(r["cmd_mrad_s"] for r in working)
        eff = median([r["efficiency"] for r in working])
        out["ANGULAR_MIN_ROLLING_MRAD_S"] = ceil_to(floor, 10)
        out["ARC_YAW_EFFICIENCY"] = round(max(0.05, min(1.0, eff)), 2)
        say(f"ANGULAR_MIN_ROLLING_MRAD_S = {out['ANGULAR_MIN_ROLLING_MRAD_S']}   (CS 220)")
        say(f"ARC_YAW_EFFICIENCY         = {out['ARC_YAW_EFFICIENCY']}   (CS ~0.10-0.25)")
        if any(r["wheel_mrad_s"] < 0.5 * r["cmd_mrad_s"] for r in working):
            say("note: wheels read well below the command on some rates - the "
                "Dashboard may be limiting angular rate; check its GUI limits.")
    Results().save("rolling", out)
    return 0


if __name__ == "__main__":
    run_test(main)
