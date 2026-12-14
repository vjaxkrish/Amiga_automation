#!/usr/bin/env python3
"""
10_heading_offset.py - how the receiver's heading relates to the machine's.

The LG580P reports the heading of the line between its two antennas. How
that relates to the way the Amiga points depends on how the mast is mounted
and wired: 180 deg on the College Station mast (antenna 1 forward), about
+-90 if the mast goes left-right on the Dallas machine.

Drives straight forward --dist metres (default 5) at --speed (300 mm/s), then
straight back. Course over ground from the RTK track is the truth; the
offset is the mean of (course - receiver heading). No steering at all.

    python3 10_heading_offset.py
    python3 10_heading_offset.py --dist 8 --speed 300

Needs: --dist + 2 m clear straight ahead, 1 m either side.
Run FIRST: every later test uses this number.
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dallas_common import (Amiga, Gps, Results, RunLog, banner, circ_mean,  # noqa: E402
                           confirm, run_test, say, settle, tick, wrap180)

PAIR_M = 0.25        # course from position pairs at least this far apart


def leg(amiga, gps, log, phase, v, start, axis, target, timeout):
    """Drive straight at v until the along-axis distance from start reaches
    target (signed). Returns samples taken after the first 0.4 m."""
    amiga.set(v, 0)
    samples = []
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        st, snap = tick(amiga, gps, log, phase)
        along = (st["x"] - start[0]) * axis[0] + (st["y"] - start[1]) * axis[1]
        samples.append((along, st["x"], st["y"], st["raw_heading"]))
        if (v > 0 and along >= target) or (v < 0 and along <= target):
            break
    amiga.set(0, 0)
    return [s for s in samples if abs(s[0] - samples[0][0]) > 0.4]


def offsets_from(samples, reverse):
    out = []
    j = 0
    for i in range(len(samples)):
        while j < len(samples) and math.hypot(samples[j][1] - samples[i][1],
                                              samples[j][2] - samples[i][2]) < PAIR_M:
            j += 1
        if j >= len(samples):
            break
        dx = samples[j][1] - samples[i][1]
        dy = samples[j][2] - samples[i][2]
        cog = math.degrees(math.atan2(dx, dy)) % 360.0
        if reverse:
            cog = (cog + 180.0) % 360.0
        raw_mid, _ = circ_mean([samples[i][3], samples[j][3]])
        if raw_mid is not None:
            out.append(wrap180(cog - raw_mid) % 360.0)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dist", type=float, default=5.0)
    p.add_argument("--speed", type=int, default=300)
    a = p.parse_args()

    banner("HEADING OFFSET - straight forward, then straight back",
           f"{a.dist + 2:.0f} m clear straight ahead, 1 m either side")
    gps = Gps(heading_offset=0.0)
    gps.wait_good()
    confirm()

    log = RunLog("heading")
    with Amiga(max_speed=a.speed) as amiga:
        amiga.engage()
        settle(amiga, gps, log, "start", 1.0)
        x0, y0, raw0 = gps.average(3.0)
        # Axis: we do not know the offset yet, so take the direction from the
        # first metre of travel.
        amiga.set(a.speed, 0)
        t_end = time.monotonic() + 10
        while time.monotonic() < t_end:
            st, _ = tick(amiga, gps, log, "find-axis")
            if math.hypot(st["x"] - x0, st["y"] - y0) > 0.8:
                break
        dx, dy = st["x"] - x0, st["y"] - y0
        n = math.hypot(dx, dy) or 1.0
        axis = (dx / n, dy / n)
        timeout = a.dist / (a.speed / 1000.0) * 2 + 5
        fwd = leg(amiga, gps, log, "forward", a.speed, (x0, y0), axis,
                  a.dist, timeout)
        settle(amiga, gps, log)
        back = leg(amiga, gps, log, "reverse", -a.speed, (x0, y0), axis,
                   0.3, timeout)
        settle(amiga, gps, log)
    log.close()

    of = offsets_from(fwd, reverse=False)
    ob = offsets_from(back, reverse=True)
    m_all, sd_all = circ_mean(of + ob)
    m_f, sd_f = circ_mean(of)
    m_b, sd_b = circ_mean(ob)
    if m_all is None:
        say("not enough movement to measure. Longer --dist?")
        return 1

    # straightness: how far the forward leg wandered off its own line
    lat = [abs(-(s[1] - x0) * axis[1] + (s[2] - y0) * axis[0]) for s in fwd]
    say("\n" + "=" * 60)
    say(f"forward  : {m_f:7.1f} deg  (sd {sd_f:.1f}, n {len(of)})")
    if m_b is not None:
        say(f"reverse  : {m_b:7.1f} deg  (sd {sd_b:.1f}, n {len(ob)})")
        say(f"fwd - rev: {wrap180(m_f - m_b):+.1f} deg   (want within ~2; more "
            "means the machine crabs or the run was too short)")
    say(f"forward leg wandered up to {max(lat) * 100:.0f} cm off its line" if lat else "")
    off = round(m_all, 1)
    say(f"\nHEADING_OFFSET_DEG = {off}   (College Station was 180.0)")
    say("true heading = receiver heading + this. Every later test uses it.")
    Results().save("heading", {"heading_offset_deg": off,
                               "sd_deg": round(sd_all, 2),
                               "fwd_deg": round(m_f, 2),
                               "rev_deg": None if m_b is None else round(m_b, 2),
                               "n": len(of) + len(ob)})
    return 0


if __name__ == "__main__":
    run_test(main)
