#!/usr/bin/env python3
"""
04_engage_check.py - can the Pi take control of the Dallas Amiga?

No GPS needed. Steps:
  1. waits for the Dashboard heartbeat (OPERATIONAL) and an 8-byte 0x18E
  2. requests AUTO_ACTIVE at zero speed and holds it --hold seconds (10)
  3. --nudge: 50 mm/s forward for 1 s, checks 0x18E reads it back as
     forward-positive, then 300 mrad/s for 1 s and checks left-positive
  4. back to AUTO_READY

    python3 04_engage_check.py               zero speed only
    python3 04_engage_check.py --nudge       plus a 5 cm creep and a small left turn

Before running: Amiga powered, state 1 MANUAL_READY (don't touch the
pendant after boot), AUTO ARMED ON THE DASHBOARD TAB.
--nudge moves the machine a few cm: wheels on the ground, clear around it.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dallas_common import STATE_NAMES, Amiga, confirm, median, run_test, say  # noqa: E402


def watch(amiga, secs):
    vs, ws = [], []
    t_end = time.monotonic() + secs
    while time.monotonic() < t_end:
        amiga.check_active()
        s = amiga.snapshot()
        vs.append(s["meas_v"])
        ws.append(s["meas_w"])
        time.sleep(0.05)
    return vs, ws


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--hold", type=float, default=10.0)
    p.add_argument("--nudge", action="store_true")
    a = p.parse_args()

    say("Amiga on, untouched since boot, auto ARMED on the Dashboard tab.")
    if a.nudge:
        say("--nudge will creep ~5 cm forward and turn a few degrees left.")
    confirm()
    fails = []
    with Amiga(max_speed=60, max_angular=320) as amiga:
        amiga.wait_operational()
        s = amiga.snapshot()
        say(f"Dashboard OPERATIONAL. 0x18E {amiga.tpdo_dlc} bytes, state "
            f"{s['state']} {STATE_NAMES.get(s['state'], '?')}, SoC {s['soc']}%")
        t0 = time.monotonic()
        amiga.engage()
        say(f"AUTO_ACTIVE in {time.monotonic() - t0:.2f} s. Holding zero for {a.hold:.0f} s ...")
        vs, _ = watch(amiga, a.hold)
        if max(abs(v) for v in vs) > 10:
            fails.append("wheels read speed while commanded zero")
        say("  held, no drop-outs.")
        if a.nudge:
            amiga.set(50, 0)
            vs, _ = watch(amiga, 1.2)
            amiga.set(0, 0)
            amiga.wait_still()
            mv = median(vs[8:]) or 0
            say(f"  commanded +50 mm/s, wheels read {mv:+.0f} mm/s")
            if mv < 25:
                fails.append(f"forward command read back as {mv:+.0f} mm/s "
                             "(expected about +50) - sign or units differ")
            amiga.set(0, 300)
            _, ws = watch(amiga, 1.0)
            amiga.set(0, 0)
            amiga.wait_still()
            mw = median(ws[6:]) or 0
            say(f"  commanded +300 mrad/s (left), wheels read {mw:+.0f} mrad/s"
                " - and did it turn LEFT? (look at it)")
            if mw < 100:
                fails.append(f"left turn read back as {mw:+.0f} mrad/s")
    say("\nback to AUTO_READY, stopped streaming.")
    for f in fails:
        say(f"FAIL  {f}")
    if not fails:
        say("PASS  the Pi controls this Amiga.")
    return 1 if fails else 0


if __name__ == "__main__":
    run_test(main)
