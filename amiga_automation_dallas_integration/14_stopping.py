#!/usr/bin/env python3
"""
14_stopping.py - how fast it gets up to speed, and how far and how long it
takes to stop.

For each speed in --speeds: step the command straight to that speed (the
Dashboard's own acceleration limit, i.e. maximum acceleration), hold it
--hold s, then command zero and measure until it is still. Then reverse
slowly back to the start line for the next speed.

    python3 14_stopping.py                        300, 500, 800 mm/s
    python3 14_stopping.py --speeds 300,500,800,1200
    python3 14_stopping.py --watchdog --speeds 500

--watchdog: instead of commanding zero, STOP SENDING (what happens if the
Pi crashes). CS: state reverts after ~550 ms, wheels stop ~900 ms after the
last frame. After a watchdog stop the Dashboard will not go back to auto by
itself - the script asks you to re-arm the tab.

Per speed it reports:
  time and distance to reach 90% of the speed
  stop time   (zero command -> wheels read still)
  stop distance from RTK, and from integrating the wheel speed

Needs: ~2 m + 1.5 x the top speed in m/s, times --hold, straight ahead
(~6 m for 800 mm/s), 1 m either side.
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dallas_common import (Amiga, Gps, Results, RunLog, banner, confirm,  # noqa: E402
                           run_test, say, settle, tick)


def stop_phase(amiga, gps, log, start, watchdog):
    """Zero (or silence) now; measure until still. No auto check here: in
    watchdog mode the state is expected to drop."""
    t0 = time.monotonic()
    st0 = gps.read()
    if watchdog:
        amiga.streaming = False
    else:
        amiga.set(0, 0)
    wheel_dist = 0.0
    last_t = t0
    t_still = still_since = None
    t_state = None
    while time.monotonic() - t0 < 8.0:
        time.sleep(0.02)
        now = time.monotonic()
        snap = amiga.snapshot()
        wheel_dist += snap["meas_v"] / 1000.0 * (now - last_t)
        last_t = now
        log.row("stop", snap, gps.read())
        if watchdog and t_state is None and snap["state"] != 5:
            t_state = now - t0
        if abs(snap["meas_v"]) <= 5:
            still_since = still_since or now
            if now - still_since > 0.3:
                t_still = still_since - t0
                break
        else:
            still_since = None
    time.sleep(0.5)
    x1, y1, _ = gps.average(1.5)
    # axis from the actual track, so a wrong heading offset cannot skew it
    dx, dy = x1 - start[0], y1 - start[1]
    n = math.hypot(dx, dy) or 1.0
    axis = (dx / n, dy / n)
    along0 = (st0["x"] - start[0]) * axis[0] + (st0["y"] - start[1]) * axis[1]
    along1 = (x1 - start[0]) * axis[0] + (y1 - start[1]) * axis[1]
    return {"stop_time_s": None if t_still is None else round(t_still, 2),
            "stop_dist_gps_m": round(along1 - along0, 3),
            "stop_dist_wheel_m": round(wheel_dist, 3),
            "state_revert_s": None if t_state is None else round(t_state, 2),
            "_axis": axis}


def back_to_start(amiga, gps, log, start, axis, speed=300):
    amiga.set(-speed, 0)
    t_end = time.monotonic() + 60
    while time.monotonic() < t_end:
        st, _ = tick(amiga, gps, log, "return")
        along = (st["x"] - start[0]) * axis[0] + (st["y"] - start[1]) * axis[1]
        if along <= 0.2:
            break
    settle(amiga, gps, log)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--speeds", default="300,500,800")
    p.add_argument("--hold", type=float, default=1.5)
    p.add_argument("--watchdog", action="store_true")
    p.add_argument("--no-return", action="store_true",
                   help="don't reverse back between speeds (needs a long strip)")
    a = p.parse_args()
    speeds = [int(s) for s in a.speeds.split(",")]
    top = max(speeds) / 1000.0
    per_run = 2 + top * (1.5 + a.hold)
    need = per_run * (len(speeds) if a.no_return else 1)

    banner("STOPPING " + ("(WATCHDOG - stops sending)" if a.watchdog else
                          "(zero command)") + f" from {a.speeds} mm/s",
           f"~{need:.0f} m straight ahead, 1 m either side. Nothing in front "
           "of the machine: this is the test that finds out how far it rolls.")
    gps = Gps()
    gps.wait_good()
    confirm()

    log = RunLog("stopping")
    rows = []
    with Amiga(max_speed=max(speeds) + 50) as amiga:
        amiga.engage()
        for v in speeds:
            settle(amiga, gps, log)
            x0, y0, _ = gps.average(1.5)
            say(f"\n{v} mm/s ...")
            amiga.set(v, 0)
            t0 = time.monotonic()
            t90 = None
            while time.monotonic() - t0 < 10:
                st, snap = tick(amiga, gps, log, f"accel{v}")
                if t90 is None and snap["meas_v"] >= 0.9 * v:
                    t90 = time.monotonic() - t0
                    a90 = math.hypot(st["x"] - x0, st["y"] - y0)
                    break
            if t90 is None:
                say(f"  never reached 90% of {v} mm/s in 10 s - Dashboard speed "
                    "limit lower than this? Skipping.")
                amiga.set(0, 0)
                amiga.wait_still()
                continue
            t_hold = time.monotonic()
            while time.monotonic() - t_hold < a.hold:
                tick(amiga, gps, log, f"hold{v}")
            r = stop_phase(amiga, gps, log, (x0, y0), a.watchdog)
            axis = r.pop("_axis")
            r.update({"speed_mm_s": v, "accel_time_s": round(t90, 2),
                      "accel_dist_m": round(a90, 3)})
            rows.append(r)
            say(f"  up to 90% in {t90:.2f} s / {a90:.2f} m;  stopped in "
                f"{r['stop_time_s']} s, {r['stop_dist_gps_m']:.3f} m by RTK, "
                f"{r['stop_dist_wheel_m']:.3f} m by wheels"
                + (f";  state reverted at {r['state_revert_s']} s"
                   if a.watchdog else ""))
            if a.watchdog:
                amiga.streaming = True
                with amiga.lock:
                    amiga.req_state = 4
                if v != speeds[-1]:
                    say("  watchdog tripped. RE-ARM AUTO ON THE DASHBOARD TAB.")
                    confirm("  re-armed? Enter to continue, q to quit: ")
                    amiga.engage(timeout=5)
            if not a.no_return and v != speeds[-1]:
                back_to_start(amiga, gps, log, (x0, y0), axis)
    log.close()

    say("\n" + "=" * 72)
    say(f"{'speed':>6} {'to 90%':>8} {'accel m':>8} {'stop s':>7} "
        f"{'stop m RTK':>11} {'stop m wheel':>13}")
    for r in rows:
        say(f"{r['speed_mm_s']:>6} {r['accel_time_s']:>8} {r['accel_dist_m']:>8} "
            f"{str(r['stop_time_s']):>7} {r['stop_dist_gps_m']:>11} "
            f"{r['stop_dist_wheel_m']:>13}")
    say("\nRTK distance lags ~0.1 s, so it reads a bit long at speed; the wheel "
        "number reads short if the wheels slip. Truth is in between.")
    say("Use the 500 mm/s stop distance as the minimum for DECEL_START_M "
        "(currently 1.2 m) and the watchdog distance as the safety standoff.")
    sec = "watchdog_stop" if a.watchdog else "stopping"
    Results().save(sec, {"runs": rows})
    return 0


if __name__ == "__main__":
    run_test(main)
