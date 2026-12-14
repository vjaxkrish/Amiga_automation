#!/usr/bin/env python3
"""
15_arc_radius.py - the tightest headland curve this machine holds.

The headland turn between rows is one rolling curve of radius ARC_RADIUS_M
(amiga_nav HEADLAND_TURN "arc"). Too tight and the inside wheels stop and
it pivots, tearing turf and swinging the mast.

For each radius in --radii (default 3.0, 2.5, 2.0, 1.5 m), at --speed
(300 mm/s), drives ~150 deg of a curve, alternating left and right, with
the turn command scaled by ARC_YAW_EFFICIENCY from 13_rolling_turn.py.
Fits a circle to the rotation-centre track and reports what it actually
held. Open loop on purpose: the mission steers back onto the curve with
GPS, so this is the conservative number.

    python3 15_arc_radius.py
    python3 15_arc_radius.py --radii 2.5,2.0,1.75,1.5

Needs: run 10_, 12_ and 13_ first. A clear square about 2 x the largest
radius + 2 m on each side (~8 x 8 m with the defaults), plot surface, off
the plots.
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dallas_common import (Amiga, Gps, Results, RunLog, banner, confirm,  # noqa: E402
                           fit_circle, run_test, say, settle, tick, wrap180)


def centre_xy(st, L, S):
    th = math.radians(st["heading"])
    return (st["x"] - L * math.sin(th) + S * math.cos(th),
            st["y"] - L * math.cos(th) - S * math.sin(th))


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--radii", default="3.0,2.5,2.0,1.5")
    p.add_argument("--speed", type=int, default=300)
    p.add_argument("--deg", type=float, default=150.0)
    a = p.parse_args()
    radii = [float(r) for r in a.radii.split(",")]

    res = Results()
    eff = res.get("rolling", "ARC_YAW_EFFICIENCY")
    L = res.get("centre", "ANTENNA_OFFSET_M")
    S = res.get("centre", "ANTENNA_LATERAL_M", 0.0)
    if eff is None:
        say("no ARC_YAW_EFFICIENCY yet (13_rolling_turn.py) - using 1.0, "
            "the curves will come out much wider than asked.")
        eff = 1.0
    if L is None:
        say("no antenna offset yet (12_rotation_centre.py) - using 0.80.")
        L = 0.80

    side = 2 * max(radii) + 2
    banner(f"ARC RADIUS at {a.speed} mm/s, radii {a.radii} m",
           f"~{side:.0f} x {side:.0f} m clear, plot surface, off the plots")
    gps = Gps()
    gps.wait_good()
    confirm()

    log = RunLog("arc")
    rows = []
    with Amiga(max_speed=a.speed, max_angular=1000) as amiga:
        amiga.engage()
        for i, R in enumerate(radii):
            sign = +1 if i % 2 == 0 else -1
            w = min(1000, a.speed / R / eff) * sign
            settle(amiga, gps, log)
            say(f"\nR {R} m: {a.speed} mm/s, {abs(w):.0f} mrad/s "
                f"{'left' if sign > 0 else 'right'}")
            amiga.set(a.speed, w)
            turned, last = 0.0, None
            pts = []
            t_end = time.monotonic() + 3 * math.radians(a.deg) * R / (a.speed / 1000) + 10
            while time.monotonic() < t_end:
                st, _ = tick(amiga, gps, log, f"arc{R}")
                if last is not None:
                    turned += wrap180(st["heading"] - last)
                last = st["heading"]
                if abs(turned) > 20:
                    pts.append(centre_xy(st, L, S))
                if abs(turned) >= a.deg:
                    break
            amiga.set(0, 0)
            amiga.wait_still()
            fit = fit_circle([q[0] for q in pts], [q[1] for q in pts])
            if fit is None:
                say(f"  turned only {turned:.0f} deg - no fit")
                rows.append({"R_cmd": R, "turned_deg": round(turned, 1), "ok": False})
                continue
            _, _, r_got, rms = fit
            ok = abs(turned) >= a.deg * 0.95 and abs(r_got / R - 1) <= 0.25 \
                and rms <= 0.08
            rows.append({"R_cmd": R, "R_held": round(r_got, 3),
                         "rms_m": round(rms, 3), "turned_deg": round(turned, 1),
                         "cmd_mrad_s": round(abs(w)), "ok": ok})
            say(f"  held R {r_got:.2f} m (asked {R}), wobble {rms * 100:.1f} cm, "
                f"turned {turned:+.0f} deg   {'ok' if ok else 'NO'}")
        settle(amiga, gps, log)
    log.close()

    good = [r for r in rows if r["ok"]]
    out = {"speed_mm_s": a.speed, "efficiency_used": eff, "steps": rows}
    say("\n" + "=" * 60)
    if not good:
        say("no radius held cleanly. Try larger --radii, or re-run 13_ "
            "(efficiency may be off).")
    else:
        best = min(good, key=lambda r: r["R_cmd"])
        rec = math.ceil((max(best["R_cmd"], best["R_held"]) + 0.2) * 10) / 10
        out["ARC_RADIUS_M"] = rec
        out["ARC_SPEED_MM_S"] = a.speed
        say(f"tightest clean: asked {best['R_cmd']} m, held {best['R_held']} m")
        say(f"ARC_RADIUS_M = {rec}  (with 0.2 m margin; default was 2.0)")
        say(f"ARC_SPEED_MM_S = {a.speed}")
        say("Headland needed past the last plot is roughly 2.5 x this - "
            "check with `amiga_nav.py plan` after teaching.")
    Results().save("arc", out)
    return 0


if __name__ == "__main__":
    run_test(main)
