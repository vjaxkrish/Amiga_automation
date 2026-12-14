#!/usr/bin/env python3
"""
03_rtk_check.py - is the rover's RTK good enough to calibrate and teach on?

Machine standing still. Reads what rtcm-forward.service publishes, for
--secs seconds (default 60), and reports:

  - how much of the time it was rtk_fixed, worst correction age
  - position scatter while standing still (want ~1 cm)
  - heading scatter (want well under 0.5 deg)
  - the receiver's antenna baseline vs your tape measure (--tape)

    python3 03_rtk_check.py --tape 1.346        tape = antenna centre to centre, metres
    python3 03_rtk_check.py --secs 300          a longer look

No motion, no CAN.
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dallas_common import (Gps, GpsError, Results, circ_mean, say,  # noqa: E402
                           run_test)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--secs", type=float, default=60.0)
    p.add_argument("--tape", type=float, default=None,
                   help="antenna separation measured with a tape, m")
    a = p.parse_args()

    gps = Gps(heading_offset=0.0)     # raw heading is all we need here
    st = gps.read()
    if st["age"] > 5:
        raise GpsError(f"state file is {st['age']:.0f} s old - "
                       "rtcm-forward.service is dead. sudo systemctl restart rtcm-forward")

    say(f"watching {a.secs:.0f} s, machine still ...")
    seen = set()
    n = fixed = 0
    worst_age = 0.0
    xs, ys, hs, bl, sats = [], [], [], [], []
    t_end = time.monotonic() + a.secs
    last_print = 0
    while time.monotonic() < t_end:
        st = gps.read()
        key = st.get("gga_n")
        if key not in seen and st.get("lat") is not None:
            seen.add(key)
            n += 1
            worst_age = max(worst_age, st["corr_age"])
            if st.get("fix_q") == "4":
                fixed += 1
                xs.append(st["x"])
                ys.append(st["y"])
            if st.get("raw_heading") is not None:
                hs.append(st["raw_heading"])
            if st.get("baseline_m") is not None:
                bl.append(st["baseline_m"])
            try:
                sats.append(int(st.get("nsat")))
            except (TypeError, ValueError):
                pass
        if time.monotonic() - last_print > 5:
            last_print = time.monotonic()
            say(f"  {st['fix']:<11} sats {st.get('nsat')}  corr age "
                f"{st['corr_age']:.1f} s  heading {st.get('raw_heading')}")
        time.sleep(0.05)

    if n == 0:
        raise GpsError("no GGA readings at all")
    pct = 100.0 * fixed / n
    say("\n" + "=" * 60)
    say(f"readings          : {n}")
    say(f"rtk_fixed         : {pct:.0f} %   (want 100)")
    say(f"worst corr age    : {worst_age:.1f} s   (want < 3)")
    if sats:
        say(f"satellites        : {min(sats)} .. {max(sats)}")
    sd_xy = None
    if len(xs) > 5:
        mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
        sd_xy = math.sqrt(sum((x - mx) ** 2 + (y - my) ** 2
                              for x, y in zip(xs, ys)) / len(xs))
        say(f"position scatter  : {sd_xy * 100:.1f} cm   (want ~1)")
    h_mean, h_sd = circ_mean(hs)
    if h_sd is not None:
        say(f"heading (raw)     : {h_mean:.2f} deg, scatter {h_sd:.2f} deg   (want < 0.5)")
    b = sum(bl) / len(bl) if bl else None
    if b is not None:
        line = f"antenna baseline  : {b:.3f} m"
        if a.tape:
            line += f"   tape {a.tape:.3f} m, diff {(b - a.tape) * 100:+.1f} cm (want within 2)"
        say(line)

    ok = pct >= 99 and worst_age < 5 and (sd_xy is None or sd_xy < 0.03)
    say("\n" + ("PASS - good enough to calibrate and teach on." if ok else
                "NOT GOOD - fix this before calibrating. See README_day2 'RTK not fixed'."))
    Results().save("rtk", {"fixed_pct": round(pct, 1),
                           "worst_corr_age_s": round(worst_age, 1),
                           "scatter_cm": None if sd_xy is None else round(sd_xy * 100, 2),
                           "heading_sd_deg": None if h_sd is None else round(h_sd, 3),
                           "baseline_m": None if b is None else round(b, 3),
                           "tape_m": a.tape, "pass": ok})
    return 0 if ok else 2


if __name__ == "__main__":
    run_test(main)
