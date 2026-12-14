#!/usr/bin/env python3
"""
16_write_profile.py - turn what the tests measured into the machine profile
the navigation code reads.

amiga_nav.py, rover_log.py and teach_gui.py all load ~/amiga_vehicle.json
(via vehicle.py) at start-up. This writes the numbers from
~/logs/dallas/results.json into it, in the same format commission.py uses.
Keys you did not measure are left as they are. The old file is kept as
~/amiga_vehicle.json.bak-<time>.

    python3 16_write_profile.py            show the table, ask, write
    python3 16_write_profile.py --dry-run  show only

Check afterwards: `python3 amiga_nav.py plan <teach file>` - the first line
names the machine and the offsets it is using.
"""

import argparse
import json
import os
import shutil
import sys
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dallas_common import RESULTS_PATH, Results, confirm, say  # noqa: E402

PROFILE = os.path.expanduser(os.environ.get("AMIGA_PROFILE", "~/amiga_vehicle.json"))

# (results section, key in results, where it goes, College Station value)
MAP = [
    ("heading", "heading_offset_deg", "heading_offset_deg", 180.0),
    ("centre", "ANTENNA_OFFSET_M", "antenna_offset_m", 0.80),
    ("centre", "ANTENNA_LATERAL_M", "antenna_lateral_m", 0.0),
    ("breakaway", "CREEP_SPEED_MM_S", "nav.CREEP_SPEED_MM_S", 40),
    ("breakaway", "ANGULAR_MIN_MRAD_S", "nav.ANGULAR_MIN_MRAD_S", 220),
    ("breakaway", "TURN_SLOW_MRAD_S", "nav.TURN_SLOW_MRAD_S", 260),
    ("breakaway", "TURN_IN_PLACE_MRAD_S", "nav.TURN_IN_PLACE_MRAD_S", 350),
    ("rolling", "ANGULAR_MIN_ROLLING_MRAD_S", "nav.ANGULAR_MIN_ROLLING_MRAD_S", 220),
    ("rolling", "ARC_YAW_EFFICIENCY", "nav.ARC_YAW_EFFICIENCY", 1.0),
    ("arc", "ARC_RADIUS_M", "nav.ARC_RADIUS_M", 2.0),
    ("arc", "ARC_SPEED_MM_S", "nav.ARC_SPEED_MM_S", 300),
]


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dry-run", action="store_true")
    p.add_argument("--machine", default="dallas")
    a = p.parse_args()

    res = Results()
    if not res.data:
        say(f"nothing in {RESULTS_PATH} yet - run the 10_-15_ tests first.")
        return 1

    prof = {}
    if os.path.isfile(PROFILE):
        with open(PROFILE) as f:
            prof = json.load(f)
    prof.setdefault("nav", {})

    say(f"{'value':<30} {'CS':>8} {'in file now':>12} {'measured':>10}  test")
    changes = 0
    for sec, key, dest, cs in MAP:
        new = res.get(sec, key)
        if dest.startswith("nav."):
            cur = prof["nav"].get(dest[4:])
        else:
            cur = prof.get(dest)
        when = res.data.get(sec, {}).get("measured", "")[:10]
        say(f"{dest:<30} {cs!s:>8} {cur!s:>12} {new!s:>10}  "
            f"{sec + ' ' + when if new is not None else '(not measured)'}")
        if new is None:
            continue
        changes += 1
        if dest.startswith("nav."):
            prof["nav"][dest[4:]] = new
        else:
            prof[dest] = new

    stop = res.data.get("stopping", {}).get("runs")
    if stop:
        say("\nstopping (not written to the profile, for your notes):")
        for r in stop:
            say(f"  {r['speed_mm_s']} mm/s: {r['stop_dist_gps_m']} m / "
                f"{r['stop_time_s']} s")

    if not changes:
        say("\nnothing measured to write.")
        return 1
    prof["machine"] = a.machine
    prof["measured"] = datetime.now().strftime("%Y-%m-%d")
    prof["source"] = RESULTS_PATH
    say("\n" + json.dumps(prof, indent=2))
    if a.dry_run:
        return 0
    confirm(f"\nWrite this to {PROFILE}? Enter to write, q to quit: ")
    if os.path.isfile(PROFILE):
        bak = f"{PROFILE}.bak-{datetime.now():%Y%m%d_%H%M%S}"
        shutil.copy2(PROFILE, bak)
        say(f"old profile kept: {bak}")
    tmp = PROFILE + ".tmp"
    with open(tmp, "w") as f:
        json.dump(prof, f, indent=2)
    os.replace(tmp, PROFILE)
    say(f"written: {PROFILE}")
    say("check:   cd ~/amiga-phase0 && python3 -c \"import vehicle; print(vehicle.describe())\"")
    return 0


if __name__ == "__main__":
    sys.exit(main())
