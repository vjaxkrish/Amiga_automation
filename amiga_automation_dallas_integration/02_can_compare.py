#!/usr/bin/env python3
"""
02_can_compare.py - is the Dallas bus the same as College Station's?

    python3 02_can_compare.py --capture 35       record 35 s live, then compare
    python3 02_can_compare.py --log <file>       compare a candump log you have
    python3 02_can_compare.py --ref <file> ...   different reference log

Default reference: reference/candump-2026-10-21_165954.log (College Station,
21 Oct: boot, manual driving, e-stop).

For a fair comparison do the same things during the capture: power the
Amiga on with the capture already running, drive a little with the pendant,
forward and a left turn. Read-only, sends nothing.

Checks, most important first:
  1. 0x18E (state/speed) is 8 bytes and decodes the same way
     (forward = positive speed, left turn = positive angular)
  2. the periodic IDs the College Station machine sends are all there,
     with the same lengths, at about the same rate
  3. anything new on the bus
"""

import argparse
import os
import re
import socket
import struct
import sys
import time
from collections import defaultdict
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from dallas_common import CAN_IFACE, LOG_DIR, STATE_NAMES  # noqa: E402

DEFAULT_REF = os.path.join(HERE, "reference", "candump-2026-10-21_165954.log")

# Sent continuously on the College Station bus. Missing one of these matters.
PERIODIC = {0x18A, 0x18B, 0x18C, 0x18D, 0x18E, 0x18F, 0x20A, 0x20B, 0x20C,
            0x20D, 0x20F, 0x23A, 0x28E, 0x38E, 0x70A, 0x70B, 0x70C, 0x70D,
            0x70E, 0x70F}
# Event-driven (NMT, EMCY, SDO): presence depends on what happened.
LINE = re.compile(r"\((\d+\.\d+)\)\s+\S+\s+([0-9A-Fa-f]+)#([0-9A-Fa-f]*)")


def parse(path):
    frames = []
    with open(path, errors="ignore") as f:
        for line in f:
            m = LINE.search(line)
            if not m:
                continue
            data = m.group(3)
            if len(data) % 2:
                continue
            frames.append((float(m.group(1)), int(m.group(2), 16),
                           bytes.fromhex(data)))
    return frames


def summarise(frames):
    if not frames:
        return None
    t0, t1 = frames[0][0], frames[-1][0]
    dur = max(t1 - t0, 1e-3)
    ids = defaultdict(lambda: {"n": 0, "lens": set()})
    tp = {"lens": set(), "states": [], "v": [], "w": [], "soc": []}
    for t, cid, d in frames:
        ids[cid]["n"] += 1
        ids[cid]["lens"].add(len(d))
        if cid == 0x18E and len(d) >= 5:
            st, v, w = struct.unpack_from("<Bhh", d)
            tp["lens"].add(len(d))
            if not tp["states"] or tp["states"][-1] != st:
                tp["states"].append(st)
            tp["v"].append(v)
            tp["w"].append(w)
            if len(d) >= 8:
                tp["soc"].append(d[7])
    for v in ids.values():
        v["hz"] = v["n"] / dur
    return {"dur": dur, "ids": dict(ids), "tp": tp, "n": len(frames)}


def capture(seconds, iface):
    os.makedirs(LOG_DIR, exist_ok=True)
    path = os.path.join(LOG_DIR, f"candump-{datetime.now():%Y-%m-%d_%H%M%S}.log")
    fmt = struct.Struct("<IB3x8s")
    s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((iface,))
    s.settimeout(0.2)
    print(f"capturing {seconds:.0f} s from {iface} -> {path}")
    print("power on / drive forward / turn left with the pendant now.")
    t_end = time.time() + seconds
    n = 0
    with open(path, "w") as f:
        while time.time() < t_end:
            try:
                raw = s.recv(16)
            except socket.timeout:
                continue
            cid, dlc, data = fmt.unpack(raw)
            cid &= 0x1FFFFFFF
            f.write(f"({time.time():.6f}) {iface} {cid:03X}#"
                    f"{data[:dlc].hex().upper()}\n")
            n += 1
            if n % 500 == 0:
                print(f"  {n} frames, {t_end - time.time():4.0f} s left")
    s.close()
    print(f"{n} frames captured.\n")
    return path


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--capture", type=float, metavar="SECONDS")
    g.add_argument("--log")
    p.add_argument("--ref", default=DEFAULT_REF)
    p.add_argument("--iface", default=CAN_IFACE)
    a = p.parse_args()

    new_path = capture(a.capture, a.iface) if a.capture else a.log
    ref = summarise(parse(a.ref))
    new = summarise(parse(new_path))
    if ref is None:
        print(f"reference log {a.ref} is empty or unreadable")
        return 1
    if new is None:
        print(f"{new_path}: no frames. Amiga on? Adapter on the bus?")
        return 1

    fails, warns = [], []
    print(f"reference : {a.ref}  ({ref['n']} frames, {ref['dur']:.0f} s)")
    print(f"this bus  : {new_path}  ({new['n']} frames, {new['dur']:.0f} s)\n")

    # 1. the frame everything depends on
    print("== 0x18E  state / speed / angular / SoC ==")
    tp = new["tp"]
    if not tp["lens"]:
        fails.append("0x18E never seen - the Dashboard is not broadcasting")
    else:
        lens = sorted(tp["lens"])
        print(f"  length          : {lens} bytes   (College Station: "
              f"{sorted(ref['tp']['lens'])})")
        if lens != [8]:
            fails.append(f"0x18E is {lens} bytes, not 8 - firmware differs, "
                         "RPDO1 layout may differ. Do not command motion.")
        print("  states seen     : " + " -> ".join(
            f"{s} {STATE_NAMES.get(s, '?')}" for s in tp["states"]))
        bad = [s for s in tp["states"] if s not in STATE_NAMES]
        if bad:
            fails.append(f"unknown control state values {bad}")
        vmin, vmax = min(tp["v"]), max(tp["v"])
        wmin, wmax = min(tp["w"]), max(tp["w"])
        print(f"  speed range     : {vmin} .. {vmax} mm/s")
        print(f"  angular range   : {wmin} .. {wmax} mrad/s")
        if tp["soc"]:
            print(f"  SoC range       : {min(tp['soc'])} .. {max(tp['soc'])} %")
        if max(abs(vmin), abs(vmax)) > 3000:
            fails.append("speed decodes beyond 3 m/s - byte order or units differ")
        if vmax <= 20 and vmin >= -20:
            warns.append("speed never moved - drive with the pendant during the "
                         "capture to check the sign (forward should be +)")
        if wmax <= 20 and wmin >= -20:
            warns.append("angular never moved - turn left with the pendant during "
                         "the capture (left should be +)")

    # 2. the periodic set
    print("\n== periodic IDs (College Station sends these continuously) ==")
    print(f"  {'ID':>6} {'CS Hz':>7} {'here Hz':>8} {'CS len':>7} {'here len':>9}")
    for cid in sorted(PERIODIC):
        r = ref["ids"].get(cid)
        n = new["ids"].get(cid)
        rhz = f"{r['hz']:.1f}" if r else "-"
        nhz = f"{n['hz']:.1f}" if n else "MISSING"
        rl = ",".join(map(str, sorted(r["lens"]))) if r else "-"
        nl = ",".join(map(str, sorted(n["lens"]))) if n else "-"
        mark = ""
        if r and not n:
            mark = "  <-- missing"
            fails.append(f"0x{cid:03X} missing")
        elif r and n:
            if n["lens"] != r["lens"]:
                mark = "  <-- length differs"
                fails.append(f"0x{cid:03X} length {nl} vs {rl}")
            elif not (0.5 <= n["hz"] / max(r["hz"], 1e-3) <= 2.0):
                mark = "  <-- rate differs"
                warns.append(f"0x{cid:03X} at {n['hz']:.1f} Hz vs {r['hz']:.1f}")
        print(f"  0x{cid:03X} {rhz:>7} {nhz:>8} {rl:>7} {nl:>9}{mark}")

    # 3. new things
    extra = sorted(set(new["ids"]) - set(ref["ids"]) - {0x20E})
    if extra:
        print("\n== on this bus but never seen at College Station ==")
        for cid in extra:
            v = new["ids"][cid]
            print(f"  0x{cid:03X}  {v['hz']:.1f} Hz  len {sorted(v['lens'])}")
        warns.append(f"{len(extra)} new ID(s): "
                     + ", ".join(f"0x{c:03X}" for c in extra))
    gone = sorted(set(ref["ids"]) - set(new["ids"]) - PERIODIC)
    if gone:
        print("\n(event-driven IDs from the CS log not seen here - normal, they "
              "depend on what happened: " + ", ".join(f"0x{c:X}" for c in gone) + ")")

    print("\n" + "=" * 60)
    for f in fails:
        print(f"FAIL  {f}")
    for w in warns:
        print(f"WARN  {w}")
    if not fails:
        print("PASS  same frames, same lengths, 0x18E decodes the same way."
              + ("" if not warns else "  Read the warnings."))
        print("      Also read the Dashboard firmware version off the screen "
              "(CS = v0.8.0) and the speed limit.")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
