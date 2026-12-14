#!/usr/bin/env python3
"""
01_can_live.py - live decode of the Amiga bus. Read-only, sends nothing.

    python3 01_can_live.py                 refresh a status block once a second
    python3 01_can_live.py --log           also write a candump-format log
                                           (~/logs/dallas/candump-<time>.log)
                                           that 02_can_compare.py can read

What to look for on the Dallas machine:
  - Dashboard heartbeat 0x70E = 05 (OPERATIONAL)
  - 0x18E is 8 bytes (5 bytes = older firmware, different layout - STOP)
  - state follows what you do: 1 after boot, 2 when you touch the pendant,
    6 on e-stop. Drive with the pendant and watch speed / angular track it,
    forward positive, left turn positive.
  - motor controllers 0x18A-0x18D all present at ~8 Hz

Ctrl-C to stop.
"""

import argparse
import os
import socket
import struct
import sys
import time
from collections import defaultdict
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dallas_common import CAN_IFACE, LOG_DIR, STATE_NAMES  # noqa: E402

CAN_FRAME = struct.Struct("<IB3x8s")

KNOWN = {
    0x18E: "Dashboard TPDO1 (state/speed/SoC)",
    0x28E: "Dashboard TPDO2",
    0x38E: "Dashboard TPDO3",
    0x20E: "RPDO1 to Dashboard (our command)",
    0x20F: "Dashboard -> pendant",
    0x70E: "Dashboard heartbeat",
    0x70F: "Pendant heartbeat",
    0x18A: "Motor A TPDO1", 0x18B: "Motor B TPDO1",
    0x18C: "Motor C TPDO1", 0x18D: "Motor D TPDO1",
    0x70A: "Motor A heartbeat", 0x70B: "Motor B heartbeat",
    0x70C: "Motor C heartbeat", 0x70D: "Motor D heartbeat",
    0x23A: "unmapped (seen at CS)",
}
NMT = {0x00: "BOOT", 0x04: "STOPPED", 0x05: "OPERATIONAL", 0x7F: "PRE-OP"}


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--log", action="store_true", help="write a candump-format log")
    p.add_argument("--iface", default=CAN_IFACE)
    a = p.parse_args()

    try:
        s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        s.bind((a.iface,))
    except OSError as e:
        print(f"cannot open {a.iface}: {e}\n  sudo ./00_can_up.sh")
        return 1
    s.settimeout(0.1)

    log = None
    if a.log:
        os.makedirs(LOG_DIR, exist_ok=True)
        path = os.path.join(LOG_DIR,
                            f"candump-{datetime.now():%Y-%m-%d_%H%M%S}.log")
        log = open(path, "w")
        print(f"logging to {path}")

    counts = defaultdict(int)
    dlcs = {}
    last = {}
    tp = None
    transitions = []
    prev_state = None
    t0 = time.time()
    next_print = t0 + 1.0
    try:
        while True:
            try:
                raw = s.recv(16)
            except socket.timeout:
                raw = None
            now = time.time()
            if raw:
                cid, dlc, data = CAN_FRAME.unpack(raw)
                cid &= 0x1FFFFFFF
                data = data[:dlc]
                counts[cid] += 1
                dlcs[cid] = dlc
                last[cid] = data
                if log:
                    log.write(f"({now:.6f}) {a.iface} {cid:03X}#{data.hex().upper()}\n")
                if cid == 0x18E and dlc >= 5:
                    st, v, w = struct.unpack_from("<Bhh", data)
                    tp = (st, v, w, data[7] if dlc >= 8 else None, dlc)
                    if st != prev_state:
                        transitions.append((now - t0, st))
                        prev_state = st
            if now >= next_print:
                next_print = now + 1.0
                el = now - t0
                os.system("clear")
                print(f"CAN {a.iface}   {el:6.1f} s   (Ctrl-C to stop)\n")
                hb = last.get(0x70E)
                hbs = f"{hb[0]:02X} {NMT.get(hb[0], '?')}" if hb else "NOT SEEN"
                print(f"Dashboard heartbeat 0x70E : {hbs}")
                if tp:
                    st, v, w, soc, dlc = tp
                    flag = "" if dlc == 8 else "   <-- NOT 8 BYTES, firmware differs, STOP"
                    print(f"0x18E length             : {dlc} bytes{flag}")
                    print(f"state                    : {st} {STATE_NAMES.get(st, '?')}")
                    print(f"measured speed           : {v:6d} mm/s   (forward +)")
                    print(f"measured angular         : {w:6d} mrad/s (left +)")
                    print(f"SoC (estimate only)      : {soc}%")
                else:
                    print("0x18E                    : NOT SEEN - Amiga off, or adapter not on the bus")
                print("\nstate changes: " + "  ".join(
                    f"{t:.1f}s->{st}" for t, st in transitions[-8:]))
                print(f"\n{'ID':>5} {'Hz':>6} {'len':>4}  {'last data':<18} meaning")
                for cid in sorted(counts):
                    hz = counts[cid] / max(el, 1e-3)
                    print(f"0x{cid:03X} {hz:6.1f} {dlcs[cid]:>4}  "
                          f"{last[cid].hex():<18} {KNOWN.get(cid, '')}")
    except KeyboardInterrupt:
        pass
    finally:
        if log:
            log.close()
            print(f"\nlog written. Compare it:  python3 02_can_compare.py --log {log.name}")
        s.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
