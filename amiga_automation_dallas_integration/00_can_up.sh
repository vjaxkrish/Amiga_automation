#!/usr/bin/env bash
# 00_can_up.sh - bring up can0 for the Amiga bus and report its health.
#
#   sudo ./00_can_up.sh          bring up can0 at 250 kbps
#   ./00_can_up.sh check         report only, touch nothing
#   sudo ./00_can_up.sh down     take it down
#
# 250 kbps, sample-point 0.875, restart-ms 0 (a bus that silently recovers
# hides the faults that matter), txqueuelen 10. Same as College Station.

set -u
IFACE="${AMIGA_CAN_IFACE:-can0}"

check() {
    if ! ip link show "$IFACE" >/dev/null 2>&1; then
        echo "FAIL  $IFACE does not exist."
        if lsusb 2>/dev/null | grep -qi "0483:df11"; then
            echo "      Adapter is in DFU mode (0483:df11). Check its BOOT switch is OFF,"
            echo "      unplug, wait a full 5 s, plug back in."
        else
            echo "      Adapter unplugged? lsusb should show 1d50:606f."
        fi
        return 1
    fi
    local d
    d=$(ip -details -statistics link show "$IFACE")
    echo "$d"
    echo
    grep -q "ERROR-ACTIVE"  <<<"$d" && echo "OK    ERROR-ACTIVE"
    grep -q "ERROR-PASSIVE" <<<"$d" && echo "WARN  ERROR-PASSIVE - errors on the bus. Check wiring / termination switch."
    grep -q "BUS-OFF"       <<<"$d" && echo "FAIL  BUS-OFF - sudo $0 down && sudo $0"
    grep -q "bitrate 250000" <<<"$d" || echo "WARN  bitrate is not 250000"
    return 0
}

case "${1:-up}" in
    check) check ;;
    down)  ip link set "$IFACE" down && echo "$IFACE down" ;;
    up)
        [[ $EUID -ne 0 ]] && { echo "needs root: sudo $0"; exit 1; }
        ip link set "$IFACE" down 2>/dev/null
        ip link set "$IFACE" type can bitrate 250000 sample-point 0.875 restart-ms 0 || {
            echo "FAIL  could not configure $IFACE"; check; exit 1; }
        ip link set "$IFACE" txqueuelen 10
        ip link set "$IFACE" up || exit 1
        echo "$IFACE up: 250 kbps, sample-point 0.875, restart-ms 0"
        echo
        check
        ;;
    *) echo "usage: $0 [up|check|down]"; exit 2 ;;
esac
