#!/usr/bin/env bash
# 05_install_on_pi.sh - set up the navigation side on the Dallas Pi (the one
# that already runs the cameras). Run it ONCE, as your normal user (not sudo;
# it asks for sudo itself), after cloning amiga-phase0.
#
#   ./05_install_on_pi.sh                    repo at ~/amiga-phase0
#   ./05_install_on_pi.sh /path/to/amiga-phase0
#
# What it installs - the same two things that make College Station hands-off:
#
#   1. udev rule /etc/udev/rules.d/90-can.rules
#      can0 comes up at 250 kbps / sample-point 0.875 / restart-ms 0 by itself
#      on every boot and every USB replug. Written with THIS Pi's path to `ip`
#      (the rule silently does nothing if the path is wrong).
#
#   2. systemd service rtcm-forward.service
#      Forwards radio corrections into the LG580P from boot, forever, and
#      publishes position/heading to /dev/shm/rover_state.json. This is what
#      stops the GPS going stale: the receiver drops out of RTK about a minute
#      after corrections stop and takes ~6 min to get it back over the radio.
#      The College Station unit file says User=amiga-pi and /home/amiga-pi;
#      this writes it for THIS user and THIS repo path instead.
#
# Also: pyserial, dialout group. Existing files are backed up to *.bak-<time>.
# Safe to run again.

set -u
REPO="${1:-$HOME/amiga-phase0}"
REPO="$(cd "$REPO" 2>/dev/null && pwd)" || { echo "FAIL  no repo at ${1:-$HOME/amiga-phase0}"; exit 1; }
ME="$(id -un)"
STAMP="$(date +%Y%m%d_%H%M%S)"
ok()   { echo "OK    $*"; }
warn() { echo "WARN  $*"; }
fail() { echo "FAIL  $*"; exit 1; }

[[ $EUID -eq 0 ]] && fail "run as your normal user, not sudo (the service must run as you)"
for f in rtcm_forward.py amiga_nav.py vehicle.py; do
    [[ -f "$REPO/$f" ]] || fail "$REPO/$f missing - is this the amiga-phase0 repo?"
done
ok "repo $REPO, user $ME"

# --- python + serial permissions -------------------------------------------
if python3 -c "import serial" 2>/dev/null; then ok "pyserial present"
else
    pip3 install pyserial --break-system-packages >/dev/null && ok "pyserial installed" \
        || fail "could not install pyserial"
fi
if id -nG "$ME" | grep -qw dialout; then ok "$ME in dialout"
else
    sudo usermod -aG dialout "$ME" && warn "added $ME to dialout - LOG OUT AND BACK IN (the service is fine either way)"
fi

# --- 1. CAN udev rule -------------------------------------------------------
IP="$(command -v ip)" || fail "no 'ip' command"
RULE=/etc/udev/rules.d/90-can.rules
[[ -f $RULE ]] && sudo cp "$RULE" "$RULE.bak-$STAMP"
sudo tee "$RULE" >/dev/null <<EOF
# can0 up and configured whenever the adapter appears (boot and USB replug).
# 250 kbps / sample-point 0.875: the Amiga bus. restart-ms 0 on purpose: a
# bus-off stays visible instead of silently self-healing.
# Written by 05_install_on_pi.sh $STAMP for this Pi ($IP).
SUBSYSTEM=="net", ACTION=="add", KERNEL=="can0", RUN+="$IP link set can0 up type can bitrate 250000 sample-point 0.875 restart-ms 0"
EOF
sudo udevadm control --reload-rules
ok "udev rule written ($IP)"

# --- 2. rtcm-forward service ------------------------------------------------
UNIT=/etc/systemd/system/rtcm-forward.service
[[ -f $UNIT ]] && sudo cp "$UNIT" "$UNIT.bak-$STAMP"
sudo tee "$UNIT" >/dev/null <<EOF
[Unit]
Description=RTCM forwarder, radio B to LG580P (keeps RTK fixed)
After=multi-user.target

[Service]
Type=simple
User=$ME
WorkingDirectory=$REPO
ExecStart=/usr/bin/python3 $REPO/rtcm_forward.py
Restart=always
RestartSec=5
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable rtcm-forward >/dev/null 2>&1
sudo systemctl restart rtcm-forward
ok "rtcm-forward.service installed and enabled for $ME"

# --- check what is plugged in now ------------------------------------------
echo
echo "---- checking ----"
if ip link show can0 >/dev/null 2>&1; then
    # apply the rule to an adapter that was already plugged in
    sudo udevadm trigger --subsystem-match=net --action=add
    sleep 1
    if ip -details link show can0 | grep -q "bitrate 250000"; then
        ok "can0 up at 250 kbps"
    else
        warn "can0 exists but is not configured - unplug the adapter 5 s and replug, then: ip -details link show can0"
    fi
else
    warn "no can0 - CAN adapter not plugged in (or in DFU: lsusb shows 0483:df11)"
fi

ls /dev/serial/by-id/ 2>/dev/null | grep -q "1a86_USB_Dual_Serial" \
    && ok "LG580P on USB" || warn "LG580P not found in /dev/serial/by-id"
ls /dev/serial/by-id/ 2>/dev/null | grep -q "DU0E5OQL" \
    && ok "radio B (DU0E5OQL) on USB" \
    || warn "radio B DU0E5OQL not found. If a different radio is on the rover, change RADIO_FRAG in rtcm_forward.py"

sleep 4
if systemctl is-active --quiet rtcm-forward; then
    ok "rtcm-forward running"
    python3 "$REPO/rtcm_forward.py" --status || true
    echo "      (rtk_fixed takes ~6 min from cold over the radio, and needs the base on)"
else
    warn "rtcm-forward not running: journalctl -u rtcm-forward -n 20 --no-pager -o cat"
fi

echo
echo "Last step: sudo reboot, then without touching anything:"
echo "   ip -details link show can0        # ERROR-ACTIVE, bitrate 250000"
echo "   python3 $REPO/rtcm_forward.py --status"
