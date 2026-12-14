# Amiga automation: Dallas integration

The step-by-step plan for getting the turf bot running at Dallas, with one
script per test. Work down the list in order. Each step has its command and
says what "good" looks like.

**What's in this folder and what isn't.** The tests here (`00_` to `16_`)
are standalone: they import only `dallas_common.py` from this folder. The
things that already work stay in the `amiga-phase0` repo and are run from
there: the base station, `rtcm_forward`, `teach_gui.py`, `amiga_nav.py
mission`, and the camera app's Autonomous run screen.

| File | Day | What it does | Moves the robot? |
|---|---|---|---|
| `00_can_up.sh` | 1 | Brings up can0 at 250 kbps and reports its health | no |
| `01_can_live.py` | 1 | Live decode of the bus: state, speed, turn rate, SoC, every ID | no |
| `02_can_compare.py` | 1 | Diffs the Dallas bus against College Station's 21 Oct log | no |
| `03_rtk_check.py` | 2 | Rover RTK health: fix %, scatter, baseline vs tape | no |
| `04_engage_check.py` | 1 | The Pi takes auto, holds zero; `--nudge` checks the signs | `--nudge`: 5 cm |
| `05_install_on_pi.sh` | 1 | Installs the CAN udev rule and the rtcm-forward service on the Dallas Pi | no |
| `10_heading_offset.py` | 2 | Receiver heading vs real direction of travel | 5 m straight, and back |
| `11_breakaway.py` | 2 | Slowest speed that rolls, slowest turn rate that rotates | about 1.5 m, then pivots |
| `12_rotation_centre.py` | 2 | Where it turns about; antenna offset ahead and sideways | pivots, 3 m circle |
| `13_rolling_turn.py` | 2 | Smallest turn that works while rolling, and turn efficiency | about 9 m |
| `14_stopping.py` | 2 | Time and distance to reach speed and to stop; `--watchdog` | about 6 m runs |
| `15_arc_radius.py` | 2 | Tightest headland curve it holds | about 8 x 8 m |
| `16_write_profile.py` | 2 | Writes the results into `~/amiga_vehicle.json` for the nav code | no |
| `sim_check.py` | any | Runs every motion test against a simulated Amiga (laptop) | no |
| `ERIC_SOP.md` | 4 | Operating procedure and troubleshooting for Eric | |

Everything measured is saved to `~/logs/dallas/results.json`, plus one CSV
per test run in `~/logs/dallas/`. You can run the tests on different days
and re-run any one by itself. Later tests read what earlier ones measured,
so run them in number order the first time.

Safety for every motion test: do it on open ground, **never on the plots**.
Keep the pendant in hand, because X is the real stop. Ctrl-C in the
terminal commands zero, waits for the wheels to stop, and hands back
AUTO_READY. Each script prints how much clear ground it needs and waits for
Enter before it moves.

---

## Before you leave College Station

- [ ] `python3 sim_check.py` on the laptop. Every test runs against the
      simulated machine and recovers its numbers. That's about 10 s.
- [ ] Commit and push `amiga-phase0`, and copy this folder into it or next to it.
- [ ] Pack: CAN adapter (BOOT and R120 switches OFF), M12 drop cable,
      LG580P, 2 mast antennas and cables, mast, F9P base and antenna,
      ground plane, base Pi 4, both SiK radios with antennas, power bank,
      tape measure, zip ties, USB dock for the 16 GB Pi.
- [ ] Write down the IPs of both Pis. Both are hostnamed `raspberrypi`.

---

## Day 1: fix up the install, mechanical, wiring, CAN

Do your own software backup of the Dallas Pi first.

### 1.1 Mechanical and wiring

- [ ] **Mast.** It must be rigid: at a 1.35 m baseline, 1 cm of flex is
      0.4° of heading error. Note which way it goes (front-back or left-right)
      and which antenna is ANT1. `10_heading_offset.py` measures the result;
      just make it rigid and write it down.
- [ ] **Tape the antenna separation** centre to centre. It's needed for `03_`.
      CS: 1.346 m.
- [ ] **CAN tap.** M12 drop cable: red +24 V cut and insulated, black GND,
      white CAN_H, blue CAN_L. Adapter BOOT switch OFF and R120 switch OFF.
- [ ] USB on the 16 GB Pi (through the dock): CAN adapter, LG580P, radio B
      (`DU0E5OQL`). Cameras as before.
- [ ] Power the Pi and check `vcgencmd get_throttled` reads `0x0`.

### 1.2 Navigation software on the Dallas Pi (the camera Pi already there)

Navigation and cameras share this one 16 GB Pi, as planned. Nav is its own
process and talks to the camera app over the socket. Nothing in the camera
app changes.

```bash
git clone <your repo> ~/amiga-phase0
# copy this folder in as ~/amiga-phase0/amiga_automation_dallas_integration, then:
cd ~/amiga-phase0/amiga_automation_dallas_integration
chmod +x *.py *.sh
./05_install_on_pi.sh            # as yourself, not sudo; it asks for sudo
sudo reboot
```

`05_install_on_pi.sh` puts the two things that make College Station
hands-off onto this Pi, written for **this** Pi's user and paths:

- **udev rule `90-can.rules`**: can0 comes up configured (250 kbps,
  sample-point 0.875, restart-ms 0) on every boot and every USB replug.
  It uses this Pi's path to `ip`, because a wrong path makes the rule
  silently do nothing.
- **`rtcm-forward.service`**: forwards corrections into the LG580P from
  boot, forever, so the fix never goes stale. It's also the only program
  that opens the GPS ports; everything else reads `/dev/shm/rover_state.json`.
  The College Station unit file is hardwired to `User=amiga-pi` and
  `/home/amiga-pi`, so **don't copy it across**; the script writes a correct
  one.

It also installs pyserial, adds you to `dialout`, backs up anything it
replaces, and checks what's plugged in. After the reboot, **without
touching anything**:

```bash
ip -details link show can0                       # ERROR-ACTIVE, bitrate 250000
python3 ~/amiga-phase0/rtcm_forward.py --status  # running (fix needs the base on)
```

Then pull the CAN adapter, wait 5 s, plug it back in, and check can0 again.
It should come back configured by itself.

### 1.3 CAN check: same bus, same decoding

```bash
cd ~/amiga-phase0/amiga_automation_dallas_integration
sudo ./00_can_up.sh                       # want: ERROR-ACTIVE, bitrate 250000
python3 01_can_live.py                    # Amiga on: heartbeat 05, 0x18E 8 bytes
```

Drive a little with the pendant while `01_` runs. Forward should read
positive speed and a left turn positive angular. Ctrl-C when done.

Now compare against College Station. Start the capture **with the Amiga
off**, then switch it on, drive forward, turn left, and stop:

```bash
python3 02_can_compare.py --capture 35
```

Want `PASS`. A `FAIL` on 0x18E length or a missing ID means the firmware
differs: **stop and don't command motion** until that's understood. New IDs
on their own are only a warning.

While you're at the Dashboard:
- [ ] Firmware version off the screen (CS: **v0.8.0**): ______
- [ ] Speed limit on the GUI: ______. It must match what you tuned at CS, or
      identical code behaves differently.
- [ ] The auto tab exists and arms.

### 1.4 The Pi takes control

Power-cycle the Amiga and **don't touch the pendant** (it has to stay at
state 1 MANUAL_READY). Arm auto on the Dashboard **tab**, not the start
button.

```bash
python3 04_engage_check.py                # zero speed, holds 10 s
python3 04_engage_check.py --nudge        # 5 cm forward, small left turn: check the signs
```

Want `PASS`, with the machine creeping forward and turning **left**.

### 1.5 (Recommended) Start the base survey tonight

The survey needs 3–4 h, and while it runs the rover gets no corrections,
so none of the day-2 tests can run. If the base antenna can go in its
permanent spot today, start the survey (2.1) before you leave. Day 2 then
starts with a fixed base.

---

## Day 2: base station, then calibrate this Amiga

### 2.1 Base station: survey once, then fixed for good

The base position must be fixed **before any plot is taught**. Teach first,
and you teach twice.

- [ ] Antenna in its **permanent** spot, on the ground plane, clear sky,
      away from metal. Radio A antenna on **before** power.

```bash
ssh amiga-base@<base-ip>
sudo systemctl stop amiga-base            # the survey needs the F9P to itself
tmux new -s survey                        # survives the ssh dropping
python3 base_station.py survey --hours 4 --acc 0.3 --site dallas
# Ctrl-b d to detach; tmux attach -t survey to look again
```

Want `survey complete, 0.xxx m -> ~/base/base_position.json`. Then:

```bash
sudo systemctl edit --full amiga-base     # add --fixed to the end of ExecStart
sudo systemctl start amiga-base
journalctl -u amiga-base -n 5 --no-pager -o cat    # want FIXED and RTCM count climbing
sudo reboot                               # then check it comes back up fixed on its own
```

### 2.2 Rover RTK

```bash
python3 ~/amiga-phase0/rtcm_forward.py --status     # wait for rtk_fixed (~6 min cold over radio)
python3 03_rtk_check.py --tape <your tape, m>
```

Want 100% fixed, correction age under 3 s, scatter about 1 cm, and a
baseline within 2 cm of the tape.

### 2.3 Calibrate. In this order, on the plot surface, off the plots

Arm auto on the tab before each test. If anything drops it out of auto
(watchdog, pendant), re-arm and re-run that test.

| # | Command | What you get | College Station value |
|---|---|---|---|
| 1 | `python3 10_heading_offset.py` | `HEADING_OFFSET_DEG` | 180 (about ±90 if the mast is left-right) |
| 2 | `python3 11_breakaway.py` | `CREEP_SPEED_MM_S`, `ANGULAR_MIN_MRAD_S`, turn rates | 40 mm/s, 220 mrad/s |
| 3 | `python3 12_rotation_centre.py --repeat 3` | `ANTENNA_OFFSET_M` (ahead), `ANTENNA_LATERAL_M` | 0.80 m, 0 |
| 4 | `python3 13_rolling_turn.py` | `ANGULAR_MIN_ROLLING_MRAD_S`, `ARC_YAW_EFFICIENCY` | 220, about 0.1–0.25 |
| 5 | `python3 14_stopping.py` | accel time, stop time and distance at 300/500/800 | not measured |
| 6 | `python3 14_stopping.py --watchdog --speeds 500` | stop distance if the Pi dies | 552 ms to revert, 902 ms to stop (at 50 mm/s) |
| 7 | `python3 15_arc_radius.py` | `ARC_RADIUS_M`, `ARC_SPEED_MM_S` | 2.0 m default |
| 8 | `python3 16_write_profile.py` | writes everything to `~/amiga_vehicle.json` | |

Notes:
- **10_ first, always.** Every later test uses the heading offset.
- **12_:** if `ANTENNA_OFFSET_M` comes out negative, the heading offset is
  180° wrong. Re-check 10_ before trusting anything.
- **14_:** the 500 mm/s stop distance should be well under `DECEL_START_M`
  (1.2 m). The watchdog distance is the standoff from anything in front of
  the machine.
- **Mast swing:** you saw the antenna swing at CS. If it swings on starts
  or turns here, run `python3 ~/amiga-phase0/commission.py swing`, which
  tunes the command ramps. These tests don't cover that.
- **16_** prints CS / current file / measured side by side before writing,
  and keeps a `.bak` of the old profile.

Check the nav code picked it up:

```bash
cd ~/amiga-phase0 && python3 -c "import vehicle; print(vehicle.describe())"
```

It should name `dallas` and show the new offsets.

---

## Day 3: first plot

### 3.1 Teach (base must already be `--fixed`)

```bash
cd ~/amiga-phase0
python3 teach_gui.py --map "<plot map name>" --start-row 1
```

Drive with the pendant and **stop fully** at each plot centre, square to
the row, facing the way the robot will drive it. Then use these keys:
`t` marks the plot, `m` marks a headland point, `s` skips a missing plot,
`u` undoes, `q` saves and quits.

Each row turn needs **two** `m` points: the run-out point (about 2 m past
the last plot, machine clear of the plots) and the lead-in point level with
it on the next row, facing down that row. The file saves after every mark.

### 3.2 Check the plan (no motion)

```bash
python3 amiga_nav.py plan ~/logs/rover_<time>.json
```

Read the first line: it must name the `dallas` profile. Then check that
no plot is flagged for a turn, and that the headland curve fits in the
space you have.

### 3.3 Run it, first without cameras, then with

```bash
python3 amiga_nav.py mission ~/logs/rover_<time>.json --dwell 5     # nav only, watch it
```

Then start the real run from the camera app: **AUTONOMOUS RUN** on the map
screen, pick the teach file, choose Automatic, then START RUN. Start the
first one in "Wait for me" mode, so you confirm each capture by hand.

Afterwards, check the run CSV next to the teach file
(`..._run_<UTC>.csv`): the stop error per plot and the capture result per
plot.

---

## Day 4: remaining plots and Eric

- [ ] Teach and run the other plot areas the same way (3.1 to 3.3).
- [ ] Walk Eric through `ERIC_SOP.md` while he does each step himself:
      power-up order, check fix, arm auto, start the run, stop, recover.
- [ ] Have him do one full run with you hands-off.
- [ ] Leave the logs, `results.json` and `~/amiga_vehicle.json` in git (or
      copy them off).

## Day 5: buffer

---

## If something goes wrong

| Symptom | Likely cause | Fix |
|---|---|---|
| `cannot open can0` | adapter unplugged, or in DFU | `lsusb`: `0483:df11` = DFU. BOOT switch OFF, unplug for 5 s |
| can0 `BUS-OFF` / `ERROR-PASSIVE` | e-stop, wiring, termination | `sudo ./00_can_up.sh down && sudo ./00_can_up.sh` |
| `CAN send failed ... E-stop?` | e-stop takes the whole bus down | release the e-stop, power-cycle the Amiga |
| `state stayed 1/4` | auto not armed on the tab | arm the **tab**; after any watchdog trip it must be re-armed by hand |
| `MANUAL_ACTIVE` | pendant or start button latched it | power-cycle, don't touch the pendant |
| `no /dev/shm/rover_state.json` | rtcm-forward not running | `sudo systemctl restart rtcm-forward` |
| `fix is dgps/sbas` | corrections not arriving | base service up? Radios paired? Correction age climbing? |
| `corrections 6.0 s old` | radio link struggling | move the base radio higher or closer |
| 12_ antenna offset negative | heading offset 180° out | re-run 10_ |
| 11_ never rotates | surface too grippy, rates too low | `--rates 200,250,300,400,500` |
| 15_ no radius holds | efficiency wrong, or radius too tight | re-run 13_, then try `--radii 3.5,3,2.5` |
