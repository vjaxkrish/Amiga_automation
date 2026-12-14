# Turf bot: operating procedure

For running the Amiga turf phenotyping robot at Dallas. Plots are
already taught; you only start, watch and stop runs. If something here
doesn't match what you see, stop the machine and call Vijai.

**The one rule:** the pendant stays in your hand the whole run. **X on the
pendant stops everything.** The red e-stop button on the machine does too.

---

## 1. Power up (in this order)

1. **Base station** (the GPS box on the pole by the field). Power it on.
   It needs **about 10 minutes** before the robot can get an accurate
   position, so do this first.
2. **Amiga** on. Then **do not touch the pendant**. Touching it locks the
   robot in manual mode until it is switched off and on again.
3. **Pi and cameras** on (the computer on the robot). Wait for the desktop.

## 2. Check it is ready

Open a terminal on the robot's Pi:

```bash
python3 ~/amiga-phase0/rtcm_forward.py --status
```

| You see | Meaning | Do |
|---|---|---|
| `rtk_fixed` | ready | carry on |
| `rtk_float` or `dgps/sbas` | not accurate yet | wait 5 more minutes and check again |
| `not running` / `STALE` | GPS program stopped | `sudo systemctl restart rtcm-forward`, wait, check again |

**Never start a run unless it says `rtk_fixed`.**

## 3. Drive to the start

With the pendant, drive to the start of row 1 and stop **outside the
plots**, roughly lined up with the row. The wheels go in the alleys and
never on a plot. When you're there, **let go of the pendant**.

## 4. Arm auto

On the Amiga's **Dashboard touchscreen**, open the **auto tab** and arm
it. (The big start button is **not** auto; it puts the robot in manual.)

## 5. Start the run

1. In the camera app, press **AUTONOMOUS RUN** on the map screen.
2. Pick the teach file for this plot area (newest is the default; it says
   the date).
3. Choose **Automatic**.
4. Press **START RUN**.

The robot drives to each plot, stops, takes pictures for about 5 seconds,
and moves to the next one. At the end of each row it drives out past the
plots and curves round into the next row.

## 6. While it runs

Walk alongside. Watch for:
- anything in its path (people, hoses, flags): **press X**
- a wheel heading onto a plot: **press X**
- the screen saying `HOLD`: GPS lost its accuracy for a moment. It waits
  and carries on by itself. If it waits more than 90 s it stops.

## 7. Stopping

- **Normal end:** it stops by itself and the screen says complete.
- **Stop now:** **STOP RUN** in the app, or **X on the pendant**.
- **Skip a plot:** SKIP PLOT in the app.

## 8. Finish

1. Drive it back with the pendant.
2. Close the camera app (it stops a run first if one is going).
3. Switch off: Pi (shut down from the menu), then the Amiga, then the base.
4. Images are saved to the drive as usual.

---

## Troubleshooting

| What happens | Why | What to do |
|---|---|---|
| START RUN does nothing / "state 1" or "state 4" | auto not armed | arm the auto **tab** on the Dashboard, start again |
| "MANUAL_ACTIVE" | pendant was touched after power-on | switch the Amiga off and on, don't touch the pendant, arm auto |
| robot stopped mid-row, screen says AUTO_READY | it lost contact with the Pi for half a second (safety stop) | re-arm the auto tab; start again with **Resume** ticked |
| e-stop was pressed | | twist the e-stop out, switch the Amiga off and on, re-arm, Resume |
| `HOLD` for a long time, then stops | base station off, or the radio can't reach | check the base box is on; then `rtcm_forward.py --status` |
| `rtk_float` won't go to fixed | base was just switched on, or sky blocked | wait 10 min; move away from trees and buildings |
| a plot is marked `flag_capture` | camera didn't confirm | carry on; recapture those plots at the end (they're listed in the run file) |
| robot stops before the plot and won't continue | it can't reach it without turning on plots, so it refuses | STOP RUN, drive it past by hand, Resume |
| CAN error / "bus down" message | e-stop, or the cable on the robot is loose | check the e-stop, then the CAN plug; switch the Amiga off and on |
| anything else | | STOP, photo of the screen, call Vijai |

Vijai: ____________________
