# Next lab session: plant identification, PID-slow repeats, camera geometry (prepared 17 Nov 2026, nothing executed)

Rules, abort limits, stop order, box procedure, battery plan, commands per step: `LAB_NEXT_PROTOCOL.md` and `LAB_NEXT_SHORT.md` (unchanged). `export ROBOT_IP=192.168.1.110`. No file or config change on the robot; runtime parameters only (pidslow as in `LAB_NEXT_SHORT.md` step 6).

**Before anything (every boot):** 1. ZED body tracking OFF at runtime and logged (`LAB_NEXT_SHORT.md` step 1; it came back after both 13 Nov reboots; verify the skeleton topic is silent). 2. **CHANGES entry still to apply** (`LAB_NEXT_SHORT.md` step 2): back up `~/CHANGES_BY_ERDEM.md`, cut the 13 Nov 19:17 / 19:28 UTC entries, append `~/erdem_jackal_data/robot_CHANGES_entry_20261113_clean.txt`; then add today's lines (body tracking off time, pidslow on / off times). 3. Clock offset at start and end.

## (a) Lateral excitation: plant gain, lag, closed-loop bandwidth (about 35 min, belt 1.0 km/h, tuned profile)
Why: the barrier assumes yaw gain 0.85-1.25, the closed-loop fit says 0.66 with 0.40 s lag at R2 0.2-0.5 (`analysis/barrier_plant/results/`). Needs an open-loop-like yaw-rate edge, not steady station keeping.
- Per controller, in this order **PID, SMC, ADRC, PID-slow** (pidslow = pid.wn 0.2262 / zeta 1.0 at runtime, back to 1.0 / 0.8 afterwards, checked): `rec` label `lat_<ctrl>_r1`; `protocol_steps --controller <ctrl> --belt-kmh 1.0 --repeat 1` (y steps +-10 mm at +70 / +90 s; protocol as before).
- **Yaw step** in the same run after the protocol (belt running, controller engaged, steady 20 s): `ros2 service call /controller_node/set_setpoint erdem_treadmill_msgs/srv/SetSetpoint "{x: <x0>, y: <y0>, yaw: 0.035}"` (2 deg: the footprint corners reach the side edge at about 7.6 deg), hold 12 s, back to yaw 0, hold 12 s. Note the two times. Abort: any barrier event or |y| > 15 mm.
- **Not available:** a true open-loop yaw-rate step (no tool injects w; not written, supervisor / controller untouched). The yaw setpoint step gives a command edge; `lateral_excitation.py` reports `cmd_over_gyro_std` and whether T and tau separate (`separable`); if not, k is still usable, T / tau are not.
- Analysis (ready, `--selftest` passes): `python3 analysis/lateral/lateral_excitation.py --label lat_<ctrl>_r1 --yaw-win <t0>,<t1> --ystep <t_step>,0.010` -> yaw-rate gain k, dead time T, lag tau, closed-loop lateral bandwidth (2nd-order fit of the y step, -3 dB Hz). Compare with `lateral_validation.md` A3 / A4 and with the barrier's 0.85-1.25 and 0.12 / 0.15 s.

## (b) PID-slow box runs, interleaved with ADRC (about 45 min)
Order: `box25_pidslow_r3`, `box25_adrc_r5`, `box25_pidslow_r4`, `box25_adrc_r6`, `box25_pidslow_r5` (pidslow ON only for its runs; check 1.0 / 0.8 after). Box procedure of `LAB_NEXT_SHORT.md`; **every impact starts in supervisor `normal`** (after any barrier / fault: key, reset, re-centre, re-engage, 20 s, then the drop); **operator far from the belt and still** (no walking near the belt during a hit; position noted); camera recording on (`record_oakd.py --run <L> ...`; the script now refuses an existing run folder unless `--force`). Mark each hit (`b`). Quick-look after each run.

## (c) Static camera calibration and tag height (about 15 min, belt stopped, robot disengaged)
- Static check as `LAB_NEXT_SHORT.md` step 4: robot by hand to x = -200, -100, 0, +100 mm (>= 10 s each), `static_cal.py` (x positions on a ruler; **it does not handle y or tilt positions**: if y / tilt positions are wanted the script must be extended first, it was only checked here by its unit tests, which pass).
- **Measure the tag height above the robot base** (tag centre above the base plate / the ground-contact plane of the wheels; ruler, 2 readings, mm) and the camera height and its distance to the tag; write them into the lab notes. The lever-arm bound (roll x tag height) will be computed from this number; the 0.25 m in earlier notes is a guess.

## (d) Optional: ADRC lateral ESO compensation off by an existing parameter only?
Not examined in this round (dropped from the scope on 17 Nov): no answer, nothing implemented.
