# Lab day results, 2026-10-28 (Jackal j100-0948, lab treadmill): first station-keeping bring-up

Robot on lab Wi-Fi 192.168.1.6. Workspace synced and built on the robot at 13:19 UTC (`--packages-up-to erdem_treadmill_control
erdem_treadmill_estimator erdem_treadmill_tools`, 5 packages, 22.5 s, preflight clean; `~/CHANGES_BY_ERDEM.md`). Procedure:
`docs/BRINGUP.md`. Robot config: `control_robot.yaml` (longitudinal wn 1.0 / zeta 0.9, lateral wn 1.0 / zeta 0.8, |v| <= 0.7 m/s,
|w| <= 0.5 rad/s, a <= 0.5 m/s^2, fault_mode walk, fault_walk_time 1.5 s). Belt re-measured: walking surface 1.40 x 0.50 m (3.5 cm
clearance per side for the 0.43 m robot). Times are UTC (robot clock).

## 1. Real twist_mux (read-only, `/etc/clearpath/platform/config/twist_mux.yaml`)

Controller input `cmd_vel` priority 1, timeout 0.5 s; joy_teleop 10, twist_marker_server 8, rc_teleop 12; locks
platform/emergency_stop 255, platform/safety_stop 254. Same as the configuration control_robot.launch.py assumes.

## 2. Belt ramps (belt empty; values for the fault-walk envelope and the sim calibration)

| change | value | source |
|---|---|---|
| acceleration, console 1.5 -> 9 km/h | +0.10 m/s^2 over 20 s | FTMS, reliable |
| safety key, from 3 km/h (0.83 m/s) | ~-0.44 m/s^2 (1.88 s to standstill) | stopwatch; FTMS >= 0.8, coarse |
| console stop | -0.14 m/s^2 | 26 Oct |
| console speed decrease 10 -> 3 km/h | ~-2 m/s^2 (2.78 -> 0.83 m/s in ~1 s; visually ~1 s) | FTMS + visual |

Consequences: fault_walk_time 3.0 -> 1.5 s (envelope in `docs/FAULT_BEHAVIOUR.md`: key pulls 0.5-2 s after the alarm stay on
the belt up to 0.5 m/s at 0.44 m/s^2). Late-pull rear risk mitigated by a slack tether to the handrail. Console speed decreases
are not allowed with the robot on the belt (up-steps only, down only with the console STOP). The sim ramp (0.5 m/s^2 both ways)
is not changed yet; the real values are noted in `treadmill.yaml`.

## 3. G1, engage with the belt stopped

Bags: robot `~/erdem_jackal_data/bags/run_20261028_133425_g1`, `run_20261028_133722_g1b`.

**G1 (`run_..._133425_g1`) is not a valid run: the robot's emergency stop was active (motors off) for the whole bag.**
`/j100_0948/platform/emergency_stop` was `True` in all 95 messages. The twist_mux was locked (e_stop lock, priority 255), so it published nothing on
`platform/cmd_vel` (0 messages) while the supervisor published 2838 commands (engaged 27.46-84.22 s, disengaged by the user).
This is not a recorder gap. **G1b is the valid G1.**

**G1b (`run_..._133722_g1b`)**: e-stop released (`emergency_stop` `False` in all 74 messages). Engaged 4.58-67.36 s (62.8 s),
disengaged by the user; supervisor `normal` throughout, no supervisor event, estimate valid 100 %, controller in `low_speed` mode
(belt 0: x and heading held, y not controlled), no saturation.

| error while engaged | mean | std | min | max |
|---|---|---|---|---|
| x [mm] | +0.00 | 0.79 | -2.60 | +2.42 |
| y [mm] | +0.49 | 0.30 | -0.14 | +1.37 |
| yaw [deg] | +0.00 | 0.01 | -0.03 | +0.04 |

* Commanded v -0.0117 .. +0.0079 m/s, w -0.0010 .. +0.0007 rad/s; supervisor output and mux output identical (3139 messages each).
* Wheels essentially still: |wheel speed| < 1 mm/s for 83 % of the time, net wheel travel 0.4 mm over 62.8 s.
* No significant stick-slip. Commands of a few mm/s sit below the wheels' breakaway, so the x error wanders by +-1-2.6 mm over
  several seconds before a short wheel movement corrects it (x std 0.79 mm vs 0.4 mm estimator noise at rest). No growing
  oscillation. Expected to disappear with the belt running (wheels turning continuously).
* Pass against the G1 criteria (|x|, |y| < 1 cm, robot stays put).

`/treadmill/estop_request` (both bags): only `False`. The supervisor publishes it each time it starts commanding after an engage
(the "estop cleared" signal: G1 at 27.464 s, G1b at 4.583 s). G1b also has the stored copy of the previous value at 0.026 s
(the topic is latched, transient local). No `supervisor_event` because events are only emitted for hold / resume / estop / fault phases,
and there were none.

## Open items

* IMU-based belt-slowing detection to end the fault walk (`docs/FAULT_BEHAVIOUR.md`); not built.
* Hood (console) distance; sim belt ramp calibration (section 2); lag of the belt-speed estimate under a key stop.
