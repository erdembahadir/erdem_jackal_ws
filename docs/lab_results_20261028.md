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

## 4. G2 and what followed (details: `analysis/lab_20261028/README.md`)

G2 (`run_20261028_134254_g2`, engaged 16:43:07-16:46:37) included hand tests by the operator: belt 1.0 km/h, console up / down steps
up to 2.4 km/h, an x pull, two y pushes. The second push latched a lateral-limit fault: the walk ran for 1.5 s, then the ramp, and
the robot stopped on the running belt. **16:46:16-16:46:35 was manual handling** (robot pushed / pulled / moved by hand) and is
excluded from the controller and fault evaluation. Findings, and the changes made the same day (tested in the sim, not yet on the robot):
* A 1.67 Hz limit cycle at every belt speed (lidar x +-15-25 mm, estimate worse than the lidar). Cause: lidar poses and wheel / IMU
  data misaligned by 0.19 s in the EKF, with the belt-speed estimate fed forward. Fixed by the EKF `lidar_time_offset` 0.19 (robot
  config). Confirmed by the offline replay of G2 and by reproducing the cycle in the sim with the misalignment injected.
* A lateral fault with a valid estimate stopped the robot on the running belt, and the walk held the disturbed heading. Fixed by
  `fault_track`: station keeping continues while the estimate is valid; the open-loop walk is used only when the estimate is invalid,
  holding the setpoint yaw.
* Controller mode flapped run / low_speed at 0.278 m/s: v_min_sched 0.15 with 0.05 hysteresis; feed-forward low-pass 0.3 s.

## 5. Belt speed: FTMS is not ground truth

**FTMS reports the console setpoint, not the belt speed**: `/treadmill/state` speed == target in all 301 samples of G2, and it jumps
when a console key is pressed. Measured belt speed (robot wheels - lidar dx/dt while driving) vs FTMS: 1.0 km/h -> 0.272 m/s (-2 %),
1.5 km/h -> 0.445 (+7 %), 2.4 km/h -> 0.733-0.740 (+10-11 %). Real ramps from wheels + lidar: **up +0.13-0.22 m/s^2, down
-0.20 / -0.21 m/s^2**. Consequences:
* The FTMS-derived ramps in this file and on 26 Oct (accel +0.10, console stop -0.14, console decrease "~2", key "FTMS >= 0.8") are
  setpoint ramps, not belt ramps. The safety-key value ~-0.44 m/s^2 is a stopwatch measurement and stands, but it is a single
  measurement.
* **Ground truth needs an independent belt-speed sensor.** Wheels + lidar works only while the robot is driving on the belt (wheels
  rolling); it reads 0 when the robot is held or slipping. Options: a measuring wheel / encoder on the belt surface or roller, an
  optical speed sensor under the deck, or the lidar on a belt marker with the robot off the belt. FTMS stays useful as the
  operator's record of the setpoint.
* Sim calibration: use ~0.15-0.2 m/s^2 both ways (wheels + lidar), not the FTMS values.

## 6. Fault envelope with the real belt deceleration (~0.20 m/s^2)

Since `fault_track`, the open-loop walk only runs when the estimate is lost. With a valid estimate the robot follows the belt down
when the key is pulled. Recomputed for the walk (`analysis/robot_bringup/walk_model.py`: fault at 0, alarm at 0.5 s (hold_time),
key pulled `key` s after the alarm, actuator delay 0.10 s / tau 0.086 s, worst over belt 0.278-0.5 m/s). Cells are forward /
rearward travel [m] against clearances 0.416 (hood) / 0.476 (rear); `!` = outside.

| walk | belt stop | key 0.5 s | 1.0 s | 1.5 s | 2.0 s |
|---|---|---|---|---|---|
| **1.5 s (set)** | **0.20** | 0.08 / 0.03 | 0.00 / 0.28 | 0.00 / **0.53 !** | 0.00 / **0.78 !** |
| 1.5 s | 0.44 (stopwatch key) | 0.31 / 0 | 0.06 / 0 | 0 / 0.19 | 0 / 0.44 |
| 2.0 s | 0.20 | 0.23 / 0 | 0.08 / 0.03 | 0 / 0.28 | 0 / **0.53 !** |
| 2.0 s | 0.44 | **0.56 !** | 0.31 / 0 | 0.06 / 0 | 0 / 0.19 |
| 2.5 s | 0.20 | **0.47 !** | 0.23 / 0 | 0.08 / 0.03 | 0 / 0.28 |

Per belt speed with 0.20 m/s^2 and the 1.5 s walk (rearward travel, key 1.0 / 1.5 / 2.0 s): 0.278 m/s 0.06 / 0.20 / 0.34 (all inside),
0.4 m/s 0.17 / 0.37 / **0.57**, 0.5 m/s 0.28 / **0.53** / **0.78**.
* If the key really stops the belt at ~0.20 m/s^2, the 1.5 s walk is safe at 0.278 m/s for key pulls up to ~2.5 s. At 0.4-0.5 m/s
  the key must come within ~1-1.5 s, or the robot goes off the rear (the tether is the mitigation).
* No single walk time covers both 0.20 and 0.44 m/s^2 for quick and slow pulls: 2.0 s is better at 0.20 but drives into the hood
  for a quick pull at 0.44. **Keep 1.5 s** until the key deceleration is measured against an independent belt-speed reference.
  Until then, estimate-loss faults at 0.4-0.5 m/s rely on a quick key pull plus the tether.

## 7. Robot build with A-C + viz relay, relay latency check (15:16-15:28 UTC)

Synced and built on the robot (5 packages, 27.9 s, `~/erdem_jackal_data/logs/build_151638.log`): fault_track, EKF
`lidar_time_offset` 0.19, v_min_sched 0.15 + hysteresis, feed-forward low-pass 0.3 s, viz_relay. Robot standing still on the stopped
belt (where G2 left it, x -0.409, y +0.023, yaw -1.9 deg), estimator live with today's reference (loaded, not re-captured), ZED up,
no controller, no motion. Per-scan latency (`~/erdem_jackal_data/estimator/latency_20261028_151741.csv`), 60 s per phase, 10.0 Hz,
valid 100 %:

| phase | latency mean / p50 / p95 / max [ms] | registration p95 [ms] |
|---|---|---|
| relay off | 43.0 / 42.8 / 46.4 / 50.9 | 15.7 |
| relay on + PC subscriber over Wi-Fi | 44.0 / 43.6 / 47.8 / 52.0 | 16.1 |
| relay off again | 43.1 / 42.8 / 46.6 / 54.1 | 15.8 |

Relay cost +1.0 ms mean, +1.3 ms p95: pass (BRINGUP: rise < 3 ms, p95 < 50 ms), with 2.2 ms margin left to 50 ms. Bandwidth received by the
PC over the lab Wi-Fi (zenoh): cloud 17.2 kB x 5.1 Hz (1461 points) + markers 2.9 kB x 5.1 Hz + tf = **0.105 MB/s** (target < 0.5).
ZED running: p95 46.4-46.6 ms live, vs 45.2 ms on 26 Oct without the ZED (Recording B replay). Different conditions (live vs replay),
so treat ~+1 ms as a rough ZED effect.
