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

## 8. G2c and G2r with the fixes (lidar_time_offset 0.19, v_min_sched 0.15 + hysteresis, FF low-pass 0.3 s, fault_track)

Bags copied to the PC and verified (md5 identical, every message read): `run_20261028_154011_g2c` (100 s), `run_20261028_153119_g2r`
(356 s), latency CSVs. Analysis and plots: `analysis/lab_20261028/` (`compare_g2c.py` -> `g2c_vs_g2.md/.png`, `analyse_g2r.py` ->
`g2r_segments.md`, `g2r_overview.png`, `g2r_fault_track.png`). x, y, yaw from the lidar pose.

**G2c (clean, nobody touching): the 1.67 Hz oscillation is gone.**

| | G2 steady 0.278 (100-124 s), before | **G2c steady 1.0 km/h (40-90 s), after** | G2c engaged, belt 0 (10-23 s) |
|---|---|---|---|
| duration [s] | 24 | 50 | 13 |
| x err RMS / std [mm] (lidar) | 9.5 / 9.5 | 2.0 / 2.0 | 28.1 / 27.7 |
| x err mean [mm] | +0.4 | -0.0 | +4.8 |
| x err peak [mm] | -29.1 | -6.8 | +70.6 |
| 1-2.5 Hz band amplitude of x [mm] | 14.38 | 2.18 | 1.30 |
| peak frequency in 1-2.5 Hz [Hz] | 1.67 | 1.30 | 1.46 |
| y RMS / peak [mm] | 2.7 / +6.7 | 1.5 / +4.7 | 1.9 / +5.6 |
| yaw RMS / peak [deg] | 0.15 / -0.44 | 0.14 / -0.43 | 0.04 / -0.11 |
| estimate x std [mm] | 22.9 | 2.1 | 27.6 |
| estimate vs lidar x RMS [mm] | 15.6 | 1.6 | 1.1 |
| vb_hat mean / std [m/s] | 0.273 / 0.0463 | 0.267 / 0.0057 | 0.000 / 0.0067 |
| belt from wheels - lidar [m/s] | 0.272 | 0.267 | 0.001 |
| v_cmd std [m/s] | 0.0510 | 0.0058 | 0.0733 |
| w_cmd std [rad/s] | 0.0054 | 0.0046 | 0.0010 |
| wheel speed std [m/s] | 0.0423 | 0.0063 | 0.0374 |
| IMU acc x std [m/s^2] | 0.711 | 0.158 | 0.220 |
| controller mode run [%] | 66 | 100 | 0 |
| mode switches | 81 | 0 | 0 |
| v saturated [%] | 0 | 0 | 0 |
| estimate valid [%] | 100 | 100 | 100 |

* At 1.0 km/h: x error RMS 9.5 -> 2.0 mm, peak -29 -> -7 mm. The 1-2.5 Hz band of x drops 14.4 -> 2.2 mm with no peak at 1.67 Hz.
  vb_hat std 0.046 -> 0.006 m/s, command std 0.051 -> 0.006 m/s, IMU 0.71 -> 0.16 m/s^2 (no more shaking). Estimate vs lidar 15.6 ->
  1.6 mm. Controller mode 100 % run with 0 switches (before: 66 %, 81 switches).
* Belt real speed 0.267 m/s for FTMS 1.0 km/h.
* Belt start 0 -> 0.27: peak about -57 mm (G2c) / -60 mm (G2r), settles within ~5 s. Same as G2 (-58 mm): the feed-forward lag at
  start (EKF + 0.3 s filter) is inside the 10 cm abort but the largest error of a clean run.

**New finding: integrator windup while the platform e-stop is active.** In both runs the controller was engaged while the
robot's e-stop was latched (G2c 8.2-12.2 s, G2r 109.9-163.7 s). The mux was locked and the wheels did not move, but the PI kept
integrating the error. In G2c (robot 35 mm behind the setpoint) the command wound up to 0.19 m/s, and when the e-stop was released
the robot lurched ~10 cm forward (overshoot +67 mm, settled in ~4 s). G2r: small error, small jolt (-15 mm). Proposal (not
implemented): refuse engage and freeze the integrators while `/j100_0948/platform/emergency_stop` is true, and flag "command but
no wheel motion".

**G2r (with manual tests): fault_track on the real robot.** Segments from the data (`g2r_segments.md`). Steady 0.27 and 0.40 m/s:
x RMS 1.7 / 2.2 mm, y 1.6 / 1.7 mm, yaw 0.14 deg, 100 % run mode. FTMS "2.7 km/h" was really **0.79 m/s > v_max 0.7**: saturation
again, x error -212 mm (above the BRINGUP 1.8 km/h limit). The console decreases back to 0.27 were followed (real deceleration as
measured before). Disturbances recovered: push at 290 s (x -32, y +21 mm, yaw -2.7 deg, back within 3 s), knocks at 302-306 s (x -26
mm, back within 3.4 s).

fault_track (18:36:14.40-18:36:43.06 local):
* Trigger: lateral push to y -35 mm, yaw +7 deg -> `lateral_limit` at 18:36:14.40, estimate valid.
* Station keeping continued. The supervisor forwarded the controller's command (|difference| <= 0.034 m/s, the acceleration limit;
  w 0.0002 rad/s). y back within +-10 mm in ~0.4 s, yaw < 1.3 deg in ~1.5 s, x (peak -38 mm) in ~1.2 s. Then 18 s of normal holding
  incl. more manual disturbances (x RMS 2-4 mm in the quiet parts). Under G2 rules the same push would have stopped the robot on
  the running belt.
* Belt stopped from the console (setpoint 0.417 -> 0 over 317.4-320.3 s). vb_hat and wheel speed < 0.05 m/s continuously from
  18:36:42.06 -> `fault_stopped` exactly 1.0 s later (18:36:43.06) as designed. Final x -0.003 m (error -33 mm), y +0.1 mm. During
  the stop the error went +49 mm (the feed-forward lagging the belt) and the PI then reversed (-0.094 m/s) to -35 mm.
  `fault_stopped` froze that position, which is harmless with the belt stopped.

## 9. Console and RViz fixes (after the session)

* Console `r` was refused with "belt is running (0.28 m/s, target 0.28)" on a stopped belt, because FTMS reports the console setpoint.
  The FTMS-based refusal is removed. It is now a warning; the localizer's onboard stillness check (consecutive scans + IMU) refuses
  the capture itself. The reset refusal during fault phases still uses FTMS (conservative); it can only refuse more.
* Console crash on exit (rclpy shut down twice): shutdown is now idempotent (`rclpy.try_shutdown()`, guarded destroy). The crash did not
  reproduce on the PC (q / Ctrl-C, no zenoh), so check on the next live session. Same change in viz_relay and latency_monitor.
* RViz `treadmill_robot.rviz`: point cloud style Points, 3 px.

## 10. E-stop windup fix (implemented 2 Nov, sim only, not on the robot yet)

The proposal of section 8. `platform_estop_topic` on the controller and the supervisor (`control_robot.launch.py`). Engage is refused while
the e-stop is true or never heard. True while engaged: no control cycle runs (integrators frozen), the controller publishes zero (not silence,
which would trip the watchdog) and the supervisor output is zero in every state. Release: integrators reset, re-entry, supervisor output
from the wheel speed. Console: `ROBOT E-STOP`, `COMMAND BUT NO WHEEL MOTION` (|v_cmd| > 0.05 m/s, wheels < 0.03 m/s, > 1 s).

Sim: `analysis/robot_bringup/validate_estop.py`, on the real topic (the sim's twist_mux has the robot's e_stop lock, the wheels really stop).
G2c reproduced: belt 0, robot 35 mm behind the setpoint, e-stop 4 s, release.

| | without the gate (`--no-gate`) | with the gate | G2c on the robot, 28 Oct |
|---|---|---|---|
| v_cmd during the e-stop [m/s] | up to +0.169 | 0 | up to 0.19 |
| peak command after the release [m/s] | +0.171 | +0.057 | |
| overshoot past the setpoint [mm] | +48.9 | +8.9 | +67 |
| back within 10 mm after [s] | 3.9 | 0.8 | ~4 (settled) |

Belt 0.4 m/s, e-stop 1.2 s (sim wheels stop after the platform's command timeout; carried back 116 mm): output 0.066 m/s 0.2 s after the
release (a_max 0.5, from the wheels at +0.005), no fault, back at the setpoint, peak forward +20 mm. The robot's e-stop topic comes at ~1 Hz
(101 messages in the 100 s G2c bag), so the gate can act up to ~1 s late: at most ~1 s of integration before the freeze (cleared on release).
