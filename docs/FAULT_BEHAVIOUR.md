# Fault behaviour on the real belt (safety_supervisor, `fault_mode: walk`)

## Why not zero velocity

On a running belt, zero wheel speed means the belt carries the robot backwards at belt speed. From x0 = +0.03 m the robot's rear
(0.508 m long) is 0.476 m from the rear belt end: 1.7 s at 0.278 m/s, 0.95 s at 0.5 m/s. The belt cannot be stopped from the PC:
FTMS writes are disabled. Only the safety key or the console stops it, and slowly (-0.14 m/s^2, so 0.5 m/s needs 3.6 s and
0.89 m). A stop from 0.5 m/s with the robot standing still always ends off the belt. On a fault the robot therefore keeps walking
at the belt speed while a person pulls the key.

## Exact behaviour

Config: `erdem_treadmill_control/config/control_robot.yaml`. Code: `src/safety_supervisor_node.cpp`.

| trigger | what happens |
|---|---|
| estimate invalid or stale (> 0.3 s), or controller silent (> 0.2 s) | **hold** (recoverable): v = belt-speed estimate, w = gyro heading hold. Valid data again within `hold_time` 0.5 s gives a `resume` with no fault. Otherwise the fault latches (`estop,hold_timeout_<cause>`). The fault start is the hold start. |
| position limit (footprint within 5 cm of the hood or the rear belt end, within 5 mm of a side edge) | the fault latches immediately (`estop,longitudinal_limit` / `lateral_limit`) |

After the fault latches (only if the controller was engaged), the supervisor status shows the phase, also published as
`/treadmill/supervisor_event`:

1. `fault_walk`: v = belt-speed estimate. While the estimate is still valid (limit and watchdog faults) this is the live EKF value,
   so it follows the belt down when the key is pulled. With the estimate invalid it is the last valid value. w = -heading_kp *
   (gyro-integrated heading change since the fault start), using the platform IMU minus the EKF gyro bias, clamped to w_max.
   No gyro for 0.2 s gives w = 0. Lasts until `fault_walk_time` (3.0 s) after the fault start.
2. `fault_ramp`: v ramps to 0 at `fault_ramp_decel` (0.5 m/s^2), w = 0.
3. `fault_stopped`: zero command at the lowest twist_mux priority.

* **Teleop overrides everything**: joystick / interactive marker / rc have a higher mux priority. Any teleop message also ends the walk
  (`fault_teleop`: zero command from then on, so the robot does not resume walking when the joystick is released).
* The walk runs whatever the controller's mode (disengaging does not stop it). The console's `x` (reset) ends it, and it is refused
  while `fault_walk` / `fault_ramp` runs and `/treadmill/state` does not show a stopped belt.
* The console shows `!!! PULL THE SAFETY KEY !!!` in red, with the bell, for every fault phase (and for a stop-mode `estop`).
  The alarm starts when the fault latches: immediately for a limit fault, after `hold_time` (0.5 s) for an estimate or controller
  fault. `hold` is shown in the status line but is not an alarm.
* While disengaged (monitor) a limit only latches the estop with a zero command, as before. The robot is then not under our control.
* `/treadmill/estop_request` is still published. Nothing on the real robot acts on it; the sim belt stops on it.
* `fault_mode: stop` (default, control.yaml) is the old behaviour (hold, then zero). The sim evaluations use it.

## Choosing fault_walk_time

`analysis/robot_bringup/walk_model.py` is a 1-D model (fault at t=0, belt 0.278-0.5 m/s, key pulled at alarm + t_r, belt
decelerating at a_key afterwards). Worst forward / rearward excursion in metres, against the limits 0.416 (hood) / 0.476 (rear):

| a_key | walk / ramp | key 0.5 s | 1 s | 2 s | 3 s |
|---|---|---|---|---|---|
| 0.14 (measured console stop) | **3.0 s / 0.5** | 0.39 / 0 | 0.22 / 0 | 0.02 / 0.39 | 0 / **0.89 off** |
| 0.14 | 2.0 s / 0.5 | 0.10 / 0.14 | 0.02 / 0.39 | 0 / **0.89 off** | off |
| 0.3 | 3.0 s / 0.5 | **0.83 hood** | **0.58 hood** | 0.09 / 0 | 0 / 0.42 |
| 0.3 | 2.0 s / 0.5 | 0.33 / 0 | 0.09 / 0 | 0 / 0.42 | off |

* With the measured -0.14 m/s^2, 3 s is right if the key is pulled 0.5-2 s after the alarm. It fails if nobody pulls the key within
  about 2.5 s, and nothing on the robot can prevent that.
* **If the safety key stops the belt faster than the console** (unmeasured, open item of 26 Oct), a 3 s walk drives the robot
  into the hood when the key is pulled quickly. Measure it before G2 (BRINGUP pre-gate P2). If a_key > 0.2 m/s^2, use
  `fault_walk_time` 2.0.
* Sim check (`validate_robot_launch.py --case dropout`, belt 0.4, sim belt decel 0.5 m/s^2, key after 0.9 s): walk, ramp and stop
  as designed, but the robot reached x = +0.471, 2.5 cm past the hood limit. That is the a_key = 0.5 row of the model; the sim belt is
  3.6x faster than the real one.
* An estimate fault walks open loop on the frozen belt-speed estimate, so its error adds up at (v_b error) x 3 s: 1 cm per 3 mm/s.

## Tests

* `test/test_supervisor_fault_walk.py` (sim time, real supervisor binary): dropout -> hold -> walk at 0.3 for 3 s -> ramp at
  0.5 m/s^2 -> stopped; short dropout recovers without a fault; limit walks immediately; silent controller walks; gyro heading
  hold acts against a turn; teleop ends the walk.
* `analysis/robot_bringup/validate_robot_launch.py`: the robot launch files end to end in the sim (namespace j100_0000).
