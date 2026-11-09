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

After the fault latches (only if the controller was engaged) the phase depends on whether control is still possible. It is
shown as the supervisor status and published on `/treadmill/supervisor_event` (since 28 Oct, after G2: a lateral limit with a valid
estimate had stopped the robot on the running belt, and the walk had held the heading the push produced):

1. **`fault_track`** (estimate valid: position limits, silent controller). Station keeping continues with no time limit. The
   supervisor forwards the controller's command, and the controller keeps its integrators running in this phase. If the controller
   is silent, the supervisor runs a fallback law on the estimate: v = (v_b_hat - kp_x (x - x_sp)) / cos(yaw) and
   w = -2 zeta wn yaw_err - (wn^2 / v_b_hat) y_err (y only above 0.15 m/s), with kp_x 1.0, wn 1.0, zeta 0.8 and no integrators,
   toward the setpoint (y = 0, yaw = 0). It ends with `fault_stopped` when the belt-speed estimate and the wheel speed have both
   stayed below 0.05 m/s for 1 s (the key or console has stopped the belt). If the estimate is lost, it switches to the walk.
2. **`fault_walk`** (estimate invalid: control really impossible). Open loop at the last valid belt-speed estimate. Heading is
   held at the **setpoint yaw**: last valid estimate yaw, propagated with the bias-corrected platform gyro;
   w = -heading_kp (yaw - yaw_sp), clamped to w_max; no gyro for 0.2 s gives w = 0. It lasts until `fault_walk_time` (1.5 s) after
   the fault start; a valid estimate again returns to `fault_track`.
3. `fault_ramp`: v ramps to 0 at `fault_ramp_decel` (0.5 m/s^2), w = 0 (a valid estimate returns to `fault_track`).

Acceleration and speed limits in the fault phases (9 Nov): `fault_track`, `fault_walk`, `fault_teleop` and `fault_stopped` use
`limits.fault_a_max` (0.5 m/s^2) and `limits.fault_v_max` (0.7 m/s) from control_robot.yaml, not the normal-operation
`limits.a_max` / `v_max` of the profile (tuned: 1.9 m/s^2, 1.0 m/s). So raising the normal limits does not change any fault
behaviour described here (test/test_fault_limits_unchanged.py: static and on the running supervisor). Unset (-1): the normal
limits, as before.

Braking-distance velocity barrier (10 Nov, every phase with a valid estimate, include/erdem_treadmill_control/barrier.hpp):
- **What it does:** near the hood and the rear end the output wheel speed is capped so that the lab-frame speed toward
  that edge can still be braked to zero before the footprint is closer than d_min (5 cm). The braking assumes
  a_brake 1.5 m/s² after T_d 0.25 s.
- **Where it acts:** after the phase's own acceleration limit, so it also caps fault_track's forwarding of a faulty
  controller command.
- **What else stays:** every other part of the fault behaviour is unchanged. It does not act on the joystick (twist_mux)
  or with an invalid estimate (fault_walk).
- **Evidence:** Gazebo runaway with the output forced to +v_max, -0.2 or 0: closest approach 3.4-4.4 cm
  (analysis/comparison_gz/results/phase4_tuned_gz.md).

Lateral barrier (10 Nov, every phase with a valid estimate, barrier.hpp `lateral_barrier`):
- **The requirement:** keep the yaw-rotated footprint >= 5 mm from both side edges. It changes **only w**: it never touches
  or increases the longitudinal command, and it may override w to turn the robot away from an edge.
- **Why the corner swing matters:** sideways drift is y_dot = v sin(psi), but the swing of the footprint's corners when the
  robot turns matters as much. At y 0 the corners reach the edge at about 7.6 deg of yaw.
- **How:** every 20 ms each candidate w is checked by a prediction from the estimate (y_hat, psi_hat):
  - the supervisor's own outputs still in the actuator pipeline;
  - then the candidate held 0.1 s;
  - then a turn back to heading 0.
- **Yaw-response model** (sysid w_cmd → IMU, taken ~20 % beyond):
  - dead time 0.12 s, first-order lag 0.15 s;
  - the platform's 4.0 rad/s^2;
  - yaw gain 0.85-1.25 (sim 1.22, robot 0.89-0.93), worst case in each phase.
- **The choice:** the admissible w closest to the command is used. If none is admissible, the w that keeps the most margin
  (turning away).
- **Margin target:** the prediction targets 8 mm. In Gazebo the actual approach overshoots it by up to ~3 mm.
- **Evidence, Gazebo:** w forced to +-w_max at 1.0 and 1.5 km/h, both profiles: the closest side approach is 6.3-8.9 mm.
  It never activated in the tuned protocol runs, the y step included.
4. `fault_stopped`: zero command at the lowest twist_mux priority, latched until reset.

* **Teleop overrides everything while it lasts**: joystick / interactive marker / rc have a higher mux priority. A teleop message
  disengages the controller. During a fault phase the supervisor gives way (`fault_teleop`, zero at the lowest priority).
* **Teleop release on a running belt (since 7 Nov 2026, walk mode).** The release is detected when no teleop message has
  arrived for `teleop_release_timeout` (0.5 s, the twist_mux timeout). The supervisor then checks the belt:
  - **Running and estimate valid** (belt-speed estimate > `belt_stop_speed` 0.05 m/s): `estop,teleop_release` →
    **`fault_track`**. Station keeping continues on the fallback law (the controller is disengaged) or on the
    controller's command, with the alarm. It ends latched in `fault_stopped` once the belt is seen stopped, or on the reset.
  - **Running and estimate invalid** (wheel speed > 0.05 m/s is the proxy): **`fault_walk`** at the last belt-speed
    estimate, then the ramp.
  - **Stopped:** zero, as before. In a fault phase it stays `fault_teleop`; otherwise nothing happens.

  With a valid estimate the decision rests on the belt-speed estimate alone. Wheel speed alone would also fire when the
  robot is positioned with the joystick on a stopped belt, and the robot would then drive back to the setpoint by itself.
  Until 7 Nov the supervisor commanded zero after every teleop, and the belt carried the robot off the rear end
  (`analysis/comparison_gz/results/p0_validation.md`).
* **Joystick rule on a running belt (lab sheets, 7 Nov):** only in an emergency, only to drive forward, never held
  neutral; KEY pulls the safety key first, then the joystick operator keeps the robot driving forward at about belt speed
  until the belt has stopped. Mandatory at 1.5 km/h. The supervisor's recovery cannot undo the time the wheels spend near
  zero: the joystick held still, the 0.5 s mux timeout, and the climb back to belt speed at a_max. At 1.5 km/h, a
  joystick held neutral for 0.5 s still ends 4.4 cm (PID) / 5.7 cm (SMC) past the rear end in the sim (teleop sim case,
  `analysis/teleop_release/README.md`). No faster recovery acceleration is used: wheel slip on the belt is not modelled.
* The fault phases run whatever the controller's mode (disengaging does not stop them). The console's `x` (reset) ends them; it is
  refused while `fault_track` / `fault_walk` / `fault_ramp` runs and `/treadmill/state` does not show a stopped belt.
* The console shows `!!! PULL THE SAFETY KEY !!!` in red, with the bell, for every fault phase (and for a stop-mode `estop`).
  The alarm starts when the fault latches: immediately for a limit fault, after `hold_time` (0.5 s) for an estimate or controller
  fault. `hold` is shown in the status line but is not an alarm.
* While disengaged (monitor) a limit only latches the estop with a zero command, as before. The robot is then not under our control.
* Robot e-stop (`platform/emergency_stop`, mux locked), not a supervisor fault: engage refused; while engaged the controller holds zero with its integrators frozen, the supervisor output is zero in every state including the fault phases (their timers keep running), and after the release control restarts from the wheel speed with the integrators reset (lab_results_20261028.md section 10).
* `/treadmill/estop_request` is still published. Nothing on the real robot acts on it; the sim belt stops on it.
* `fault_mode: stop` (default, control.yaml) is the old behaviour (hold, then zero). The sim evaluations use it.

## Choosing fault_walk_time (safety key measured 28 Oct; since fault_track it only applies to an invalid estimate)

Belt ramps: safety key **~-0.44 m/s^2** (stopwatch 1.88 s from 0.83 m/s; FTMS says >= 0.8, coarse), console stop -0.14,
console speed decrease ~-2 (sharp, so down-steps are not allowed in BRINGUP), acceleration +0.10. The key is above 0.2 m/s^2,
so `fault_walk_time` was set to 2.0 s (BRINGUP P2 rule) and then, from the envelope below, to **1.5 s** (decision 28 Oct; was 3.0).
The rear risk of a late key pull is mitigated physically by a slack tether from the robot to the treadmill handrail.

`analysis/robot_bringup/walk_model.py` is a 1-D model, x' = v_robot - v_belt. The fault starts at t = 0. The alarm comes at
0.5 s for an estimate or controller fault (hold_time) and at 0 s for a limit fault. The robot walks at the frozen belt speed v0 and
then ramps at 0.5 m/s^2, through the measured actuator (delay 0.10 s, tau 0.086 s). The key is pulled `key` s after the alarm and
the belt then decelerates at a_key. Cells are worst forward / rearward travel in metres. Clearances at x0 = +0.03: **hood 0.416,
rear 0.476** (hood assumed at the belt front edge, not yet measured). `!` = out of the clearance.

Estimate / controller fault (open loop, the realistic worst case), fault_walk_time 2.0 s (previous setting):

| belt v0 | a_key | key 0.5 s | 1.0 s | 1.5 s | 2.0 s |
|---|---|---|---|---|---|
| 0.278 | 0.44 | 0.32 / 0 | 0.18 / 0 | 0.04 / 0 | 0 / 0.10 |
| 0.278 | 0.8 | 0.36 / 0 | 0.22 / 0 | 0.08 / 0 | 0 / 0.06 |
| 0.3 | 0.44 | 0.34 / 0 | 0.19 / 0 | 0.04 / 0 | 0 / 0.11 |
| 0.3 | 0.8 | 0.39 / 0 | 0.24 / 0 | 0.09 / 0 | 0 / 0.06 |
| 0.4 | 0.44 | **0.45 !** | 0.25 / 0 | 0.05 / 0 | 0 / 0.15 |
| 0.4 | 0.8 | **0.53 !** | 0.33 / 0 | 0.13 / 0 | 0 / 0.07 |
| 0.5 | 0.44 | **0.56 !** | 0.31 / 0 | 0.06 / 0 | 0 / 0.19 |
| 0.5 | 0.8 | **0.69 !** | **0.44 !** | 0.19 / 0 | 0 / 0.07 |

Same with fault_walk_time **1.5 s (current setting)**:

| belt v0 | a_key | key 0.5 s | 1.0 s | 1.5 s | 2.0 s |
|---|---|---|---|---|---|
| 0.278-0.3 | 0.44 / 0.8 | <= 0.24 / 0 | <= 0.09 / 0 | 0 / <= 0.11 | 0 / <= 0.26 |
| 0.4 | 0.44 | 0.25 / 0 | 0.05 / 0 | 0 / 0.15 | 0 / 0.35 |
| 0.4 | 0.8 | 0.33 / 0 | 0.13 / 0 | 0 / 0.07 | 0 / 0.27 |
| 0.5 | 0.44 | 0.31 / 0 | 0.06 / 0 | 0 / 0.19 | 0 / 0.44 |
| 0.5 | 0.8 | **0.44 !** | 0.19 / 0 | 0 / 0.07 | 0 / 0.31 |

Reading:
* **With 2.0 s, belt <= 0.3 m/s (G1, G2, G3 at 0.3) is inside the envelope for any key pull 0.5-2 s after the alarm**, at both
  0.44 and 0.8 m/s^2.
* **With 2.0 s at 0.4-0.5 m/s, a quick key pull (0.5 s after the alarm) drives the robot into the hood**: the belt has stopped
  while the robot still walks. The safe window there is about 1.0-2.5 s (0.44 m/s^2).
* **With 1.5 s, the whole 0.5-2 s window is inside the envelope at 0.44 m/s^2 for every speed up to 0.5**. At 0.8 m/s^2, 0.5 m/s
  and a 0.5 s pull it is 2.4 cm over. The cost is a smaller rear margin when the key is late: 0.44 m at 2 s, off at 2.5 s.
* No fixed walk time covers both a very quick and a late key pull at 0.5 m/s. The spread in the key timing (1.5 s x 0.5 m/s =
  0.75 m) is about the whole belt clearance (0.89 m). Possible fixes: detect the belt deceleration with the IMU accelerometer
  during the walk (the robot is accelerated forward by a_key) and stop the walk then; or keep the first runs at <= 0.3 m/s.
* Limit and controller-silent faults keep a valid estimate. Their walk uses the live belt-speed estimate and follows the belt
  down, so the tables (frozen v0) are pessimistic for them.
* **Engaged abort** (no fault, KEY pulls, the controller follows the belt down at most a_max 0.5): forward travel 0.15 m at
  0.3 m/s and 0.24-0.34 m at 0.5 m/s (a_key 0.44-0.8, assuming a 0.3 s lag of the belt-speed estimate, not measured). Inside the
  0.416 m hood clearance.
* Sim check (`validate_robot_launch.py --case dropout`, 3.0 s walk, belt 0.4, sim belt decel 0.5, key after 0.9 s): the robot
  reached x = +0.471, 2.5 cm past the hood limit. That matches the model's 3 s row. The sim belt ramp (0.5 symmetric) is not
  calibrated yet: real accel +0.10, console decrease ~-2, console stop -0.14, key ~-0.44 m/s^2 (treadmill.yaml comment).
* An estimate fault walks open loop on the frozen belt-speed estimate, so its error adds up at (v_b error) x walk time.

## Open items

* **IMU-based belt-slowing detection** (later, not built): during the walk the belt's deceleration accelerates the robot forward
  over the ground at a_key (0.44 m/s^2 for the key), which the platform accelerometer can see. End the walk (ramp to zero) when it is
  detected. This removes the dependence on the key timing that no fixed walk time can cover at 0.5 m/s.
* Hood distance not measured (hood assumed at the belt front edge, x = +0.70).
* Lag of the EKF belt-speed estimate under a fast belt deceleration (assumed 0.3 s in the engaged-abort numbers).

## Tests

* `test/test_supervisor_fault_walk.py` (sim time, real supervisor binary): dropout -> hold -> walk at 0.3 for 3 s (test parameter) -> ramp at
  0.5 m/s^2 -> stopped; short dropout recovers without a fault; lateral limit keeps forwarding the controller far beyond the walk
  time; fault_track ends (latched) when the belt is seen stopped; silent controller -> fallback law (v and steering toward y = 0);
  walk turns back to the setpoint yaw; walk returns to fault_track when the estimate is back; teleop gives way while active; a teleop release on a running belt
  enters fault_track / fault_walk (7 Nov).
* `analysis/robot_bringup/validate_robot_launch.py`: the robot launch files end to end in the sim (namespace j100_0000); case
  `lateral` (y push to the side limit at 0.4 m/s): fault_track, steered back to |y| < 1 mm, fault_stopped after the belt stopped,
  robot stayed on the belt.
