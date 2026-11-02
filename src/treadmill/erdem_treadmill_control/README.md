# erdem_treadmill_control

Station keeping of the Jackal on the treadmill: controllers (pluginlib) + safety supervisor. The estimate comes
from `erdem_treadmill_estimator` (`/treadmill/estimate`); the belt speed is **never** read from the treadmill or
Gazebo (see the project framing in `../README.md` and `../erdem_treadmill_estimator/test/test_no_belt_inputs.py`,
which also checks this package).

```
/treadmill/estimate --> controller_node --/treadmill/cmd_vel_raw--> safety_supervisor --/<ns>/cmd_vel--> robot
                         |  (pluginlib: pid | ff_only)                |  limits, hold-then-estop
                         +--> /treadmill/control_debug                +--> /treadmill/estop_request (Bool)
```

* `controller_node` (50 Hz): `ControllerBase::compute(ControlInput, dt) -> ControlOutput` (v, w + debug terms).
  Plugins `pid` and `ff_only` (`src/controllers.cpp`). Select with the parameter `controller`, or the service
  `~/set_controller` (integrators are reset on a change). Gains are dynamic parameters read every cycle
  (`ros2 param set /controller_node pid.kp_x 2.0`). Setpoint (x, y, yaw) = (0, 0, 0) in the treadmill frame,
  `~/set_setpoint`. `~/reset` clears the integrators. Debug topic `/treadmill/control_debug`: errors, v_b_hat, FF/P/I
  terms, saturation flags, active controller, mode (`run` | `low_speed` | `ff` | `invalid`).
  Without a fresh valid estimate (older than 0.2 s) it publishes nothing and the supervisor's watchdog takes over.
* `safety_supervisor` (50 Hz): sits between controller and robot. Limits v in [-0.2, 1.2] m/s, |w| <= 1 rad/s,
  |dv/dt| <= 1 m/s^2. If the estimate is invalid or the controller silent (> 0.2 s): hold v = the last
  feed-forward belt speed estimate, w = 0 for `hold_time` = 0.5 s (zero wheel speed on a moving belt would carry the
  robot off), then `estop_request = true` and zero command (latched until `~/reset_estop`). Position limits on the
  estimate are geometric (`geometry.*`, `margins.*` in `config/control.yaml`): margin between the yaw-rotated robot
  footprint (0.508 x 0.43 m with fenders) and the rear belt end (x = -0.70), the motor hood (x = +0.70, first obstacle in
  front) and the belt side edges (y = +-0.26): warning below 10 cm (x) / 15 mm (y), estop below 5 cm (x) / 5 mm (y).
  Commands are filtered and forwarded **on arrival** (event-driven, no added latency); the 50 Hz timer is only the
  watchdog (no command for 0.2 s -> hold, then estop). It publishes nothing until the loop is closed
  (valid estimate + first controller command). It publishes `/treadmill/estop_request` and reads no belt-speed
  source; the sim's `treadmill_interface` stops the belt with its normal ramp when the request arrives.
* **Engage / disengage.** The controller starts disengaged (no command; the supervisor only watches the position limits and
  reports `monitor` on `/treadmill/supervisor_status`, an estop request still stops the belt and commands zero at the lowest
  twist_mux priority). `/treadmill/controller/engage` (`std_srvs/SetBool`) engages: refused unless the estimate is valid, the
  supervisor is not in hold/estop and the robot is within `engage.max_ex/max_ey/max_eyaw` (0.15 m, 0.08 m, 0.35 rad) of the
  setpoint. Engage resets the integrators, uses the bumpless re-entry (rate-limited feedback) and the supervisor starts from the
  current wheel speed. Mode on `/treadmill/controller/status` (`engaged` | `disengaged,<reason>`, latched, 2 Hz). Any message on
  the teleop inputs of the robot's twist_mux (`<ns>/joy_teleop|twist_marker_server|rc_teleop/cmd_vel`, all above the controller's
  priority 1) disengages. `engage_on_start:=true` (launch argument / parameter; `sim.launch.py control:=true` sets it) is the
  one-step path of the experiment runner. Console: `erdem_treadmill_tools station_keeping_console`.
* Launch: `ros2 launch erdem_treadmill_control control.launch.py` (parameters in `config/control.yaml`), or in
  the sim `sim.launch.py estimator:=true control:=true [controller:=pid|ff_only]`.
* Test-only: the estimate source of both nodes can be switched at runtime with the parameter `estimate_topic`; the
  Stage 3 evaluation points it at `/treadmill/oracle_estimate` (ground truth, published by the sim package).

## Models and control laws

Notation: (x, y, yaw) is the pose of base_link in the treadmill (ground) frame, x toward the console, belt surface
moving toward -x at speed v_b >= 0, v the wheel speed along the heading, w the yaw rate.

    x'   = v cos(yaw) - v_b          (the belt carries the robot backwards)
    y'   = v sin(yaw)
    yaw' = w

### FF_ONLY (feedforward-only ablation)
v = v_b_hat, w = 0 (an ablation of the PID+FF controller, not Unhelkar's method, which adds position feedback): the wheels cancel the estimated belt speed, no feedback. With v = v_b and yaw = 0 the model gives
x' = 0, y' = 0, so any error in v_b_hat, any wheel scale error or any disturbance integrates: x(t) = integral of
(v_b_hat - v_b) dt (a speed error of 5 mm/s is 5 cm in 10 s), and yaw and y are never corrected.

### PID
**Longitudinal.** Choose the virtual input u_x = x' and invert the model: v = (v_b_hat + u_x) / cos(yaw). Then
x' = u_x, with u_x = -kp x - I and I' = ki x: the closed loop is s^2 + kp s + ki = 0 with an exactly cancelled belt
(the integral term removes the constant part of the v_b_hat error and of the wheel scale error). Defaults
kp = 1.5 1/s, ki = 0.5 1/s^2: wn = 0.71 rad/s, zeta = 1.06 (just over-damped, time constant ~0.7 s). The division by
cos(yaw) is limited to cos >= 0.5 (|yaw| < 60 deg). Optional derivative kd * xdot from a filtered difference of x
(tau = 0.2 s), default 0 (x is already smooth and the noise of a derivative is not worth it).
*Anti-windup*: back-calculation, I' = ki x + kt (u_x - u_x_sat), kt = 5 1/s, where u_x_sat is what the saturated wheel
speed achieves (v_sat cos(yaw) - v_b_hat). Chosen over clamping because it uses the actual saturation (the supervisor's
limits are the same as the controller's), unwinds smoothly in proportion to the excess instead of switching, and has
one tuning number (the unwind rate kt, about 1/(3 x 0.07 s)); clamping stops integrating only above a threshold
and can chatter at the limit. The integrator is reset when the controller or the low-speed mode changes.

**Lateral / heading.** Linearize y' = v sin(yaw) ~ v_b yaw (the wheels run at about the belt speed): y'' = v_b w. Pick
the pole placement of the 2nd-order loop with natural frequency wn and damping zeta:

    w = -2 zeta wn yaw - (wn^2 / v_sched) y - I_y,         v_sched = max(|v_b_hat|, v_min_sched)

gives y'' + 2 zeta wn y' + wn^2 y = 0 (substitute yaw = y'/v_b). The gain on y is scheduled with 1/v_b (the plant
gain is proportional to v_b); `v_sched` floors it so the gain stays bounded. Optional integral action ki_y (default 0,
there is no lateral drift source in the model; with the same back-calculation anti-windup).
**Low-speed mode** (|v_b_hat| < v_min_sched = 0.25 m/s, i.e. the belt is (nearly) stopped): y' = v yaw is not
controllable without motion along the heading and a skid-steer robot cannot move sideways, so the controller holds
x and yaw only (w = -2 zeta wn yaw), accepts the y error, and reports `mode = low_speed`. This is a known limitation of
this PID design; the nonlinear controllers planned for a later stage address it (e.g. by driving a small
arc / maneuver to correct y).

**Defaults vs the loops below it.** The lidar localizer updates at 10 Hz (63 rad/s sampling frequency) with about
0.04-0.1 s latency, handled by the EKF's delayed-measurement update; the estimate is available at 100 Hz and the
controller runs at 50 Hz. The heading loop's wn = 1.5 rad/s (0.24 Hz) is about 40 times below the sampling frequency
of the lidar, so a 0.1 s delay costs only about 9 degrees of phase at wn (0.15 rad). The inner wheel velocity loop of the
Jackal is assumed to have a time constant of at most 0.1-0.2 s (bandwidth >= 5 rad/s; not measured here), which keeps
the 1.5 rad/s outer loops (rule of thumb: outer crossover <= 1/3 ... 1/5 of the inner bandwidth) well inside; the
longitudinal loop is slower (kp = 1.5 1/s, a 0.7 s time constant) because its input noise is the v_b_hat error and
its actuator is the same wheel loop. At the gain scheduling floor (0.25 m/s) the lateral gain on y is wn^2/v = 9 (rad/s)/m,
i.e. 9 mm of y error asks for 0.08 rad/s.

## Hardening against estimate outages (Stage 3b)

Gains and structure are unchanged; only what the controller does around a lost or jumping estimate.

* **Integrators freeze** while the estimate is invalid or stale (the node publishes no command; `notify_hold()` is
  called every cycle) and while the supervisor reports `hold`/`estop` (`ControlInput.freeze`; the node subscribes to
  `/treadmill/supervisor_status`). Without this the integrator keeps integrating a stale error over the 0.5 s hold.
* **Conditional integration.** While the wheel command is saturated the error term `ki * e` is dropped and only the
  back-calculation term acts (`I' = kt (u - u_sat)`), for both `I_x` and `I_y`.
* **Bumpless re-entry.** When the first valid estimate returns after an outage, after a supervisor hold, or when two
  consecutive estimates differ by more than `jump_position` (20 mm) or `jump_yaw` (1 deg), the feedback terms
  (`u_x`, and the lateral/heading `w`) are rate-limited for `reentry_time` (0.5 s): `pid.reentry_rate_x` 0.1 m/s^2 and
  `pid.reentry_rate_w` 0.3 rad/s^2. The limiter starts from zero, because during a hold the wheels follow only the held
  feed-forward `v_b` (no feedback is applied). The feed-forward itself is never rate-limited. A 30 mm jump (u = 0.045 m/s)
  is thus applied over about 0.45 s instead of one 20 ms cycle.
* **Robot e-stop** (`platform_estop_topic`, set by `control_robot.launch.py`; "" = not monitored, as in the sim's `control.launch.py`). Engage is refused
  while it is true or never heard. True while engaged: no control cycle (integrators frozen), zero command, `control_debug.mode` `platform_estop`, supervisor
  output zero. Release: integrators reset, bumpless re-entry, supervisor output from the current wheel speed. Subscribed best effort, as the platform publishes it.
* **Causes are logged.** The supervisor logs each hold and estop with its cause and publishes
  `/treadmill/supervisor_event` (`"<hold|resume|estop>,<cause>"`): `lidar_outage` (estimate invalid or stale),
  `watchdog` (estimate fine, controller silent), `lateral_limit`, `longitudinal_limit`; an estop that follows a hold is
  reported as `hold_timeout_<cause>`. (Guard test: the topic is on the allowed list, it carries no belt-speed information.)
