# erdem_treadmill_tools

Operator tools (simulator). Nothing in the estimator or controller may subscribe to what they publish (guard test `erdem_treadmill_estimator/test/test_no_belt_inputs.py`).

## Manual driving and station keeping in the simulator (one terminal per tool)

Every terminal: `source ~/erdem_jackal_ws/install/setup.bash` and `sim_mode` first. Start them in this order.

| # | tool | command |
|---|---|---|
| 1 | simulator (Gazebo GUI, estimator, no controller; robot placed at x0, no automatic reference capture) | `sim_mode && ros2 launch erdem_treadmill_sim sim.launch.py estimator:=true control:=false auto_capture:=false x:=0.03 rviz:=false` |
| 2 | controller + safety supervisor (controller starts disengaged) | `sim_mode && ros2 launch erdem_treadmill_control control.launch.py` |
| 3 | station keeping console | `sim_mode && ros2 run erdem_treadmill_tools station_keeping_console` |
| 4 | belt keyboard | `sim_mode && ros2 run erdem_treadmill_tools keyboard_belt` |
| 5 | manual driving (teleop keyboard) | `sim_mode && ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/j100_0000/joy_teleop/cmd_vel -p stamped:=true -p speed:=0.15` |
| 6 | optional RViz with the treadmill markers | not a separate terminal: use `rviz:=true` in terminal 1 (the markers come from a node that the launch file starts with RViz) |

Workflow:
1. With the belt stopped the robot stands at x0 (`x:=0.03`). Drive it with the teleop terminal if you want to move it (teleop_twist_keyboard
   keeps repeating the last command: press `k` to stop). Put it back at x0 (y = 0, facing the console).
2. Console: `r` captures the lidar reference and resets the estimator (about 3 s). It is refused while the belt runs, the robot moves or the
   controller is engaged. The status line says why the estimate is invalid until then.
3. Console: `e` engages (refused with the reason unless the estimate is valid and the robot is within 0.15 m in x, 0.08 m in y and 0.35 rad in yaw
   of x0). Bumpless start: integrators reset, the output starts from the current wheel speed and the feedback is rate limited for 0.5 s.
4. Belt terminal: `3` (0.5 m/s), PgUp, Up, Up (0.8), `1` (0.3), space (0).
5. Any teleop command overrides the controller (twist_mux priority: teleop 8..12, controller 1) and disengages it; engage again with `e`.

Console keys: `e` engage, `d` disengage, `r` reference + estimator reset, `x` reset the supervisor's estop, `q` quit (the controller keeps its mode).
The status line: mode, x, y, yaw error (to the setpoint), belt speed estimate vb, estimate state with the reason, supervisor state
(`monitor` = controller disengaged, only the position limits are watched; `normal`, `hold`, `estop`) and the last answer or refusal.
Services: `/treadmill/controller/engage` (`std_srvs/SetBool`), mode topic `/treadmill/controller/status` (`engaged` | `disengaged,<reason>`).

The one-step path used by the experiment runner is unchanged: `sim.launch.py estimator:=true control:=true` starts the controller engaged
(`engage_on_start:=true`) and captures the reference by itself 8 s after the first scan (the belt must stay stopped until the supervisor reports
active; a reference captured on a moving robot is rejected, see below).

## Keyboard belt control (simulation)

Start it as in the table above; `--ros-args -p max_speed:=0.8` limits the speed.

| key | action |
|---|---|
| Up / Down | speed +-0.05 m/s |
| PgUp / PgDn | speed +-0.2 m/s |
| Right / Left | incline +-1 % |
| 1 .. 8 | speed 0.3 .. 1.0 m/s |
| space | speed 0 |
| i | incline 0 |
| q | speed 0 and quit |

Speed is 0 or >= `min_speed` (0.28): up from 0 jumps to 0.28, down below 0.28 goes to 0. Parameters: `max_speed` (1.0),
`min_speed` (0.28), `incline_min` (0), `incline_max` (15). It publishes `/treadmill/cmd_speed` and `/treadmill/cmd_incline`
(`std_msgs/Float64`, m/s and %) on each key press and at 2 Hz, starting from the belt's current targets
(`/treadmill/state`), so launching it changes nothing until a key is pressed. The status line shows commanded and
actual values and `ESTOP requested` when the supervisor asks for it (the belt then ignores speed commands). The terminal is
restored on exit. Tests: `colcon test --packages-select erdem_treadmill_tools`.
