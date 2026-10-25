# erdem_treadmill_tools

Operator tools (simulator). Nothing in the estimator or controller may subscribe to what they publish (guard test `erdem_treadmill_estimator/test/test_no_belt_inputs.py`).
A Turkish startup guide generated from this file: `docs/TREADMILL_SIM_BASLATMA.txt` (`python3 docs/make_baslatma.py`).

## Manual driving and station keeping in the simulator (one terminal per tool)

Start the terminals in this order. In every terminal first `source ~/erdem_jackal_ws/install/setup.bash`; the commands below include `sim_mode`.

### Terminal 1: simulator
Gazebo GUI with moving belt stripes, RViz (robot, lidar, TF, setpoint marker), estimator, no controller; robot placed at x0, no automatic reference capture.
```bash
source ~/erdem_jackal_ws/install/setup.bash && sim_mode && ros2 launch erdem_treadmill_sim sim.launch.py estimator:=true control:=false auto_capture:=false x:=0.03 rviz:=true
```

### Terminal 2: controller and safety supervisor
The controller starts disengaged.
```bash
source ~/erdem_jackal_ws/install/setup.bash && sim_mode && ros2 launch erdem_treadmill_control control.launch.py
```

### Terminal 3: station keeping console
```bash
source ~/erdem_jackal_ws/install/setup.bash && sim_mode && ros2 run erdem_treadmill_tools station_keeping_console
```

### Terminal 4: belt keyboard
```bash
source ~/erdem_jackal_ws/install/setup.bash && sim_mode && ros2 run erdem_treadmill_tools keyboard_belt
```

### Terminal 5: manual driving (teleop keyboard)
Only needed to move the robot by hand; close it (Ctrl-C) before pressing `r`.
```bash
source ~/erdem_jackal_ws/install/setup.bash && sim_mode && ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/j100_0000/joy_teleop/cmd_vel -p stamped:=true -p speed:=0.15
```

Workflow:
1. With the belt stopped the robot stands at x0 (`x:=0.03`). Drive it with the teleop terminal if you want to move it (teleop_twist_keyboard
   keeps repeating the last command: press `k` to stop). Put it back at x0 (y = 0, facing the console), then close the teleop terminal.
2. Console: `r` captures the lidar reference and resets the estimator (about 3 s). It is refused while the belt runs, the robot moves or the
   controller is engaged. The status line says why the estimate is invalid until then.
3. Console: `e` engages (refused with the reason unless the estimate is valid and the robot is within 0.15 m in x, 0.08 m in y and 0.35 rad in yaw
   of x0). Bumpless start: integrators reset, the output starts from the current wheel speed and the feedback is rate limited for 0.5 s.
4. Belt terminal: `3` (0.5 m/s), PgUp, Up, Up (0.8), `1` (0.3), space (0).
5. Console disturbance keys (simulator only): pushes and a yaw kick, see below.
6. Any teleop command overrides the controller (twist_mux priority: teleop 8..12, controller 1) and disengages it; engage again with `e`.

Console keys:

| key | action |
|---|---|
| e | engage |
| d | disengage |
| r | capture reference and reset the estimator |
| x | reset the supervisor's estop |
| i / k | push +x / -x (simulator only) |
| j / l | push +y / -y (simulator only) |
| u / o | yaw kick + / - (simulator only) |
| q | quit (the controller keeps its mode) |

The status line: mode, x, y (mm), yaw error to the setpoint, belt speed estimate vb, peak |y| and |yaw| since the last push, estimate state with
the reason, supervisor state (`monitor` = controller disengaged, only the position limits are watched; `normal`, `hold`, `estop`) and the last
answer or refusal. Services: `/treadmill/controller/engage` (`std_srvs/SetBool`), mode topic `/treadmill/controller/status`
(`engaged` | `disengaged,<reason>`).

**Disturbances** act on Gazebo only (the same persistent wrench on `base_link` as the experiment runner, 120 N for 0.1 s; the yaw kick is 10 N m
for 0.1 s) and are refused when the console does not find the simulator. The text shows what was applied. **Lateral correction needs belt motion:**
the robot is nonholonomic, so y is corrected by steering while it moves relative to the belt. At belt speed 0 the low-speed mode applies (x and yaw
are held, y is not), and a lateral push stays (about 7 mm remained 8 s after a push at belt 0, against < 1 mm at 0.5 m/s).

**Estop recovery:** the supervisor requests an estop when the robot gets too close to a belt end or the hood. The belt stops (command ignored while the
estop is active). Recover with: belt keyboard `space` (belt speed 0), console `x` (reset estop), put the robot back at x0 and wait until it is at rest,
console `e` (engage; add `r` first if the estimate is invalid).

The one-step path used by the experiment runner is unchanged: `sim.launch.py estimator:=true control:=true` starts the controller engaged
(`engage_on_start:=true`) and captures the reference by itself 8 s after the first scan (the belt must stay stopped until the supervisor reports
active; a reference built from inconsistent scans is rejected). The stripes are only created with the GUI (`belt_stripes:=auto`).

**Frames.** The treadmill frame lies on the belt surface (0 % incline), +x toward the console; the robot (`base_link`) is 0.0635 m above it
(`base_height` in `estimator.yaml`, applied to the TF only: the estimate and the controller stay 3-DoF).

## Keyboard belt control (simulation)

Start it as in Terminal 4 above; `--ros-args -p max_speed:=0.8` limits the speed.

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
