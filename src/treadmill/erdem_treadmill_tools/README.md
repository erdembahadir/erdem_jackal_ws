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
2. Console: `r` captures the lidar reference and resets the estimator (about 3 s). Two independent checks: the console (an operator tool) refuses
   while `/treadmill/state` shows the belt running, the wheel odometry shows the robot moving or the controller is engaged; the localizer itself
   rejects a capture during which the robot moved relative to the lab, from onboard signals only (consecutive scans registered to each other:
   > 20 mm or > 0.57 deg; IMU not quiet), because a belt carries a robot whose wheels are still. The status line says why the estimate is invalid.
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

## Simulator hygiene

`ros2 run erdem_treadmill_sim sim_kill` stops our simulator and all its ROS nodes (every ROS / Gazebo process with `ROS_DOMAIN_ID=42`, plus a
`gz sim` server of our world), removes Fast DDS shared-memory segments that no process uses and prints what is left (`--list` only lists,
`--domain N` for another domain). Shells and terminals are never touched. `sim.launch.py` refuses to start when another of our sims is already
running in the same ROS domain (it names the pids and points to `sim_kill`).

## System identification (robot and simulator): `sysid`

Real J100 topics (namespace `j100_0948`; the sim uses `j100_0000` with the same names):

| what | topic | type |
|---|---|---|
| velocity command, lowest twist_mux priority (1) | `/<ns>/cmd_vel` | `geometry_msgs/TwistStamped` |
| teleop inputs (override the above) | `/<ns>/joy_teleop/cmd_vel` (10), `/<ns>/twist_marker_server/cmd_vel` (8), `/<ns>/rc_teleop/cmd_vel` (12) | `TwistStamped` |
| twist_mux output to the platform | `/<ns>/platform/cmd_vel` | `TwistStamped` |
| wheel states | `/<ns>/platform/joint_states` (front/rear left/right wheel joints) | `sensor_msgs/JointState` |
| IMU (Jackal, 50 Hz) / ZED IMU | `/<ns>/sensors/imu_0/data` / `/<ns>/sensors/camera_0/imu/data` | `sensor_msgs/Imu` |
| odometry (wheels / wheels + IMU EKF) | `/<ns>/platform/odom` / `/<ns>/platform/odom/filtered` | `nav_msgs/Odometry` |
| battery (BMS) | `/<ns>/platform/bms/state` (Clearpath standard name; not simulated; check with `ros2 topic list \| grep bms` on the robot) | `sensor_msgs/BatteryState` |

Profiles (`-p profile:=...`, all start and end at zero):

| profile | content | duration | expected travel |
|---|---|---|---|
| `linear_steps` | 0 -> +v -> 0 -> -v -> 0 for v = 0.1, 0.2, 0.3, 0.5 m/s, 2 s each | 33 s | max 1.0 m from the start, returns |
| `angular_steps` | +0.3, -0.3, +0.6, -0.6 rad/s for 1.5 s, 2 s rest between | 15 s | in place, heading 0 .. +52 deg, returns |
| `sine_sweep` | log chirp 0.1 -> 3 Hz, amplitude 0.05 around 0.2 m/s (`sweep_mean`, `sweep_amp`, `sweep_duration` 20 s) | 26 s | **4.5 m straight ahead** (10 s: 2.5 m) |
| `yaw_osc` | heading +-10 deg at 0.5 Hz (faded in and out), no full turns | 12 s | in place |

    ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=linear_steps -p dry_run:=true    # print profile + expected travel
    ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=linear_steps                      # robot, j100_0948
    ros2 run erdem_treadmill_tools sysid --ros-args -p namespace:=j100_0000 -p profile:=yaw_osc -p battery_override:=true   # sim

Safety: hard caps |v| <= 0.5 m/s and |w| <= 0.8 rad/s (`max_v` / `max_w` can only lower them; a profile that needs more is refused, never
clipped); dry run; 5 s countdown; any key (in a terminal) or Ctrl-C / SIGTERM aborts and sends zero twists; dead-man: the command is streamed
at 50 Hz on the lowest twist_mux input, if the tool dies the mux input times out after 0.5 s and the platform brakes; any teleop overrides it.
Battery from the BMS at start, refused below `min_battery` (0.5) or when unknown, unless `battery_override:=true`.
Bag: `~/erdem_jackal_data/bags/sysid_<profile>_<timestamp>/` with the command, mux output, teleop input, joint states, both IMUs, both
odometries, BMS, tf, tf_static and `sysid/info` (profile parameters, battery).

Analysis: `ros2 run erdem_treadmill_tools bag2csv <bag>` -> `<bag>/csv/*.csv` and `sysid.csv` (50 Hz: t, v_cmd, w_cmd, v_wheel, w_wheel, w_imu,
v_odom, w_odom; one clock: the bag receive time). Then in MATLAB `~/treadmill_matlab/sysid/fit_actuator.m` (first order + dead time per
channel: tau_m, T, DC gain, fit %).

## Recording B (robot, stopped belt): `record_b`

    ros2 run erdem_treadmill_tools record_b                 # robot; sim: --ros-args -p namespace:=j100_0000 -p scale:=0.1

Five holds, the operator moves the robot by hand in between and presses Enter: static at the tape mark 60 s, +2 cm lateral 30 s, back at the
mark 20 s, +5 cm longitudinal 30 s, back 20 s. Events on `/<ns>/recording_b/event` in the same bag; lidar, both IMUs, joint states, odometry,
tf and `/treadmill/state` (if the FTMS logger runs; evaluation only). ~5.3 GB; it refuses to start without 1.5x that free.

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
