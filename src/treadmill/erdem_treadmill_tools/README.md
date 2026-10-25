# erdem_treadmill_tools

Operator tools. Nothing in the estimator or controller may subscribe to what they publish (guard test `erdem_treadmill_estimator/test/test_no_belt_inputs.py`).

## Keyboard belt control (simulation)

Terminal 1, simulator (Gazebo GUI, estimator and controller):
```bash
sim_mode && ros2 launch erdem_treadmill_sim sim.launch.py estimator:=true control:=true rviz:=false
```
Terminal 2, keyboard (start it once the sim is up):
```bash
sim_mode && ros2 run erdem_treadmill_tools keyboard_belt            # optional: --ros-args -p max_speed:=0.8
```
Terminal 3, optional RViz (or drop `rviz:=false` in terminal 1 to start it there):
```bash
sim_mode && ros2 run rviz2 rviz2 -d $(ros2 pkg prefix erdem_treadmill_sim)/share/erdem_treadmill_sim/rviz/treadmill.rviz
```
(`sim_mode` must be in every terminal; source `install/setup.bash` first.)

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
