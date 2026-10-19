# erdem_jackal_teleop

Arrow-key teleop for the real Jackal. It reads keys from the terminal and
publishes `geometry_msgs/TwistStamped` on `/<namespace>/cmd_vel`
(`header.frame_id` = `base_link`, `header.stamp` = current time) at 20 Hz.
It uses arrow keys and a few symbols, so it does not depend on the letter
layout (works on a Turkish Q keyboard).

## Run

    cd ~/erdem_jackal_ws && colcon build --symlink-install --packages-select erdem_jackal_teleop
    source install/setup.bash
    ros2 run erdem_jackal_teleop keyboard_teleop

Over Wi-Fi, in the same terminal, set the Zenoh client first:

    export RMW_IMPLEMENTATION=rmw_zenoh_cpp
    export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/172.20.10.6:7447"]'

Parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `namespace` | `j100_0948` | Robot namespace. Topic is `/<namespace>/cmd_vel`. |
| `max_linear` | `0.3` | Linear speed in m/s while an up/down key is active. Range 0.1 to 1.0. |
| `max_angular` | `0.8` | Angular speed in rad/s while a left/right key is active. Range 0.2 to 1.5. |

Example: `ros2 run erdem_jackal_teleop keyboard_teleop --ros-args -p max_linear:=0.2`

## Keys

| Key | Action |
|---|---|
| Up / Down | Forward / backward |
| Left / Right | Rotate left (counter-clockwise) / right |
| Space | Stop immediately |
| `+` or `=` / `-` or `_` | Speed up / down by 10% (both linear and angular) |
| `q` or Ctrl+C | Send zero velocity 5 times, restore the terminal, quit |

Only one direction is active at a time. The last arrow key pressed wins.

The status line shows the current command and the speed limits:

    cmd lin +0.30 m/s  ang +0.00 rad/s | max lin 0.30 m/s  ang 0.80 rad/s

## How hold-to-drive works

Each key press (including terminal auto-repeat) refreshes a timer. If no key
event arrives for 0.5 s, the command goes to zero. The terminal's first
auto-repeat delay is usually shorter than 0.5 s, but if the robot stops right
after the first press on your setup, shorten the delay in the keyboard
settings. The node needs an interactive terminal (a TTY); it exits if stdin
is not one.

## Safety notes

- The node only publishes. It does not read odometry or sensors, so it will
  not avoid obstacles.
- Keep the hardware e-stop within reach and keep a clear area around the robot.
- On Wi-Fi the link has high and variable latency (about 100 ms average, spikes
  above 200 ms were measured). The robot keeps the last command until the
  0.5 s `twist_mux` timeout, so it can keep moving briefly after the link drops
  or the key is released. Use low speeds on Wi-Fi.
- `twist_mux` priorities on the robot: `rc_teleop` 12, `joy_teleop` 10,
  `twist_marker_server` (RViz marker) 8, this node (`cmd_vel`) 1. A source with
  higher priority overrides this node while it is publishing. The e-stop and
  safety-stop locks (priority 255 and 254) block all of them.
- If the node is killed (SIGKILL) it cannot send the stop commands. The robot
  then stops after the `twist_mux` timeout of 0.5 s.
