# Treadmill station-keeping: Stage 1 (simulation)

Gazebo Harmonic (ROS 2 Jazzy) model of the lab treadmill (Voit Pro Z10) with a simulated
Clearpath Jackal on the belt. No real robot involved.

| package | what |
|---|---|
| `erdem_treadmill_description` | `config/treadmill.yaml` (every dimension, tagged measured / estimated / to_confirm) and the generator that turns it into the SDF model |
| `erdem_treadmill_msgs` | `TreadmillState.msg` |
| `erdem_treadmill_sim` | `treadmill_interface` node, `worlds/lab_treadmill.sdf`, launch file, Jackal config, verification tool |

## Run (sim shell: no zenoh)

```bash
sim_mode && ros2 launch erdem_treadmill_sim sim.launch.py            # GUI
sim_mode && ros2 launch erdem_treadmill_sim sim.launch.py gui:=false # headless
```

Arguments: `robot:=false` (treadmill only), `rviz:=true`, `x/y/z/yaw` (robot start on the belt).
Treadmill frame: origin on the floor under the belt centre, +x toward the console, +y left. The
robot spawns at the belt centre facing the console; the belt surface moves toward -x.

```bash
ros2 topic pub --once /treadmill/cmd_speed std_msgs/msg/Float64 "{data: 0.3}"    # m/s, 0 or 0.28..6.1
ros2 topic pub --once /treadmill/cmd_incline std_msgs/msg/Float64 "{data: 6.0}"  # percent, 0..15
ros2 topic echo /treadmill/state
```

Speed commands in (0, 0.28) m/s and negative ones are rejected (target unchanged), above 6.1 are
clamped; incline is clamped to 0..15 %. Speed ramps at 0.5 m/s^2, incline at 1 %/s (both in the YAML).
`/treadmill/state` is the ramped command sent to Gazebo, not a measurement.

## Source of truth

* Treadmill: `erdem_treadmill_description/config/treadmill.yaml`. The launch file regenerates the model
  from it on every start (`~/.cache/erdem_treadmill/models/`); no rebuild needed after editing.
* Robot: `erdem_treadmill_sim/config/clearpath/robot.yaml`. The launch file copies it into the
  untracked setup path `~/clearpath_sim_treadmill/`, runs the Clearpath generators and applies
  `config/clearpath/xt32_override.yaml` (Hesai XT32 scan pattern) to the generated description.

## Verify (needs a running sim)

```bash
ros2 run erdem_treadmill_sim verify_treadmill box        # box carried at belt speed
ros2 run erdem_treadmill_sim verify_treadmill incline    # deck pitch vs command
ros2 run erdem_treadmill_sim verify_treadmill robot      # drift with / without cmd_vel
ros2 run erdem_treadmill_sim verify_treadmill lidar      # which parts the lidar hits
```

## Known differences to the real setup

Lidar: Clearpath's `hesai_lidar` (XT32) has fixed Gazebo parameters (20 Hz, 0.09 deg, 31 rings) that
`robot.yaml` cannot change, and its STL housing blocks the outer beams. `clearpath_setup.py` therefore
swaps in `urdf/hesai_xt32_sim.urdf.xacro` (32 rings, -16..+15 deg, 1.0 deg steps, 2000 x 0.18 deg,
10 Hz, 0.05..120 m, cylinder housing). Still different from the real sensor: ideal scan (no range
noise, no rolling-shutter motion distortion, no per-point `timestamp` field), no multi-return, ideal
reflectivity (`intensity` is not the Hesai value), range is a plain min/max cut, and the Clearpath
Gazebo generator has no bridge for the Hesai, so `sim.launch.py` bridges
`/j100_0000/sensors/lidar3d_0/points` itself.
