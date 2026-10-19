# erdem_jackal_bringup

RViz 2 configuration and launch file for viewing the real Clearpath Jackal
(`j100_0948`) from the PC. It starts only `rviz2`. It does not start anything on
the robot and does not change it.

## Setup assumed

- Robot: Ubuntu 24.04, ROS 2 Jazzy, `rmw_zenoh_cpp`, Zenoh router at `tcp/192.168.131.1:7447`, domain 0.
- PC: `~/.bashrc` exports `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and
  `ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/192.168.131.1:7447"]'`.
  `sim_mode` unsets both and stops the ROS 2 daemon.
- The robot publishes TF as `/j100_0948/tf` and `/j100_0948/tf_static`. The launch
  file remaps `/tf` and `/tf_static` to these, the same way `clearpath_viz` does.

## Run

    colcon build --symlink-install   # in ~/erdem_jackal_ws
    source install/setup.bash
    ros2 launch erdem_jackal_bringup view_robot.launch.py

Arguments:

| Argument | Default | Meaning |
|---|---|---|
| `namespace` | `j100_0948` | Robot namespace. Topics in the RViz config are relative to it. |
| `use_sim_time` | `false` | Use `/clock` instead of wall time. |
| `rviz_config` | installed `rviz/view_robot.rviz` | RViz config file. |

## Displays

Fixed frame is `odom` (`odom` -> `base_link` is published at 50 Hz by `ekf_node`).

Enabled:

| Display | Topic (under `/j100_0948`) | Notes |
|---|---|---|
| Grid | | |
| TF | `tf`, `tf_static` | Names off, axes scale 0.2 |
| RobotModel | `robot_description` | Transient local |
| Odometry | `platform/odom/filtered` | Keeps last 50 arrows |
| Lidar (XT32) | `sensors/lidar3d_0/points` | 10 Hz, 3.3 MB/msg, colored by intensity |
| Camera color | `sensors/camera_0/color/image` with `compressed` transport | about 7.5 MB/s |

Disabled by default (tick the box in RViz to enable):

| Display | Topic | Why off |
|---|---|---|
| Camera depth | `sensors/camera_0/depth/image` (raw) | about 110 MB/s, close to the full 1 Gbit link |
| ZED point cloud | `sensors/camera_0/point_cloud/cloud_registered` | about 55 MB/s |

Measured bandwidth is from `ros2 topic bw` on the PC over Ethernet. Enabling raw
depth, or raw color, can saturate the link and slow every other display.

## Not included

- IMU: `rviz_imu_plugin` is not installed on the PC, so there is no IMU display.
  Topics: `sensors/imu_0/data`, `sensors/camera_0/imu/data`.
- GPS: RViz has no NavSatFix display without an extra plugin (e.g. `rviz_satellite`).
  Topic: `sensors/gps_0/fix`.

## Known warnings

`pros01_description` is installed only on the robot. RViz cannot load its meshes,
so the links `lidar_mount_link` and `lidar3d_0_base_link` show a missing-mesh
error in RobotModel. The rest of the model and the lidar data are not affected.
