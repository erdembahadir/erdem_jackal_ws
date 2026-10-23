# erdem_jackal_mapping

3D lab mapping with the Jackal `cpr-j100-0948`: **FAST-LIO2** (hku-mars, ROS 2 branch, commit `a4743b0`) on the Hesai XT32 and the
ZED IMU, built on the robot. Our code, config and launch files are in this package (tracked); the third-party SLAM source lives
only on the robot in `~/erdem_jackal_ws/src/third_party/` (git-ignored, never in this repo). This package cannot be built on
the PC (its `fast_lio` dependency is robot-only); the PC only runs RViz and the viewer scripts.

## Robot rules (this package)
Only `~/erdem_jackal_ws`, `~/erdem_jackal_data` and `~/CHANGES_BY_ERDEM.md` are touched. Nothing under `/etc/clearpath`, `robot.yaml`,
`~/colcon_ws`, `~/jackal_*`, `~/maps` or `~/bags`. No apt/pip installs were needed. Recordings go to `~/erdem_jackal_data/bags/`,
products to `~/erdem_jackal_data/lab_map/`, logs to `~/erdem_jackal_data/logs/` (`export ROS_LOG_DIR=~/erdem_jackal_data/ros_log`).

## Sync PC -> robot (never deletes robot-only sources)
Only the mapping package is synced with `--delete`; `src/third_party/`, `build/`, `install/`, `log/` are excluded everywhere:

    cd ~/erdem_jackal_ws
    rsync -av --delete --exclude=src/third_party/ --exclude=build/ --exclude=install/ --exclude=log/ --exclude=__pycache__/ \
          src/mapping/ robot@192.168.1.4:erdem_jackal_ws/src/mapping/        # add -n for a dry run first

(Syncing the whole workspace instead: the same excludes, and then without `--delete`.)

## Install / build on the robot
    bash ~/erdem_jackal_ws/src/mapping/erdem_jackal_mapping/scripts/setup_third_party.sh     # clone FAST-LIO at the pinned commit, apply patches, add the livox msg stub
    cd ~/erdem_jackal_ws && source /opt/ros/jazzy/setup.bash && export ROS_LOG_DIR=~/erdem_jackal_data/ros_log
    colcon build --symlink-install --packages-up-to erdem_jackal_mapping --parallel-workers 3

Patches (`patches/fast_lio_erdem.patch`): drop `pcl_ros` (not installed, nothing uses it; `tf2_ros` added explicitly), C++17 (Jazzy's rclcpp
does not compile as C++14), IMU subscription `SensorDataQoS` with a 500-sample queue, lidar queue 20. `stubs/livox_ros_driver2`: message-only stub
(FAST-LIO includes `livox_ros_driver2/msg/CustomMsg` unconditionally; there is no Livox lidar here).

## What it does
`xt32_to_fastlio` -> `fast_lio` -> `light_products`

* XT32 cloud: `x y z intensity` float32, `ring` uint16, `timestamp` float64 (**absolute** seconds per point), 128000 points (32 x 4000), 26 B/point,
  3.3 MB per scan at 10 Hz. `xt32_to_fastlio` writes the layout FAST-LIO's Velodyne handler reads (`time` float32 seconds relative to the scan
  start, `ring`); no points are dropped except non-finite ones.
* `fast_lio` config: `config/fastlio_xt32.yaml` (settings and reasons are in the file).
* `light_products`: on the robot it writes `trajectory_tum.txt` and `map_2cm.pcd` / `map_3cm.pcd` (voxel-downsampled, intensity kept; autosaved every 30 s,
  final save at shutdown) from the dense registered scans, so FAST-LIO's own PCD saving (all dense scans in RAM, ~3 MB each) is off; for the PC it
  publishes light topics (below).

## Offline (bag replay on the robot)
    source /etc/clearpath/setup.bash; source ~/erdem_jackal_ws/install/setup.bash; export ROS_LOG_DIR=~/erdem_jackal_data/ros_log
    ros2 launch erdem_jackal_mapping mapping.launch.py mode:=bag bag:=~/bags/lab_test_XXXX      # rate:=1.0 default, out:=... optional
    python3 $(ros2 pkg prefix erdem_jackal_mapping)/lib/erdem_jackal_mapping/quality_note.py ~/erdem_jackal_data/lab_map/bag_*/trajectory_tum.txt [--loop]

The replay runs in ROS domain 88 (its own zenoh key space), so nothing reaches the robot's live topics. It stops by itself 5 s after the bag ends
and writes `~/erdem_jackal_data/lab_map/bag_<time>/`. The bag needs `/j100_0948/sensors/lidar3d_0/points` and `/j100_0948/sensors/camera_0/imu/data`.

## Live
Start on the robot (tmux), records the raw bag to `~/erdem_jackal_data/bags/lab_scan_<time>/` (about 33 MB/s = 2 GB/min, mcap, uncompressed: zstd gains ~10 %):

    ssh robot@192.168.1.4
    tmux new-session -d -s erdem_mapping 'bash -c "export ROS_LOG_DIR=$HOME/erdem_jackal_data/ros_log; source /etc/clearpath/setup.bash; source ~/erdem_jackal_ws/install/setup.bash; ros2 launch erdem_jackal_mapping mapping.launch.py mode:=live 2>&1 | tee ~/erdem_jackal_data/logs/live_$(date +%H%M%S).log; exec bash"'
    # stop: tmux send-keys -t erdem_mapping C-c   (maps are written on the way out; record:=false disables the bag)

View on the PC (RViz, zenoh client to the robot's router; fixed frame `camera_init`):

    RMW_IMPLEMENTATION=rmw_zenoh_cpp ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/192.168.1.4:7447"]' ROS_DOMAIN_ID=0 rviz2 -d ~/erdem_jackal_ws/src/mapping/erdem_jackal_mapping/rviz/mapping_live.rviz

Topics sent to the PC (all in `camera_init`; measured with `scripts/measure_bw.py`, robot stationary in the lab, 30 s each):

| topic | content | rate | size | on the robot side | at the PC over Wi-Fi |
|---|---|---|---|---|---|
| `/erdem_map/map` | accumulated map, 10 cm voxels, xyz float32, transient local | 0.93 Hz (grows slower than 1 Hz past ~33k points: capped at 400 kB/s) | 383 kB | 356 kB/s | 194 kB/s (map was still small) |
| `/erdem_map/scan` | current scan, 15 cm voxels | 2.5 Hz | 96 kB | 242 kB/s | 235 kB/s |
| `/erdem_map/odom` | SLAM odometry | 5 Hz | 0.7 kB | 3.6 kB/s | 3.6 kB/s |
| `/erdem_map/path` | trajectory, one pose per 0.25 m or 5 deg, transient local | 1 Hz when it changes | grows (about 110 B per pose) | - | - |
| `/tf` | `camera_init` -> `body` | 10 Hz | 0.1 kB | 1 kB/s | 1 kB/s |
| total | | | | 603 kB/s | 433 kB/s |

The map topic is capped (`map_bw_limit`, default 400 kB/s) so the total stays under about 1 MB/s even for a large map: a 100k-point map is sent every 3 s.
Tunable at launch: `map_leaf` (0.10), `scan_leaf` (0.15), `scan_rate` (3), `map_bw_limit`.

## View a saved PCD on the PC (no installs)
    bash ~/erdem_jackal_ws/src/mapping/erdem_jackal_mapping/scripts/view_pcd.sh ~/erdem_jackal_data/lab_map/test/map_3cm.pcd

(publishes the file on `/erdem_map/map` and opens the same RViz config; `pcl_viewer` / CloudCompare are not installed on the PC.)

## Extrinsics
`scripts/extrinsics_from_tf.py` (run on the robot, robot stationary): the ZED wrapper publishes **no transform for `camera_0_imu_link`** (not in `/tf_static`, not in `/tf`),
so the IMU frame is taken as `camera_0_camera_center` (tf: lidar at (-0.124, 0, 0.084) m, the camera pitched down 2.9 deg by the `fath_pivot`).
The ZED accelerometer disagrees with that pitch by 4.2 deg (lidar assumed level), so the rotation is turned by that angle (roll/pitch only, yaw from tf) and FAST-LIO
refines the extrinsics online (`extrinsic_est_en: true`). The Jackal IMU (`imu_0`, 50 Hz, identity to `chassis_link`) has clean tf but reads |g| = 9.66 (1.5 % low) and is 4x slower.
