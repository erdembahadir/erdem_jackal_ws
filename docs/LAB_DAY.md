# Lab day checklist (Jackal `j100_0948` + treadmill)

Turkish copy: `docs/LAB_GUNU.txt` (also on the desktop as `LAB_GUNU.txt`). Same steps and commands.

**Robot rules (all steps).** On the robot only `~/erdem_jackal_ws`, `~/erdem_jackal_data` and `~/CHANGES_BY_ERDEM.md` are touched. No apt / pip,
nothing under `/etc/clearpath`, `robot.yaml`, `~/colcon_ws`, `~/jackal_*`, `~/maps`, `~/bags`. Recordings go to `~/erdem_jackal_data/bags/`,
ROS logs to `~/erdem_jackal_data/ros_log`. Note every change on the robot in `~/CHANGES_BY_ERDEM.md`.
**Belt data rule.** `/treadmill/state` (FTMS) is evaluation ground truth only; nothing on the robot's estimator or controller reads it (guard tests).

**Safety (all steps).** Hardware e-stop within reach of the person next to the robot, always. Nobody on the treadmill belt while the robot or
the belt moves. The treadmill is only operated from its own console (the FTMS logger never writes to it). On Wi-Fi the robot keeps the last
command up to the 0.5 s twist_mux timeout: low speeds only.

## 0. Environment

PC terminal setup (the robot's zenoh router; pick the address of today's network):

    export ROBOT_IP=192.168.1.4        # lab Wi-Fi (mapping README); robot's own AP: 192.168.131.1 (~/.bashrc default); phone hotspot: 172.20.10.6
    source /opt/ros/jazzy/setup.bash && source ~/erdem_jackal_ws/install/setup.bash
    export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
    export ZENOH_CONFIG_OVERRIDE="mode=\"client\";connect/endpoints=[\"tcp/$ROBOT_IP:7447\"]"

Robot terminals: one tmux session, one window per tool (a dropped Wi-Fi link does not kill anything):

    ssh robot@$ROBOT_IP
    tmux new -s erdem                       # later: tmux attach -t erdem ; new window: Ctrl-b c ; switch: Ctrl-b n / Ctrl-b <number>
    # in every robot window:
    source /etc/clearpath/setup.bash && source ~/erdem_jackal_ws/install/setup.bash && export ROS_LOG_DIR=~/erdem_jackal_data/ros_log

No simulator on the PC today (it would not interfere: domain 42, localhost only, but it costs CPU). Check: `ros2 run erdem_treadmill_sim sim_kill --list` prints nothing.

## Sync and build our packages on the robot (before step 1, ~10 min)

From the PC, dry run first (`-n`), then for real. Never `--delete`, never into `src/third_party` (FAST-LIO lives only on the robot):

    cd ~/erdem_jackal_ws
    rsync -avn --exclude=build/ --exclude=install/ --exclude=log/ --exclude=src/third_party/ --exclude=.venv_ftms/ --exclude=.git/ \
          --exclude=__pycache__/ ./ robot@$ROBOT_IP:erdem_jackal_ws/          # look at the list, then repeat without -n
    # small_gicp (needed by the estimator) only if the robot does not have it yet:
    ssh robot@$ROBOT_IP 'ls ~/erdem_jackal_ws/src/third_party/small_gicp >/dev/null && echo present' || \
      rsync -av src/third_party/small_gicp/ robot@$ROBOT_IP:erdem_jackal_ws/src/third_party/small_gicp/

What the robot needs (checked on the PC with a clean build of only these packages against `/opt/ros/jazzy`, sim packages not
built: OK in 27 s; none of them depends on gz / ros_gz / clearpath sim / `erdem_treadmill_sim`):
* source, synced: `erdem_treadmill_msgs`, `erdem_treadmill_estimator`, `erdem_treadmill_tools`, `src/third_party/small_gicp`
* ROS (ros-jazzy-*, normally on the Clearpath image): rclcpp, rclpy, sensor_msgs, std_msgs, std_srvs, geometry_msgs, nav_msgs, tf2, tf2_ros,
  tf2_geometry_msgs, rosidl_default_generators / runtime, rosidl_runtime_py, rosbag2_py, ros2bag, rosbag2_storage_mcap, ament_cmake_pytest
  (comes with ros-core); system: libeigen3-dev, python3-numpy, python3-yaml. No apt on the robot: if the preflight below reports something
  missing, stop and decide on the PC.
* not on the robot: `erdem_treadmill_sim`, `erdem_treadmill_control`, `erdem_treadmill_ftms` and its venv `.venv_ftms` (bleak; PC only).

On the robot (tmux window `build`), preflight, then build (`--packages-up-to` also builds `small_gicp` and the messages):

    cd ~/erdem_jackal_ws && source /etc/clearpath/setup.bash && export ROS_LOG_DIR=~/erdem_jackal_data/ros_log
    for p in rclcpp tf2_ros tf2_geometry_msgs rosidl_default_generators rosidl_runtime_py rosbag2_py ros2bag rosbag2_storage_mcap ament_cmake_pytest; do
      ros2 pkg prefix $p >/dev/null 2>&1 || echo "MISSING $p"; done; python3 -c "import numpy, yaml" && ls /usr/include/eigen3/Eigen/Core >/dev/null && echo preflight done
    nice -n 19 colcon build --packages-up-to erdem_treadmill_estimator erdem_treadmill_tools --parallel-workers 2
    source install/setup.bash
    echo "$(date): synced + built erdem_treadmill_msgs/estimator/tools + small_gicp in ~/erdem_jackal_ws" >> ~/CHANGES_BY_ERDEM.md

Check: `ros2 pkg executables erdem_treadmill_tools` lists `sysid`, `record_b`, `bag2csv`; `ros2 pkg executables erdem_treadmill_estimator`
lists `lidar_localizer`, `treadmill_ekf`.

## Estimator format check on real data (right after the build, ~10 min)

No real XT32 bag is on the PC (only the maps of the 23 Oct scan), so the estimator has never seen a real cloud. Robot at rest on the floor,
nothing moving near it. Robot (tmux window `build`): record 20 s of sensors (~0.7 GB), then check format, frames, timing and run the
localizer + EKF offline on it with the robot config (`config/estimator_robot.yaml`):

    B=~/erdem_jackal_data/bags/format_check_$(date +%H%M%S)
    timeout -k 10 -s INT 20 ros2 bag record -o $B --topics /j100_0948/sensors/lidar3d_0/points /j100_0948/sensors/imu_0/data \
        /j100_0948/platform/joint_states /j100_0948/tf /j100_0948/tf_static
    python3 analysis/estimator_eval/check_real_bag.py $B

It prints the cloud fields (x y z must be float32; ring / timestamp / intensity are reported), point count (~128000 expected), frame id,
offered QoS, rate, stamp vs receive time, IMU rate and |g| and its overlap with the scan stamps, the wheel joint names, and compares
`tf_static` base_link -> lidar frame with the configured extrinsics (z 0.3445 m, yaw 1.57079 from the real robot.yaml). Then the replay
(private ROS domain, nothing reaches the robot's graph) prints the registration time per scan. Expect the last line
`format / frame / timing: no problems found`. Note the registration median / p95 ms (128k points; the sim cloud had 64k: 7.7 / 12.8 ms on the PC).
If it lists a problem: write it down, do not change config on the robot; the steps that only record (3, 4, 6) are not affected.
If `sensors/imu_0/data` is missing: `ros2 topic list | grep imu_0`, note the real name (the config is changed on the PC, then synced).
Live (record-only, publishes `/treadmill/estimate`, no tf, commands nothing):
`ros2 launch erdem_treadmill_estimator estimator_robot.launch.py [record:=true]`; offline on any bag: `... bag:=<bag>`.

## 1. Charge, network, sensors (~30 min, charging longer)

* Battery: charge before anything else. Need >= 50 % for sysid (the tool refuses below).
* Network: `ping -c 5 $ROBOT_IP` (expect < 20 ms typical; spikes > 200 ms happen on Wi-Fi).
* Sensors (PC, zenoh env above), expect the rates in brackets:

      ros2 topic hz /j100_0948/sensors/lidar3d_0/points      # ~10 Hz
      ros2 topic hz /j100_0948/sensors/imu_0/data             # ~50 Hz
      ros2 topic hz /j100_0948/sensors/camera_0/imu/data      # ZED IMU (FAST-LIO input)
      ros2 topic hz /j100_0948/platform/joint_states          # wheel states
      ros2 topic list | grep -i bms                           # BMS topic name (expected platform/bms/state)
      ros2 topic echo --once /j100_0948/platform/bms/state | grep -E "percentage|voltage"

  If the BMS topic has another name: `sysid --ros-args -r /j100_0948/platform/bms/state:=<real name>` and note it.
* Disk on the robot: `df -h ~/erdem_jackal_data` (lidar bags ~2 GB/min; need ~25 GB free for steps 3 + 6).

## 2. Mark x0 on the treadmill side rail (~10 min)

x0 = +0.03 m from the belt centre toward the console (`control.yaml setpoint.x` = `estimator.yaml target_x`). Measure from the belt centre
(half of the 1.40 m belt length = 0.70 m from the rear belt end), add 3 cm toward the console, and put tape on the side rail at that point. Mark
the robot centre line too (tape on the robot's side at its base_link x). The teach-and-hold reference is only as accurate as this placement:
1 cm placement error = 1 cm setpoint error. Also mark y = 0 (belt centre line) at the rear end.

## 3. Full lab scan with FAST-LIO2 (~30-40 min)

Robot (tmux window `map`), records the raw bag and writes the maps (details: `src/mapping/erdem_jackal_mapping/README.md`):

    ros2 launch erdem_jackal_mapping mapping.launch.py mode:=live 2>&1 | tee ~/erdem_jackal_data/logs/live_$(date +%H%M%S).log

PC: view (fixed frame `camera_init`) and drive slowly with the keyboard teleop (arrows, space = stop, q = quit):

    rviz2 -d ~/erdem_jackal_ws/src/mapping/erdem_jackal_mapping/rviz/mapping_live.rviz
    ros2 run erdem_jackal_teleop keyboard_teleop --ros-args -p max_linear:=0.2 -p max_angular:=0.4

Drive the whole lab at <= 0.2 m/s, close the loop at the start point, include the treadmill and the front wall from several sides. Stop with
Ctrl-C in the `map` window (maps are written on exit). Check: `~/erdem_jackal_data/lab_map/<time>/map_3cm.pcd` exists; the quality note
(`quality_note.py ... --loop`) reports a small loop-closure gap.

## 4. Sysid on the floor (~30 min)

Free floor area: 2 m around the robot for steps / yaw, a **5 m straight lane** for the sine sweep (or `-p sweep_duration:=10.0`: 2.5 m).
Robot (tmux window `sysid`, a real terminal so any key aborts):

    ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=linear_steps -p dry_run:=true     # read the expected travel
    ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=linear_steps
    ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=angular_steps
    ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=yaw_osc
    ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=sine_sweep            # after placing the robot at the lane start

Each run: battery printed (refused below 50 %), 5 s countdown, any key / Ctrl-C aborts with zero twist. The joystick or the PC keyboard
teleop overrides at any time (higher twist_mux priority). Put the robot back at the start between runs (teleop). Check after each run:
the tool printed `profile done` and a bag path; `ros2 bag info <bag>` shows `cmd_vel`, `platform/cmd_vel`, `platform/joint_states`,
`sensors/imu_0/data`, odometry and BMS with messages. Repeat linear_steps once at the end (repeatability).

## 5. FTMS logger, belt running, nothing on it (~15 min)

PC (Bluetooth on; nobody and nothing on the belt). CSV only (the robot is not needed here):

    $(ros2 pkg prefix erdem_treadmill_ftms)/lib/erdem_treadmill_ftms/ftms_logger.sh --no-ros

Expect: `connected`, the speed and inclination ranges, `subscribed`, then every 10 s the notification rate (note it) and the last speed.
On the treadmill console: start the belt, then change the speed a few times and wait at each (e.g. 2 -> 5 -> 8 -> 3 -> 1 km/h, ~15 s each),
then stop. Ctrl-C the logger. Then:

    ros2 run erdem_treadmill_ftms belt_accel ~/erdem_jackal_data/ftms/ftms_<time>.csv

Note the median acceleration / deceleration (sim ramp is 0.5 m/s^2). If it says "coarse", the notification rate is too low for that ramp.
To publish `/treadmill/state` on the robot's graph during step 6 instead: `ftms_logger.sh --zenoh tcp/$ROBOT_IP:7447`.

## 6. Recording B, stopped belt, robot at the tape mark (~20 min)

Belt **stopped** (console off or 0). Put the robot on the belt at the tape mark (base_link mark on the x0 tape, on the centre line, facing
the console). Robot (tmux window `recb`):

    ros2 run erdem_treadmill_tools record_b

Follow the prompts: static 60 s; move 2 cm left, 30 s; back to the mark, 20 s; move 5 cm toward the console, 30 s; back, 20 s. Move the
robot by hand, step away, then press Enter. Nobody touches the robot or the treadmill during a hold. ~5.3 GB. Check: the bag has
`sensors/lidar3d_0/points` (~10 Hz), `sensors/imu_0/data`, `platform/joint_states` and 10 `recording_b/event` messages.

## 7. robot_timing.sh on Recording B (~15-30 min, unattended)

Robot (tmux window `timing`); decides `source_voxel` 0.02 vs 0.03:

    cd ~/erdem_jackal_ws && analysis/estimator_eval/robot_timing.sh ~/erdem_jackal_data/bags/recording_b_<time>

Output: `analysis/estimator_eval/results/<bag>_robot.md` (+ sysinfo, CPU log). Decision (from `analysis/estimator_eval/results/summary.md`):
keep **0.02** if its latency p95 on the robot is < 50 ms (the criterion of that summary: half the 100 ms scan period) with the other robot processes running;
otherwise use **0.03** (1.2 mm more bias, ~45 % less time).

## 8. Copy data back to the PC (~20 min)

PC:

    rsync -av --progress robot@$ROBOT_IP:erdem_jackal_data/bags/ ~/erdem_jackal_data/bags/
    rsync -av robot@$ROBOT_IP:erdem_jackal_data/lab_map/ ~/erdem_jackal_data/lab_map/
    rsync -av robot@$ROBOT_IP:erdem_jackal_data/estimator_eval/ ~/erdem_jackal_data/estimator_eval/
    rsync -av robot@$ROBOT_IP:erdem_jackal_ws/analysis/estimator_eval/results/ ~/erdem_jackal_ws/analysis/estimator_eval/results/

Then sysid analysis on the PC:

    for b in ~/erdem_jackal_data/bags/sysid_*; do ros2 run erdem_treadmill_tools bag2csv $b; done
    cd ~/treadmill_matlab/sysid && matlab -batch "R = fit_actuator()"

Check: every sysid bag gives a `sysid.csv`; the fit report lists tau_m, T, K and fit % per run (sim reference: linear tau_m 0.08 s, K 0.99).

## End of the day

Robot: stop every tmux window with Ctrl-C, `tmux kill-session -t erdem`. Robot on the charger. PC: `ros2 run erdem_treadmill_sim sim_kill`.
