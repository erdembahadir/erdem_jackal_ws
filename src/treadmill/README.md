# Treadmill station-keeping: Stage 1 (simulation)

Gazebo Harmonic (ROS 2 Jazzy) model of the lab treadmill (Voit Pro Z10) with a simulated
Clearpath Jackal on the belt. No real robot involved.

| package | what |
|---|---|
| `erdem_treadmill_description` | `config/treadmill.yaml` (every dimension, tagged measured / estimated / to_confirm) and the generator that turns it into the SDF model |
| `erdem_treadmill_msgs` | `TreadmillState`, `LidarPose`, `TreadmillEstimate` messages |
| `erdem_treadmill_control` | Stage 3: controllers (pluginlib: FF_ONLY, PID) and safety supervisor, see its README |
| `erdem_treadmill_estimator` | Stage 2: lidar teach-and-hold localizer + EKF (C++), pose in the treadmill frame and belt speed |
| `erdem_treadmill_tools` | operator tools: keyboard belt, station keeping console, sysid, bag2csv, Recording B (see its README) |
| `erdem_treadmill_ftms` | read-only FTMS logger of the real treadmill (Bluetooth), belt acceleration helper |
| `erdem_treadmill_sim` | `treadmill_interface` node, `worlds/lab_treadmill.sdf`, launch file, Jackal config, verification tool |

## Project framing

**Problem.** Station keeping of a nonholonomic skid-steer ground robot on a *moving surface*. It is the ground-vehicle
analogue of marine dynamic positioning (DP): the surface (belt) speed plays the role of the current, a slowly
varying bias that the vessel must estimate and counteract while holding a position relative to the earth.
The treadmill is the controlled testbed: the belt speed can be stepped, ramped and stopped on demand.

**Key rule: the belt speed is estimated onboard only** (lidar + wheel speeds + gyro, see Stage 2). Any
external belt-speed source (treadmill FTMS/Bluetooth, the console, or Gazebo's commanded/ramped speed) is
used **only as evaluation ground truth** and must never be an input to the estimator or to any controller.
Enforced in code: `erdem_treadmill_estimator/test/test_no_belt_inputs.py` fails if an estimator or controller
package (`erdem_treadmill_estimator*`, `erdem_treadmill_control*`) mentions `/treadmill/state`, `/treadmill/cmd_speed`,
`/treadmill/cmd_incline`, any other `/treadmill/cmd_*`, `/treadmill/gz/`, `TreadmillState` or FTMS (names, UUIDs 0x2ACD / 0x2AD3-0x2ADF, bleak).
Run it with `colcon test --packages-select erdem_treadmill_estimator` (or `pytest` on the file). A runtime check
(`erdem_treadmill_control/test/test_no_belt_subscriptions.py`) starts the localizer, EKF, controller and supervisor with their configuration and
fails if any of them subscribes to such a topic or type. The evaluation tools in `erdem_treadmill_sim`, the operator tools in
`erdem_treadmill_tools` and the FTMS logger (`erdem_treadmill_ftms`, publishes `/treadmill/state` from the real treadmill) may use them.

**Experiment protocol.** Capture the lidar reference with the belt stopped and the robot at rest on the target
pose (the scene does not depend on the belt, and a robot cannot hold a position on the moving belt before a
controller and an estimate exist).
The target pose is the setpoint `x0` (treadmill frame, `+0.03 m` toward the console, `control.yaml` `setpoint.x`; the
same value is `lidar_localizer` `target_x` in `estimator.yaml`). **Place the robot at x0 (y = 0, yaw = 0) before teaching**,
on the real machine too (0.03 m ahead of the belt centre; the margins at the worst excursions are then 276 mm to the hood and
278 mm to the rear belt end, `analysis/baseline_v1/geometry/setpoint_x0.md`). The sim runner teleports the robot to x0 before each capture.

**Related work.**
* K. P. Unhelkar, et al., mobile robots working on moving floors of automotive assembly lines, IEEE Robotics &
  Automation Magazine, 2018 - the conveyor speed is measured with off-board contact sensors, which is exactly
  what this project avoids.
* A. J. Sorensen, "A survey of dynamic positioning control systems", Annual Reviews in Control, 35(1), 2011 - DP
  structure: observer with bias (current) estimation, feed-forward of the estimated bias, position/heading feedback.
* K. P. Unhelkar, MIT S.M. thesis, 2015, Sec. 2.1.2.1: compared high-bandwidth position control, adaptive control
  (the surface speed as an estimated parameter) and reference shaping; the first two were rejected because of the wheel
  torques when the robot STRADDLES the line between surfaces and the transients when the surface speed jumps. Our case
  differs: the robot is fully on the belt, one surface speed under all wheels, and the belt-step tests (step, stop)
  quantify the transient. They chose an off-board encoder because onboard estimation errors "cascade" into the
  control; our oracle-vs-estimate comparison quantifies exactly that cascade. Their architecture is position
  feedback (trajectory generator at 20 Hz) plus a per-wheel surface-speed subtraction, so the closest analogue in
  our controller set is PID+FF. FF_ONLY is a feedforward-only ablation, not their method.
* J. Englsberger et al., IEEE-RAS Humanoids 2018: walking on moving support surfaces (the legged counterpart).
  (Citations written from memory / from notes; check the exact bibliographic details before using them in a paper.)

## Run (sim shell: no zenoh)

```bash
sim_mode && ros2 launch erdem_treadmill_sim sim.launch.py            # GUI
sim_mode && ros2 launch erdem_treadmill_sim sim.launch.py gui:=false # headless
```

Arguments: `robot:=false` (treadmill only), `rviz:=false` (RViz is on by default), `treadmill_tf:=false`
(do not publish the ground-truth TF `treadmill -> odom`, e.g. when an estimator does), `gui:=false`, `x/y/z/yaw` (robot start on the belt).
Treadmill frame: origin on the floor under the belt centre, +x toward the console, +y left. The
robot spawns at the belt centre facing the console; the belt surface moves toward -x.

```bash
ros2 topic pub --once /treadmill/cmd_speed std_msgs/msg/Float64 "{data: 0.3}"    # m/s, 0 or 1 km/h (1/3.6 m/s)..6.1
ros2 topic pub --once /treadmill/cmd_incline std_msgs/msg/Float64 "{data: 6.0}"  # percent, 0..15
ros2 topic echo /treadmill/state
```

Speed commands in (0, 1/3.6) m/s (below 1 km/h) and negative ones are rejected (target unchanged), above 6.1 are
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

Robot (`config/clearpath/robot.yaml`) mirrors the real j100-0948: fenders, `lidar_mount` and
`lidar3d_0_base` meshes from `erdem_jackal_description` at the real poses, `lidar3d_0_laser` frame
(0.2975 + 0.047 = 0.3445 m above base_link, yaw 1.57079), Fath pivot at (0.12, 0, 0.194) and a
ZED (`zed2i`) on `fath_pivot_0_mount`. In sim the lidar is a Gazebo sensor on the laser frame and the
ZED is Gazebo's `rgbd_camera`; no vendor driver runs.

Lidar: Clearpath's `hesai_lidar` (XT32) has fixed Gazebo parameters (20 Hz, 0.09 deg, 31 rings) that
`robot.yaml` cannot change, so `clearpath_setup.py` swaps in `urdf/hesai_xt32_sim.urdf.xacro` (32 rings,
-16..+15 deg, 1.0 deg steps, 2000 x 0.18 deg, 10 Hz, 0.05..120 m). The Hesai housing STL is opaque to
Gazebo's lidar (all 64000 rays hit it inside the min range), so the robot SDF is built in
`build_sim_sdf` and the housing visual is hidden from the lidar via `visibility_flags`. Still different
from the real sensor: ideal scan (no range noise, no motion distortion, no per-point `timestamp`),
no multi-return, `intensity` is not the Hesai value. The Clearpath Gazebo generator has no bridge for
the Hesai, so `sim.launch.py` bridges `/j100_0000/sensors/lidar3d_0/points` itself.

ZED in sim: `camera_0/color/image` (rgb8, 1280x720), `color/camera_info`, `depth/image` (32FC1),
`depth/camera_info`, `points` (PointCloud2), all in `camera_0_left_camera_frame_optical`. Not in sim
(present on the real robot): `imu/data`, `_odom`, `point_cloud/cloud_registered` (sim name: `points`),
body tracking and `stereolabs_zed/status/*`.

World: floor, the treadmill and one front wall with a window (`lab_front_wall`, generated from the
`environment.front_wall` block of treadmill.yaml). The glass is visual-only and hidden from the lidar.

## RViz and TF

`rviz/treadmill.rviz`, fixed frame `treadmill` (acts like `map`). `treadmill_tf` publishes `treadmill -> odom`
from the Gazebo ground-truth pose, so `treadmill -> base_link` is ground truth, plus `/treadmill/gt_path`
(last 10 s). `treadmill_viz` draws the treadmill and the wall as markers from the same YAML (same part list
as the SDF) and publishes `treadmill -> treadmill_deck` (measured incline), plus a belt speed / incline text.
RViz runs in the robot namespace with `/tf` remapped, so the same config works for the real robot.

Gazebo GUI: the Visualize Lidar plugin is added to the GUI config but has no option for a default topic
(pick `/j100_0000/sensors/lidar3d_0/scan` in its list); `gz_lidar_points` therefore also draws the cloud as a
marker (green, every 6th point, ~2 Hz).

## Stage 2: state estimator

Estimates the robot pose (x, y, yaw) in the treadmill (ground) frame and the belt speed v_b from lidar,
wheel speeds and gyro, at 100 Hz. Only topics the real Jackal also has: `sensors/lidar3d_0/points`,
`platform/joint_states`, `sensors/imu_0/data` (all under `/<robot_ns>/`, parameters in
`erdem_treadmill_estimator/config/estimator.yaml`; `platform/odom*` is not used).

* `lidar_localizer`: crop (own body, ROI, height), voxel downsample, GICP-style registration of the scan to a
  reference cloud taught at the target pose (`~/capture_reference`, saved to `~/.ros/treadmill_reference.pcd`),
  Huber kernel, covariance from the 3x3 Hessian over (x, y, yaw) with the weak directions inflated;
  published as `/treadmill/lidar_pose` (`LidarPose`: pose, covariance, fitness, Hessian eigenvalues, timing).
  Roll/pitch of the scan come from the accelerometer, so the 6 % incline does not tilt the scan.
* `treadmill_ekf`: state (x, y, yaw, v_b), prediction at 100 Hz from the wheel speed and the gyro
  (x' = v cos(yaw) - v_b, y' = v sin(yaw)), lidar poses applied at their own timestamp through a state/input
  history (delayed measurements), gyro bias averaged at start-up. Publishes `/treadmill/estimate`
  (`TreadmillEstimate`, `valid` is false 0.3 s after the last lidar update) and TF `treadmill -> odom`.
* Library: `small_gicp` (MIT, Eigen + OpenMP only; `scripts/fetch_third_party.sh` pins it into the git-ignored
  `src/third_party`), used for voxel sampling, kd-tree and local covariances; the 3-DoF solver is ours.

```bash
./scripts/fetch_third_party.sh && colcon build --symlink-install     # once per machine
sim_mode && ros2 launch erdem_treadmill_sim sim.launch.py estimator:=true     # sim, RViz, reference captured after 8 s
ros2 service call /lidar_localizer/capture_reference std_srvs/srv/Trigger      # (re)teach the reference
ros2 launch erdem_treadmill_estimator estimator_robot.launch.py [record:=true]          # real robot j100_0948, record-only (no tf)
ros2 launch erdem_treadmill_estimator estimator_robot.launch.py bag:=<real bag>         # same, offline (private domain!)
python3 analysis/estimator_eval/check_real_bag.py <real bag>       # cloud fields / frames / QoS / stamps / extrinsics + offline replay timing
```

`config/estimator_robot.yaml` (loaded after `estimator.yaml`) holds only the real-robot differences: namespace `j100_0948`, the
platform IMU `sensors/imu_0/data` (base-aligned; the ZED IMU is pitched and not in tf), lidar extrinsics from the real `robot.yaml`,
`publish_tf: false`, reference file under `~/erdem_jackal_data/estimator/`.

With `estimator:=true` the sim adds sensor noise (`config/sim_noise.yaml`), the ground truth moves to the
frame `base_link_gt` (green ghost box and green path in RViz), the estimate drives the RobotModel (orange
path). Evaluation: `ros2 run erdem_treadmill_sim eval_stage2` (sim started with `gui:=false rviz:=false
estimator:=true auto_capture:=false`), then `python3 analysis/stage2_report.py`; results in `analysis/stage2/`.

## Sim lidar delivery (Stage 3b)

The earlier "lidar stalls" were not the renderer: this machine renders the lidar on the Intel iGPU (Mesa,
`GL_RENDERER = Mesa Intel(R) Graphics (RPL-S)`; the RTX 4070 runs on nouveau and is not used) and Gazebo produced every
scan 0.100 s apart in sim time. The loss was in delivery: the bridge publishes the 2 MB cloud reliable, the localizer
subscribed best-effort (`SensorDataQoS`), and fastrtps dropped about a quarter of the clouds. `sim.launch.py` now starts
the localizer with `scan_reliable:=true`; the default (real robot, best-effort driver topic) is unchanged. The sensor model
is identical (no sim-only deviation, no reduction of the 2000 columns). Gazebo still runs at RTF about 0.46 headless
(~2 cores, lidar render + physics); this slows the wall clock, not the sim-time behaviour. Tool: `analysis/stage3b/probe_lidar.py`.

### Lidar rendering on the NVIDIA GPU (Stage 3c)

With the NVIDIA driver installed (595.99, RTX 4070, prime-select on-demand) `sim.launch.py` now renders the lidar on the
dGPU by default (`render_gpu:=auto`; `default` restores the system choice = Intel iGPU/Mesa, `nvidia` forces it). It sets
`__NV_PRIME_RENDER_OFFLOAD=1`, `__GLX_VENDOR_LIBRARY_NAME=nvidia` and `__EGL_VENDOR_LIBRARY_FILENAMES` to the NVIDIA EGL
vendor file; `nvidia-smi` then lists `gz sim ... --headless-rendering` (186 MiB). Headless only was tested.

| 10 min headless, estimator + control | iGPU (Stage 3b) | RTX 4070 |
|---|---|---|
| real-time factor | 0.46 | 0.83 |
| gz CPU load [cores] mean / max | 1.8 / 1.9 | 2.0 / 2.2 |
| scan gaps > 0.15 s (gz, bridge, localizer) | 0 | 0 |
| localizer processing median / p95 [ms] | 4 / 5 | 2 / 3 |

Probe data: `analysis/stage3c/probes/`.

## Stage 3c: why PID got worse in Stage 3b, and the fix

The Stage 3b regression (PID RMS x 8 -> 31..175 mm on the estimate, with fewer estops) was not the lidar and not the
hardening idea but one bug in how the controller node counted cycles: the 50 Hz wall timer sometimes fires twice
within one sim clock tick (RTF < 1), `dt` is then 0, and the node treated that cycle as an estimate outage
(`notify_hold()`, `was_hold_ = true`), which armed the 0.5 s bumpless re-entry (feedback rate-limited to 0.1 m/s^2).
About 4 % of all cycles were such cycles, so the re-entry was active 55-65 % of every run. Evidence in `analysis/stage3c/`:
`diag/` (full-rate recording of three runs, `hold_causes.md`, `diag_plots.pdf`), `ablation/` (A none, B freeze, C
conditional integration, D bumpless, E all; D and E are the bad ones, A/B/C are equal within noise), `jump_stats.md`,
`fixed/` (PID estimate rows after the fix, `comparison_pid.md`). Fix: a cycle without elapsed sim time is skipped.

The remaining holds (about one per run) are a single ICP scan that did not converge (1 of 240 scans): the EKF sets
`estimate.valid = false` as soon as the latest lidar pose is invalid (not only after `lidar_timeout`), the supervisor holds
for 0.06-0.09 s and resumes. They are harmless now; the jump detector (20 mm / 1 deg) never fires in steady belt
motion with the unmodified controller (0 of 14.7k messages) and a few times at start-up and in belt-step windows.
Hardening switches: `controller_node` parameters `hardening.freeze`, `hardening.conditional`, `hardening.bumpless`.

## Stage 3: control

`erdem_treadmill_control` (README there): `controller_node` with pluginlib controllers (`ff_only`, `pid`) and a
`safety_supervisor` that limits the command, holds the last belt-speed feed-forward when the estimate is invalid and
requests an estop (the sim then stops the belt). Live in the sim, headless or with RViz:

```bash
sim_mode && ros2 launch erdem_treadmill_sim sim.launch.py estimator:=true control:=true      # PID, RViz
# the reference is captured 8 s after the first scan: keep the belt stopped until then, then
ros2 topic pub --once /treadmill/cmd_speed std_msgs/msg/Float64 "{data: 0.5}"
ros2 service call /controller_node/set_controller erdem_treadmill_msgs/srv/SetController "{name: ff_only}"
```

Evaluation: `ros2 run erdem_treadmill_sim eval_stage3` (sim with `gui:=false rviz:=false estimator:=true control:=true
auto_capture:=false`), then `python3 analysis/stage3_report.py`; results in `analysis/stage3/`.
