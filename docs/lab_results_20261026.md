# Lab day results, 2026-10-26 (Jackal j100-0948, lab treadmill)

Robot on lab Wi-Fi 192.168.1.6. Workspace synced and built on the robot (`--packages-up-to erdem_treadmill_estimator
erdem_treadmill_tools`, 35 s, preflight clean). Times are UTC (robot clock). Raw data: robot `~/erdem_jackal_data/bags/`;
PC copies listed per section. Recording B (11 GB) stays on the robot; a partial PC copy (436 MB) can be resumed with
`rsync -a --partial robot@<ip>:erdem_jackal_data/bags/recording_b_20261026_162624/ ~/erdem_jackal_data/bags/recording_b_20261026_162624/`
(over Wi-Fi it ran at 1.2 MB/s, ~2.5 h: use the ethernet link 192.168.131.1, profile `jackal-wired`).

## 1. Sensor format check (robot standing still, 20 s, `format_check_154227`)

| item | result |
|---|---|
| cloud | `lidar3d_0_laser_link`, 1 x 128000 points, all finite; x y z intensity float32, ring uint16, timestamp float64 (0 .. +100 ms from the header stamp) |
| rates | lidar 9.99 Hz; platform IMU 50 Hz (`imu_0_link`) |
| QoS offered | reliable (all topics) |
| \|g\| | 9.64 m/s^2 (platform IMU) |
| stamps | receive - stamp: lidar 102 ms (stamp = scan start), IMU 15 ms; scans inside the IMU stamp range 49/50 |
| extrinsics | tf_static base_link -> lidar = config: z 0.3445 m, yaw 1.57079, tilt 0.00 deg |
| registration (robot, replay 1x) | 7.4 ms median, 8.4 ms p95; receive -> publish 25.5 / 28.9 ms |
| capture stillness noise | still: lidar 1.0-1.2 mm (4 captures; limit 10 mm = 8x) |

## 2. Estimator timing on the robot (`robot_timing.sh`, Recording B, 349 s, 3492 scans, replay 1x)

| variant | latency mean / p95 / max [ms] | registration mean / p95 / max [ms] | source points | valid |
|---|---|---|---|---|
| plain 0.02 | 39.6 / **45.2** / 95.3 | 13.9 / 17.8 / 67.3 | 18541 | 100 % |
| plain 0.03 | 29.9 / 33.6 / 69.6 | 10.3 / 12.0 / 48.1 | 13227 | 100 % |
| plain 0.04 | 24.0 / 27.7 / 57.5 | 7.9 / 9.3 / 37.2 | 9739 | 100 % |
| dither 0.04 | 24.1 / 27.4 / 52.9 | 8.0 / 9.2 / 34.8 | 9695 | 100 % |
| plain 0.08 | 12.9 / 14.9 / 27.5 | 3.5 / 4.6 / 8.7 | 3819 | 100 % |

CPU (i7-13700TE, 24 threads): idle median 93 % (min 34 %); lidar_localizer mean 27 % of one core (max 52 %), EKF 1.5 %.
**Decision (summary.md criterion, p95 < 50 ms): source_voxel 0.02 stays** (p95 45.2 ms). Margin is small (5 ms) and
the max reached 95 ms. Caveat: the ZED driver was not running during the measurement (it died at 16:14, section 6), so
"with the other robot processes running" is short of the ZED. Re-check 0.02 vs 0.03 with the ZED up before relying on it.
Files: `analysis/estimator_eval/results/recording_b_20261026_162624_robot.md`, `~/erdem_jackal_data/estimator_eval/recording_b_20261026_162624/`.

## 3. Recording B: first real-robot accuracy result

Belt stopped, robot placed by hand against tape marks. Evaluated ON the robot (lidar_localizer + treadmill_ekf, robot
config, source_voxel 0.02, private ROS domain, replay 2x). Reference captured 3 s into the static hold at the target
x0 = (0.030, 0, 0): the static mean is x0 by construction; everything else is relative to it. Results:
`~/erdem_jackal_data/estimator_eval/recording_b_eval/` (summary .md, per-scan `*_lidar_pose.csv`, `*_estimate.csv`, events).

Capture: 7678 reference points, **still: lidar 0.7 mm / 0.00 deg**, gyro max 0.010 rad/s (accepted).

Per hold, lidar pose (valid scans; x, y in mm, yaw in deg; drift = linear trend over the hold):

| hold | s | x mean | x std | x drift | y mean | y std | y drift | yaw mean | yaw std | yaw drift |
|---|---|---|---|---|---|---|---|---|---|---|
| static | 60 | +30.02 | 0.38 | -0.20 | -0.29 | 0.33 | +0.15 | +0.001 | 0.003 | -0.003 |
| offset_lateral_+0.02 | 30 | +33.10 | 0.37 | +0.15 | +16.38 | 0.29 | -0.27 | -0.753 | 0.004 | -0.001 |
| back_at_mark_1 | 20 | +36.47 | 0.36 | +0.05 | -3.73 | 0.32 | -0.10 | -0.367 | 0.003 | +0.003 |
| offset_longitudinal_+0.05 | 30 | +92.66 | 0.40 | +0.32 | -3.75 | 0.27 | +0.02 | -0.381 | 0.005 | -0.012 |
| back_at_mark_2 | 20 | +30.03 | 1.25 | -1.69 | -2.11 | 0.78 | +0.71 | -0.182 | 0.017 | -0.013 |

The EKF estimate agrees with the lidar means within 0.2 mm / 0.02 deg (table in the summary .md).

Offsets and returns, relative to the static mean (lidar; EKF identical within 0.1 mm):

| hold | nominal (hand placed) | dx | dy | dyaw |
|---|---|---|---|---|
| offset_lateral_+0.02 | y +20 mm | +3.1 mm | **+16.7 mm** | -0.75 deg |
| back_at_mark_1 | 0 | +6.4 mm | -3.4 mm | -0.37 deg |
| offset_longitudinal_+0.05 | x +50 mm | **+62.6 mm** (+56.2 mm from back_at_mark_1) | -3.5 mm | -0.38 deg |
| back_at_mark_2 | 0 | +0.0 mm | -1.8 mm | -0.18 deg |

Reading:
* **Static noise and drift are sub-millimetre**: std 0.4 / 0.3 mm (x / y), 0.003 deg; drift over 60 s -0.2 / +0.15 mm,
  -0.003 deg. Same in the 30 s offset holds. This is the estimator's precision on the real robot at rest.
* **The offsets cannot separate estimator error from placement error** (no ground truth; hand placement against tape).
  Lateral: 16.7 mm for nominal 20 (-3.3 mm), with a 3 mm x change and a -0.75 deg heading change from the move.
  Longitudinal: 62.6 mm for nominal 50 relative to static, but 56.2 mm relative to the preceding back_at_mark_1, which
  itself was 6.4 mm off the static position. The deviations go in opposite directions on the two axes (lateral short,
  longitudinal long), which argues against a scale error of the estimator and for placement; a few mm of placement
  error per move, as expected, but the longitudinal one (+6 to +13 mm) is larger than "a few mm".
* **Return to the mark**: back_at_mark_1 was 6.4 / -3.4 mm, -0.37 deg away from static; back_at_mark_2 0.0 / -1.8 mm,
  -0.18 deg. This is the repeatability of hand placement against the tape (a few mm), the estimator resolves it.
* back_at_mark_2 is noisier than the other holds (std 1.25 mm x, drift -1.7 mm over 20 s): something moved slightly
  during that hold (robot settling or a person near the robot); not seen in the other holds.
* Replay at 2x: the best-effort cloud subscription dropped ~19 % of the scans (8.1 Hz processed); the EKF marks the
  estimate invalid during the longer gaps (valid 81-88 % in three holds). The means and stds are not biased by this.
  The robot_timing replays (1x) processed 98 % of the scans.
* For a validation of the absolute offsets: a measured placement (ruler / calipers against fixed stops) or a 1x replay
  with an independent reference (e.g. the FAST-LIO map) is needed.

## 4. Actuator identification (sysid, battery 26.0-26.5 V, 60-65 %)

PC: `~/erdem_jackal_data/bags/sysid_*_20261026_*` (+ `csv/sysid.csv`); MATLAB `~/treadmill_matlab/sysid/sysid_fit_results_20261026.csv`.
Model per channel: K / (tau_m s + 1) e^{-T s} (tfest, T on the 20 ms grid).

| run (UTC) | battery V (mean) | channel | K | tau_m [s] | T [s] | fit % |
|---|---|---|---|---|---|---|
| linear_steps 16:10 | 26.35 | v_cmd -> v_wheel | 0.995 | 0.086 | 0.06 | 91.7 |
| linear_steps 16:16 | 26.47 | v_cmd -> v_wheel | 0.992 | 0.079 | 0.10 | 91.6 |
| sine_sweep 16:15 (10 s) | 26.46 | v_cmd -> v_wheel | 1.001 | 0.029 | 0.08 | 98.0 |
| sine_sweep 16:17 (10 s) | 26.46 | v_cmd -> v_wheel | 1.003 | 0.027 | 0.08 | 98.1 |
| angular_steps 16:12 | 26.03 | w_cmd -> w_wheel | 0.953 | 0.089 | 0.08 | 92.2 |
| | | w_cmd -> w_imu | 0.886 | 0.094 | 0.08 | 88.3 |
| yaw_osc 16:14 | 26.27 | w_cmd -> w_wheel | 0.945 | 0.125 | 0.00 | 94.0 |
| | | w_cmd -> w_imu | 0.825 | 0.111 | 0.00 | 84.1 |

* Repeatability, linear steps: K 0.995 / 0.992; tau_m and T trade off (0.086 + 0.06 vs 0.079 + 0.10), the sum
  tau_m + T = 0.15-0.18 s is the robust quantity.
* Sine sweeps: identical (tau_m 0.029 / 0.027 s, T 0.08 s, K 1.00): at 0.1-3 Hz and small amplitude the response is
  delay-dominated, the steps also contain the acceleration limits of the platform controller.
* IMU vs wheel yaw rate (regression slope, |w_wheel| > 0.05 rad/s): **0.93** (angular_steps), **0.89** (yaw_osc). The
  wheel-based yaw rate (track 0.37559 x 1.5) overestimates the real turn rate on this floor by 7-11 % (the simulator gave
  1.22, the other way). The EKF uses the IMU gyro for yaw; the wheel yaw-rate factor matters only where wheel yaw is used.
* The yaw_osc run is the one during which the ZED driver crashed (section 6); the IMU used here is the platform IMU.

## 5. Delay margins with the measured actuator (`~/treadmill_matlab/design/delay_margins.m`)

Loop delay = actuator T + 20 ms (50 Hz control and estimate age). Longitudinal PI (zeta 0.9), lateral state feedback
(zeta 0.8, vb 0.5 m/s). PM [deg] / DM [ms]:

| wn [rad/s] | long. nominal (tau 0.083, T 0.08) | long. conservative (0.086, 0.10) | lat. nominal (0.089, 0.08) | lat. conservative (0.125, 0.08) |
|---|---|---|---|---|
| 1.0 | 53.9 / 507 | 51.5 / 485 | 51.5 / 532 | 48.1 / 502 |
| 1.5 | 44.5 / 283 | 41.0 / 260 | 42.6 / 297 | 38.0 / 270 |
| 2.0 | 35.5 / 172 | 30.9 / 150 | 34.0 / 181 | 28.6 / 156 |
| 3.0 | 19.1 / 64 | 12.5 / 42 | 18.3 / 67 | 12.1 / 47 |

The pre-sysid assumption (tau 0.05, T 0) gave PM 50-66 deg over the same range: the real actuator costs 10-30 deg.
**Recommended first real bring-up: wn 1.0-1.5 rad/s** (PM >= 38 deg, DM >= 260 ms in the conservative case); 2.0 only
after the first runs (PM ~30 deg); 3.0 is not usable (PM 12-19 deg). The current control.yaml (longitudinal kp/ki ->
wn 0.71, lateral wn 1.5) is inside this range.

## 6. ZED driver crash (read-only journal check)

At 16:14:48 the component container that hosts the ZED wrapper (`image_processing_container` in the camera_0
namespace) died with SIGSEGV (kernel: segfault in libc.so.6, exit -11). It was the only process of
`clearpath-sensors.service`, so the service ended ("Deactivated successfully") and systemd did not restart it; the
camera topics stopped. No USB disconnect / reset in the kernel log, only one segfault this boot. The crash happened 12 s
into the yaw_osc sysid run (in-place yaw oscillation). Earlier the ZED had logged "Positional tracking diverged.
Reinitializing odometry" (15:25) and a deprecation warning for positional tracking GEN 2. Likely cause: a crash inside
the ZED wrapper / SDK (positional tracking under fast rotation is a candidate), not a hardware or USB failure.
Nothing was restarted; `sudo systemctl restart clearpath-sensors` (operator decision) brings it back. Recording B and the
timing run had no ZED (neither needs it; FAST-LIO mapping does).

## 7. Treadmill belt acceleration (FTMS, `~/erdem_jackal_data/ftms/ftms_20261026_192048.csv`, PC local time)

`belt_accel`: 186 notifications over 185 s (1.0 Hz).
* Deceleration (stop from 1.67 m/s = 6 km/h): **-0.139 m/s^2** (reliable: 13 s ramp).
* Acceleration (console steps of 0.14 m/s): +0.05 .. +0.07 m/s^2 (median 0.064), **coarse**: most ramps have < 3
  samples at 1 Hz, so these are lower bounds.
* The simulator ramp is 0.5 m/s^2 (both directions): the real belt is 3.6x (stop) to ~8x (start) slower. The sim
  default is NOT changed yet (decision pending a proper large step, open items).

## 8. Fixes made during the day

* `ros2 bag record` with positional topics hung on the robot (no bag, SIGINT ignored): all recorders use `--topics`;
  sysid / record_b use a supervised recorder (start check, SIGINT -> SIGTERM -> SIGKILL, bag verified). Recorder test
  without motion on the robot (sysid `record_only`, record_b scale 0.03): bags closed and readable.
* check_real_bag.py: lidar / IMU clock check by overlap (the median comparison was a false positive).

## Open items

* **Safety-key stop time**: stopping distance / time of the treadmill safety key (and of the robot e-stop) not measured.
* **Belt acceleration**: a proper large belt step (e.g. 0 -> 1.0 m/s and back in one console command, robot off the
  belt) with a faster speed source than 1 Hz FTMS (video of a belt mark or the lidar on a belt marker) before changing
  the sim ramp (0.5 m/s^2).
* **Lab map**: not recorded today (no new FAST-LIO scan; the ZED, its IMU input, was down after 16:14).
* Recording B absolute offsets need a measured placement or an independent reference (section 3).
* source_voxel 0.02 timing with the ZED running (section 2); ZED crash under rotation (section 6).
* Full Recording B copy to the PC over ethernet (raw bag on the robot).
