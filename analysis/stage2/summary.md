# Stage 2 evaluation: treadmill state estimator (simulation)

Estimator: lidar teach-and-hold (small_gicp-based 3-DoF GICP, Huber) + 100 Hz EKF (x, y, yaw, v_b) with
wheel speed and gyro. Truth: Gazebo pose of the robot model (= base_link in the treadmill frame). Sim sensor
noise from `src/treadmill/erdem_treadmill_sim/config/sim_noise.yaml` (lidar range 0.015 m, gyro 0.003 rad/s +
0.002 rad/s bias + slow walk, wheel speed 0.01 m/s). 20 s per run (sim time), first 1 s excluded from the
metrics, v_b error measured after 4 s. Regenerate: `ros2 run erdem_treadmill_sim eval_stage2` then
`python3 analysis/stage2_report.py`. Plots: `stage2_plots.pdf`; per-run data: `csv/`.

Scenario script (open loop, no controller): reference taught with the belt stopped and the robot at rest on the
target pose; then cmd_vel.x = belt speed + 0.05 sin(2 pi 0.3 t) and a heading weave (0.02 rad, 0.15 Hz) that moves y
by about +-1.5 cm; a slow ground-truth x trim (0.3 /s) keeps the robot, which slides back on the incline, on
the belt. Disturbances: `push` = 100 N lateral for 0.1 s at t = 8 s; `person` = 0.5 x 0.3 x 1.75 m box walking
a 1.25 m circle around the robot at 0.75 m/s (it passes between the treadmill and the wall and behind the
belt); `incline_step` = reference taught at 0 %, incline raised to 6 % at t = 5 s.

| scenario | RMSE x [mm] | max x [mm] | RMSE y [mm] | max y [mm] | RMSE yaw [deg] | max yaw [deg] | RMSE v_b [m/s] | NEES mean | NEES<95% | valid | ICP mean [ms] | ICP max [ms] | CPU [% core] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| belt0.0_inc0 | 5.1 | 14.8 | 3.1 | 5.9 | 0.244 | 0.574 | 0.009 | 2.94 | 1.00 | 0.87 | 5.2 | 15.1 | 16 |
| belt0.3_inc0 | 5.8 | 15.0 | 2.6 | 5.8 | 0.178 | 0.357 | 0.009 | 2.08 | 1.00 | 0.89 | 5.1 | 18.6 | 16 |
| belt0.8_inc0 | 8.0 | 36.6 | 2.7 | 6.2 | 0.163 | 0.346 | 0.013 | 2.02 | 1.00 | 0.93 | 5.0 | 14.9 | 16 |
| belt0.0_inc6 | 5.6 | 14.4 | 3.0 | 6.5 | 0.109 | 0.246 | 0.010 | 1.39 | 1.00 | 0.95 | 5.3 | 18.8 | 17 |
| belt0.3_inc6 | 3.9 | 12.1 | 3.7 | 9.3 | 0.049 | 0.108 | 0.012 | 0.65 | 1.00 | 0.84 | 5.4 | 13.8 | 16 |
| belt0.8_inc6 | 5.5 | 14.4 | 3.3 | 8.6 | 0.057 | 0.138 | 0.030 | 0.88 | 1.00 | 0.88 | 5.5 | 15.3 | 16 |
| push_belt0.3 | 5.9 | 17.0 | 3.2 | 10.3 | 0.096 | 0.256 | 0.010 | 1.29 | 1.00 | 0.90 | 4.2 | 13.9 | 16 |
| person_belt0.3 | 5.8 | 17.3 | 4.8 | 11.0 | 0.064 | 0.153 | 0.009 | 1.22 | 1.00 | 0.93 | 5.1 | 22.6 | 16 |
| incline_step_belt0.3 | 6.1 | 17.5 | 3.2 | 7.2 | 0.092 | 0.166 | 0.011 | 1.31 | 1.00 | 0.94 | 4.4 | 12.8 | 16 |

NEES = e' P^-1 e over (x, y, yaw), ideal mean 3, "NEES<95%" = fraction below the 95 % bound 7.81.
CPU = both estimator nodes together, % of one core, measured with the simulator running on the same PC.

## Other numbers
* Registration: 5.0 ms mean per scan (max 23 ms) on about 1500 source points and a 4800-point reference; the wall time
  from receiving a scan to publishing its pose is 8.6 ms on average (queue + registration + publishing). Lidar
  stamp to arrival at the localizer: 0.04 s in sim time (Gazebo sensor + bridge). With the EKF's delayed-measurement
  handling this delay does not matter; the estimate itself is available at 100 Hz.
* Raw registration error vs truth (mean over runs): x 4.7 mm, y 4.9 mm, yaw 0.12 deg.
* Degeneracy: Hessian eigenvalues per inlier about (6, 280, 1050): the weakest direction is lateral y (reported
  sigma 11 mm against 1.6 mm in x and 0.05 deg in yaw), as expected: x and yaw are held by the wall, y only by
  the two uprights, the hood edge and the window frame.
* Validity: 84-95 % of the time. The gaps are in the simulator, not in the estimator: software-rendered
  lidar scans arrive with sim-time gaps up to 0.9 s (90th percentile 0.3 s), and `valid` drops after 0.3 s without
  a lidar update. The EKF rides through them with wheels and gyro.

## Findings
* All nine scenarios stay within 8 mm RMS in x, 5 mm in y and 0.25 deg in yaw; belt speed within 0.01 m/s
  (0.03 m/s at 0.8 m/s on 6 %, where the robot slides and the belt ramps).
* Weakest: (1) lateral y has the largest relative uncertainty and the largest maxima under disturbances
  (push 10 mm, person 11 mm); (2) yaw at rest on a flat belt (0.24 deg RMS, 0.57 deg max): with no motion there is
  no excitation for v_b and the yaw error drifts with the gyro bias until a lidar update pulls it back; (3) the 0.8 m/s
  runs have the largest x peaks (37 mm at 0.8 m/s, 6 % incline: 14 mm) because the wheel-speed noise and the
  speed ripple at high belt speed matter more during the lidar gaps.
* Consistency: the EKF covariance is honest (mean NEES 0.65-2.9, always inside the 95 % bound). The raw registration
  covariance is optimistic in x and yaw (1.6 mm / 0.05 deg reported against 4.7 mm / 0.12 deg actual) and pessimistic in
  y (11 mm against 4.9 mm); the EKF's measurement floor (5 mm, 0.005 rad) and `cov_scale` cover this. Tune
  `cov_scale` / `min_eig_per_point` on real data.
* Not covered by the sim: scan-time distortion while moving (Gazebo scans are instantaneous), a real person
  (legs are thinner than the box), reflective or transparent surfaces other than the window, lidar sync jitter, wheel
  slip and scale error (k stays 1.0 and v_b absorbs the rest), accelerometer errors in the levelling.
* Incline change after the teach (`incline_step`): no visible loss (x 6 mm) because the wall, which does not tilt, dominates x;
  the uprights and hood tilt with the deck and are slightly inconsistent with the reference (about 5 cm at the
  top of the uprights for 6 %).
