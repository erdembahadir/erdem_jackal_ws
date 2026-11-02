---
title: "Station keeping of a skid-steer robot on a running treadmill"
subtitle: "Project report (living document), state of 2 November 2026"
author: |
  Erdem Bahadır, M.Sc.\
  PhD student, Mechatronics Engineering, Istanbul Technical University
date: "2 November 2026"
lang: en
figure-prefix: Figure
table-prefix: Table
abstract: |
  A Clearpath Jackal holds its position on a running treadmill using only onboard sensing: a lidar localiser taught at the
  start pose, wheel speeds and the platform gyro, fused in an EKF that also estimates the belt speed. The belt speed is never
  measured or read from the treadmill. The problem is the ground-robot analogue of marine dynamic positioning (DP), with the
  belt playing the role of the current. This report collects what has been built and measured so far: the estimator and its
  accuracy, the controller and its margins, the simulation infrastructure, the first three lab days on the real robot, a
  Simulink model validated against the robot, and the plan for a paper. Its main technical finding is that a 0.19 s timestamp
  offset between the lidar and the wheel/IMU data turned the estimate-based belt-speed feed-forward into a second feedback loop.
  The linearised model of that loop has an unstable pole pair at about 1.9 Hz; the robot itself showed a limit cycle at 1.67 Hz.
  The offset was compensated and the cycle disappeared. Results are marked **preliminary** where they rest on a single run, an estimator-reported quantity or an
  inferred parameter; what has not been validated is listed in each section.
---

# Reading guide {-}

Status markers used throughout: **[measured]** = from robot or simulator data with the evaluation stated; **[preliminary]** =
one run, no independent ground truth, or an inferred parameter; **[not validated]** = designed or implemented, not yet tested
where it matters. All lab times are in UTC unless marked "local" (lab local time = UTC + 3 h). Sources are files in
`~/erdem_jackal_ws` (ROS 2 workspace, the "ROS repo") and `~/treadmill_matlab` (the "MATLAB repo"); they are named in the
text so that every number can be traced. Figures and tables are numbered; the editable sources of all diagrams are in
`docs/report/diagrams/`.

# Goal and framing

**Problem.** Station keeping of a nonholonomic skid-steer ground robot on a moving surface: the robot must hold a position and
heading relative to the earth (the lab) while the surface under its wheels moves at an unknown, time-varying speed $v_b$.
The treadmill is the testbed: its belt speed can be stepped, ramped and stopped from the console, but not commanded from the PC.
The project started during the author's M.Sc. in System Dynamics and Control at Istanbul Technical University (ITU).

**DP analogue.** In marine dynamic positioning a vessel holds position against a slowly varying current that it must estimate
and counteract; the standard structure is an observer with bias (current) estimation, feed-forward of the estimated bias and
position/heading feedback [8]. On the treadmill the belt is the current, the wheel speed is the thruster command, and the
lidar pose is the position reference. The analogy is close but not exact: the "current" acts through wheel contact (the
robot is carried at exactly $-v_b$ when the wheels stand still), it is one-dimensional, and the robot is nonholonomic, so the
lateral position is only controllable while the robot moves relative to the belt (section 4).

**The no-belt-data rule.** The belt speed is estimated onboard only, from lidar, wheel speeds and gyro. Any external belt-speed
source (the treadmill's Bluetooth FTMS service, the console, or the simulator's commanded speed) may be used **only as evaluation
ground truth** and never as an input to the estimator, the controller or the supervisor. It is enforced in three ways:

* a static test (`erdem_treadmill_estimator/test/test_no_belt_inputs.py`) fails if any estimator or controller package mentions
  `/treadmill/state`, `/treadmill/cmd_*`, `/treadmill/gz/`, `TreadmillState`, FTMS UUIDs or the BLE library;
* a runtime test (`erdem_treadmill_control/test/test_no_belt_subscriptions.py`) starts the localiser, EKF, controller and
  supervisor with their configuration and fails if any of them subscribes to such a topic or type;
* on the robot, before every bring-up, a live check (`ros2 node info` on the four nodes, docs/BRINGUP.md) prints
  "BELT GUARD VIOLATION: STOP" if a forbidden subscription exists.

The FTMS logger (`erdem_treadmill_ftms`) is read-only (a unit test checks that the package never writes to the treadmill) and
publishes `/treadmill/state` only for recording and for the operator console. The rule was tightened on 26 Oct: the stillness
check that guards the reference capture had used FTMS; it now uses onboard signals only (consecutive-scan registration and a
quiet IMU), and the console's FTMS check became a warning (commit `6e9d5de`, lab notes 28 Oct section 9).

**What "belt speed is not measured" costs.** The evaluation also has no independent belt-speed sensor: on 28 Oct it turned out
that FTMS reports the console setpoint, not the belt (section 7.2). Real belt speeds in this report are reconstructed from the
robot's own wheels and lidar while it drives on the belt; this is independent of the estimator's filter but not of its sensors.
An independent ground truth is the first gap a reviewer will raise (section 9).

# System

## Robot, sensors and treadmill

| item | value | source |
|---|---|---|
| robot | Clearpath Jackal J100, unit j100-0948, footprint 0.508 x 0.43 m with fenders | control.yaml geometry |
| robot computer | Intel i7-13700TE (24 threads), ROS 2 Jazzy, rmw_zenoh | lab_results_20261026 sec. 2 |
| lidar | Hesai XT32, 32 rings, 10 Hz, ~128 000 points per scan, 0.3445 m above base_link, yaw +90 deg | lab_results_20261026 sec. 1 |
| IMU used | Jackal platform IMU, 50 Hz, aligned with base_link (the ZED IMU is pitched and not in TF: not used) | estimator_robot.yaml |
| wheel speeds | `platform/joint_states`, 50 Hz, $r = 0.098$ m | estimator.yaml, diff_4wd.yaml |
| treadmill | Voit Pro Z10; walking surface 1.40 x 0.50 m (measured 28 Oct); 3.5 cm clearance per side for the robot | lab_results_20261028 |
| belt speeds used | console 1.0 km/h (real 0.267-0.278 m/s) to 2.7 km/h (real 0.79 m/s) | section 7.2 |
| belt ramps | console changes +0.13..0.22 / -0.20 m/s^2 (wheels + lidar); safety key ~-0.44 m/s^2 (stopwatch, one measurement) | section 7.2 |
| lab PC | Intel i9-14900HX (32 threads), RTX 4070, MATLAB R2026b | |

## Software architecture

The software is a ROS 2 workspace with seven treadmill packages (`src/treadmill/`): description (treadmill model and
geometry), msgs, estimator (lidar localiser + EKF), control (controller plugins + safety supervisor), tools (operator console,
recorder, system identification, viz relay, bag export), ftms (read-only logger) and sim (Gazebo interface and evaluation
runners). @fig:sw and @fig:swpc show the live configuration on the robot and the PC; topic names, types and QoS were read from
the publisher and subscription calls in the code. @fig:deploy shows where things run.

![Software architecture, robot side, during a live session. Topics with type, nominal rate and QoS (R reliable, BE best effort, TL transient local, queue depth). Grey: Clearpath / vendor nodes. Orange outline: topics the PC side also reads. Dashed: secondary inputs. Inputs of viz_relay and run_recorder are named in their boxes.](figures/diag_software_robot.png){#fig:sw width=100% docx-width=96%}

![Software architecture, PC side. Red: belt data, which ends at the console and the recorder; the guard keeps it out of the loop.](figures/diag_software_pc.png){#fig:swpc width=100% docx-width=94%}

Key points:

* **Command path.** `controller_node` (50 Hz) publishes `/treadmill/cmd_vel_raw`; `safety_supervisor` filters each command on
  arrival (event-driven since baseline v1.2) and publishes on `/j100_0948/cmd_vel`, which is the lowest-priority input (1) of the
  robot's own `twist_mux`. Joystick (10), interactive marker (8) and RC (12) override it, and the platform e-stop and safety stop
  lock it (255, 254) (`/etc/clearpath/platform/config/twist_mux.yaml`, read 28 Oct). Any teleop message also disengages the
  controller and ends a fault phase.
* **Engage.** The controller starts disengaged; `/treadmill/controller/engage` (SetBool) is refused unless the platform e-stop
  is known to be off, the estimate is valid, the supervisor is not holding or faulted and the robot is within 0.15 m / 0.08 m / 0.35 rad of the setpoint.
* **zenoh.** The robot runs the zenoh router; the PC connects as a client over the lab Wi-Fi (tcp/7447, domain 0). The viz relay
  sends a downsampled cloud, markers and a separate TF branch at 5 Hz (~0.1 MB/s measured on 28 Oct) so that RViz on the PC never
  touches the robot's TF tree.
* **FTMS.** `ftms_logger` on the PC reads the treadmill over BLE and publishes `/treadmill/state` onto the robot graph for the
  recorder and the console only.

![Deployment: the robot (tmux session with the estimator, controller, recorder, check and viz windows), the PC (console, FTMS logger, teleop, RViz) and the simulator, which runs on the PC in an isolated ROS domain.](figures/diag_deployment.png){#fig:deploy width=95%}

## Frames

One convention everywhere (`analysis/baseline_v1/frame_check/frame_conventions.md`): the **treadmill frame** has its origin on
the belt surface under the belt centre, +x toward the console, +y left, z up. @fig:frames shows this frame, the setpoint and the supervisor's footprint limits. The estimate is the pose of `base_link` in this
frame. The setpoint is $x_0 = +0.03$ m, $y = 0$, yaw = 0, the maximin of the margins to the hood and the rear belt end over the
simulated PID runs (276 mm / 278 mm, `analysis/baseline_v1/geometry/setpoint_x0.md`). The robot is placed at $x_0$ by hand
before the reference is taught, so the taught pose and the setpoint coincide. The x0 audit found that $x_0$ enters exactly once
at each place (runner placement, reference capture, controller setpoint, metrics) after two metric bugs were fixed. @fig:tf shows the TF trees on the
robot and in the simulator.

![Frames and the teach-and-hold reference. Left: belt, treadmill frame, base_link at the setpoint, lidar frame and the supervisor's footprint limits (estop 5 cm, warn 10 cm to the hood and the rear belt end; 5 mm to the side edges). Right: heights.](figures/diag_frames.png){#fig:frames width=100%}

![TF trees. On the robot the estimator publishes no TF (publish_tf false); RViz on the PC uses the relay's own viz/ branch. In the simulator the EKF publishes treadmill -> odom.](figures/diag_frames_tf.png){#fig:tf width=85%}

# Estimation

## Teach-and-hold lidar localiser

The localiser captures a reference cloud while the robot stands still at the setpoint and the belt is stopped (20 scans,
voxels seen in at least half of them kept, 0.05 m reference voxel). The capture is refused if any scan moved by more than 10 mm or
0.29 deg relative to the first one or the IMU is not quiet; this check uses onboard signals only. Every later scan is cropped
(own body, region of interest, height band that removes the belt), levelled with the accelerometer roll/pitch, voxel-downsampled
and registered against the reference with a 3-DoF (x, y, yaw) GICP-style solver with a Huber kernel. The covariance comes from
the 3x3 Hessian with the weak directions inflated. The scene is the treadmill frame, hood, uprights and the lab wall; it does
not move with the belt, so the pose is measured in the ground frame.

## EKF

State $s = [x, y, \psi, v_b]$ (pose of base_link in the treadmill frame and belt speed). Prediction at 100 Hz from the measured
wheel speed $v$ and the bias-corrected gyro rate $\omega$:

$$\dot x = v\cos\psi - v_b,\qquad \dot y = v\sin\psi,\qquad \dot\psi = \omega,\qquad \dot v_b = w_b$$

with $v_b$ a random walk ($\sigma = 0.1$ m/s/$\sqrt{s}$, tuned in simulation: convergence 0.15 s after a belt change versus
1.1 s at 0.05; `analysis/stage2/summary_timevarying.md`). Lidar poses are delayed measurements: the filter keeps a 3 s history of
states and inputs, applies each pose at the history entry nearest to `stamp + lidar_time_offset` and re-propagates the later
entries; a pose whose time is ahead of the newest state waits until the state reaches it. A chi-square gate (25, 3 dof) rejects
outliers (re-acquiring after 15 consecutive rejects with inflated noise); the estimate is `valid` while the last accepted lidar
update is less than 0.3 s old. The belt speed is observable only through the lidar: between lidar updates the filter cannot
tell a belt-speed change from a wheel-speed error.

## The voxel bias: finding and fix

In the simulation baseline v1.2 the PID-with-estimate error rose by 3.5 mm in all flat steady scenarios compared with v1. The
investigation (`analysis/baseline_v1/investigation_v1.2_open_items.md`) separated bias and spread per run: the robot error
bias changed from -7.1 mm to +10.9 mm while its spread did not change, and the estimate bias was +8.9 mm in v1 and -8.9 mm in
v1.2, identical across repeats to 0.1 mm. A frame error was excluded (section 2.3). A displacement scan (robot moved through
x0 +- 100 mm in 5 mm steps, belt stopped) showed the cause: the registration error is a sinusoid in the robot position with a
period equal to the source voxel leaf (0.08 m) and an amplitude of 9 mm (@fig:voxel). The voxel grid is fixed to the robot,
so the downsampled scan aliases differently at every position. The bias shrinks with the leaf: peak 9.5 mm at 0.08, 5.4 mm at
0.04, 1.9 mm at 0.02. Dithering the grid removes the bias but turns it into per-scan noise (3.5 mm at 0.04), so it was rejected.

![Registration error versus robot position for three source voxel sizes (simulation sweep, offline replay of the real localiser; `analysis/estimator_eval/results/sweep.md`).](figures/data_voxel_bias.png){#fig:voxel width=90%}

**Fix:** `source_voxel` 0.08 -> 0.02 m (commit "Fix 2"). In simulation the estimator RMS error fell from 9.0 to 2.1 mm and the
PID-with-estimate RMS x to 4.2 / 6.4 / 9.8 mm at 0.3 / 0.5 / 0.8 m/s [measured, sim, 3 repeats]. The cost is compute: on the
robot the per-scan latency p95 is 45.2 ms at 0.02 against the 50 ms criterion (section 7.1), a 5 ms margin; 0.03 is the
documented fallback (bias peak 3.1 mm, p95 33.6 ms).

## Offline evaluation tool

`analysis/estimator_eval/` records simulator bags and replays the real localiser and EKF on them faster than real time, without
Gazebo, for any parameter set. It produced the voxel sweep above (7 variants, 54 poses) and closed-loop error estimates on
recorded motion, and it is how the robot data are replayed (`check_real_bag.py`, `replay_eval.py`). The same idea was used on the
robot's own G2 bag to test the lidar timestamp offset (section 7.5) and, in the MATLAB repo, to check the Simulink port of the
EKF against the robot's live output (section 5.2).

## Real-robot accuracy: Recording B and G0

**Recording B** (26 Oct, belt stopped, robot placed by hand against tape marks, evaluated on the robot with the robot config):
static noise and drift are sub-millimetre (@tbl:recb). The capture's own stillness was 0.7 mm / 0.00 deg. The offsets cannot
separate estimator error from placement error: a nominal +20 mm lateral move read +16.7 mm and a nominal +50 mm longitudinal move
+62.6 mm (+56.2 mm from the preceding return). The deviations go in opposite directions on the two axes, which argues against
an estimator scale error, but this is **not validated**: absolute accuracy needs a measured placement or an independent pose
reference.

::: {#tbl:recb}
Table: Recording B, lidar pose per hold (valid scans; EKF identical within 0.2 mm / 0.02 deg). Robot standing still between hand moves.

| hold | s | x mean [mm] | x std | x drift | y mean [mm] | y std | yaw std [deg] |
|---|---|---|---|---|---|---|---|
| static at the mark | 60 | +30.02 | 0.38 | -0.20 | -0.29 | 0.33 | 0.003 |
| lateral +20 mm (nominal) | 30 | +33.10 | 0.37 | +0.15 | +16.38 | 0.29 | 0.004 |
| back at the mark | 20 | +36.47 | 0.36 | +0.05 | -3.73 | 0.32 | 0.003 |
| longitudinal +50 mm (nominal) | 30 | +92.66 | 0.40 | +0.32 | -3.75 | 0.27 | 0.005 |
| back at the mark | 20 | +30.03 | 1.25 | -1.69 | -2.11 | 0.78 | 0.017 |
:::

**G0** (28 Oct, gate "estimator live, belt stopped, 2 min"; `run_20261028_133125_g0`, started at 13:31:25 UTC, before the reference
capture at 13:31:57; robot e-stop active throughout). **The 1 mm and 2-minute criteria were not met:** max |x error| 2.13 mm and
max |y| 1.26 mm in the lidar pose, and 116.7 s of poses after the capture. The abort criterion ('drift > 2 mm') is not defined precisely in BRINGUP: in the lidar pose, as a slow trend (last vs first 2 s) the drift was -0.41 mm in x
and +0.13 mm in y; as distance from the setpoint the peak was 2.13 mm; in `/treadmill/estimate`, by the definition set after G0 (1 s moving average of the estimate against its mean over the first 2 s) the peak is 1.93 mm. The latency p95 (46.3 ms, limit 50 ms) and the estimate validity
(100 % after the capture) were met. Lidar pose std: x 0.60 mm, y 0.35 mm [measured, one run]. The bag on the PC, `run_20261028_163037_g0`, is a stray recording started
there by mistake and stopped before the capture; it says nothing about G0. The G0, G1 and G1b numbers are reproduced from the raw bags by
`analysis/lab_20261028/verify_g0_g1.py` (archive: `docs/bag_archive.md`).

**G1b** (robot engaged, belt 0, 62.8 s): x error std 0.79 mm (min -2.6 / max +2.4), y std 0.30 mm, yaw std 0.01 deg, controller
in low-speed mode. G0, with the robot held still, already shows a slow x wander in the lidar pose (1 s average std 0.53 mm; raw std 0.60 mm including 0.20 mm scan-to-scan noise), most of it correlated with the scan
levelling (pitch/roll). G1b differs: levelling explains little of its x wander, the wander is about twice that of G1, and it has a sharp
0.128 Hz component, which is consistent with real motion such as wheel stick-slip [measured, one run; cause not confirmed].

# Control design

## Models and the loss of controllability at $v_b = 0$

With heading $\psi$ near zero and the wheels running at about the belt speed, the model splits into a longitudinal channel
($\dot x = v\cos\psi - v_b$) and a lateral one. Linearised around $\psi = 0$, $v = v_b$:

$$\dot y = v_b\,\psi,\qquad \dot\psi = \omega \quad\Rightarrow\quad A=\begin{bmatrix}0&v_b\\0&0\end{bmatrix},\; B=\begin{bmatrix}0\\1\end{bmatrix}$$

The controllability matrix $[B\;AB]$ has rank 2 for $v_b\neq0$ and rank 1 at $v_b = 0$ (`~/treadmill_matlab/models/lateral_model.m`).
A skid-steer robot cannot move sideways; it corrects $y$ only by steering while it moves relative to the ground, and on the
treadmill "moving relative to the ground" means the wheels running at the belt speed. With the belt stopped, $y$ is
uncontrollable by smooth feedback (the Brockett obstruction [UNVERIFIED citation, see section 8]); the belt is what makes the
lateral regulation possible.

## PI with belt-speed feed-forward (longitudinal)

Inverting the model with a virtual input $u_x = \dot x$ gives

$$v = \frac{\hat v_b + u_x}{\max(\cos\hat\psi,\,0.5)},\qquad u_x = -k_p e_x - I,\qquad \dot I = k_i e_x + k_t\,(u_x - u_{x,\mathrm{sat}})$$

so that with a perfect belt estimate the closed loop is $s^2 + k_p s + k_i = 0$. The integral term removes the constant part of
the belt-speed error and of the wheel scale error. Anti-windup is back-calculation ($k_t = 5$ 1/s) with conditional
integration (no error term while saturated). The robot configuration places both poles with $\omega_n = 1.0$ rad/s,
$\zeta = 0.9$ ($k_p = 1.8$, $k_i = 1.0$). Since 28 Oct the feed-forward passes through a first-order low-pass of 0.3 s
(section 7.5). The feed-forward-only controller (FF_ONLY, $v = \hat v_b$, $\omega = 0$) is kept as an ablation: it has no
position stiffness, so any belt-speed error integrates into position.

## Gain-scheduled lateral law and the low-speed mode

Pole placement on $\ddot y = v_b\,\omega$ gives

$$\omega = -2\zeta\omega_n\,e_\psi - \frac{\omega_n^2}{v_\mathrm{sched}}\,e_y,\qquad v_\mathrm{sched} = |v_{ff}|$$

with $\omega_n = 1.0$ rad/s, $\zeta = 0.8$ on the robot. The gain on $y$ is scheduled with $1/v_b$ because the plant gain is
proportional to $v_b$. Below `v_min_sched` the controller enters the **low-speed mode**: it holds $x$ and heading only and
accepts the $y$ error. On the robot the threshold was 0.25 m/s in G2, where the oscillating belt-speed estimate (around 0.278 m/s)
crossed it 81 times in 24 s; since 28 Oct it is 0.15 m/s with 0.05 m/s hysteresis (run mode is left only below 0.10).

Limits: $-0.2 \le v \le 0.7$ m/s, $|\omega| \le 0.5$ rad/s in the controller; the supervisor adds $|dv/dt| \le 0.5$ m/s^2.
After an estimate jump of more than 20 mm or 1 deg between consecutive estimates the feedback terms are rate-limited for
0.5 s (0.1 m/s^2, 0.3 rad/s^2); the feed-forward is not. @fig:block shows the loop as it runs on the robot and
@tbl:params the parameters.

![Control block diagram of the real-robot loop. Red dashed: the second loop that a lidar timestamp offset closes through the belt-speed estimate and the feed-forward (section 7.5). Forward path downward on the left, measurement path upward on the right; rates in brackets.](figures/diag_control_block.png){#fig:block width=100% docx-width=92%}

::: {#tbl:params}
Table: Loop parameters on the robot (control_robot.yaml, estimator_robot.yaml, sysid 26 Oct). "G2" marks values that differed in the G2 run.

| block | parameter | value | source |
|---|---|---|---|
| controller | rate | 50 Hz | control.yaml |
| controller | longitudinal $k_p$, $k_i$, $k_t$ | 1.8 1/s, 1.0 1/s^2, 5 1/s | control_robot.yaml / control.yaml |
| controller | lateral $\omega_n$, $\zeta$ | 1.0 rad/s, 0.8 | control_robot.yaml |
| controller | feed-forward low-pass | 0.3 s (G2: none) | control_robot.yaml |
| controller | `v_min_sched` / hysteresis | 0.15 / 0.05 m/s (G2: 0.25 / 0) | control_robot.yaml |
| controller | limits | $v \in [-0.2, 0.7]$ m/s, $\lvert\omega\rvert \le 0.5$ rad/s | control_robot.yaml |
| supervisor | acceleration limit | 0.5 m/s^2 | control_robot.yaml |
| EKF | rate, $\sigma_{v_b}$ walk, gate | 100 Hz, 0.1 m/s/$\sqrt{s}$, chi2 25 | estimator.yaml |
| EKF | `lidar_time_offset` | 0.19 s (G2: 0) | estimator_robot.yaml |
| localiser | source voxel | 0.02 m | estimator.yaml |
| actuator, v | $K$, $\tau_m$, $T$ | 1.00, 0.028 s, 0.08 s (sine sweep); steps: 0.99, 0.083 s, 0.08 s | sysid 26 Oct |
| actuator, $\omega$ (gyro) | $K$, $\tau_m$, $T$ | 0.82, 0.11 s, 0 (yaw_osc); steps: 0.89, 0.094 s, 0.08 s | sysid 26 Oct |
| platform | diff_drive limits | 2 m/s, +2 / -4 m/s^2, 4 rad/s | clearpath diff_4wd.yaml (PC copy) |
:::

## Margins with the measured actuator

The actuator was identified on the robot on 26 Oct (section 7.1) as $K e^{-Ts}/(\tau_m s+1)$ per channel. With that model
and a 20 ms allowance for the 50 Hz loop, the design analysis (`~/treadmill_matlab/design/delay_margins.m`) gives the margins
in @tbl:margins. The real actuator costs 10-30 deg against the pre-sysid assumption ($\tau = 0.05$ s, no delay). The
recommendation for the first bring-up was $\omega_n = 1.0$-1.5 rad/s; the robot runs 1.0. These margins assume a known belt
speed; the loop through the estimator is analysed in section 5.3. @fig:looplong shows the simplified linear loops analysed in @sec:linear-analysis.

::: {#tbl:margins}
Table: Phase margin / delay margin of the longitudinal PI and the lateral law with the measured actuator ($v_b$ = 0.5 m/s for the lateral loop; `design/delay_margins_20261026.txt`).

| $\omega_n$ [rad/s] | long. nominal ($\tau$ 0.083, T 0.08) | long. conservative (0.086, 0.10) | lat. nominal (0.089, 0.08) | lat. conservative (0.125, 0.08) |
|---|---|---|---|---|
| 1.0 | 53.9 deg / 507 ms | 51.5 / 485 | 51.5 / 532 | 48.1 / 502 |
| 1.5 | 44.5 / 283 | 41.0 / 260 | 42.6 / 297 | 38.0 / 270 |
| 2.0 | 35.5 / 172 | 30.9 / 150 | 34.0 / 181 | 28.6 / 156 |
| 3.0 | 19.1 / 64 | 12.5 / 42 | 18.3 / 67 | 12.1 / 47 |
:::

![Simplified linear loops (as linearised in section 5.3). Top: longitudinal axis with the PI, the feed-forward filter and the EKF; the red path is the offset-induced belt-speed error. Bottom: lateral axis; the loop gain does not depend on $v_b$ while the schedule holds.](figures/diag_loop_longitudinal.png){#fig:looplong width=100%}

![](figures/diag_loop_lateral.png){width=100%}

## Supervisor and fault behaviour

The safety supervisor sits between the controller and the robot (@fig:states). Its design rule for the real belt is that
**stopping is not safe**: with the wheels still, the belt carries the robot backwards at belt speed, and from $x_0$ the rear of
the robot is 0.476 m from the belt end (1.7 s at 0.278 m/s). The belt cannot be stopped from the PC; only the safety key or the
console stops it, and slowly. On a fault the robot therefore keeps controlling or walking while a person pulls the key:

* **hold** (recoverable, up to 0.5 s) when the estimate is invalid or the controller silent: $v$ = last belt-speed estimate;
* **fault_track** (estimate valid, e.g. a position limit): station keeping continues with no time limit; the controller keeps
  its integrators; if the controller is silent the supervisor runs a fallback law on the estimate; ends with `fault_stopped`
  once the belt is seen stopped (belt-speed estimate and wheel speed below 0.05 m/s for 1 s);
* **fault_walk** (estimate invalid): open loop at the last belt-speed estimate, heading held at the setpoint yaw with the gyro,
  for 1.5 s from the fault start, then **fault_ramp** to zero at 0.5 m/s^2.

`fault_track` was added on 28 Oct after G2, where a lateral-limit fault with a valid estimate had stopped the robot on the
running belt and the walk had held the heading the push produced (section 7.6). The walk time was chosen from a 1-D envelope
model (section 7.3).

![Safety supervisor state machine (from `safety_supervisor_node.cpp`).](figures/diag_supervisor_states.png){#fig:states width=85%}

# Simulink model and its validation against the robot

The MATLAB repo now holds a Simulink model of the full real-robot loop (`~/treadmill_matlab/simulink/`, commit `daa5d8e`).
It is built programmatically by `build_station_keeping.m`, so it is reproducible and diffable, and its parameters are read at
run time from the installed robot configs and the sysid results by `params_robot.m`, which also records the source of every
value. This section summarises it; `simulink/README.md` has the details and the commands.

## Structure

One subsystem per part (@fig:slxtop): Belt (reconstructed real belt speed or synthetic ramps), Disturbance (pushes),
Actuator (diff_drive limits, dead time, static friction, first-order lag per channel), Robot (nonlinear kinematics in the
treadmill frame), Lidar (10 Hz, latency, the timestamp offset, 0.4 mm noise), Wheels/IMU (50 Hz, as the EKF sees them),
Estimator (a line-by-line MATLAB port of `treadmill_ekf` in a MATLAB Function block), Controller (the `controller_node` PID law
including the estimate-jump re-entry, and the supervisor's normal path) and Logging. Solver: fixed step 1 ms. @fig:slxctl to @fig:slxideal in appendix B show the subsystems.

![Top level of `station_keeping.slx` (exported from MATLAB with `print`, not a screenshot).](figures/slx_model.png){#fig:slxtop width=100%}

Two modelling choices were forced by the data and are documented as such:

* **Actuator fit.** The default is the 26 Oct small-signal fit (sine sweep, yaw oscillation), not the step fit: the step fit
  ($\tau_m$ ~0.08 s) contains the platform's 2 m/s^2 acceleration ramp, which the model applies separately. On the belt the
  wheels respond faster still: a fit on the 28 Oct belt runs gives $K$ 1.01, $\tau_m$ 0.010 s, $T$ 0.06 s, and at 1.67 Hz the
  robot's wheel speed lags the command by 0.076 s (belt fit 0.070, sweep fit 0.108, step fit 0.148).
* **Timing [inferred].** On the robot's clock a lidar pose arrives 0.152 s after its stamp but describes the robot at
  stamp + 0.19 s on the wheel/IMU time line, so it would reach the EKF 38 ms before the wheels show the same motion. That is only
  causal if the MCU data (wheels, platform IMU) themselves lag the motion. The model puts this lag ($d_w$ = 0.08 s) on the wheel
  and gyro measurements, which leaves a lidar latency of 42 ms. Every delay the EKF and the controller see is independent of
  how $d_w$ is split; the absolute latencies are not measured (@fig:timing).

![One lidar pose through the loop on the robot, with the measured latencies (grey: measured only in the simulator).](figures/diag_timing.png){#fig:timing width=100%}

## Validation

The wheel deadband (0.010 m/s) is an assumed value: in the G1b run the wheels stayed still 83 % of the time, 98 % of those samples at commands below 5 mm/s, but also at commands up to 11.6 mm/s; the run (5 samples at ≥ 10 mm/s) is too short to identify it. Its effect is to be checked by a sensitivity study. The lidar yaw noise (0.01 deg) is conservative; the stationary runs G0 and G1 give 0.003-0.004 deg.

Each ported block was first checked open loop against the robot's own logs (recorded inputs on their receive times):

::: {#tbl:ports}
Table: Open-loop checks of the ported code against the robot logs (`simulink/results/ports.md`). Signal standard deviations in brackets.

| check | G2 (offset 0) | G2c | G2r |
|---|---|---|---|
| EKF port: belt-speed estimate, RMS difference | 1.7 mm/s (46) | 0.2 mm/s (80) | 0.4 mm/s (128) |
| EKF port: x, RMS difference | 0.63 mm | 0.05 mm | 0.10 mm |
| controller + jump detection: v_cmd, RMS difference | 0.2 mm/s (51) | 1.2 mm/s (84) | 0.8 mm/s (127) |
| re-entry flag identical (active fraction) | 100 % (86 %) | 100 % (0 %) | 100 % (0 %) |
| supervisor: cmd_vel, RMS difference | 9 mm/s | 1.7 mm/s | 2.1 mm/s |
:::

Then the closed loop, with the model driven only by the reconstructed real belt speed (and, for the G2r pushes, by a
disturbance estimated from the run inside the push windows):

* **G2c** (clean run, belt 0.267 m/s, 13-99 s): RMS model - robot x 1.5 mm, y 1.4 mm, yaw 0.12 deg, $v_\mathrm{cmd}$ 4.8 mm/s,
  belt-speed estimate 5.1 mm/s. Belt start: x peak -64.3 mm (robot) / -63.9 mm (model) (@fig:slxg2c).
* **G2r** (one closed-loop run, 164-317 s): speed changes agree to 1-2 mm RMS per segment; the saturation at 0.79 m/s
  ($> v_\mathrm{max}$ 0.7) gives x -212 mm (robot) / -211 mm (model), 96 % / 96.5 % of the cycles saturated; the lateral push
  gives y peak -34.5 / -32.7 mm and yaw +6.9 / +6.9 deg (@fig:slxsat).
* **G2 oscillation** (@tbl:osc, @fig:slxosc): with the timestamp offset not compensated the model oscillates at 1.67 Hz, with
  80 controller mode switches against the robot's 81; with the offset compensated the cycle is gone. With the current controller
  (0.3 s feed-forward low-pass) the model does not oscillate even without the offset.

![G2c: model (blue) against the robot (dark) over the whole run, driven only by the real belt speed.](figures/slx_g2c_model_vs_robot.png){#fig:slxg2c width=90%}

![G2r: speed-up to 0.79 m/s, saturation at $v_\mathrm{max}$ and the console decreases, model against robot.](figures/slx_g2r_saturation.png){#fig:slxsat width=90%}

::: {#tbl:osc}
Table: The G2 limit cycle (100-124 s, belt 0.278 m/s) in the model and on the robot. The model is driven by the reconstructed belt with a 2 s mean (the 0.5 s reconstruction still carries part of the robot's own 1.67 Hz motion).

| case | x amplitude 1-2.5 Hz [mm] | peak [Hz] | belt-speed estimate std [m/s] | $v_\mathrm{cmd}$ std [m/s] | mode switches |
|---|---|---|---|---|---|
| robot G2 (offset 0, G2 controller) | 13.1 | 1.67 | 0.047 | 0.040 | 81 |
| model, G2 controller, offset 0 | 6.6 | 1.67 | 0.031 | 0.042 | 80 |
| model, G2 controller, offset 0.19 | 0.4 | none | 0.003 | 0.004 | 0 |
| model, current controller, offset 0 | 0.3 | none | 0.003 | 0.004 | 0 |
| robot G2c (offset 0.19, current controller, 40-90 s) | 2.0 | 1.30 (no cycle) | 0.006 | 0.006 | 0 |
:::

![The limit cycle: model with and without the offset compensation against the robot (top: x error, middle: belt-speed estimate, bottom: spectra).](figures/slx_oscillation.png){#fig:slxosc width=95%}

Two model bugs were found by these checks and are worth recording. Simulink's default slow-to-fast Rate Transition adds one
slow-rate sample of delay (100 ms for the 10 Hz lidar), which halved the oscillation frequency until the transitions were made
plain sample-and-holds. And the controller port only matched the robot after the estimate-jump re-entry was ported: in G2 it
was active 86 % of the time, and without it the port missed the recorded command by 39 mm/s RMS.

## Linear analysis of the loop with the estimator {#sec:linear-analysis}

Simulink Control Design linearises the model at steady station keeping on the G2 belt (0.278 m/s). Because the EKF block keeps a
3 s history and updates at 10 Hz it cannot be linearised by perturbation; for the linearisation it is replaced (block
substitution) by its steady-state linear equivalent: two Kalman filters (longitudinal $[x, v_b]$ and lateral $[y, \psi]$) with
the node's Q and R, and the delayed-measurement handling kept exactly (the filter runs on the history entry the pose is fused
at and is re-propagated, or the pose waits). The loop is broken at the actuator input.

::: {#tbl:linmargins}
Table: Longitudinal loop margins at 0.278 m/s (`simulink/results/linear_margins.md`). Feed-forward only = $k_p = k_i = 0$, only its gain margin is meaningful.

| case | crossover | phase margin | delay margin | gain margin | closed loop |
|---|---|---|---|---|---|
| ideal state, no estimator | 1.87 rad/s | 70 deg | 652 ms | - | stable |
| EKF, offset compensated, G2 controller | 1.85 rad/s | 61 deg | 578 ms | 16.4 dB at 13.6 rad/s | stable |
| EKF, offset compensated, current controller | 1.86 rad/s | 62 deg | 578 ms | 16.8 dB at 12.9 rad/s | stable |
| **EKF, offset 0 (as in G2), G2 controller** | 13.8 rad/s | -28 deg | - | **-1.7 dB** at 11.9 rad/s | **unstable pair at 1.94 Hz** |
| EKF, offset 0, current controller | 9.0 rad/s | 27 deg | 53 ms | 1.8 dB at 10.7 rad/s | stable, barely |
| feed-forward only, offset compensated, G2 controller | - | - | - | 35.1 dB | - |
| feed-forward only, offset 0, G2 controller | - | - | - | 4.3 dB | - |
| feed-forward only, offset 0, current controller | - | - | - | 11.1 dB | - |
:::

The lateral loop is not affected by the offset (ideal 57 deg at 1.42 rad/s, with the EKF 50 deg, GM 18.5 dB).

**Why the offset destabilises the loop.** With poses stamped 0.19 s early and fused at their stamp, the EKF compares the lidar
position of time $t$ with its own prediction for $t - m$, $m$ = 0.19 s. The difference is the distance the robot moved in
those 0.19 s, $m\,\dot x$, and the only state that can explain a position surprise is the belt speed, so $\hat v_b$ picks up
approximately $m\,\dot x$. The belt-speed estimate is the controller's feed-forward with gain 1, which closes a second loop
$v_\mathrm{cmd} \to$ wheels $\to \dot x \to$ lidar $\to \hat v_b \to v_\mathrm{cmd}$ with the gain of a differentiator:
the feed-forward-only loop rises at +20 dB/decade from -35 dB at 0.1 rad/s, i.e. $|L_{ff}| \approx 0.18\,\omega$, which is
$m\,s$ (@fig:bodeff). A differentiator has more gain the faster the motion, while the actuator (~0.1 s), the lidar latency and
the EKF lag take away phase; at 10-12 rad/s this path alone reaches -1.5 dB with the phase near -180 deg, and together with
the PI loop the gain margin is -1.7 dB: the linear loop is unstable with a pole pair at 1.94 Hz. @fig:bodelong shows the
longitudinal loop transfer for the three estimator cases.

**Why the robot showed a limit cycle at 1.67 Hz rather than divergence.** Two rate limits in the real loop bound the
amplitude: the estimate jumps of more than 20 mm at every lidar update triggered the controller's re-entry rate limit
(0.1 m/s^2 on the feedback) 86 % of the time in G2, and the supervisor's acceleration limit (0.5 m/s^2) was active in 79 % of
the cycles. A rate limit adds phase lag that grows with amplitude, so the oscillation settles where the loop's describing
function crosses -1, at a lower frequency than the linear pole (1.67 against 1.94 Hz). The nonlinear model reproduces this
(@tbl:osc).

**The filter-only case.** The 0.3 s feed-forward low-pass alone makes the loop stable even with the offset (GM 1.8 dB, PM
27 deg), consistent with the nonlinear model; with both fixes the loop has 16.8 dB / 62 deg. On the robot both fixes were
deployed together (section 7.5), so the filter-only case has **not been tested on the robot**.

![Longitudinal loop transfer for the three estimator cases (left: G2 controller, right: current controller).](figures/slx_bode_longitudinal.png){#fig:bodelong width=95%}

![The feed-forward loop alone ($k_p = k_i = 0$): without compensation it is a differentiator of gain ~m.](figures/slx_bode_feedforward.png){#fig:bodeff width=95%}

## What does not match the robot yet

* The model's G2 cycle has the right frequency and command amplitude but half the x amplitude (6.6 vs 13.1 mm); part of the
  robot's 1.67 Hz x motion is not explained by the wheels.
* The robot's y and yaw wander by about +-3 mm / +-0.3 deg at ~0.1 Hz in steady state; the model has no lateral disturbance.
* The longitudinal component of hand pushes is not reproduced (G2r push 1: robot -32 mm, model +19 mm): a push is a force, and
  replaying it as an estimated velocity disturbance cannot react to the model's different command.
* The MCU-delay split is inferred, not measured; latency jitter is not modelled.
* Only the supervisor's normal path is modelled; the e-stop wind-up and its fix (section 7.6) are not.
* The linear EKF equivalent spreads the 10 Hz update over the 100 Hz steps (equivalent noise); the lidar sample-and-hold is
  approximated by a 50 ms delay.

# Simulation infrastructure and the bugs found there

The simulator (Gazebo Harmonic, a generated model of the treadmill from `treadmill.yaml`, the Jackal configured like the real
j100-0948 including the XT32 scan pattern) was used for the estimator (Stage 2), the controllers (Stage 3) and a PID baseline of
132 runs (11 scenarios x {FF_ONLY, PID} x {estimate, oracle} x 3 repeats, @fig:baseline). The oracle input feeds the controller
the ground truth (test-only remap) and separates estimation cost from control. Most of the effort in this phase went into
making those numbers trustworthy; each bug below changed results and each taught something about the real system.

![Simulation baseline v1.2 (tag `pid-baseline-v1.2`), before the voxel fix. PID with the oracle stays at or below 7.3 mm RMS everywhere; with the onboard estimate it is 11.5-35 mm, which was the starting point of the voxel investigation.](figures/data_baseline_v12.png){#fig:baseline width=100%}

**dt = 0 cycles (Stage 3c).** With a real-time factor below 1 the controller's 50 Hz wall timer sometimes fired twice within one
sim clock tick. The node treated a cycle with $dt = 0$ as an estimate outage, which armed the 0.5 s bumpless re-entry; ~4 % of
cycles were such cycles and the re-entry was active 55-65 % of every run. PID with the estimate went from 8 to 31-175 mm RMS in
Stage 3b. An ablation of the hardening features (75 runs) pointed to the re-entry, and the fix was to skip a cycle without
elapsed time (e.g. steady 0.8 m/s: 167 -> 12 mm). The timing audit then moved all loops to the node clock with explicit $dt\le0$
handling and clock-jump callbacks (baseline v1.1). *Lesson:* a defensive mechanism with a wrong trigger can dominate the
behaviour; the same re-entry later dominated the real limit cycle.

**Stale-command latency (v1.2).** A command-path probe showed that the supervisor, whose timer fired at the same sim instant
as the controller's, ran first and forwarded the *previous* command: 1258 of 1277 changed commands were 15-25 ms late, while the
stamps said 0.3 ms. The supervisor became event-driven (filter and forward on arrival, timer only as watchdog); the first
version still lagged by a phase race and was fixed by letting the watchdog act only after 1.5 periods. The FF_ONLY-oracle offset,
a pure latency measure, went from 89 to 68-70 ms. *Lesson:* stamps can hide latency; measure by content.

**Setup on the oracle (Fix 1).** FF_ONLY-estimate runs failed the x0 guard 28 times in v1.2 and in v1 / v1.1 had silently
started 45-97 mm ahead of the setpoint: during the runner's setup (belt ramp-down, teleport, EKF reset) the controller was
already on the estimate input and drove the robot with the previous run's stale belt-speed estimate. The setup now runs on the
oracle and switches to the run's own input only when the robot stands at x0 with a valid estimate. *Lesson:* experiment
harnesses need their own invariants (start state checked from ground truth).

**Runner health.** Each run is checked (240 scans, real-time factor relative to the session median, no lidar-outage or watchdog
hold); a failing run is discarded and re-queued with a sim restart. In v1.1 the sim degraded after about an hour (scans per run
fell from 240 to 170-210); 37 runs were re-taken. Stale Fast DDS shared-memory segments from killed sessions (172 had piled up)
made discovery flaky until the runner cleaned unused ones after each stop. *Lesson:* a long batch needs health checks per run,
not per batch.

**The parallel-runner discovery race (WIP branch `wip/parallel-runner`, not merged).** Running N sim instances in separate ROS
domains and Gazebo partitions worked for N = 1 and 2; at N = 3 one instance stalled for 7051 s while its runner waited
forever on `/clock`. Gazebo itself was running (sim clock 5900 s). The ROS side never received `/clock` because the bridge's
subscription to the server's advertisement was lost in a start-up discovery race; it connected the moment another participant
joined the partition. A reproduction started three instances at once and only one of three came up. A readiness probe, a held
start lock, a stall watchdog and a heartbeat were written but are **untested**, and the par_n3 / par_n4 results are invalid.
*Lesson:* "the runner exited 0" is not evidence that an instance did valid work; report per-instance status from facts.

Other simulator findings: the sim lidar lost a quarter of the 2 MB clouds through a reliable-publisher / best-effort-subscriber
mismatch (fixed with a sim-only reliable subscription); rendering the lidar on the RTX 4070 raised the real-time factor from 0.46
to 0.83 with no scan gaps.

# Lab work

## 26 October: sysid, timing and Recording B

**Actuator identification** (sysid tool streaming profiles on the lowest twist_mux input, battery 26.0-26.5 V): @tbl:sysid.
$\tau_m$ and $T$ trade off (step sum 0.15-0.18 s is the robust quantity); the sine sweeps (0.1-3 Hz, small amplitude) see a
shorter lag with the same dead time. The wheel-based yaw rate overestimates the IMU yaw rate by 7-11 % on this floor (the EKF
uses the gyro).

::: {#tbl:sysid}
Table: First order plus dead time per channel, real robot, 26 Oct (`treadmill_matlab/sysid/sysid_fit_results_20261026.csv`).

| run | channel | K | $\tau_m$ [s] | T [s] | fit % |
|---|---|---|---|---|---|
| linear steps (2 runs) | v_cmd -> v_wheel | 0.995 / 0.992 | 0.086 / 0.079 | 0.06 / 0.10 | 91.7 / 91.6 |
| sine sweep (2 runs) | v_cmd -> v_wheel | 1.001 / 1.003 | 0.029 / 0.027 | 0.08 | 98.0 / 98.1 |
| angular steps | w_cmd -> w_wheel / w_imu | 0.953 / 0.886 | 0.089 / 0.094 | 0.08 | 92.2 / 88.3 |
| yaw oscillation | w_cmd -> w_wheel / w_imu | 0.945 / 0.825 | 0.125 / 0.111 | 0.00 | 94.0 / 84.1 |
:::

**Estimator timing on the robot** (Recording B replayed at 1x on the robot): per-scan latency p95 45.2 ms at source voxel
0.02 (max 95 ms), 33.6 ms at 0.03; localiser 27 % of one core. Decision: 0.02 stays (criterion p95 < 50 ms), small margin.
On 28 Oct, live with the ZED running: p95 46.4-46.6 ms, and the viz relay added 1.3 ms p95. **Recording B** is in section 3.5.
A ZED wrapper crash (SIGSEGV during the in-place yaw oscillation) stopped the camera for the rest of the day; the camera is not
used by the loop.

## FTMS: it reports the setpoint

On 28 Oct the FTMS speed equalled the console target in all 301 samples of G2 and jumped when a key was pressed: **FTMS reports
the console setpoint, not the belt**. The real belt speed reconstructed from the robot's wheels and lidar (wheel speed minus
lidar dx/dt while driving) was 0.272 m/s for "1.0 km/h" (-2 %), 0.445 for "1.5" (+7 %) and 0.733-0.740 for "2.4" (+10-11 %);
in G2r "2.7 km/h" was 0.79 m/s. FTMS therefore reads up to ~11 % low at higher speeds. Real ramps from wheels + lidar:
+0.13..0.22 m/s^2 up and -0.20 / -0.21 m/s^2 down. The earlier FTMS-derived ramps (26 Oct console stop -0.14, 28 Oct "console
decrease ~-2 m/s^2", acceleration +0.10) were setpoint ramps and are withdrawn. Consequences: the reconstruction works only while
the robot drives on the belt (it reads 0 when the robot is held), and an independent belt-speed sensor is needed for ground
truth [measured, 3 speeds, 1 day].

## Safety key and the fault envelope

The safety key stopped the belt from 0.83 m/s in 1.88 s (stopwatch), about -0.44 m/s^2 [preliminary: one measurement, not
against an independent belt reference]. A 1-D model of the fault walk (`analysis/robot_bringup/walk_model.py`: fault at 0,
alarm after the 0.5 s hold, key pulled $t_k$ after the alarm, measured actuator lag) gives forward / rearward travel against the
clearances 0.416 m (hood) and 0.476 m (rear). With the real belt deceleration (~0.20 m/s^2) and a 1.5 s walk, rearward travel at
key 1.0 / 1.5 / 2.0 s is 0.06 / 0.20 / 0.34 m at 0.278 m/s (inside) but 0.28 / 0.53 / 0.78 m at 0.5 m/s. No single walk time
covers both quick and late key pulls at 0.5 m/s, so `fault_walk_time` is 1.5 s, the gates stay at low speeds, and a slack tether
to the handrail is attached whenever the belt runs. Since `fault_track`, the open-loop walk applies only when the estimate is
lost.

## Bring-up gates G0-G2c

The bring-up follows gates (docs/BRINGUP.md), each with pass and abort criteria; roles are fixed (one person on the safety key,
one at the PC) and the abort action is "key first". @tbl:gates summarises them.

::: {#tbl:gates}
Table: Bring-up gates on 28 Oct (robot configuration as listed; times UTC).

| gate | what | result |
|---|---|---|
| P0-P3 | sim validation of the robot launch files, sync/build, twist_mux and key, battery | done (twist_mux as assumed; key ~-0.44 m/s^2) |
| G0 | estimator live, belt stopped, 2 min | **1 mm and 2-minute criteria not met**: max \|x\| 2.13 mm, \|y\| 1.26 mm (lidar pose), 116.7 s of poses; abort criterion not defined precisely (lidar pose: trend -0.41 / +0.13 mm, peak from the setpoint 2.13 mm; `/treadmill/estimate`: 1.93 mm by the definition set after G0); latency p95 46.3 ms and estimate validity met (section 3.5) |
| G1 | engage, belt 0 | invalid: robot e-stop active, mux locked, 0 platform commands |
| G1b | engage, belt 0, 62.8 s | pass: x std 0.79 mm, y std 0.30 mm |
| G2 | belt 0.278 m/s + hand tests up to 2.4 km/h | 1.67 Hz limit cycle; saturation above v_max; lateral fault stopped the robot |
| (fixes A-C) | fault_track, lidar_time_offset 0.19, v_min_sched 0.15 + hysteresis, FF low-pass | tested in sim, built on the robot 15:16 |
| G2c | belt 0.267 m/s, nobody touching | cycle gone: x RMS 9.5 -> 2.0 mm |
| G2r | belt 0.27-0.79 m/s with hand tests | fault_track worked; saturation again at 0.79 m/s |
:::

## G2: the 1.67 Hz oscillation and its root cause

G2 (engaged 16:43-16:46 local) oscillated at 1.67 Hz at every belt speed: lidar x +-15-25 mm, wheel speed +-0.04 m/s, the IMU
showed +-1 m/s^2 (the robot shook), and the EKF estimate was worse than the lidar it fused (x RMS 23 mm against 10 mm). The
belt-speed estimate, fed forward with gain 1, swung +-0.05 m/s in phase with the command (@fig:g2zoom). The designed loop
(crossover ~2 rad/s) could not explain a 10.5 rad/s oscillation, and the simulator, with exact timestamps, showed no cycle.

![G2, steady 0.278 m/s: the 1.67 Hz cycle in the lidar pose, the estimate, the command and the belt-speed estimate (`analysis/lab_20261028`).](figures/lab_g2_zoom_steady.png){#fig:g2zoom width=85%}

**Root cause: a timestamp offset between the lidar and the wheel/IMU data in the EKF.** Against the command, the wheel speed
lagged by 0.080 s and the IMU-integrated velocity by 0.085 s, consistent with the sysid. The lidar ground velocity, taken at
the pose stamp, *led* the command by 50-60 ms, which real motion cannot do. Cross-correlating the lidar ground velocity with the
wheel speed in four windows gave +0.175 to +0.195 s: a pose stamped $t$ describes the robot at $t + 0.19$ s on the EKF's time
line (`estimate_lidar_offset.py`). The Hesai driver stamps each cloud with the PC receive time of its first packet; ~0.05 s is the
mid-scan, and the rest could not be split between the lidar and the MCU paths with these data.

**Confirmation in three ways.** (1) Offline replay of the real EKF on the G2 bag with the stamps shifted: belt-speed estimate std
at 0.278 m/s 0.045 m/s (recorded stamps, = live) -> 0.018 m/s (offset 0.19); at 0.445 m/s 0.039 -> 0.012. (2) The closed-loop
simulator with the opposite misalignment injected reproduced the cycle at 1.69 Hz. (3) The Simulink model reproduces it at 1.67 Hz
and the linear analysis explains it (section 5.3).

**Fixes, deployed together on 28 Oct:** EKF parameter `lidar_time_offset` = 0.19 s (robot config; 0 in the sim), the 0.3 s
feed-forward low-pass, and `v_min_sched` 0.15 with 0.05 hysteresis (the oscillating estimate had flapped the mode 81 times).
**G2c confirmed it** (@fig:g2c, @tbl:g2c). Because the fixes went in together, the hardware data cannot say which one removed
the cycle; the model says either alone would have (section 5.3). The offset is a property of this driver/MCU/network setup and
must be re-estimated after any change.

![G2 against G2c, 20 s of steady belt each: x error and spectra (`analysis/lab_20261028/g2c_vs_g2.png`).](figures/lab_g2c_vs_g2.png){#fig:g2c width=85%}

::: {#tbl:g2c}
Table: G2 (before the fixes) against G2c (after), x from the lidar pose. One run each [measured, preliminary as a statistic].

| | G2 steady 0.278 (24 s) | G2c steady 0.267 (50 s) |
|---|---|---|
| x error RMS / peak [mm] | 9.5 / -29.1 | 2.0 / -6.8 |
| amplitude of x in 1-2.5 Hz [mm] | 14.4 | 2.2 |
| y RMS [mm], yaw RMS [deg] | 2.7, 0.15 | 1.5, 0.14 |
| estimate vs lidar x RMS [mm] | 15.6 | 1.6 |
| belt-speed estimate std [m/s] | 0.046 | 0.006 |
| $v_\mathrm{cmd}$ std [m/s] | 0.051 | 0.006 |
| IMU acc x std [m/s^2] | 0.71 | 0.16 |
| controller mode switches | 81 | 0 |
:::

The belt start (0 -> 0.27 m/s) gives the largest error of a clean run: -57 to -64 mm, settled in ~5 s, the same before and after
the fixes; it is the feed-forward lag (EKF + 0.3 s filter) at the real ramp. This is the motivation for the IMU belt-acceleration
idea (section 9).

## G2r: fault_track on the robot, saturation, and the e-stop wind-up

**fault_track** (@fig:g2rft): a lateral push to y -35 mm, yaw +7 deg triggered `lateral_limit` with a valid estimate. Station
keeping continued: the supervisor forwarded the controller's command (differences within the acceleration limit), y was back
within 10 mm in ~0.4 s, yaw below 1.3 deg in ~1.5 s, followed by 18 s of normal holding with further disturbances. When the
belt was stopped from the console, the phase ended with `fault_stopped` exactly 1.0 s after the belt-speed estimate and wheel
speed fell below 0.05 m/s. Under the G2 rules the same push would have stopped the robot on the running belt [measured, one
event].

![G2r: lateral push -> lateral_limit -> fault_track -> belt stopped -> fault_stopped.](figures/lab_g2r_fault_track.png){#fig:g2rft width=85%}

**Saturation.** "2.7 km/h" was really 0.79 m/s, above $v_\mathrm{max}$ = 0.7: the command sat at the limit and the robot
drifted back to x -212 mm (in G2: -154 / -196 mm at 0.73-0.74 m/s, beyond the 10 cm abort criterion). This is a configuration
limit, not a control failure; the gates now stay below FTMS 1.8 km/h (real <= ~0.55 m/s).

**E-stop integrator wind-up.** In G2c and G2r the controller was engaged while the robot's platform e-stop was latched. The mux
was locked and the wheels did not move, but the PI kept integrating: in G2c (robot 35 mm behind the setpoint) the command wound
up to 0.19 m/s, and on release the robot lurched ~10 cm forward (overshoot +67 mm, settled in ~4 s).

**Fix, implemented on 2 Nov (commit `6eb8bd0`), validated in simulation, not yet tested on the robot [not validated].** Engage is refused
while `platform/emergency_stop` is true or its state is unknown. If it becomes true while engaged, the integrators freeze and the
command is held at zero; on release the integrators reset and the output restarts from the current wheel speed. The console flags
"command but no wheel motion" (more than 0.05 m/s commanded for more than 1 s with the wheels still). In the simulator, with the
e-stop on the real topic and the same `twist_mux` lock, the G2c case (35 mm behind the setpoint, 4 s) gives an overshoot of +48.9 mm
without the gate and +8.9 mm with it (`analysis/robot_bringup/validate_estop.py`, lab notes 28 Oct section 10) [measured, sim].

# Related work and novelty

This section is based on a literature check made with Claude Science on 29 Oct (OpenAlex and arXiv, ~90 queries, forward-citation
walks), kept in `docs/report/sources/novelty_check_treadmill_dp.md`. Its marks are kept: **[V]** = the DOI/arXiv record was
retrieved and matched; **[UNVERIFIED]** = cited from memory and not confirmed. "Not found" means only that these indexes returned
nothing, not that no such work exists; claims about paywalled papers rest on titles and public abstracts.

**Closest work.** Wheeled robots on moving floors: Unhelkar et al. [1, 2] [V] ran a mobile robot on a moving automotive assembly
line, with the line speed measured by off-board sensors and the goal of travelling with the line; holding an inertial position
against the line with the line speed estimated onboard is a different problem. Robots on treadmills and other non-inertial ground
are legged or humanoid [16-21] [V]: state estimation relative to a moving frame and disturbance rejection for walking, without
wheeled DP-type station keeping or belt-speed feed-forward. Vehicle testing on rolling roads (the Illinois Roadway Simulator [5]
and scaled-car roadway simulators [6, 7] [V]) uses a known or commanded belt speed. Marine DP [8-15] [V]: observer-based current
estimation and feed-forward is textbook; the treadmill problem is a 1-D-current, nonholonomic analogue. Disturbance-observer
theory [25-35] [V] treats delay mainly as input, computation or communication delay. Online time-offset calibration [36-40] [V]
is mature for VIO/LIO/VIWO but used to improve the estimate, not to analyse closed-loop stability.

**Corrections to older notes.** The 2026 survey of robotics in non-inertial environments (arXiv 2604.20990 [20]) covers
**legged robots only**. The IEEE/ASME T-Mech paper on invariant filtering on a dynamic surface is **Gao, Yuan & Gu 2022** [16],
and it is also about legged (humanoid) robots. The README's earlier citation "Englsberger et al., Humanoids 2018, walking on
moving support surfaces" could only be matched to an ICRA 2018 paper on torque-based walking [4] whose treadmill content was not
confirmed; it should not be cited for treadmill walking until checked.

**Verdict of the check, per contribution.** (1) Offset-induced instability of estimate-based feed-forward: no published stability
condition was found for feed-forward from a *fused* disturbance estimate where the offset is between the two sensors forming
it; partial to strong, conditional on an analytic bound and on joint online offset estimation. A structural point raised by the
check: offset observability scales with $|\dot x|$, so the better the station keeping, the less observable the offset (a
dual-control conflict not seen in the time-offset papers, which assume a moving robot). (2) IMU belt acceleration to reduce the
estimator lag: partial; needs a measured improvement. (3) Fault-tolerant station keeping ("stopping is unsafe"): weak as a
standalone claim (a known DP / fail-operational principle), a design section. (4) Controller comparison under the loss of
lateral controllability: weak, a supporting section. Testbed (wheeled DP analogue, belt never measured): partial.

# Planned paper

**Working title / framing.** "Dynamic positioning on a moving surface without measuring the surface" with the take-away that
any DP-type loop that feeds back a fused disturbance estimate inherits a stability limit on the inter-sensor time offset, and
that good station keeping makes that offset hard to identify online.

**Primary contribution: offset-induced instability of estimate-based feed-forward.** (a) A stability bound on the offset $m$:
model the innovation term $m\,\dot x = m(u - v_b)$, write the resulting feed-forward loop in terms of the EKF steady-state gains
and the feed-forward filter, and derive a small-gain or exact margin condition; validate it against the measured case (0.19 s,
1.67 Hz) and the Simulink linearisation (unstable pair at 1.94 Hz, GM -1.7 dB). (b) Online offset estimation (state
augmentation) with an observability analysis under station keeping, including when excitation exists (belt transients) and the
conflict with good regulation.

**Secondary contribution: IMU belt acceleration.** During a belt change the wheels see the belt's acceleration before the lidar
position residual moves $\hat v_b$; separating robot acceleration (IMU) from belt acceleration (wheel channel) could cut the
-57 to -64 mm start-up error. Needs a measured before/after on the robot. Physics caveat from the check: slip and the 0.06-0.10 s
actuator delay will limit the gain.

**Supporting sections.** The testbed and the no-belt-data rule with its enforcement; the teach-and-hold estimator and the voxel
aliasing finding; the controller with the gain schedule and the low-speed mode; the fault behaviour (fault_track) as a design
section; the validated Simulink model as the analysis tool.

**Target venue.** Control Engineering Practice (hardware-heavy, DP precedent [12], room for the testbed, the timing analysis and
the experiments). IEEE RA-L only if narrowed to contribution 1 plus the testbed.

**Gaps reviewers will raise (to close before submission).**

1. **Independent ground truth**: a belt-speed encoder or optical tachometer and an external pose reference (motion capture or a
   fixed external lidar/camera), for evaluation only. Without them every RMS number is estimator- or lidar-reported.
2. **Offset sweep on hardware**: $m$ = 0 ... 0.25 s on the robot with the predicted stability boundary, with and without the
   feed-forward filter (the filter-only case is untested on hardware).
3. **Repeated trials**: several belt speeds and ramps, mean +- std; today every hardware result is one run.
4. The FTMS setpoint error (up to ~11 % low) as a practical note for anyone using console data as ground truth.

# Lessons learned and decisions

**Measure the belt, do not trust the console.** FTMS looked like ground truth and was the setpoint; ramps derived from it were
off by an order of magnitude in one case. Decision: belt speeds come from wheels + lidar until an independent sensor exists.

**Timing is part of the plant.** A 0.19 s stamp offset that the estimator alone tolerates (it only adds noise) destabilised the
loop once the estimate was fed forward. Decision: re-estimate `lidar_time_offset` after any driver, MCU or network change, and
model timing explicitly in the Simulink model.

**Defensive features need correct triggers.** The bumpless re-entry made Stage 3b worse through a $dt = 0$ bug, and on the robot
it shaped the limit cycle. Decision: every hardening feature has its own switch and its activity is logged (`control_debug`).

**On a moving surface, stopping is not the safe state.** Decision: fault_track while control is possible, an open-loop walk only
when it is not, and the safety key as the only way to stop the belt.

**Validate ports against the robot's logs before trusting a model.** The Simulink EKF and controller were checked open loop
against the recorded estimate and commands; that found the missing re-entry and a Simulink Rate Transition delay that halved the
oscillation frequency.

**Health-check every run.** Silent degradation (RTF, lost scans, stale shared memory, a stalled instance reported "complete")
corrupted results several times. Decision: per-run health checks and facts-based per-instance status.

**Define gates from measured noise.** With a stationary lidar x std of 0.60 mm, a 1 mm peak criterion over ~2 min was not achievable
by sensor noise alone (G0, section 3.5). Future gates should be defined from measured noise (RMS or $3\sigma$).

**Keep the record honest about n = 1.** Every hardware result so far is a single run on a single day. Decision: results are
labelled, and repeated trials are a precondition for the paper.

# Open items and next steps

1. **Independent ground truth** for evaluation: belt-speed sensor and an external pose reference; measured placement for the
   Recording B offsets.
2. **G0 and G3 / G4**: G0 did not meet its 1 mm and 2-minute criteria (max |x| 2.13 mm, |y| 1.26 mm, 116.7 s of poses; section 3.5);
   define future gates from measured noise (section 10); G3 (0.3 / 0.4 / 0.5 m/s, 60 s each) and G4 (step 0.3 -> 0.5) with repeats.
3. **Offset**: sweep on hardware; online offset estimation; re-estimate after any driver/MCU change.
4. **E-stop wind-up**: fix implemented and validated in simulation (`6eb8bd0`; section 7.6); test it on the robot.
5. **IMU belt-slowing detection** to end the fault walk (designed, not built); IMU belt-acceleration feed-forward (section 9).
6. **Safety key** deceleration against an independent belt reference; hood distance measurement (assumed at the belt front edge).
7. **Simulator**: calibrate the belt ramp (real ~0.15-0.2 m/s^2 both ways, sim 0.5); v1.3 baseline matrix with source voxel
   0.02 and the timing fixes; finish and validate the parallel runner.
8. **Simulink model**: lateral disturbance model, push as a force on a mass model, supervisor fault phases, e-stop gate.
9. **Speeds**: keep gates at FTMS <= 1.8 km/h (real <= ~0.55 m/s) with $v_\mathrm{max}$ 0.7 until a higher limit is justified.
10. **Gains**: raise $\omega_n$ to 1.5 only after a clean G3.
11. **Sensitivity study** of the wheel deadband and lidar x / yaw noise in the Simulink model.

# Acknowledgement {-}

Software, analysis and drafting of this report were assisted by Claude Code (Anthropic); all results were checked by the author.

# References {-}

Numbered as in the literature check (`docs/report/sources/novelty_check_treadmill_dp.md`); [V] = record retrieved and matched,
[UNVERIFIED] = not confirmed. Volume and issue numbers are omitted there (not verified).

[1] V. V. Unhelkar, J. Perez, J. C. Boerkoel, J. Bix, S. Bartscher, J. A. Shah, "Towards control and sensing for an autonomous mobile robotic assistant navigating assembly lines," Proc. IEEE ICRA, 2014. doi:10.1109/ICRA.2014.6907464 [V]

[2] V. V. Unhelkar, S. Dörr, A. Bubeck, P. A. Lasota, J. Perez, H. C. Siu, et al., "Mobile robots for moving-floor assembly lines: Design, evaluation, and deployment," IEEE Robot. Autom. Mag., 2018. doi:10.1109/MRA.2018.2815639 [V]

[3] V. V. Unhelkar, "Introducing mobile robots on the automotive final assembly line: control, sensing and human-robot interaction," S.M. thesis, MIT, 2015. [V, record found]

[4] J. Englsberger, G. Mesesan, A. Werner, C. Ott, "Torque-based dynamic walking – A long way from simulation to experiment," Proc. IEEE ICRA, 2018. doi:10.1109/ICRA.2018.8462862 [V] (treadmill content not confirmed)

[5] S. Brennan, A. Alleyne, "The Illinois Roadway Simulator: a mechatronic testbed for vehicle dynamics and control," IEEE/ASME Trans. Mechatronics, 2000. doi:10.1109/3516.891046 [V]

[6] P. Makarun, G. Josipović, M. Švec, et al., "Testing predictive vehicle dynamics control algorithms using a scaled remote controlled car and a roadway simulator," EDPE, 2021. doi:10.1109/EDPE53134.2021.9604086 [V]

[7] I. Šolc, P. Makarun, J. Kir Hromatko, et al., "Testing direct yaw moment control using a scaled car and a roadway simulator," MIPRO, 2022. doi:10.23919/MIPRO55190.2022.9803431 [V]

[8] A. J. Sørensen, "A survey of dynamic positioning control systems," Annu. Rev. Control, 2011. doi:10.1016/j.arcontrol.2011.03.008 [V]

[9] T. I. Fossen, J. P. Strand, "Passive nonlinear observer design for ships using Lyapunov methods: full-scale experiments with a supply vessel," Automatica, 1999. doi:10.1016/S0005-1098(98)00121-6 [V]

[10] T. I. Fossen, J. P. Strand, "Nonlinear passive weather optimal positioning control (WOPC) system for ships and rigs: experimental results," Automatica, 2001. doi:10.1016/S0005-1098(01)00006-1 [V]

[11] K. Y. Pettersen, T. I. Fossen, "Underactuated dynamic positioning of a ship – experimental results," IEEE Trans. Control Syst. Technol., 2000. doi:10.1109/87.865859 [V]

[12] S. A. T. Værnø, R. Skjetne, Ø. K. Kjerstad, V. Calabrò, "Comparison of control design models and observers for dynamic positioning of surface vessels," Control Eng. Pract., 2019. doi:10.1016/j.conengprac.2019.01.015 [V]

[13] Ø. K. Kjerstad, R. Skjetne, "Disturbance rejection by acceleration feedforward for marine surface vessels," IEEE Access, 2016. doi:10.1109/ACCESS.2016.2553719 [V]

[14] É. L. de Oliveira, E. A. de Barros, "Acceleration based control strategies applied to ROV station keeping under wave disturbance," Ocean Eng., 2025. doi:10.1016/j.oceaneng.2025.122871 [V]

[15] T. R. Torben, A. R. Teel, Ø. K. Kjerstad, E. H. T. Wittemann, R. Skjetne, "A resetting observer for linear time-varying systems with application to dynamic positioning of marine surface vessels," IEEE Trans. Control Syst. Technol., 2023. doi:10.1109/TCST.2023.3331338 [V]

[16] Y. Gao, C. Yuan, Y. Gu, "Invariant filtering for legged humanoid locomotion on a dynamic rigid surface," IEEE/ASME Trans. Mechatronics, 2022. doi:10.1109/TMECH.2022.3176015 [V]

[17] Z. He, S. Teng, T.-Y. Lin, M. Ghaffari, Y. Gu, "Legged robot state estimation within non-inertial environments," arXiv:2403.16252; IEEE CDC 2024. doi:10.1109/CDC56724.2024.10886579 [V]

[18] F. Mandali, Z. He, Y. Gu, "Proprioceptive invariant state estimation for humanoid robots on non-inertial ground," arXiv:2606.19512, 2026. [V]

[19] I-C. Chang, J. Stewart, P. A. Ioannou, Y. Gu, "Adaptive rejection of unknown hybrid sinusoidal disturbances with application to humanoid walking under unknown ground motion," arXiv:2610.23879, 2026. [V]

[20] I-C. Chang, X. Huang, T.-Y. Lin, S. Teng, W. Li, et al., "A survey of legged robotics in non-inertial environments: past, present, and future," arXiv:2604.20990, 2026. [V] (legged robots only)

[21] S. Misenti, B. Hertel, B. Weng, et al., "Experimental evaluation of commercial quadruped robots: stability and performance in non-inertial environments," Int. J. Intell. Robot. Appl., 2025. doi:10.1007/s41315-024-00412-4 [V]

[22] X. Yu, S. Teng, T. Chakhachiro, W. Tong, T. Li, et al., "Fully proprioceptive slip-velocity-aware state estimation for mobile robots via invariant Kalman filtering and disturbance observer," arXiv:2209.15140; IEEE/RSJ IROS 2023. doi:10.1109/IROS55552.2023.10342519 [V]

[23] A. Trivedi, M. Zolotas, A. Abbas, S. Prajapati, et al., "A probabilistic motion model for skid-steer wheeled mobile robot navigation on off-road terrains," arXiv:2402.18065, 2024. [V]

[24] Y. Zhang, Y. Huang, Y. Zhang, C. Li, H. Liu, et al., "Elevator-LIO: Robust LiDAR-inertial odometry for multi-floor navigation under elevator-induced non-inertial motion," arXiv:2605.24495, 2026. [V]

[25] W.-H. Chen, J. Yang, L. Guo, S. Li, "Disturbance-observer-based control and related methods—An overview," IEEE Trans. Ind. Electron., 2015. doi:10.1109/TIE.2015.2478397 [V]

[26] E. Sariyildiz, R. Oboe, K. Ohnishi, "Disturbance observer-based robust control and its applications: 35th anniversary overview," IEEE Trans. Ind. Electron., 2019. doi:10.1109/TIE.2019.2903752 [V]

[27] E. Sariyildiz, K. Ohnishi, "Stability and robustness of disturbance-observer-based motion control systems," IEEE Trans. Ind. Electron., 2014. doi:10.1109/TIE.2014.2327009 [V]

[28] E. Sariyildiz, S. Hangai, T. Uzunović, et al., "Stability and robustness of the disturbance observer-based motion control systems in discrete-time domain," IEEE/ASME Trans. Mechatronics, 2020. doi:10.1109/TMECH.2020.3032115 [V]

[29] H. Shim, N. H. Jo, "An almost necessary and sufficient condition for robust stability of closed-loop systems with disturbance observer," Automatica, 2008. doi:10.1016/j.automatica.2008.10.009 [V]

[30] H. Shim, G. Park, Y. Joo, "Yet another tutorial of disturbance observer: robust stabilization and recovery of nominal performance," Control Theory Technol., 2016. doi:10.1007/s11768-016-6006-9 [V]

[31] K.-S. Kim, K.-H. Rew, S. Kim, "Disturbance observer for estimating higher order disturbances in time series expansion," IEEE Trans. Autom. Control, 2010. doi:10.1109/TAC.2010.2049522 [V]

[32] C. J. Kempf, S. Kobayashi, "Disturbance observer and feedforward design for a high-speed direct-drive positioning table," IEEE Trans. Control Syst. Technol., 1999. doi:10.1109/87.784416 [V]

[33] Q.-C. Zhong, J. E. Normey-Rico, "Control of integral processes with dead-time. Part 1: Disturbance observer-based 2DOF control scheme," IEE Proc. Control Theory Appl., 2002. doi:10.1049/ip-cta:20020438 [V]

[34] E. Delgado, P. Falcón, M. Díaz-Cacho, A. Barreiro, "Four-channel teleoperation with time-varying delays and disturbance observers," Math. Probl. Eng., 2015. doi:10.1155/2015/574874 [V]

[35] J. Han, "From PID to active disturbance rejection control," IEEE Trans. Ind. Electron., 2009. doi:10.1109/TIE.2008.2011621 [V]

[36] M. Li, A. I. Mourikis, "Online temporal calibration for camera–IMU systems: Theory and algorithms," Int. J. Robot. Res., 2014. doi:10.1177/0278364913515286 [V]

[37] P. Furgale, J. Rehder, R. Siegwart, "Unified temporal and spatial calibration for multi-sensor systems," IEEE/RSJ IROS, 2013. doi:10.1109/IROS.2013.6696514 [V]

[38] T. Qin, S. Shen, "Online temporal calibration for monocular visual-inertial systems," IEEE/RSJ IROS, 2018. doi:10.1109/IROS.2018.8593603 [V]

[39] W. Lee, K. Eckenhoff, Y. Yang, P. Geneva, G. Huang, "Visual-inertial-wheel odometry with online calibration," IEEE/RSJ IROS, 2020. doi:10.1109/IROS45743.2020.9341161 [V]

[40] F. Zhu, Y. Ren, F. Zhang, "Robust real-time LiDAR-inertial initialization," IEEE/RSJ IROS, 2022. doi:10.1109/IROS47612.2022.9982225 [V]

Further entries of the check (CBF, fail-operational driving, underactuated marine vehicles: items 41-46 of the source file) are
not cited in this report. Not confirmed by the check: R. W. Brockett, "Asymptotic stability and feedback stabilization," 1983
[UNVERIFIED]; T. D. Larsen et al., delayed measurements in a discrete-time Kalman filter, IEEE CDC 1998 [UNVERIFIED];
K. Natori, K. Ohnishi et al., communication disturbance observer (IEEE TIE, ~2008-2010) [UNVERIFIED].

**Internal sources** (repositories, 29 Oct 2026): `docs/lab_results_20261026.md`, `docs/lab_results_20261028.md`,
`docs/BRINGUP.md`, `docs/FAULT_BEHAVIOUR.md`, `analysis/lab_20261028/README.md`, `analysis/baseline_v1/` (summaries v1-v1.2,
`timing_audit.md`, `investigation_v1.2_open_items.md`, `frame_check/frame_conventions.md`), `analysis/estimator_eval/results/`,
`analysis/stage2/`, `analysis/stage3/`, `src/treadmill/README.md`, branch `wip/parallel-runner` (`NEXT_STEPS.md`),
`~/treadmill_matlab` (`design/`, `sysid/`, `simulink/README.md`, `simulink/results/`).

# Appendix A: diagram verification {-}

Every diagram was checked against the code and configs on 29 Oct; the architecture and control block diagrams were redrawn and rechecked on 2 Nov. Confirmed from source: all topic names, message types and
queue/QoS settings of our nodes (create_publisher / create_subscription calls), services, controller and supervisor laws and
thresholds (controllers.cpp, safety_supervisor_node.cpp, control*.yaml), EKF structure and parameters (treadmill_ekf_node.cpp,
estimator*.yaml), frames and heights (estimator.yaml, frame_conventions.md), platform limits (clearpath diff_4wd.yaml on the PC).

**Could not be confirmed** (marked or worded accordingly in the figures):

* how the Hesai driver is started on the robot at boot (the notes name `pros01_bringup hesai_xt32.launch.py`; the service was
  not inspected);
* the robot's own copy of the platform controller limits (the PC's package default was used) and the QoS of the Clearpath and
  driver topics beyond what the 26 Oct format check reported (lidar offered reliable);
* that the robot runs rmw_zenoh as a router (taken from the PC connection settings in BRINGUP, not inspected on the robot);
* which node publishes odom -> base_link on the robot (Clearpath platform; the node was not checked);
* the split of the 0.19 s offset between the lidar and the MCU paths, and therefore the absolute latencies in the timing
  diagram (only the relative alignment is measured); three latencies in it are simulator measurements (grey);
* the hood position (assumed at the belt front edge, x = +0.70 m).

# Appendix B: Simulink subsystems {-}

All images exported from `station_keeping.slx` with MATLAB `print` (`docs/report/diagrams/export_simulink.m`).

![Controller: controller_node PID law, estimate-jump detection, supervisor normal path.](figures/slx_model_Controller.png){#fig:slxctl width=100%}

![Estimator: MATLAB Function block with the treadmill_ekf port.](figures/slx_model_Estimator.png){#fig:slxest width=90%}

![Actuator: saturation, rate limit, physical dead time, static friction, first-order lag per channel.](figures/slx_model_Actuator.png){#fig:slxact width=100%}

![Robot: kinematics in the treadmill frame with push inputs.](figures/slx_model_Robot.png){#fig:slxrob width=90%}

![Lidar: 10 Hz sampling, noise, stamp offset, latency.](figures/slx_model_Lidar.png){#fig:slxlid width=100%}

![Wheels/IMU: 50 Hz sampling, noise, MCU delay.](figures/slx_model_Wheels_IMU.png){#fig:slxwh width=80%}

![Belt, Disturbance and Ideal state subsystems.](figures/slx_model_Ideal_state.png){#fig:slxideal width=70%}
