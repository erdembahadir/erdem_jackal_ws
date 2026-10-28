# G2, 28 Oct 2026: first real-robot station keeping on the running belt

Bag: robot `~/erdem_jackal_data/bags/run_20261028_134254_g2`, copy on the PC (same path). Engaged 16:43:07.6-16:46:37.4 local
(12.7-222.4 s bag time). Gains and limits from `control_robot.yaml`: long. kp 1.8 / ki 1.0, lat. wn 1.0 / zeta 0.8, v_max 0.7, fault
walk 1.5 s. Scripts: `load_g2.py` (bag -> `g2.npz`), `plots_g2.py`, `metrics_g2.py` (-> `g2_segments.md`),
`replay_ekf_offset.py` (real EKF replayed offline with shifted lidar stamps). Plots: `g2_overview.png`, `g2_zoom_steady0278.png`,
`g2_belt_speed.png`, `g2_zoom_fault.png`. Reference for x and y below is the lidar pose (10 Hz, 0.4 mm noise at rest), not the EKF
estimate (see 2).

## 1. Segments

Full table: `g2_segments.md`. Short form (x, y from the lidar pose; peak / RMS):

| segment | x err [mm] | y [mm] | yaw [deg] | v_cmd [m/s] | v saturated | notes |
|---|---|---|---|---|---|---|
| belt 0, 36 s | -2 / 1 | +6 / 1.6 | 0.1 / 0.03 | +-0.01 | 0 % | as G1b |
| belt start 0 -> 0.278 | -58 / 27 | +5 / 1.8 | | 0-0.44 | 0 | |
| steady 0.278 (24 s) | -29 / 10 | +7 / 2.7 | 0.4 / 0.15 | 0.16-0.38 | 0 | **1.67 Hz limit cycle** (2) |
| up to 0.417 + steady | -54 / 28, then -20 / 8 | +9 / 2.5 | | 0.20-0.57 | 0 | |
| up to "0.667" + steady | -53 / 21, then **-140 / 97** | +10 / 3.9 | | up to 0.70 | 91 % | real belt 0.74 m/s > v_max 0.7 |
| down "0.667" -> 0.278 | **-154 / 113** | +6 / 2.4 | | 0.37-0.70 | 25 % | recovered, no fault |
| up to "0.667" + steady | -42 / 25, then **-158 / 98** | -5 / 2.0 | | up to 0.70 | 82 % | same saturation |
| down "0.667" -> 0.278 | **-196 / 134** | +6 / 3.0 | | 0.25-0.70 | 25 % | recovered, no fault |
| x pull (+37 mm) | +37 / 15 | +10 / 3.6 | 1.2 / 0.26 | 0.14-0.41 | 0 | recovered; the estimate showed +113 mm |
| y push 1 | -19 / 9 | **-24** / 8.9 | 2.3 / 1.25 | | 0 | recovered within ~1.5 s |
| y push 2 | | **-49 (-64 single scan)** | **10.8** | | | lateral limit -> fault (3) |

* **Abort criterion |x| > 10 cm was exceeded twice** (-154 and -196 mm), both times at FTMS "2.4 km/h" (0.667 m/s), which is
  really **0.73-0.74 m/s** from wheels + lidar. That is above v_max 0.7, so the robot could not keep up: the command sat at 0.70 for
  3-5 s and the robot drifted back 2-5 cm/s. It recovered when the belt was brought down. This is a configuration limit
  (BRINGUP limits the gates to 0.5 m/s), not a control failure.
* **Belt speed: FTMS reports the console setpoint, not the belt.** `/treadmill/state` speed == target in all 301 samples. Measured
  belt (wheels - lidar dx/dt): 1.0 km/h -> 0.272 m/s (-2 %), 1.5 -> 0.445 (+7 %), 2.4 -> 0.733-0.740 (+10-11 %). Real ramps: up
  +0.13-0.22 m/s^2, **down -0.20 / -0.21 m/s^2** (both console decreases). The "~2 m/s^2 decrease" from FTMS on 28 Oct was the
  setpoint jumping, not the belt. FTMS-based ramps (+0.10 accel, the 26 Oct -0.14 stop, "key >= 0.8") need re-checking the same
  way. The stopwatch key value (0.44) is independent of FTMS.
* **Belt-speed estimate vs the real belt**: unbiased at steady speed (mean error < 0.01 m/s at 0.278 and 0.445). It lags by 0.34 s
  (1 s means, cross-correlation). Against FTMS the apparent lag is 0.3-0.8 s up and 1.4-2.1 s down, but most of that is the belt's
  own ramp behind the setpoint. Above that it carries a +-0.05 m/s 1.67 Hz oscillation (2).
* **Controller mode flaps run <-> low_speed** at 0.278 m/s (run only 49-70 % of the time): the oscillating estimate crosses
  v_min_sched 0.25. Each switch changes the lateral law and resets the lateral integrator.
* Lateral and heading control held well in steady state at every speed (y RMS 1.3-3.9 mm, yaw RMS <= 0.2 deg) and after the first
  push (-24 mm, 2.3 deg).
* Settling times inside +-20 mm are mostly "never" because the +-15-30 mm limit cycle alone fills that band. Settling cannot be
  judged until the cycle is gone.

## 2. Main finding: a 1.67 Hz limit cycle through the belt-speed estimate (absent in the sim)

At every belt speed the robot oscillates at 1.67 Hz: lidar x +-15-25 mm, wheel speed +-0.04 m/s, IMU +-1 m/s^2 (the robot really
shakes). The EKF estimate is worse than the lidar it fuses: x RMS 23 mm vs 10 mm, saw-tooth +-30-60 mm (`g2_zoom_steady0278.png`).
The belt-speed estimate (the feed-forward, gain 1) swings +-0.05 m/s in phase with the command.

Cause (strong evidence, not yet proof): **the lidar poses and the wheel / IMU data are time-misaligned by ~0.14 s in the EKF**.
* Against the mux command, the wheel speed lags by 0.080 s and the IMU-integrated chassis velocity by 0.085 s. They agree, and match
  the sysid delay.
* The lidar-derived ground velocity, at its own scan time (stamp + 50 ms), **leads** the command by 50-60 ms and the wheels by
  0.135-0.145 s (correlation 0.96). Real motion cannot precede the command, so on the EKF's time line the lidar poses are ~0.14 s
  early. (lidar_pose receive - stamp = 155 ms; the Hesai header stamp may come from the lidar's own clock.)
* The EKF fuses each pose at its stamp. With poses 0.14 s early, position changes arrive "before" the wheel inputs that explain them,
  and the EKF books the difference as belt speed. That swing goes straight into the command (feed-forward), which closes a loop
  around the actuator delay.
* Offline replay of the real EKF on this bag (open loop, steady 0.278 m/s): belt-speed estimate std **0.045 m/s** with the recorded
  stamps (live: 0.046), **0.034** with +0.07 s, **0.023** with +0.14 s, 0.020 with +0.20 s.
* The simulator has exact time stamps: same robot launch files, same gains, max |x| 1.1-1.3 mm at 0.278 / 0.4 m/s, no cycle.
* The designed loop (PI, wn 1 rad/s, crossover ~1-2 rad/s, PM 54 deg in `delay_margins.m`) is not the culprit: 10.5 rad/s is far
  above its bandwidth. The MATLAB model assumes the belt speed is known and does not contain this estimator-feed-forward loop.
* Belt stopped (t = 50 s): wheels turned +-4 mm while the lidar showed no motion, so the stopped belt moves under the robot when it
  pushes. Small, but the belt is not rigid. Not needed to explain the cycle.

## 3. Fault behaviour (second y push)

Sequence (`g2_zoom_fault.png`): the push moved the robot to y -49 mm (single scan -64) and turned it 10.8 deg. The footprint with
yaw reached the side margin, so `lateral_limit` fired at 16:46:12.96 (estimate valid; 4 lidar poses then rejected by the chi2 gate
for 0.3 s). Then `fault_walk` for **1.52 s** (as designed: a limit fault starts the walk at once, fault_walk_time 1.5 s; the "~1 s"
came from second-resolution log times), `fault_ramp` 0.56 s (0.28 m/s at 0.5 m/s^2), `fault_stopped` at 16:46:15.04. The belt
kept running (FTMS 0.278 to the end of the bag). After `fault_stopped` the belt carried the robot back at 0.245 m/s (to x ~-0.29 at
201.0 s). Everything from 16:46:16 (201.0 s) to 16:46:35 was manual handling by the operator
(see "Manual handling (excluded)" below), including the abrupt stop and the later move. Disengaged by the user at 16:46:37.

Two defects:
1. **A lateral fault stopped the robot on a running belt**, although the estimate was valid all along and the robot was controllable:
   the worst outcome for a fault that does not need a stop.
2. **The walk's heading hold held the disturbed heading** (~5 deg, taken at the fault start) instead of 0. Walking at 0.25 m/s with
   5 deg yaw drove the robot from y -49 mm across to **+31 mm** in 1.5 s, to the opposite limit.

Proposed fix (not implemented):
* Split faults by whether control is still possible.
  * **Estimate valid** (lateral / longitudinal limit, controller silent): new phase `fault_track`. Alarm "PULL THE SAFETY KEY"
    immediately, as now. The supervisor keeps station keeping instead of walking blind. It forwards the controller's command when
    fresh. Otherwise (controller silent) it runs its own fallback law on the estimate: v = vb_hat - kp (x - x_sp), w = -2 zeta wn
    yaw - (wn^2 / vb_hat) y (steering back to y = 0, yaw 0), clamped to the limits, no integrators. There is no time limit. When the
    key stops the belt, vb_hat follows it down, and the phase ends when vb_hat < 0.05 m/s and the robot is still (then zero), or on
    teleop / reset. If the estimate becomes invalid during fault_track, it switches to the walk below.
  * **Estimate invalid / stale** (control really impossible): the current open-loop walk. The heading reference becomes the setpoint
    yaw (last valid estimate yaw + gyro integration since then), not the heading at the fault start. Then the ramp to zero.
  * The controller must not freeze on `fault_track` (today any `fault*` status freezes its integrators).
  * Keep the margins as alarm triggers. Optionally a stricter "unrecoverable" bound (footprint beyond the belt edge) that also only
    alarms: stopping is never better on a running belt.
* Tests: unit tests (lateral limit with valid estimate -> tracking continues and steers back; invalid -> walk with setpoint heading),
  plus the sim validation with a lateral push.

## 4. Next steps (proposals)

1. **Fix the time alignment first.** Before anything faster than 0.278 m/s: check the Hesai time source on the robot (driver
   timestamp mode, PTP / system time). Then either fix the stamps or add an EKF parameter `lidar_time_offset`, estimated from data like
   this bag (0.14 s) and verified by the offline replay and a closed-loop sim test with the offset injected.
2. **Lower the feed-forward bandwidth**: low-pass vb_hat in the controller's feed-forward (tau ~0.3-0.5 s) and/or lower
   sigma_vb_walk 0.1 -> 0.03 (it was tuned in the sim, where the stamps are exact). Check against belt ramps of 0.2 m/s^2 in the
   model (start error -51 mm at 0.5 s lag vs -58 mm measured).
3. **v_min_sched 0.25 -> 0.15 with hysteresis**, so the minimum belt speed (0.278) is never in the low-speed mode.
4. **Speeds**: keep the gates at FTMS <= 1.8 km/h (real <= ~0.55 m/s) with v_max 0.7. FTMS reads up to 11 % low; calibrate FTMS
   against wheels + lidar (this bag already gives three points).
5. **Gains**: keep wn 1.0 until the cycle is gone. The x-pull recovery and the start error match the linear model with these gains.
   Raise to 1.5 only after a clean G3.
6. **Down-step rule**: the measured decreases were -0.20 m/s^2 and were followed without a fault (the large x errors came from the
   saturation just before). The "sharp ~2 m/s^2" was the FTMS setpoint. Proposal: keep up-steps only until 1-3 are done, then allow
   console decreases of <= 0.5 km/h per step and measure them with wheels + lidar. Update the sim ramp with measured values:
   ~0.15-0.2 m/s^2 both ways (not 0.10 / 2.0 from FTMS).
7. **Repeatable disturbances instead of pushes by hand**: (a) setpoint steps via `/controller_node/set_setpoint` (x +-3 cm, y +-1 cm),
   fully repeatable and logged; (b) a velocity-pulse injection service in the controller (e.g. +0.1 m/s for 0.3 s = 3 cm, logged
   in control_debug); (c) for a physical force: a weight on a string over a pulley at the handrail (fixed force, fixed duration).
   The y pushes should stay below the 3.5 cm side clearance (with yaw, the footprint reaches the edge at y ~2-3 cm).


## 5. Lidar timing (B, 28 Oct, after G2)

Read-only on the robot. The Hesai XT32 runs `hesai_ros_driver` (HesaiLidar_ROS_2.0, `~/colcon_ws`, via pros01_bringup
`hesai_xt32.launch.py`) with `use_timestamp_type: 1`, which uses the receive timestamp. The header stamp and the per-point
timestamps come from the robot PC's clock when the UDP packets arrive. They are not the lidar's own clock, so there is no PTP or
clock offset. The header stamp is the first packet of the 100 ms frame (receive - stamp = 102 ms on 26 Oct: stamp ~ scan start).
Joint states and the platform IMU come from the MCU (proton protocol) and are stamped on arrival too
(joint_states receive - stamp 0.1 ms).

The relative alignment comes from the data: `estimate_lidar_offset.py` (lidar ground velocity at the pose stamp vs wheel speed,
cross-correlation) gives **+0.19 s** (windows at 0.278 / 0.445 / 0.278 / 0.278 m/s: +0.195 / +0.185 / +0.175 / +0.195,
correlation 0.94-0.96). On the EKF's time line the pose stamped t describes the robot at t + 0.19 s. Mid-scan accounts for
~0.05 s. The remaining ~0.14 s is between the lidar receive time and the MCU data, and these data cannot split it between the two
paths. Only the relative alignment matters to the EKF.

Fix: EKF parameter `lidar_time_offset` (pose fused at stamp + offset; a pose ahead of the newest wheel / IMU state waits until the
state reaches it). Robot config 0.19, sim 0 (exact stamps).

| check | belt-speed estimate std [m/s] | estimate x std [mm] (lidar x std) |
|---|---|---|
| G2 replay, 0.278 m/s, offset 0 (= live) | 0.045 | 24.3 (13.8) |
| same, offset 0.10 / 0.15 | 0.029 / 0.021 | 16.2 / 13.8 |
| **same, offset 0.19** | **0.018** | **12.8** (13.8) |
| same, offset 0.25 | 0.023 | 11.6 |
| G2 replay, 0.445 m/s, offset 0 / **0.19** | 0.039 / **0.012** | 19.6 / **7.8** (8.0) |

The replay is open loop (the recorded robot still oscillates), so the residual is mostly real motion. Closed-loop proof in the sim
(`validate_robot_launch.py --case none --belt 0.4`, robot launch files): injecting the opposite misalignment
(`--ekf-lidar-offset -0.19`) reproduces the cycle at **1.69 Hz** (real 1.67 Hz). v_cmd std is 0.037 m/s (offset 0: 0.0026) and
ground-truth x std 6.9 mm (offset 0: 0.4 mm).

## Manual handling (excluded)

16:46:16-16:46:35 local (bag 201.0-220.0 s): the operator pushed the robot forward, pulled it back and moved it by hand. This window
is excluded from the controller and fault-behaviour evaluation. The abrupt stop at 16:46:16.4 (IMU +2.1 m/s^2) and the move at
16:46:31 were manual, not the tether. The fault evaluation in section 3 ends at 201.0 s, when the robot had been carried back
~0.32 m (x -0.29) at 0.245 m/s after `fault_stopped`. The final position (x -0.400, y +21 mm) is the result of the manual handling.
The belt stop time cannot be read from wheels + lidar: from 201.6 s the wheels were still (< 2 mm/s) and the robot was held by hand,
so "belt = wheels - dx/dt" reads 0 whether the belt ran or not.

## 6. G2c / G2r with the fixes

See `docs/lab_results_20261028.md` section 8. Scripts: `compare_g2c.py` (G2c 40-90 s vs G2 100-124 s -> `g2c_vs_g2.md`, `g2c_vs_g2.png`),
`analyse_g2r.py` (segments, fault_track -> `g2r_segments.md`, `g2r_overview.png`, `g2r_fault_track.png`). Load first:
`python3 load_g2.py <bag>` and rename `g2.npz` to `g2c.npz` / `g2r.npz` (then re-run `load_g2.py` for G2 itself).
