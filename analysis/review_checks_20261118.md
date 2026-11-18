# Review checks, 18 Nov 2026 (branch timing-fix-20261110; no paper text, robot or config changes)

## 1. Robustness table (`paper/data/robustness_table.csv`, macros `Rob*` in `make_numbers.py`)

Producer: `analysis/review_checks/robustness_table.m` (run with `matlab -sd ~/treadmill_matlab`). It reuses the existing linear models and gains: the delta-0 plants of the three design lag cases (nominal / steps / sysid_upper, `design/timing/cache`) and the S1 floor-step plant (`pt_plants_s1`), 1.0 km/h, lidar offset 0.19 s, FF low-pass 0.3 s. Ms reproduces the earlier values (design worst case 1.455 for all four; S1 1.297 / 1.268 / 1.307 / 1.239). Stable in all 16 rows.

| controller | Ms design (worst) | Ms S1 | peak abs T design / S1 | peak abs KS <= 5 Hz [1/s] design / S1 |
|---|---|---|---|---|
| tuned PID | 1.455 | 1.297 | 1.45 / 1.29 | 3.8 / 3.3 |
| SMC (PI equiv.) | 1.455 | 1.268 | 1.11 / 1.09 | 3.0 / 2.6 |
| ADRC | 1.455 | 1.307 | 1.04 / 1.04 | 1.5 / 1.3 |
| baseline PID | 1.455 | 1.239 | 1.32 / 1.24 | 2.6 / 2.2 |

(Follow-up 18 Nov: delay-margin column dropped; KS limited to <= 5 Hz.) S, T: longitudinal loop, lateral loop closed. KS = noise added **at the x estimate, i.e. after the EKF, at the controller input** (not at the lidar; the EKF's own filtering of lidar noise is not in it), to v_cmd, both loops closed, m/s per m, peak over w <= 2 pi 5 rad/s (lidar Nyquist). Earlier unlimited PID peak 8.8 sat at the model Nyquist (derivative path).

## 2. What the Ms model includes (`sk_linearize`, `sk_ekf_linear`, `sk_timing`, `pt_fast`)

- Plant: `station_keeping.slx` linearized at 1.0 km/h steady state (Simulink Control Design), actuator K / (tau s + 1) per channel, rate limits and friction off, noise off.
- EKF: replaced by a linear steady-state equivalent (`sk_ekf_linear`): longitudinal [x, v_b] filter, lateral [y, yaw] filter, `dlqe` with the node's Q and R (R * 0.1 / 0.01, i.e. one 10 Hz update spread over the 10 ms cycles), delayed-measurement handling kept (re-propagation over the stored wheel inputs, or waiting), mean age of the held 10 Hz pose (50 ms).
- Belt feed-forward: v_b estimate (estimate row 4) through a first-order low-pass, tau 0.3 s, at 50 Hz (`Kff` in `pt_fast`). Included as a path in L.
- Rates: controller 50 Hz, EKF 100 Hz (loop linearized at 10 ms, 50 Hz parts ZOH-upsampled), wheel and IMU 50 Hz, lidar 10 Hz, 1 ms base for the continuous parts.
- Derivative filter: PID `kd_x` on the measured velocity (v_wheel - v_b), tau_d = (kd/kp)/d_N, d_N = 3, discretised at 50 Hz. SMC enters as its PI equivalent (kd 0), ADRC through its linearized controller (ESO included).
- Actuator lag: tau 0.028 s (nominal; the steps and sysid_upper cases use other fits), yaw channel separately. Dead time: `v_Tphys = max(v_T - mcu_delay, 0)`.
- MCU delay: 0.08 s on wheel and gyro (measurement side); added to the lidar latency (`latency = 0.152 - 0.19 + 0.08 = 0.042 s`).
- Double counting: not in the design cases. The sysid dead time T = 0.08 s is split into physical dead time 0 and measurement delay 0.08, counted once. The lidar pose arrives 0.042 s after the physical pose, waits 0.038 s in the EKF to meet the wheel line (d = 0.042 + 0.11 - 0.19 = -0.038), so its net delay (0.080 s) equals the wheel one; plus the 50 ms hold. **Exception: the S1 case.** T = 0.025 s (or 0.066 s, case b) is below 0.08, so Tphys = 0 but the 0.08 s measurement delay stays: cmd to wheel stamp is 0.08 s in the model against 0.025 s fitted (0.066 s by cross-correlation). The model carries 15-55 ms more delay than S1 measured. This is why cases a and b are identical, and the S1 Ms values are conservative. The 0.08 s itself is an assumption (the 26 Oct sysid T), not a measured reporting delay.

## 3. Lidar time offset 0.19 s

- **Not the timing error fixed on this branch.** The branch prepared the fix and ran the gate on 11 Nov: gate CLOSED, no PTP, no driver change, EKF stays 0.19 (`changes_by_erdem_20261111_eod.md`, `timing_before.txt`). So 0.19 is not a residual after a fix, and not explained by one.
- **Fitted, not measured as a clock offset.** `estimate_lidar_offset.py` on the belt run G2, 28 Oct: windows +0.175 .. +0.195 s, median 0.19, cross-correlation of the lidar pose with wheel-derived motion; confirmed by offline replay, sim and G2c. Floor test 11 Nov (belt stopped): effective lag only +0.045 s, lag depends on step size and frequency, rated inconclusive. Stamps agree with wheel data (G = +0.010 s). Likely part belt dynamics / localizer, source not established.
- **Where it enters:** EKF parameter `lidar_time_offset` (robot, `estimator_robot.yaml`); `P.lidar.stamp_error` in the model (`sk_timing`, `sk_ekf_linear`); every analysis uses delta = 0.19 - offset (Fig. 8 x axis).
- **Paper still depends on it:** yes. All hardware runs use 0.19, all designs (Ms 1.455, S1, robustness table) are linearized with it, Fig. 8 delays are relative to it, and Sec. 3 text calls it an effective lag.

## 4. Ms = 2 delays (69 / 98 / 109 / 175 ms)

`make_numbers.py`: worst-case Ms (max over the nominal and sysid_upper cases; unstable = inf) on the 10 ms grid, **linear interpolation in delay and Ms** between the two grid points that bracket 2.0 (e.g. PID 1.854 at 60 ms, 2.009 at 70 ms, 69.4 ms; SMC 97.6; baseline 109.0; ADRC 175.2). Ms is convex in delay: interpolation error about 0.2 ms (PID second difference 0.029). Quirk: if the upper grid point were unstable the code returns the lower grid point; not the case for these four. The `steps` case is not in the max (make_numbers uses nominal and sysid_upper only; at delta 0 steps lies between them).

## 5. FTMS speed

- FTMS is the **console set point** (display value), not the measured belt speed. Evidence: steady values are exactly 1.0 / 1.5 km/h (0.1 quantisation, zero noise) for every run; it ramps in 0.1-0.5 km/h steps once a second; the paper and quicklook already treat it that way.
- belt_loop.py cannot test 1.59 vs 1.5. It was run for 1.0 km/h only (13 Nov: 11.85 s / revolution, loop 3.29 m), and that length **assumes** the belt runs at 0.2778 m/s; no tape length was recorded (`--tape` unused), no revolution timing at 1.5. Timing resolution is about 0.3 s (2.5 %).
- What exists: EKF belt speed / console = 0.96 at 1.0 km/h (median 0.9616) and 1.06 at 1.5 km/h (1.5905 vs 1.5000). The deviation changes sign, so it is not one constant scale factor (wheel scale, slip). If 0.96 is right at 1.0 the loop is 3.16 m, not 3.29 m (4 %, 13 cm). A tape measurement of the loop plus revolution timing at 1.0 and 1.5 would settle it independently of FTMS and the EKF.

## 6. Belt speed vs longitudinal slip (observability)

Longitudinal EKF: x' = v_w - v_b, measurement z = x (lidar). With slip s (v_w = v_ground + s, wheel scale error included), the true plant is x' = v_w - (v_b + s). Augmented state [x, v_b, s], F = [[1, -Ts, -Ts], [0, 1, 0], [0, 0, 1]], H = [1 0 0]:
O = [H; HF; HF^2] = [[1,0,0], [1,-Ts,-Ts], [1,-2Ts,-2Ts]], rank 2 < 3, null vector [0, 1, -1].
So v_b and s are **not separable**: the estimate is v_b + s (what the feed-forward needs), a time-varying s looks like a belt-speed change, and wheel scale k (`wheel_scale_k` = 1.0, radius 0.098 nominal) is the same. Separation needs an independent belt or ground speed (OAK-D tag, belt mark).

## 7. Lateral ESO (`adrc_law.hpp`)

- Model y'' = b0 w + f_y, b0 = max(|v_b_hat|, v_min_sched). Reduced-order ESO on yd = v_b_hat sin(yaw): z1' = z2 + b0 w + 2 wo_y (yd - z1), z2' = wo_y^2 (yd - z1). Inputs: the **kinematic** yd (EKF yaw and belt-speed estimate, not a measured lateral velocity) and the applied w after limits.
- It observes what makes yd' differ from b0 w: i.e. a **matched yaw-channel disturbance** (yaw-rate gain / bias / actuator error, gyro error), entering through the same integrator as w.
- **Unmatched lateral slip is not observable**: a true y' = v_b sin(yaw) + v_slip does not appear in yd. It only shows up in the y position, where the control law corrects it by the plain term -wc_y^2 e_y, with no disturbance estimate (z2 stays at zero).

## Follow-up 18 Nov

**Lidar offset refit** (`analysis/review_checks/refit_lidar_offset.py`, windows in `refit_lidar_offset_windows.csv`). Same method as G2 (`estimate_lidar_offset.py`: cross-correlation of d/dt lidar x at its header stamp with the wheel speed, lags -0.3 .. +0.1 s, 5 ms), but sliding 20 s windows (step 5 s) instead of hand-picked ones, kept at correlation >= 0.5; offsets <= 0.1 s (search-edge artefacts) dropped; runs with < 5 good windows dropped. **No runs from 3-5 Nov exist** (belt runs: 26/28 Oct, 2 Nov, 11 Nov, 13 Nov), so I used belt runs of 2, 11 and 13 Nov. The EKF's own offset does not enter (raw stamps).
- Check: G2 (28 Oct) with the sliding windows: 0.175-0.195 s, median 0.182 (hand-picked: 0.19).
- 8 runs, run medians: 2 Nov g2c_rep 0.240, g2c_rep2 0.222 (PID); 11 Nov 1.0 km/h PID 0.220, SMC 0.215, ADRC 0.255; 13 Nov 1.5 km/h PID 0.215, SMC 0.237, ADRC 0.255.
- **Mean 0.232 s, sd 0.017 s (run medians; range 0.215-0.255); 198 windows: mean 0.231, sd 0.021.** About 0.04 s above 0.19; no clear dependence on speed (1.0 vs 1.5 km/h) or controller (ADRC highest in both, 1 of 2 repeats low-excitation). The 13 Nov random-speed runs gave too few good windows (one run converged at the search edge) and are excluded. Caveat: the runs are closed loop on the belt, so the same effective-lag caveat as for 0.19 applies (belt dynamics, not a clock error); the floor test gave 0.045.

**Design Ms with stamp_error 0.05 s** (`analysis/review_checks/ms_stamp_error.m`, `ms_stamp_error.csv`; 3 design lag cases, worst case; reference recomputed: 1.455 for all four). In the model `latency + stamp_offset = 0.152` regardless of stamp_error, so what changes is the physical lidar latency (0.042 -> 0.182 s) and, for the EKF offset, d = 0.152 - offset.
| controller | ref (0.19, EKF 0.19) | (b) stamp_error 0.05, EKF offset 0.05 (consistent, delta 0) | (a) stamp_error 0.05, EKF offset 0.19 (as on the robot, delta -0.14) |
|---|---|---|---|
| tuned PID | 1.455 | 1.477 | 31 |
| SMC (PI equiv.) | 1.455 | 1.468 | 5.1 |
| ADRC | 1.455 | 1.454 | 2.8 |
| baseline PID | 1.455 | 1.459 | 5.1 |
(b): change <= +0.02 (worst case moves from sysid_upper in all; nominal 1.27-1.30, steps 1.34-1.37), all stable. (a): if the true error were 0.05 s and the EKF kept 0.19, the loops would be near the stability limit; (a) is over-compensation by 0.14 s, beyond the -0.10 s of the earlier lag grid. The belt runs worked with 0.19, which is consistent with a true effective lag near 0.19-0.23, not with 0.05.

**LAB_NEXT.md:** section (e), tape length and 3-revolution timings at 1.0 / 1.5 / 2.0 km/h, added.
